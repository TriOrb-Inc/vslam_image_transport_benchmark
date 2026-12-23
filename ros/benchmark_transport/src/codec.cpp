#include "worker.hpp"
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <stdexcept>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}

namespace benchmark_transport {
namespace {
void check_av(int result, const std::string & action) {
  if (result >= 0) return;
  char reason[AV_ERROR_MAX_STRING_SIZE] = {};
  av_strerror(result, reason, sizeof(reason));
  throw std::runtime_error(action + ": " + reason);
}
}

// ffmpeg_encoder_decoder 3.0.1 has no per-frame IDR control. Use one libx264
// context for the entire stream so shifting the GOP never restarts rate control
// or resets PTS. The wire format remains compatible with its decoder.
struct EncoderWorker::Encoder {
  int gop;
  int offset;
  int64_t next_pts{0};
  AVCodecContext * context{nullptr};
  AVFrame * frame{nullptr};
  AVPacket * packet{nullptr};
  SwsContext * color{nullptr};
  std::string encoding;

  explicit Encoder(const Json & options)
      : gop(options.at("gop_size")), offset(options.value("keyframe_offset", 0)) {
    if (gop < 1 || offset < 0 || offset >= gop) {
      throw std::runtime_error("H.264 keyframe_offset must be in [0, gop_size)");
    }
  }
  ~Encoder() {
    sws_freeContext(color);
    av_packet_free(&packet);
    av_frame_free(&frame);
    avcodec_free_context(&context);
  }
  Encoder(const Encoder &) = delete;
  Encoder & operator=(const Encoder &) = delete;

  void open(const Image & image, const Json & options) {
    const auto * codec = avcodec_find_encoder_by_name("libx264");
    if (!codec) throw std::runtime_error("libx264 encoder is unavailable");
    context = avcodec_alloc_context3(codec);
    frame = av_frame_alloc();
    packet = av_packet_alloc();
    if (!context || !frame || !packet) throw std::bad_alloc();
    encoding = image.encoding;
    context->width = frame->width = image.width;
    context->height = frame->height = image.height;
    context->pix_fmt = context->sw_pix_fmt = AV_PIX_FMT_YUV420P;
    frame->format = context->pix_fmt;
    context->framerate = {static_cast<int>(std::round(options.value("frame_rate", 20.0) * 1000)), 1000};
    context->time_base = av_inv_q(context->framerate);
    context->gop_size = gop;
    context->max_b_frames = 0;
    context->qmax = -1;
    const auto set = [this](const std::string & key, const std::string & value) {
      check_av(av_opt_set(context->priv_data, key.c_str(), value.c_str(), 0), "libx264 " + key);
    };
    set("preset", options.at("preset"));
    set("tune", "zerolatency");
    set("x264-params", "threads=1:scenecut=0:open-gop=0:bframes=0:rc-lookahead=0:sync-lookahead=0:repeat-headers=1:keyint=" +
        std::to_string(gop) + ":min-keyint=" + std::to_string(gop));
    if (offset) set("forced-idr", "1");
    const std::string quality = options.at("quality_mode");
    if (quality == "bitrate") {
      context->bit_rate = options.at("bitrate_kbps").get<int>() * 1000;
    } else {
      context->bit_rate = 0;
      set(quality, options.at(quality).dump());
    }
    check_av(avcodec_open2(context, codec, nullptr), "Opening libx264");
    check_av(av_frame_get_buffer(frame, 64), "Allocating YUV frame");
    if (encoding != "mono8") {
      color = sws_getContext(frame->width, frame->height, encoding == "rgb8" ? AV_PIX_FMT_RGB24 : AV_PIX_FMT_BGR24,
                             frame->width, frame->height, context->pix_fmt, SWS_FAST_BILINEAR | SWS_ACCURATE_RND,
                             nullptr, nullptr, nullptr);
      if (!color) throw std::runtime_error("Cannot create H.264 color converter");
    }
  }

  const AVPacket & encode(const Image & image) {
    check_av(av_frame_make_writable(frame), "Preparing YUV frame");
    if (color) {
      const uint8_t * planes[] = {image.data.data(), nullptr, nullptr, nullptr};
      const int strides[] = {static_cast<int>(image.step), 0, 0, 0};
      if (sws_scale(color, planes, strides, 0, frame->height, frame->data, frame->linesize) != frame->height) {
        throw std::runtime_error("Incomplete H.264 color conversion");
      }
    } else {
      // Match the ROS wrapper's mono8 convention: preserve luma and zero both chroma planes.
      av_image_copy_plane(frame->data[0], frame->linesize[0], image.data.data(), image.step,
                          frame->width, frame->height);
      for (int i : {1, 2}) {
        std::memset(frame->data[i], 0, static_cast<size_t>(frame->linesize[i]) * (frame->height / 2));
      }
    }
    frame->pts = next_pts++;
    // Frame zero is always an IDR. Only the first GOP is shorter on shifted streams.
    const bool phased = offset && frame->pts % gop == offset;
    frame->pict_type = phased ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
    check_av(avcodec_send_frame(context, frame), "Sending H.264 frame");
    // With zerolatency, no B frames and no lookahead, each input immediately
    // yields exactly one access unit. Never attach a header to a delayed frame.
    check_av(avcodec_receive_packet(context, packet), "Receiving H.264 packet");
    if (packet->pts != frame->pts || bool(packet->flags & AV_PKT_FLAG_KEY) !=
        (frame->pts == 0 || frame->pts % gop == offset)) {
      throw std::runtime_error("libx264 output does not match the requested PTS or keyframe schedule");
    }
    return *packet;
  }
};

EncoderWorker::EncoderWorker(const Json & config)
    : Worker(config), encoder_(std::make_unique<Encoder>(config.at("h264"))) {
  stats_["keyframe_offset"] = encoder_->offset;
  pub_ = create_publisher<Packet>(config.at("output_topic"), rclcpp::QoS(64).reliable());
  sub_ = create_subscription<Image>(config.at("input_topic"), rclcpp::QoS(5).reliable(),
    [this](Image::SharedPtr image) { guarded([&] { receive(std::move(image)); last_input_ = Clock::now(); }); });
}

EncoderWorker::~EncoderWorker() = default;

void EncoderWorker::receive(Image::SharedPtr image) {
  received(image->data.size());
  const auto start = Clock::now();
  if (image->encoding != "mono8" && image->encoding != "rgb8" && image->encoding != "bgr8") {
    throw std::runtime_error("H.264 input encoding must be mono8, rgb8 or bgr8");
  }
  if (image->width == 0 || image->height == 0 || image->width % 2 || image->height % 2) {
    throw std::runtime_error("H.264 yuv420p requires positive even image dimensions");
  }
  if (image->step > std::numeric_limits<int>::max() ||
      image->step < static_cast<size_t>(image->width) * (image->encoding == "mono8" ? 1 : 3) ||
      image->data.size() < static_cast<size_t>(image->step) * image->height) {
    throw std::runtime_error("Invalid H.264 input image stride or data length");
  }
  if (!encoder_->context) {
    encoder_->open(*image, config_.at("h264"));
  } else if (image->width != static_cast<uint32_t>(encoder_->frame->width) ||
             image->height != static_cast<uint32_t>(encoder_->frame->height) || image->encoding != encoder_->encoding) {
    throw std::runtime_error("Image dimensions or encoding changed within a run");
  }
  const auto & packet = encoder_->encode(*image);
  auto message = std::make_unique<Packet>();
  message->header = image->header;
  message->encoding = "h264;yuv420p;" + image->encoding + ";" + image->encoding;
  message->width = image->width;
  message->height = image->height;
  message->pts = packet.pts;
  message->flags = packet.flags;
  message->data.assign(packet.data, packet.data + packet.size);
  pub_->publish(std::move(message));
  const bool keyframe = packet.flags & AV_PKT_FLAG_KEY;
  const char * kind = keyframe ? "keyframes" : "pframes";
  stats_[kind] = stats_[kind].get<uint64_t>() + 1;
  stats_["output_bytes"] = stats_["output_bytes"].get<uint64_t>() + packet.size;
  const double duration = elapsed_ms(start);
  published(duration);
  record_frame(rclcpp::Time(image->header.stamp).nanoseconds(), packet.size, keyframe, nullptr, duration, packet.pts);
}

void EncoderWorker::flush() {
  if (encoder_->context) {
    check_av(avcodec_send_frame(encoder_->context, nullptr), "Flushing H.264 encoder");
    if (avcodec_receive_packet(encoder_->context, encoder_->packet) != AVERROR_EOF) {
      throw std::runtime_error("Unexpected pending H.264 packet in zero-latency mode");
    }
  }
  if (!pub_->wait_for_all_acked(std::chrono::seconds(2))) {
    throw std::runtime_error("H.264 output acknowledgement timed out");
  }
}

void EncoderWorker::update_status() {
  packet_connection(pub_, stats_);
}

DecoderWorker::DecoderWorker(const Json & config) : Worker(config) {
  reset_decoder();
  pub_ = create_publisher<Image>(config.at("output_topic"), rclcpp::QoS(5).reliable());
  sub_ = create_subscription<Packet>(config.at("input_topic"), rclcpp::QoS(64).reliable(),
    [this](Packet::SharedPtr packet) { guarded([&] { receive(std::move(packet)); last_input_ = Clock::now(); }); });
}

void DecoderWorker::reset_decoder() {
  // Library reset() leaves its PTS/header map alive in 3.0.1. Destroy the whole
  // decoder so a damaged stream cannot attach an old stamp to the next replay.
  decoder_ = std::make_unique<ffmpeg_encoder_decoder::Decoder>();
  decoder_->setLogger(get_logger());
  decoder_->setMeasurePerformance(false);
}

void DecoderWorker::receive(Packet::SharedPtr packet) {
  received(packet->data.size());
  decode_started_ = Clock::now();
  const bool keyframe = (packet->flags & AV_PKT_FLAG_KEY) != 0;
  // PTS reset indicates a new replay. A gap invalidates inter-frame references;
  // resume only at the next independently decodable IDR frame.
  if (have_pts_ && (packet->pts != last_pts_ + 1 || packet->encoding != encoding_)) {
    reset_decoder();
    stats_["decoder_resets"] = stats_.value("decoder_resets", 0) + 1;
  }
  last_pts_ = packet->pts; have_pts_ = true; encoding_ = packet->encoding;
  if (!decoder_->isInitialized()) {
    if (!keyframe) {
      stats_["dropped_frames"] = stats_["dropped_frames"].get<uint64_t>() + 1;
      return;
    }
    using namespace std::placeholders;
    if (!decoder_->initialize(packet->encoding,
        std::bind(&DecoderWorker::frame, this, _1, _2, _3), "h264")) {
      throw std::runtime_error("Cannot initialize H.264 decoder");
    }
  }
  if (!decoder_->decodePacket(packet->encoding, packet->data.data(), packet->data.size(),
      packet->pts, packet->header.frame_id, packet->header.stamp)) {
    reset_decoder();
    stats_["dropped_frames"] = stats_["dropped_frames"].get<uint64_t>() + 1;
    stats_["decode_errors"] = stats_.value("decode_errors", 0) + 1;
  }
}

void DecoderWorker::frame(const Image::ConstSharedPtr & image, bool keyframe, const std::string &) {
  pub_->publish(*image);
  const char * kind = keyframe ? "keyframes" : "pframes";
  stats_[kind] = stats_[kind].get<uint64_t>() + 1;
  stats_["output_bytes"] = stats_["output_bytes"].get<uint64_t>() + image->data.size();
  stats_["output_encoding"] = image->encoding;
  stats_["width"] = image->width;
  stats_["height"] = image->height;
  published(elapsed_ms(decode_started_));
}

void DecoderWorker::flush() {
  if (decoder_->isInitialized() && !decoder_->flush()) throw std::runtime_error("Decoder flush failed");
  if (!pub_->wait_for_all_acked(std::chrono::seconds(2))) {
    throw std::runtime_error("Decoded output acknowledgement timed out");
  }
}
}
