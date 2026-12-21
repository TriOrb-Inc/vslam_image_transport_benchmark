#include "worker.hpp"
#include <cmath>
#include <functional>
#include <stdexcept>

namespace benchmark_transport {
EncoderWorker::EncoderWorker(const Json & config) : Worker(config) {
  const auto & options = config.at("h264");
  const int gop = options.at("gop_size");
  encoder_.setLogger(get_logger());
  encoder_.setEncoder("libx264");
  encoder_.setMeasurePerformance(false);
  encoder_.setGOPSize(gop);
  encoder_.setMaxBFrames(0);
  encoder_.setQMax(-1);
  encoder_.setFrameRate(static_cast<int>(std::round(options.value("frame_rate", 20.0) * 1000)), 1000);
  encoder_.setAVSourcePixelFormat("yuv420p");
  encoder_.addAVOption("preset", options.at("preset"));
  encoder_.addAVOption("tune", "zerolatency");
  encoder_.addAVOption("x264-params", "threads=1:scenecut=0:open-gop=0:bframes=0:rc-lookahead=0:sync-lookahead=0:repeat-headers=1:keyint=" +
    std::to_string(gop) + ":min-keyint=" + std::to_string(gop));
  const std::string quality = options.at("quality_mode");
  if (quality == "bitrate") {
    encoder_.setBitRate(options.at("bitrate_kbps").get<int>() * 1000);
  } else {
    encoder_.setBitRate(0);
    encoder_.addAVOption(quality, options.at(quality).dump());
  }
  pub_ = create_publisher<Packet>(config.at("output_topic"), rclcpp::QoS(64).reliable());
  sub_ = create_subscription<Image>(config.at("input_topic"), rclcpp::QoS(5).reliable(),
    [this](Image::SharedPtr image) { guarded([&] { receive(std::move(image)); last_input_ = Clock::now(); }); });
}

void EncoderWorker::receive(Image::SharedPtr image) {
  received(image->data.size());
  encode_started_ = Clock::now();
  if (image->encoding != "mono8" && image->encoding != "rgb8" && image->encoding != "bgr8") {
    throw std::runtime_error("H.264 input encoding must be mono8, rgb8 or bgr8");
  }
  if (image->width == 0 || image->height == 0 || image->width % 2 || image->height % 2) {
    throw std::runtime_error("H.264 yuv420p requires positive even image dimensions");
  }
  if (image->data.size() < static_cast<size_t>(image->step) * image->height) {
    throw std::runtime_error("Image data is shorter than height * step");
  }
  if (!encoder_.isInitialized()) {
    width_ = image->width; height_ = image->height; encoding_ = image->encoding;
    encoder_.setCVBridgeTargetFormat(image->encoding);
    using namespace std::placeholders;
    if (!encoder_.initialize(width_, height_,
        std::bind(&EncoderWorker::packet, this, _1, _2, _3, _4, _5, _6, _7, _8, _9), encoding_)) {
      throw std::runtime_error("Cannot initialize libx264 encoder");
    }
  } else if (image->width != width_ || image->height != height_ || image->encoding != encoding_) {
    throw std::runtime_error("Image dimensions or encoding changed within a run");
  }
  encoder_.encodeImage(*image);
}

void EncoderWorker::packet(const std::string & frame_id, const rclcpp::Time & stamp,
    const std::string & encoding, uint32_t width, uint32_t height,
    uint64_t pts, uint8_t flags, uint8_t * data, size_t size) {
  auto message = std::make_unique<Packet>();
  message->header.frame_id = frame_id; message->header.stamp = stamp;
  message->encoding = encoding; message->width = width; message->height = height;
  message->pts = pts; message->flags = flags; message->data.assign(data, data + size);
  pub_->publish(std::move(message));
  const char * kind = (flags & AV_PKT_FLAG_KEY) ? "keyframes" : "pframes";
  stats_[kind] = stats_[kind].get<uint64_t>() + 1;
  stats_["output_bytes"] = stats_["output_bytes"].get<uint64_t>() + size;
  const double duration = elapsed_ms(encode_started_);
  published(duration);
  record_frame(stamp.nanoseconds(), size, (flags & AV_PKT_FLAG_KEY) != 0, nullptr, duration, pts);
}

void EncoderWorker::flush() {
  if (encoder_.isInitialized()) encoder_.flush();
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
