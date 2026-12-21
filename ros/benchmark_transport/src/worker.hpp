#pragma once

#include <chrono>
#include <deque>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <ffmpeg_encoder_decoder/encoder.hpp>
#include <ffmpeg_encoder_decoder/decoder.hpp>
#include <ffmpeg_image_transport_msgs/msg/ffmpeg_packet.hpp>

namespace benchmark_transport {
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;
using Image = sensor_msgs::msg::Image;
using Packet = ffmpeg_image_transport_msgs::msg::FFMPEGPacket;

// One worker per camera for encoding/decoding and delays; the optional
// bandwidth worker is shared by every camera in the run.
class Worker : public rclcpp::Node {
 public:
  explicit Worker(const Json & config);
  ~Worker() override;
  void start();
  void fail(const std::string & error);
  virtual void stopped();
  bool failed() const { return !error_.empty(); }

 protected:
  virtual void service() {}
  virtual bool empty() const { return true; }
  virtual void flush() {}
  virtual void update_status() {}
  virtual size_t subscribers() const = 0;
  void received(size_t bytes);
  void published(double duration_ms);
  void record_frame(int64_t stamp_ns, size_t bytes, Json keyframe, Json requested_ms,
                    double duration_ms, Json pts = nullptr);
  void write_record(const Json & row);
  void packet_connection(const rclcpp::Publisher<Packet>::SharedPtr & pub, Json & stats);
  void snapshot();
  void guarded(const std::function<void()> & fn);
  const Json config_;
  Json stats_;
  Clock::time_point last_input_;
  bool draining_{false};
  double elapsed_ms(Clock::time_point start) const;

 private:
  void tick();
  std::string error_;
  Clock::time_point last_status_;
  Clock::time_point last_progress_;
  double duration_sum_{0};
  std::deque<double> recent_durations_;
  std::ofstream records_;
  size_t max_records_{0};
  size_t record_count_{0};
  rclcpp::TimerBase::SharedPtr timer_;
};

class DelayWorker : public Worker {
 public:
  explicit DelayWorker(const Json & config);
  void stopped() override;
 protected:
  void service() override;
  void flush() override;
  bool empty() const override { return queue_.empty(); }
  size_t subscribers() const override { return pub_->get_subscription_count(); }
 private:
  struct Entry {
    Image::SharedPtr image;
    Clock::time_point arrival;
    Clock::time_point release;
    double requested_ms;
  };
  void receive(Image::SharedPtr image);
  std::deque<Entry> queue_;
  std::mt19937 random_;
  std::uniform_real_distribution<double> jitter_;
  bool common_jitter_;
  size_t bytes_{0};
  rclcpp::Publisher<Image>::SharedPtr pub_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
};

class BandwidthWorker : public Worker {
 public:
  explicit BandwidthWorker(const Json & config);
  void stopped() override;
 protected:
  void service() override;
  void flush() override;
  void update_status() override;
  bool empty() const override { return queue_.empty(); }
  size_t subscribers() const override;
 private:
  struct Entry {
    size_t camera;
    Packet::SharedPtr packet;
    Clock::time_point arrival;
    std::chrono::nanoseconds transmission;
  };
  void receive(size_t camera, Packet::SharedPtr packet);
  void drop(size_t camera, const Packet & packet, const char * reason);
  std::vector<rclcpp::Publisher<Packet>::SharedPtr> publishers_;
  std::vector<rclcpp::Subscription<Packet>::SharedPtr> subscriptions_;
  std::deque<Entry> queue_;
  uint64_t kbps_;
  size_t byte_limit_;
  std::chrono::milliseconds backlog_limit_;
  Clock::time_point first_input_{};
  Clock::time_point next_release_{};
  std::chrono::nanoseconds behind_front_{0};
  size_t bytes_{0};
};

class EncoderWorker : public Worker {
 public:
  explicit EncoderWorker(const Json & config);
 protected:
  void flush() override;
  void update_status() override;
  size_t subscribers() const override { return pub_->get_subscription_count(); }
 private:
  void receive(Image::SharedPtr image);
  void packet(const std::string & frame_id, const rclcpp::Time & stamp,
              const std::string & encoding, uint32_t width, uint32_t height,
              uint64_t pts, uint8_t flags, uint8_t * data, size_t size);
  ffmpeg_encoder_decoder::Encoder encoder_;
  Clock::time_point encode_started_;
  uint32_t width_{0}, height_{0};
  std::string encoding_;
  rclcpp::Publisher<Packet>::SharedPtr pub_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
};

class DecoderWorker : public Worker {
 public:
  explicit DecoderWorker(const Json & config);
 protected:
  void flush() override;
  size_t subscribers() const override { return pub_->get_subscription_count(); }
 private:
  void receive(Packet::SharedPtr packet);
  void reset_decoder();
  void frame(const Image::ConstSharedPtr & image, bool keyframe, const std::string & format);
  std::unique_ptr<ffmpeg_encoder_decoder::Decoder> decoder_;
  Clock::time_point decode_started_;
  std::string encoding_;
  uint64_t last_pts_{0};
  bool have_pts_{false};
  rclcpp::Publisher<Image>::SharedPtr pub_;
  rclcpp::Subscription<Packet>::SharedPtr sub_;
};
}
