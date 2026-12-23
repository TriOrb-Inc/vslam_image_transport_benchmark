#include "worker.hpp"
#include <algorithm>
#include <stdexcept>

namespace benchmark_transport {
namespace {
// Match the clock used by DDS source timestamps. Durations still use steady_clock.
int64_t epoch_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}
}

DelayWorker::DelayWorker(const Json & config)
    : Worker(config), random_(config.at("seed").get<uint32_t>()),
      jitter_(-config.at("jitter_ms").get<double>(), config.at("jitter_ms").get<double>()),
      common_jitter_(config.value("jitter_mode", "independent") == "common"),
      immediate_(config.value("dispatch_mode", "timer") == "immediate") {
  if (immediate_ && (config.at("delay_ms") != 0 || config.at("jitter_ms") != 0)) {
    throw std::invalid_argument("Immediate relay requires zero delay and jitter");
  }
  stats_["dispatch_mode"] = immediate_ ? "immediate" : "timer";
  // The application queue holds the deliberate delay; DDS only absorbs callback scheduling.
  pub_ = create_publisher<Image>(config.at("output_topic"), rclcpp::QoS(5).reliable());
  sub_ = create_subscription<Image>(config.at("input_topic"), rclcpp::QoS(5).reliable(),
    [this](Image::SharedPtr image) { guarded([&] { receive(std::move(image)); last_input_ = Clock::now(); }); });
}

void DelayWorker::receive(Image::SharedPtr image) {
  received(image->data.size());
  const auto byte_limit = config_.at("max_buffer_bytes").get<size_t>();
  const auto count_limit = config_.at("queue_size").get<size_t>();
  // Drop the incoming image rather than silently shortening the delay of queued images.
  if (queue_.size() >= count_limit || image->data.size() > byte_limit - bytes_) {
    stats_["dropped_frames"] = stats_["dropped_frames"].get<uint64_t>() + 1;
    return;
  }
  const auto arrival = Clock::now();
  double offset;
  if (common_jitter_) {
    // Key the draw by capture time, so a missing frame on one camera cannot
    // shift the random sequence seen by all subsequent synchronized images.
    const auto & stamp = image->header.stamp;
    std::seed_seq seed{config_.at("seed").get<uint32_t>(), static_cast<uint32_t>(stamp.sec), stamp.nanosec};
    std::mt19937 generator(seed);
    offset = jitter_(generator);
  } else {
    offset = jitter_(random_);
  }
  const double delay = std::max(0.0, config_.at("delay_ms").get<double>() + offset);
  auto release = arrival + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double, std::milli>(delay));
  // Independent jitter must not invert timestamps within a camera stream.
  if (!queue_.empty()) release = std::max(release, queue_.back().release);
  bytes_ += image->data.size();
  queue_.push_back({std::move(image), arrival, release, delay});
  stats_["peak_buffer_bytes"] = std::max(stats_["peak_buffer_bytes"].get<size_t>(), bytes_);
  stats_["queued_frames"] = queue_.size();
  stats_["buffer_bytes"] = bytes_;
  // Keep the same queue, publication and instrumentation in both modes.
  if (immediate_) service();
}

void DelayWorker::service() {
  while (!queue_.empty() && queue_.front().release <= Clock::now()) {
    auto entry = std::move(queue_.front());
    queue_.pop_front();
    bytes_ -= entry.image->data.size();
    stats_["output_bytes"] = stats_["output_bytes"].get<uint64_t>() + entry.image->data.size();
    // The message and its original header remain unchanged.
    const auto publish_start_ns = epoch_ns();
    pub_->publish(*entry.image);
    const auto publish_end_ns = epoch_ns();
    const double duration = elapsed_ms(entry.arrival);
    published(duration);
    const auto & stamp = entry.image->header.stamp;
    record_frame(static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec,
                 entry.image->data.size(), nullptr, entry.requested_ms, duration,
                 nullptr, publish_start_ns, publish_end_ns);
  }
  stats_["queued_frames"] = queue_.size();
  stats_["buffer_bytes"] = bytes_;
}

void DelayWorker::flush() {
  if (!pub_->wait_for_all_acked(std::chrono::seconds(2))) {
    throw std::runtime_error("Delayed output acknowledgement timed out");
  }
}

void DelayWorker::stopped() {
  stats_["cancelled_frames"] = queue_.size();
  stats_["dropped_frames"] = stats_["dropped_frames"].get<uint64_t>() + queue_.size();
  queue_.clear();
  stats_["queued_frames"] = 0;
  stats_["buffer_bytes"] = 0;
  Worker::stopped();
}
}
