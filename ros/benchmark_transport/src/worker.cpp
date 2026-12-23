#include "worker.hpp"
#include <algorithm>
#include <fstream>
#include <iostream>

namespace benchmark_transport {
Worker::Worker(const Json & config)
    : Node(config.at("node_name").get<std::string>()), config_(config),
      last_input_(Clock::now()), last_status_(Clock::now()), last_progress_(Clock::now()) {
  stats_ = {{"state", "starting"}, {"received_frames", 0}, {"published_frames", 0},
            {"dropped_frames", 0}, {"input_bytes", 0}, {"output_bytes", 0},
            {"queued_frames", 0}, {"buffer_bytes", 0}, {"peak_buffer_bytes", 0},
            {"keyframes", 0}, {"pframes", 0}, {"duration_mean_ms", 0.0},
            {"duration_p95_ms", 0.0}, {"duration_max_ms", 0.0}, {"error", nullptr}};
  if (config_.contains("records_path")) {
    max_records_ = config_.at("max_frame_records").get<size_t>();
    records_.exceptions(std::ios::badbit | std::ios::failbit);
    records_.open(config_.at("records_path").get<std::string>());
    stats_["frame_records_count"] = 0;
    stats_["frame_records_truncated"] = false;
  }
}

Worker::~Worker() { try { snapshot(); } catch (...) {} }

double Worker::elapsed_ms(Clock::time_point start) const {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

void Worker::start() {
  stats_["state"] = "running";
  snapshot();
  std::ofstream(config_.at("ready_path").get<std::string>()) << "ready\n";
  timer_ = create_wall_timer(std::chrono::milliseconds(1), [this] { guarded([this] { tick(); }); });
  RCLCPP_INFO(get_logger(), "Transport ready: %s", config_.at("mode").get<std::string>().c_str());
}

void Worker::guarded(const std::function<void()> & fn) {
  try { fn(); }
  catch (const std::exception & e) { fail(e.what()); }
  catch (...) { fail("unknown transport exception"); }
}

void Worker::fail(const std::string & error) {
  error_ = error;
  stats_["error"] = error;
  stats_["state"] = "error";
  try { snapshot(); } catch (...) {}
  RCLCPP_ERROR(get_logger(), "%s", error.c_str());
  rclcpp::shutdown();
}

void Worker::received(size_t bytes) {
  last_input_ = Clock::now();
  stats_["received_frames"] = stats_["received_frames"].get<uint64_t>() + 1;
  stats_["input_bytes"] = stats_["input_bytes"].get<uint64_t>() + bytes;
}

void Worker::stopped() {
  if (stats_["state"] != "finished" && stats_["state"] != "error") stats_["state"] = "stopped";
  snapshot();
}

void Worker::published(double duration_ms) {
  const auto count = stats_["published_frames"].get<uint64_t>() + 1;
  stats_["published_frames"] = count;
  duration_sum_ += duration_ms;
  stats_["duration_mean_ms"] = duration_sum_ / static_cast<double>(count);
  stats_["duration_max_ms"] = std::max(stats_["duration_max_ms"].get<double>(), duration_ms);
  recent_durations_.push_back(duration_ms);
  if (recent_durations_.size() > 2048) recent_durations_.pop_front();
}

void Worker::record_frame(int64_t stamp_ns, size_t bytes, Json keyframe, Json requested_ms,
                          double duration_ms, Json pts, int64_t publish_start_ns, int64_t publish_end_ns) {
  Json row = {{"stamp_ns", std::to_string(stamp_ns)}, {"output_bytes", bytes},
              {"keyframe", keyframe}, {"requested_ms", requested_ms}, {"duration_ms", duration_ms}};
  if (!pts.is_null()) row["pts"] = pts;
  if (publish_start_ns) {
    row["publish_start_ns"] = std::to_string(publish_start_ns);
    row["publish_end_ns"] = std::to_string(publish_end_ns);
  }
  write_record(row);
}

void Worker::write_record(const Json & row) {
  if (!records_.is_open()) return;
  if (record_count_ >= max_records_) {
    stats_["frame_records_truncated"] = true;
    return;
  }
  records_ << row.dump() << '\n';
  stats_["frame_records_count"] = ++record_count_;
}

void Worker::packet_connection(const rclcpp::Publisher<Packet>::SharedPtr & pub, Json & stats) {
  const auto endpoints = get_subscriptions_info_by_topic(pub->get_topic_name());
  const auto expected = config_.value("expected_receiver", std::string{});
  size_t receiver_count = 0;
  for (const auto & endpoint : endpoints) {
    const auto & name = endpoint.node_name();
    if (expected.empty() ? name.rfind("benchmark_", 0) == 0 && name.find("_receiver_") != std::string::npos
                         : name == expected) ++receiver_count;
  }
  stats["decoder_subscribers"] = receiver_count;
  stats["discovered_subscribers"] = endpoints.size();
  // A packet observer alone must not start playback. Wait for the actual link
  // worker, or for a local or external decoder on each public output.
  stats["receiver_connected"] = receiver_count > 0 && pub->get_subscription_count() >= endpoints.size();
}

void Worker::snapshot() {
  if (records_.is_open()) records_.flush();
  stats_["duration_sample_count"] = recent_durations_.size();
  stats_["duration_window_frames"] = 2048;
  if (!recent_durations_.empty()) {
    std::vector<double> values(recent_durations_.begin(), recent_durations_.end());
    std::sort(values.begin(), values.end());
    stats_["duration_p95_ms"] = values[static_cast<size_t>((values.size() - 1) * .95)];
  }
  // Replace the file atomically; readers never observe a partial JSON document.
  const auto destination = config_.at("stats_path").get<std::string>();
  const auto temporary = destination + ".tmp";
  std::ofstream output(temporary);
  output.exceptions(std::ios::badbit | std::ios::failbit);
  output << stats_.dump();
  output.close();
  std::filesystem::rename(temporary, destination);
}

void Worker::tick() {
  service();
  const auto now = Clock::now();
  if (now - last_status_ >= std::chrono::milliseconds(200)) {
    last_status_ = now;
    if (std::filesystem::exists(config_.at("drain_path").get<std::string>())) {
      draining_ = true;
      stats_["state"] = "draining";
    }
    stats_["output_subscribers"] = subscribers();
    update_status();
    snapshot();
  }
  if (draining_ && empty() && now - last_input_ >= std::chrono::milliseconds(500)) {
    flush();
    stats_["state"] = "finished";
    snapshot();
    rclcpp::shutdown();
    return;
  }
  if (now - last_progress_ >= std::chrono::seconds(5)) {
    last_progress_ = now;
    RCLCPP_INFO(get_logger(), "received=%lu published=%lu dropped=%lu queued=%lu",
      stats_["received_frames"].get<unsigned long>(), stats_["published_frames"].get<unsigned long>(),
      stats_["dropped_frames"].get<unsigned long>(), stats_["queued_frames"].get<unsigned long>());
  }
}
}
