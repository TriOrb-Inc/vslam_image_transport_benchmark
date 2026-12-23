#include "worker.hpp"
#include <algorithm>
#include <stdexcept>

namespace benchmark_transport {
namespace {
void increment(Json & counters, const char * name, uint64_t amount = 1) {
  counters[name] = counters.at(name).get<uint64_t>() + amount;
}
}

BandwidthWorker::BandwidthWorker(const Json & config)
    : Worker(config), kbps_(config.at("bandwidth_kbps").get<uint64_t>()),
      byte_limit_(config.at("max_buffer_bytes").get<size_t>()),
      backlog_limit_(config.at("max_backlog_ms").get<int>()) {
  if (!kbps_ || !byte_limit_ || backlog_limit_.count() <= 0 || config.at("streams").empty()) {
    throw std::runtime_error("Invalid H.264 bandwidth configuration");
  }
  stats_["bandwidth_kbps"] = kbps_;
  stats_["max_buffer_bytes"] = byte_limit_;
  stats_["max_backlog_ms"] = backlog_limit_.count();
  stats_["payload_kbps"] = nullptr;
  stats_["dropped_bytes"] = 0;
  stats_["buffer_limit_drops"] = 0;
  stats_["backlog_limit_drops"] = 0;
  stats_["cancelled_frames"] = 0;
  stats_["streams"] = Json::array();
  if (config.contains("feedback_topic")) {
    feedback_ = create_publisher<LinkCompletion>(config.at("feedback_topic"), rclcpp::QoS(128).reliable());
  }
  for (const auto & stream : config.at("streams")) {
    const size_t camera = publishers_.size();
    stats_["streams"].push_back({
      {"received_frames", 0}, {"published_frames", 0}, {"dropped_frames", 0},
      {"input_bytes", 0}, {"output_bytes", 0}, {"dropped_bytes", 0}});
    publishers_.push_back(create_publisher<Packet>(stream.at("output_topic"), rclcpp::QoS(64).reliable()));
    subscriptions_.push_back(create_subscription<Packet>(stream.at("input_topic"), rclcpp::QoS(64).reliable(),
        [this, camera](Packet::SharedPtr packet) {
          guarded([&] { receive(camera, std::move(packet)); });
        }));
  }
}

// Selection admits at most one batch at a time. Every terminal outcome
// releases exactly one camera, including the link's emergency safety limits.
void BandwidthWorker::complete(size_t camera) {
  if (!feedback_) return;
  LinkCompletion msg;
  msg.data = camera;
  feedback_->publish(msg);
}

void BandwidthWorker::drop(size_t camera, const Packet & packet, const char * reason) {
  const auto bytes = packet.data.size();
  increment(stats_, reason);
  increment(stats_, "dropped_frames");
  increment(stats_, "dropped_bytes", bytes);
  auto & stream = stats_["streams"][camera];
  increment(stream, "dropped_frames");
  increment(stream, "dropped_bytes", bytes);
  write_record({{"camera", camera}, {"pts", packet.pts},
                {"bandwidth_ms", nullptr}, {"bandwidth_drop", reason}});
  complete(camera);
}

void BandwidthWorker::receive(size_t camera, Packet::SharedPtr packet) {
  const auto arrival = Clock::now();
  if (first_input_ == Clock::time_point{}) first_input_ = arrival;
  const auto size = packet->data.size();
  received(size);
  auto & stream = stats_["streams"][camera];
  increment(stream, "received_frames");
  increment(stream, "input_bytes", size);
  if (size > byte_limit_ - bytes_) {
    drop(camera, *packet, "buffer_limit_drops");
    return;
  }
  // Decimal kbit/s, charged once per compressed payload, including I-frames.
  // Never block an encoder callback and never accumulate credit while idle.
  const auto transmission = std::chrono::nanoseconds((size * 8000000ULL + kbps_ - 1) / kbps_);
  const auto pending = queue_.empty() ? Clock::duration::zero() :
      std::max(next_release_, arrival) - arrival + behind_front_;
  if (pending + transmission > backlog_limit_) {
    drop(camera, *packet, "backlog_limit_drops");
    return;
  }
  if (queue_.empty()) next_release_ = arrival + transmission;
  else behind_front_ += transmission;
  queue_.push_back({camera, std::move(packet), arrival, transmission});
  bytes_ += size;
  stats_["queued_frames"] = queue_.size();
  stats_["buffer_bytes"] = bytes_;
  stats_["peak_buffer_bytes"] = std::max(stats_["peak_buffer_bytes"].get<size_t>(), bytes_);
}

void BandwidthWorker::service() {
  while (!queue_.empty() && rclcpp::ok() && next_release_ <= Clock::now()) {
    const auto & entry = queue_.front();
    const auto size = entry.packet->data.size();
    publishers_[entry.camera]->publish(*entry.packet);
    const double duration = elapsed_ms(entry.arrival);
    published(duration);
    write_record({{"camera", entry.camera}, {"pts", entry.packet->pts},
                  {"bandwidth_ms", duration}, {"bandwidth_drop", nullptr}});
    increment(stats_, entry.packet->flags & AV_PKT_FLAG_KEY ? "keyframes" : "pframes");
    auto & stream = stats_["streams"][entry.camera];
    increment(stream, "published_frames");
    increment(stream, "output_bytes", size);
    increment(stats_, "output_bytes", size);
    const double elapsed = elapsed_ms(first_input_);
    if (elapsed > 0) stats_["payload_kbps"] = stats_["output_bytes"].get<uint64_t>() * 8.0 / elapsed;
    bytes_ -= size;
    complete(entry.camera);
    queue_.pop_front();
    if (!queue_.empty()) {
      // Compensate for at most one 1 ms timer tick. A stalled process must not
      // dump its whole backlog to the network when the executor resumes.
      const auto duration = queue_.front().transmission;
      next_release_ = std::max(next_release_, Clock::now() - std::chrono::milliseconds(1)) + duration;
      behind_front_ -= duration;
    }
  }
  stats_["queued_frames"] = queue_.size();
  stats_["buffer_bytes"] = bytes_;
}

size_t BandwidthWorker::subscribers() const {
  size_t count = 0;
  for (const auto & pub : publishers_) count += pub->get_subscription_count();
  return count;
}

void BandwidthWorker::update_status() {
  bool connected = !feedback_ || feedback_->get_subscription_count() > 0;
  for (size_t i = 0; i < publishers_.size(); ++i) {
    auto & stream = stats_["streams"][i];
    packet_connection(publishers_[i], stream);
    connected = connected && stream.at("receiver_connected").get<bool>();
  }
  stats_["receiver_connected"] = connected;
}

void BandwidthWorker::flush() {
  const auto deadline = Clock::now() + std::chrono::seconds(2);
  for (const auto & pub : publishers_) {
    const auto remaining = std::max(Clock::duration::zero(), deadline - Clock::now());
    if (!pub->wait_for_all_acked(remaining)) throw std::runtime_error("H.264 link acknowledgement timed out");
  }
}

void BandwidthWorker::stopped() {
  for (const auto & entry : queue_) drop(entry.camera, *entry.packet, "cancelled_frames");
  queue_.clear();
  stats_["queued_frames"] = 0;
  stats_["buffer_bytes"] = 0;
  Worker::stopped();
}
}
