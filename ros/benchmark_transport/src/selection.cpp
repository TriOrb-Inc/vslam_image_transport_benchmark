#include "selection.hpp"
#include <algorithm>
#include <stdexcept>

namespace benchmark_transport {
namespace {
void increment(Json & counters, const char * name, size_t amount = 1) {
  counters[name] = counters.at(name).get<uint64_t>() + amount;
}
}

SelectionWorker::SelectionWorker(const Json & config)
    : Worker(config), sync_(config.at("sync_cameras")), latest_(config.at("queue_policy") == "latest"),
      limit_(config.at("max_wait_ms").get<int>()), byte_limit_(config.at("max_buffer_bytes")) {
  if ((!latest_ && config.at("queue_policy") != "deadline") ||
      limit_.count() <= 0 || !byte_limit_ || config.at("streams").empty()) {
    throw std::runtime_error("Invalid H.264 image selection configuration");
  }
  for (const auto * key : {"queue_policy", "sync_cameras", "max_wait_ms", "max_buffer_bytes"}) {
    stats_[key] = config.at(key);
  }
  stats_["published_groups"] = stats_["dropped_groups"] = 0;
  stats_["streams"] = Json::array();
  Json counters = {{"received_frames", 0}, {"published_frames", 0}, {"dropped_frames", 0}};
  for (const auto * key : {"expired_frames", "replaced_frames", "incomplete_frames",
                           "cancelled_frames", "buffer_limit_frames"}) {
    counters[key] = stats_[key] = 0;
  }
  for (const auto & stream : config.at("streams")) {
    const size_t camera = publishers_.size();
    stats_["streams"].push_back(counters);
    publishers_.push_back(create_publisher<Image>(stream.at("output_topic"), rclcpp::QoS(5).reliable()));
    subscriptions_.push_back(create_subscription<Image>(stream.at("input_topic"), rclcpp::QoS(5).reliable(),
        [this, camera](Image::SharedPtr image) {
          guarded([&] { receive(camera, std::move(image)); });
        }));
  }
  in_flight_.resize(publishers_.size());
  feedback_ = create_subscription<LinkCompletion>(config.at("feedback_topic"), rclcpp::QoS(128).reliable(),
      [this](const LinkCompletion & msg) { guarded([&] { completed(msg.data); }); });
}

void SelectionWorker::update_queue() {
  stats_["queued_frames"] = frames_;
  stats_["buffer_bytes"] = bytes_;
  stats_["peak_buffer_bytes"] = std::max(stats_["peak_buffer_bytes"].get<size_t>(), bytes_);
  stats_["in_flight"] = outstanding_;
}

void SelectionWorker::account(size_t camera, const Image & image, const char * reason, double wait_ms) {
  auto & stream = stats_["streams"][camera];
  --frames_;
  bytes_ -= image.data.size();
  if (reason) {
    increment(stats_, "dropped_frames");
    increment(stats_, reason);
    increment(stream, "dropped_frames");
    increment(stream, reason);
  } else {
    published(wait_ms);
    increment(stats_, "output_bytes", image.data.size());
    increment(stream, "published_frames");
  }
}

SelectionWorker::Queue::iterator SelectionWorker::discard(Queue::iterator it, const char * reason) {
  if (sync_ && complete(*it)) increment(stats_, "dropped_groups");
  for (size_t i = 0; i < it->images.size(); ++i) {
    if (it->images[i]) account(i, *it->images[i], reason, 0);
  }
  return waiting_.erase(it);
}

void SelectionWorker::receive(size_t camera, Image::SharedPtr image) {
  const auto stamp = rclcpp::Time(image->header.stamp).nanoseconds();
  const auto size = image->data.size();
  if (!size) throw std::runtime_error("Empty H.264 input image");
  received(size);
  increment(stats_["streams"][camera], "received_frames");
  auto it = waiting_.end();
  if (sync_) {
    // Each occurrence consumes at most one image per camera, even for duplicate stamps.
    it = std::find_if(waiting_.begin(), waiting_.end(), [&](const Group & group) {
      return group.stamp == stamp && !group.images[camera];
    });
  }
  if (it == waiting_.end()) {
    waiting_.push_back({stamp, last_input_, std::vector<Image::SharedPtr>(publishers_.size())});
    it = std::prev(waiting_.end());
  }
  it->images[camera] = std::move(image);
  ++it->count;
  ++frames_;
  bytes_ += size;
  if (complete(*it)) {
    // A partial next set must never replace the last complete one. All inputs
    // are ordered per topic. A missing eye must not block later full sets.
    for (auto prev = waiting_.begin(); prev != it;) {
      if (!complete(*prev)) prev = discard(prev, "incomplete_frames");
      else if (latest_ && (sync_ || prev->images[camera])) prev = discard(prev, "replaced_frames");
      else ++prev;
    }
  }
  while (bytes_ > byte_limit_) discard(waiting_.begin(), "buffer_limit_frames");
  update_queue();
  service();
}

void SelectionWorker::completed(size_t camera) {
  if (camera >= in_flight_.size() || !in_flight_[camera]) {
    throw std::runtime_error("Unexpected H.264 link completion");
  }
  in_flight_[camera] = false;
  --outstanding_;
  update_queue();
  service();
}

void SelectionWorker::service() {
  const auto now = Clock::now();
  if (outstanding_ && now - dispatched_ > std::chrono::seconds(35)) {
    throw std::runtime_error("H.264 link completion timed out. Check encoder input and DDS reception.");
  }
  while (!waiting_.empty()) {
    auto & front = waiting_.front();
    const bool expired = !latest_ && now - front.arrival > limit_;
    if (!complete(front)) {
      if (!expired && !(draining_ && now - last_input_ >= std::chrono::milliseconds(500))) break;
      discard(waiting_.begin(), "incomplete_frames");
    } else if (expired) {
      discard(waiting_.begin(), "expired_frames");
    } else {
      if (outstanding_) break;
      // One decision per set. Even a large IDR is sent in full. Do not
      // admit a new set until every camera has left the shared link.
      dispatched_ = now;
      const double wait_ms = std::chrono::duration<double, std::milli>(now - front.arrival).count();
      for (size_t i = 0; i < front.images.size(); ++i) {
        if (!front.images[i]) continue;
        publishers_[i]->publish(*front.images[i]);
        in_flight_[i] = true;
        ++outstanding_;
        account(i, *front.images[i], nullptr, wait_ms);
      }
      if (sync_) increment(stats_, "published_groups");
      waiting_.pop_front();
    }
    update_queue();
  }
}

size_t SelectionWorker::subscribers() const {
  size_t count = 0;
  for (const auto & pub : publishers_) count += pub->get_subscription_count();
  return count;
}

void SelectionWorker::update_status() {
  stats_["receiver_connected"] = feedback_->get_publisher_count() > 0 &&
      std::all_of(publishers_.begin(), publishers_.end(), [](const auto & pub) {
        return pub->get_subscription_count() > 0;
      });
}

void SelectionWorker::stopped() {
  while (!waiting_.empty()) discard(waiting_.begin(), "cancelled_frames");
  update_queue();
  Worker::stopped();
}
}
