#pragma once

#include "worker.hpp"
#include <list>

namespace benchmark_transport {
// Only raw images can be replaced safely. Keep the player and timing observer
// upstream of this queue, and the per-camera H.264 reference chains downstream.
class SelectionWorker : public Worker {
 public:
  explicit SelectionWorker(const Json & config);
  void stopped() override;

 protected:
  void service() override;
  void update_status() override;
  bool empty() const override { return waiting_.empty() && outstanding_ == 0; }
  size_t subscribers() const override;

 private:
  struct Group {
    int64_t stamp;
    Clock::time_point arrival;
    std::vector<Image::SharedPtr> images;
    size_t count{0};
  };
  using Queue = std::list<Group>;
  void receive(size_t camera, Image::SharedPtr image);
  void completed(size_t camera);
  Queue::iterator discard(Queue::iterator it, const char * reason);
  void account(size_t camera, const Image & image, const char * reason, double wait_ms);
  void update_queue();
  bool complete(const Group & group) const {
    return !sync_ || group.count == publishers_.size();
  }
  bool sync_, latest_;
  std::chrono::milliseconds limit_;
  size_t byte_limit_, bytes_{0}, frames_{0}, outstanding_{0};
  Queue waiting_;
  Clock::time_point dispatched_;
  std::vector<bool> in_flight_;
  std::vector<rclcpp::Publisher<Image>::SharedPtr> publishers_;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> subscriptions_;
  rclcpp::Subscription<LinkCompletion>::SharedPtr feedback_;
};
}
