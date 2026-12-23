#include "worker.hpp"
#include "selection.hpp"
#include <fstream>
#include <iostream>

int main(int argc, char ** argv) {
  using namespace benchmark_transport;
  Json config;
  try {
    if (argc < 2) throw std::runtime_error("usage: stream_worker CONFIG.json");
    std::ifstream input(argv[1]);
    input >> config;
    rclcpp::init(argc, argv);
    std::shared_ptr<Worker> worker;
    const std::string mode = config.at("mode");
    if (mode == "delay") worker = std::make_shared<DelayWorker>(config);
    else if (mode == "bandwidth") worker = std::make_shared<BandwidthWorker>(config);
    else if (mode == "selection") worker = std::make_shared<SelectionWorker>(config);
    else if (mode == "encoder") worker = std::make_shared<EncoderWorker>(config);
    else if (mode == "decoder") worker = std::make_shared<DecoderWorker>(config);
    else throw std::runtime_error("unknown worker mode");
    worker->start();
    rclcpp::spin(worker);
    worker->stopped();
    const bool failed = worker->failed();
    rclcpp::shutdown();
    return failed ? 1 : 0;
  } catch (const std::exception & e) {
    std::cerr << "Transport error: " << e.what() << std::endl;
    if (config.contains("stats_path")) {
      try { std::ofstream(config.at("stats_path").get<std::string>()) << Json({{"state", "error"}, {"error", e.what()}}).dump(); }
      catch (...) {}
    }
    rclcpp::shutdown();
    return 1;
  }
}
