// Observe the Fast DDS statistics topic only. There are no camera subscriptions.
#include <fastdds/dds/domain/DomainParticipant.hpp>
#include <fastdds/dds/domain/DomainParticipantFactory.hpp>
#include <fastdds/dds/domain/DomainParticipantListener.hpp>
#include <fastdds/dds/subscriber/DataReader.hpp>
#include <fastdds/dds/subscriber/Subscriber.hpp>
#include <fastdds/dds/topic/TypeSupport.hpp>
#include <fastdds/rtps/transport/UDPv4TransportDescriptor.h>
#include <fastdds/rtps/transport/shared_mem/SharedMemTransportDescriptor.h>
#include <fastdds/statistics/dds/subscriber/qos/DataReaderQos.hpp>
#include <fastdds/statistics/topic_names.hpp>
#include <fastrtps/utils/IPLocator.h>
#include <fastrtps/utils/md5.h>

#include <array>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <set>
#include <string>
#include <unistd.h>

namespace fdds = eprosima::fastdds::dds;
namespace rtps = eprosima::fastrtps::rtps;
namespace stats = eprosima::fastdds::statistics;
using ReturnCode = eprosima::fastrtps::types::ReturnCode_t;

namespace {
// Jazzy installs fastdds/statistics/types.idl but not the generated C++ types.
// WriterReaderData consists of two keyed GUIDs (octet[12] + octet[4] each)
// followed by a float. We only need the octets, independent of CDR byte order.
using Endpoints = std::array<uint8_t, 32>;

class HistoryType final : public fdds::TopicDataType {
 public:
  HistoryType() {
    setName("eprosima::fastdds::statistics::WriterReaderData");
    m_typeSize = 4 + sizeof(Endpoints) + 4;
    m_isGetKeyDefined = true;
  }

  bool deserialize(rtps::SerializedPayload_t *payload, void *sample) override {
    if (payload->length != m_typeSize || payload->data[0] != 0 ||
        (payload->data[1] != 0 && payload->data[1] != 1)) {
      return false;
    }
    std::memcpy(sample, payload->data + 4, sizeof(Endpoints));
    return true;
  }

  bool getKey(void *sample, rtps::InstanceHandle_t *key, bool) override {
    // DDS instance keys longer than 16 bytes use the standard RTPS key hash.
    MD5 md5;
    md5.update(static_cast<const uint8_t *>(sample), sizeof(Endpoints));
    md5.finalize();
    std::memcpy(key->value, md5.digest, 16);
    return true;
  }

  void *createData() override { return new Endpoints{}; }
  void deleteData(void *sample) override { delete static_cast<Endpoints *>(sample); }
  bool serialize(void *, rtps::SerializedPayload_t *) override { return false; }
  std::function<uint32_t()> getSerializedSizeProvider(void *) override {
    return []() { return 0u; };
  }
};

std::string hex(const uint8_t *ptr, size_t length) {
  constexpr char digits[] = "0123456789abcdef";
  std::string gid;
  gid.reserve(2 * length);
  for (size_t i = 0; i < length; ++i) {
    gid += digits[ptr[i] >> 4];
    gid += digits[ptr[i] & 15];
  }
  return gid;
}

// A discovery callback can run after the first statistic, so send the GID
// mapping separately. The parent retains the mapping for departed endpoints.
class Readers final : public fdds::DomainParticipantListener {
 public:
  Readers(char **begin, char **end) : topics_(begin, end) {}

  void on_subscriber_discovery(fdds::DomainParticipant *, rtps::ReaderDiscoveryInfo &&event) override {
    const auto &info = event.info;
    const std::string name = info.topicName().c_str();
    if (name.compare(0, 3, "rt/") != 0 || !topics_.count(name.substr(2))) return;
    const std::string type = info.typeName().c_str();
    if (type != "sensor_msgs::msg::dds_::Image_" &&
        type != "sensor_msgs::msg::dds_::CompressedImage_") return;
    const auto &guid = info.guid();
    auto id = hex(guid.guidPrefix.value, 12) + hex(guid.entityId.value, 4);
    std::printf("DDS reader %s %s\n", id.c_str(), name.c_str() + 2);
  }

 private:
  const std::set<std::string> topics_;
};

bool collect(fdds::DomainParticipant *participant) {
  fdds::TypeSupport type(new HistoryType);
  if (type.register_type(participant) != ReturnCode::RETCODE_OK) return false;
  auto *topic = participant->create_topic(stats::HISTORY_LATENCY_TOPIC, type.get_type_name(),
                                         fdds::TOPIC_QOS_DEFAULT);
  auto *subscriber = participant->create_subscriber(fdds::SUBSCRIBER_QOS_DEFAULT);
  if (!topic || !subscriber) return false;
  stats::dds::DataReaderQos qos;
  // Never replay a previous run from the transient-local statistics writer.
  qos.durability().kind = fdds::VOLATILE_DURABILITY_QOS;
  qos.resource_limits().max_instances = 256;
  qos.resource_limits().max_samples_per_instance = 256;
  qos.resource_limits().max_samples = 256 * 256;
  auto *reader = subscriber->create_datareader(topic, qos);
  if (!reader) return false;

  // Give a receiver that was started before the benchmark time to match.
  // Missing statistics must never hold up playback indefinitely.
  fdds::SubscriptionMatchedStatus matched;
  for (int i = 0; i < 100; ++i) {
    if (reader->get_subscription_matched_status(matched) != ReturnCode::RETCODE_OK) return false;
    if (matched.current_count > 0) break;
    poll(nullptr, 0, 10);
  }
  if (matched.current_count == 0) std::puts("DDS waiting");
  std::puts("DDS ready");
  pollfd control{STDIN_FILENO, POLLIN, 0};
  while (true) {
    fdds::SampleInfo info;
    Endpoints pair{};
    for (int i = 0; i < 1024; ++i) {
      const auto rc = reader->take_next_sample(&pair, &info);
      if (rc == ReturnCode::RETCODE_NO_DATA) break;
      if (rc != ReturnCode::RETCODE_OK) return false;
      if (!info.valid_data) continue;
      std::printf("DDS notice %s %s\n", hex(pair.data() + 16, 16).c_str(),
                  hex(pair.data(), 16).c_str());
    }
    std::fflush(stdout);
    const int rc = poll(&control, 1, 5);
    if (rc == 0 || (rc < 0 && errno == EINTR)) continue;
    if (rc < 0) return false;
    char command;
    if (read(STDIN_FILENO, &command, 1) != 1 || command == 'Q') return true;
    if (command == 'M') std::puts("DDS measuring");
  }
}
}  // namespace

int main(int argc, char **argv) {
  if (argc < 3) return 2;
  Readers listener(argv + 2, argv + argc);
  auto *factory = fdds::DomainParticipantFactory::get_instance();
  fdds::DomainParticipantQos qos;
  factory->get_default_participant_qos(qos);
  qos.name("benchmark_dds_history");
  const auto *local = std::getenv("ROS_LOCALHOST_ONLY");
  const auto *range = std::getenv("ROS_AUTOMATIC_DISCOVERY_RANGE");
  const bool localhost = (local && std::strcmp(local, "1") == 0) ||
                         (range && std::strcmp(range, "LOCALHOST") == 0);
  if (localhost && qos.transport().use_builtin_transports) {
    using namespace eprosima::fastdds::rtps;
    auto udp = std::make_shared<UDPv4TransportDescriptor>();
    udp->interfaceWhiteList.emplace_back("127.0.0.1");
    udp->maxInitialPeersRange = 32;
    auto &builtin = qos.wire_protocol().builtin;
    builtin.metatrafficUnicastLocatorList.push_back(rtps::Locator_t{});
    rtps::Locator_t peer;
    rtps::IPLocator::setIPv4(peer, "127.0.0.1");
    builtin.initialPeersList.push_back(peer);
    qos.transport().use_builtin_transports = false;
    qos.transport().user_transports.emplace_back(udp);
    qos.transport().user_transports.emplace_back(std::make_shared<SharedMemTransportDescriptor>());
  }
  auto *participant = factory->create_participant(std::stoul(argv[1]), qos, &listener);
  if (!participant) return 3;
  const bool success = collect(participant);
  participant->delete_contained_entities();
  factory->delete_participant(participant);
  return success ? 0 : 4;
}
