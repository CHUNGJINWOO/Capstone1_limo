// Humble rclpy의 샘플 메타데이터에는 publisher GID가 없어 rclcpp의 MessageInfo를 사용한다.
#include <algorithm>
#include <array>
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

namespace {
using Edge = std::pair<std::string, std::string>;
using Gid = std::array<uint8_t, RMW_GID_STORAGE_SIZE>;
using TF = tf2_msgs::msg::TFMessage;

enum class Topic {edge, dynamic_tf, static_tf};

class Authority {
 public:
  explicit Authority(std::string map_owner) : map_owner_(std::move(map_owner)) {
    if (map_owner_ != "amcl" && map_owner_ != "slam_toolbox") {
      throw std::invalid_argument("map_owner must be amcl or slam_toolbox");
    }
  }

  const char * check(const Edge &edge, Topic topic, const Gid &gid, const std::string &node) {
    const bool odom = edge == Edge{"odom", "base_footprint"};
    const bool map = edge == Edge{"map", "odom"};
    if (!odom && !map) {
      return nullptr;
    }
    // 원본 staging의 writer와 중계 후 writer를 따로 추적한다. 상위 Edge 세션 정책은 D2 경계에서 수행한다.
    if (topic == Topic::edge && odom) {
      return record(topic, edge, gid) ? nullptr : "EDGE_TF_DUPLICATE_WRITER";
    }
    if (topic != Topic::dynamic_tf || node != (odom ? "d3_ingress" : map_owner_)) {
      return "TF_AUTHORITY_CONFLICT";
    }
    return record(topic, edge, gid) ? nullptr : "TF_DUPLICATE_WRITER";
  }

 private:
  bool record(Topic topic, const Edge &edge, const Gid &gid) {
    if (gid == Gid{}) {
      return false;
    }
    return writers_.emplace(std::make_pair(topic, edge), gid).first->second == gid;
  }

  std::string map_owner_;
  std::map<std::pair<Topic, Edge>, Gid> writers_;
};

class TfAudit : public rclcpp::Node {
 public:
  TfAudit() : Node("d3_tf_audit"), authority_(declare_parameter<std::string>("map_owner")) {
    verdict_ = create_publisher<std_msgs::msg::String>("/d3/central/tf_fault", rclcpp::QoS(1).transient_local());
    dynamic_ = observe("/tf", rclcpp::SensorDataQoS(), Topic::dynamic_tf);
    static_ = observe("/tf_static", rclcpp::QoS(1).transient_local(), Topic::static_tf);
    ingress_ = observe("/d3/edge/tf", rclcpp::SensorDataQoS(), Topic::edge);
  }

 private:
  rclcpp::Subscription<TF>::SharedPtr observe(
      const std::string &topic, const rclcpp::QoS &qos, Topic kind) {
    return create_subscription<TF>(topic, qos, [this, topic, kind](
        const TF &msg, const rclcpp::MessageInfo &info) {
      if (blocked_) {
        return;
      }
      Gid gid{};
      std::copy_n(info.get_rmw_message_info().publisher_gid.data, gid.size(), gid.begin());
      std::string node;
      if (kind == Topic::dynamic_tf) {
        const auto endpoints = get_publishers_info_by_topic(topic);
        const auto p = std::find_if(endpoints.begin(), endpoints.end(), [&gid](const auto &ep) {
          return ep.endpoint_gid() == gid;
        });
        if (p != endpoints.end()) {
          node = p->node_name();
        }
      }
      for (const auto &t : msg.transforms) {
        const auto * reason = authority_.check({t.header.frame_id, t.child_frame_id}, kind, gid, node);
        if (reason) {
          blocked_ = true;
          std_msgs::msg::String notice;
          notice.data = reason;
          verdict_->publish(notice);
          RCLCPP_ERROR(get_logger(), "%s", reason);
          return;
        }
      }
    });
  }

  Authority authority_;
  bool blocked_ = false;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr verdict_;
  rclcpp::Subscription<TF>::SharedPtr dynamic_, static_, ingress_;
};

int self_test() {
  // DDS 없이 런타임과 동일한 판정에 두 writer, 권한 없는 간선 및 모드 변경을 주입한다.
  Authority mapping("slam_toolbox"), navigation("amcl");
  const Edge odom{"odom", "base_footprint"}, map{"map", "odom"};
  const Gid first{1}, second{2};
  const auto expect = [](const char *actual, const std::string &expected) {
    if ((actual ? actual : "") != expected) {
      throw std::runtime_error("TF authority verdict mismatch");
    }
  };
  expect(mapping.check(odom, Topic::edge, first, ""), "");
  expect(mapping.check(odom, Topic::edge, first, ""), "");
  expect(mapping.check(odom, Topic::edge, second, ""), "EDGE_TF_DUPLICATE_WRITER");
  expect(mapping.check(odom, Topic::dynamic_tf, first, "d3_ingress"), "");
  expect(mapping.check(odom, Topic::dynamic_tf, second, "d3_ingress"), "TF_DUPLICATE_WRITER");
  expect(mapping.check(map, Topic::static_tf, first, ""), "TF_AUTHORITY_CONFLICT");
  expect(mapping.check(map, Topic::edge, first, ""), "TF_AUTHORITY_CONFLICT");
  expect(mapping.check(map, Topic::dynamic_tf, first, "slam_toolbox"), "");
  expect(navigation.check(map, Topic::dynamic_tf, first, "slam_toolbox"), "TF_AUTHORITY_CONFLICT");
  expect(navigation.check(map, Topic::dynamic_tf, second, "amcl"), "");
  std::cout << "PASS TF 권한·중복 및 모드 전환 정책 10건\n";
  return 0;
}
}  // namespace

int main(int argc, char **argv) {
  if (argc == 2 && std::string(argv[1]) == "--self-test") {
    return self_test();
  }
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfAudit>());
  rclcpp::shutdown();
}
