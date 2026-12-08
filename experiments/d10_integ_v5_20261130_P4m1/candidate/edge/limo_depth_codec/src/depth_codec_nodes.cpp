/**
 * @file depth_codec_nodes.cpp
 * @brief Depth 압축 노드(LIMO 측)와 복원 노드(노트북 측). 하나의 실행 파일에서 `mode` 파라미터로 고른다.
 *
 * 데이터 흐름 (설계: docs/design/distributed/PHASE1_DESIGN.md §6, Sensor Plane P2)
 *   LIMO:   camera/depth/image_raw (Image) ──[depth_codec mode:=compress]──▶ depth/ldc (CompressedImage, format "16UC1; ldc1 rvl")
 *           camera/depth/camera_info ──────────────(그대로 중계)──────────────▶ depth/camera_info
 *   노트북:  depth/ldc ──[depth_codec mode:=decompress]──▶ depth/image_restored (Image) → PointCloud·장애물 필터(다음 단계)
 * header(stamp, frame_id)는 입력 Image의 것을 그대로 옮긴다 — 수신 시각으로 덮어쓰지 않는다.
 * CameraInfo는 압축하지 않고 같은 header 그대로 중계(보정값·stamp 보존). 영상과 CameraInfo의 짝은 stamp로 맞춘다.
 *
 * QoS: 입력·출력 모두 SensorData(BestEffort) + KeepLast(1). 재전송으로 오래된 프레임을 기다리지 않고 최신만 쓴다.
 * 스레드: executor 콜백은 LatestSlot에 넣기만 하고, 별도 작업 스레드가 압축/복원 → publish(rclcpp publish는 스레드 안전).
 * 상태: `<ns>/status_json` 1 Hz — 입력·출력·버림(덮어쓰기/체류 시간 초과)·오류 수, 압축률, 처리 시간 p50/p95/max,
 *       마지막 입력 이후 경과(로컬 시계)와 input_stale(센서 단절) 플래그, 프로세스 CPU 시간·RSS.
 */
#include <sys/resource.h>

#include <atomic>
#include <chrono>
#include <deque>
#include <cstdio>
#include <memory>
#include <sstream>
#include <string>
#include <thread>

#include "limo_depth_codec/container.hpp"
#include "limo_depth_codec/node_common.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/string.hpp"

namespace limo_depth_codec
{
using Image = sensor_msgs::msg::Image;
using CImage = sensor_msgs::msg::CompressedImage;

class DepthCodecNode : public rclcpp::Node
{
public:
  DepthCodecNode()
  : Node("depth_codec")
  {
    mode_ = declare_parameter<std::string>("mode", "compress");
    codec_name_ = declare_parameter<std::string>("codec", "rvl");          // 16UC1 기본. 32FC1이면 자동으로 shuf_zstd1
    max_age_ms_ = declare_parameter<int64_t>("max_queue_age_ms", 200);     // 슬롯 체류 상한(로컬 시계)
    input_timeout_ms_ = declare_parameter<int64_t>("input_timeout_ms", 500);
    // 느린 장비(예: Jetson)나 과부하를 흉내 내는 인위적 처리 지연[ms]. 기본 0. 실행 중 `ros2 param set`으로 바꿀 수 있고
    // 작업 스레드가 매 프레임 읽는다 → "최신 1개 슬롯" 버림 동작을 시험할 때 사용.
    declare_parameter<int64_t>("extra_processing_delay_ms", 0);
    lim_.max_width = static_cast<uint32_t>(declare_parameter<int64_t>("max_width", 4096));
    lim_.max_height = static_cast<uint32_t>(declare_parameter<int64_t>("max_height", 4096));
    lim_.max_raw_bytes = static_cast<std::size_t>(declare_parameter<int64_t>("max_raw_bytes", 32LL << 20));
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    // D5 변경(기본값은 원본 동작): 호스트 간 링크로 나가는 압축 Depth·CameraInfo의 QoS를 고를 수 있게 한다.
    // D1/D2가 선택한 구성은 Reliable/KeepLast 2다. 원본은 SensorData(BestEffort, KeepLast 1)라서 Reliable 구독자는 아무것도
    // 받지 못하고, BestEffort로 받으면 지연+손실 5 %에서 사용 가능률이 1.6~4 %였다(D1). 깊이는 2로 작게 두어 단절 뒤
    // 오래된 프레임이 쌓이지 않게 한다. 카메라 입력 구독은 원본 그대로(드라이버의 어느 QoS와도 호환).
    const bool link_reliable = declare_parameter<bool>("link_reliable", false);
    const int64_t link_depth = declare_parameter<int64_t>("link_depth", link_reliable ? 2 : 1);
    if (link_depth < 1 || link_depth > 10) {throw std::invalid_argument("link_depth must be 1..10");}
    rclcpp::QoS link_qos = rclcpp::QoS(rclcpp::KeepLast(static_cast<std::size_t>(link_depth))).durability_volatile();
    if (link_reliable) {link_qos.reliable();} else {link_qos.best_effort();}
    status_pub_ = create_publisher<std_msgs::msg::String>("status_json", rclcpp::QoS(10).reliable());
    if (mode_ == "compress") {
      codec_ = codec_from_name(codec_name_);
      out_c_ = create_publisher<CImage>("depth/ldc", link_qos);
      info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("depth/camera_info", link_qos);
      sub_img_ = create_subscription<Image>("camera/depth/image_raw", qos, [this](Image::ConstSharedPtr m) {on_input(m);});
      // D5 변경(기본 0 = 원본: 모든 프레임): 링크로 보내는 Depth의 최대 빈도 [Hz]. 좁은 링크에서 Depth가 제어·하트비트를 밀어내면
      // Edge 명령 신선도(400 ms)를 넘겨 정지한다(runs/v20). LIMO 로컬 Depth 안전 필터의 입력·처리율은 바꾸지 않는다.
      const double link_max_hz = declare_parameter<double>("link_max_hz", 0.0);
      if (link_max_hz < 0.0 || link_max_hz > 60.0) {throw std::invalid_argument("link_max_hz must be 0..60");}
      link_period_ns_ = link_max_hz > 0.0 ? static_cast<int64_t>(1e9 / link_max_hz) : 0;
      sub_info_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "camera/depth/camera_info", qos, [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m) {on_info(m);});
      worker_ = std::thread([this] {loop_compress();});
    } else if (mode_ == "decompress") {
      out_i_ = create_publisher<Image>("depth/image_restored", qos);
      sub_c_ = create_subscription<CImage>("depth/ldc", qos, [this](CImage::ConstSharedPtr m) {on_input_c(m);});
      worker_ = std::thread([this] {loop_decompress();});
    } else {
      throw std::invalid_argument("mode must be compress|decompress");
    }
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] {publish_status();});
    RCLCPP_INFO(get_logger(), "depth_codec mode=%s codec=%s", mode_.c_str(), codec_name_.c_str());
  }

  ~DepthCodecNode() override
  {
    slot_i_.stop();
    slot_c_.stop();
    if (worker_.joinable()) {worker_.join();}
  }

private:
  int64_t link_period_ns_{0}, last_link_ns_{0};
  std::deque<int64_t> chosen_;
  std::deque<sensor_msgs::msg::CameraInfo::ConstSharedPtr> held_info_;
  using SteadyClock = std::chrono::steady_clock;

  void mark_input()
  {
    ++in_;
    last_in_ns_ = SteadyClock::now().time_since_epoch().count();
  }
  void on_input(Image::ConstSharedPtr m)
  {
    mark_input();
    if (link_period_ns_ > 0) {
      // 단조 시계 기준 간격 제한. 고른 프레임의 원본 stamp는 그대로 보내고, 같은 stamp의 CameraInfo만 함께 보낸다
      // (Central은 stamp가 정확히 같은 쌍만 쓴다). 콜백은 단일 스레드 executor에서 순차 실행된다.
      const int64_t now = rclcpp::Clock(RCL_STEADY_TIME).now().nanoseconds();
      if (last_link_ns_ != 0 && now - last_link_ns_ < link_period_ns_ - link_period_ns_ / 10) {return;}
      last_link_ns_ = now;
      const int64_t stamp = rclcpp::Time(m->header.stamp).nanoseconds();
      chosen_.push_back(stamp);
      while (chosen_.size() > 10) {chosen_.pop_front();}
      for (const auto & info : held_info_) {
        if (rclcpp::Time(info->header.stamp).nanoseconds() == stamp) {info_pub_->publish(*info);}
      }
    }
    if (slot_i_.put(std::move(m))) {++drop_overwrite_;}
  }

  void on_info(sensor_msgs::msg::CameraInfo::ConstSharedPtr m)
  {
    if (link_period_ns_ <= 0) {info_pub_->publish(*m); return;}
    const int64_t stamp = rclcpp::Time(m->header.stamp).nanoseconds();
    for (const auto s : chosen_) {
      if (s == stamp) {info_pub_->publish(*m); return;}   // 영상이 먼저 온 경우
    }
    held_info_.push_back(std::move(m));                   // CameraInfo가 먼저 온 경우: 영상이 선택되면 보낸다
    while (held_info_.size() > 10) {held_info_.pop_front();}
  }
  void on_input_c(CImage::ConstSharedPtr m)
  {
    mark_input();
    if (slot_c_.put(std::move(m))) {++drop_overwrite_;}
  }
  void simulate_load()
  {
    const auto d = get_parameter("extra_processing_delay_ms").as_int();
    if (d > 0) {std::this_thread::sleep_for(std::chrono::milliseconds(d));}
  }

  bool too_old(std::chrono::nanoseconds age)
  {
    if (age > std::chrono::milliseconds(max_age_ms_)) {++drop_age_; return true;}
    return false;
  }

  void loop_compress()
  {
    while (rclcpp::ok()) {
      auto got = slot_i_.take(std::chrono::milliseconds(100));
      if (!got) {if (stopping()) {return;} continue;}
      if (too_old(got->second)) {continue;}
      simulate_load();
      const Image & m = *got->first;
      try {
        DepthImage d{m.encoding, m.width, m.height, m.step, m.is_bigendian, {}};
        d.data = m.data;  // ROS 메시지 버퍼 → 코덱 입력(복사 1회)
        const Codec c = (m.encoding == "32FC1" && codec_ == Codec::RVL) ? Codec::SHUF_ZSTD1 : codec_;
        const auto t0 = SteadyClock::now();
        auto blob = encode(d, c, lim_);
        const double ms = std::chrono::duration<double, std::milli>(SteadyClock::now() - t0).count();
        CImage out;
        out.header = m.header;  // stamp·frame_id 보존
        out.format = m.encoding + "; ldc1 " + codec_name(c);
        out.data = std::move(blob);
        ratio_.add(static_cast<double>(m.data.size()) / static_cast<double>(out.data.size()));
        proc_ms_.add(ms);
        out_c_->publish(out);
        ++out_;
      } catch (const CodecError & e) {
        ++errors_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "compress rejected: %s", e.what());
      }
    }
  }

  void loop_decompress()
  {
    while (rclcpp::ok()) {
      auto got = slot_c_.take(std::chrono::milliseconds(100));
      if (!got) {if (stopping()) {return;} continue;}
      if (too_old(got->second)) {continue;}
      simulate_load();
      const CImage & m = *got->first;
      try {
        const auto t0 = SteadyClock::now();
        DepthImage d = decode(m.data.data(), m.data.size(), lim_);
        const double ms = std::chrono::duration<double, std::milli>(SteadyClock::now() - t0).count();
        Image out;
        out.header = m.header;
        out.encoding = d.encoding; out.width = d.width; out.height = d.height; out.step = d.step;
        out.is_bigendian = d.is_bigendian;
        out.data = std::move(d.data);
        ratio_.add(static_cast<double>(out.data.size()) / static_cast<double>(m.data.size()));
        proc_ms_.add(ms);
        out_i_->publish(out);
        ++out_;
      } catch (const CodecError & e) {
        // 손상·위조·상한 초과 프레임은 버리고 센다. 부분 복원 영상을 내보내지 않는다(장애물 거리를 틀리게 만들 수 있음).
        ++errors_;
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "decompress rejected: %s", e.what());
      }
    }
  }

  bool stopping() const {return !rclcpp::ok();}

  void publish_status()
  {
    const int64_t now = SteadyClock::now().time_since_epoch().count();
    const int64_t last = last_in_ns_.load();
    const double age_ms = last == 0 ? -1.0 : static_cast<double>(now - last) / 1e6;
    const bool stale = last == 0 || age_ms > static_cast<double>(input_timeout_ms_);
    auto [r50, r95, rmax] = ratio_.summary();
    auto [p50, p95, pmax] = proc_ms_.summary();
    (void)r95; (void)rmax;
    rusage ru{};
    getrusage(RUSAGE_SELF, &ru);
    std::ostringstream s;
    s << "{\"mode\":\"" << mode_ << "\",\"in\":" << in_ << ",\"out\":" << out_ << ",\"drop_overwrite\":" << drop_overwrite_
      << ",\"drop_age\":" << drop_age_ << ",\"errors\":" << errors_ << ",\"ratio_p50\":" << r50
      << ",\"proc_ms_p50\":" << p50 << ",\"proc_ms_p95\":" << p95 << ",\"proc_ms_max\":" << pmax
      << ",\"last_input_age_ms\":" << age_ms << ",\"input_stale\":" << (stale ? "true" : "false")
      << ",\"cpu_s\":" << (static_cast<double>(ru.ru_utime.tv_sec + ru.ru_stime.tv_sec) +
      static_cast<double>(ru.ru_utime.tv_usec + ru.ru_stime.tv_usec) / 1e6)
      << ",\"maxrss_kb\":" << ru.ru_maxrss << "}";
    std_msgs::msg::String msg;
    msg.data = s.str();
    status_pub_->publish(msg);
  }

  std::string mode_, codec_name_;
  Codec codec_{Codec::RVL};
  int64_t max_age_ms_{200}, input_timeout_ms_{500};
  Limits lim_;
  LatestSlot<Image> slot_i_;
  LatestSlot<CImage> slot_c_;
  RollingStats ratio_, proc_ms_;
  std::atomic<uint64_t> in_{0}, out_{0}, drop_overwrite_{0}, drop_age_{0}, errors_{0};
  std::atomic<int64_t> last_in_ns_{0};
  std::thread worker_;
  rclcpp::Publisher<CImage>::SharedPtr out_c_;
  rclcpp::Publisher<Image>::SharedPtr out_i_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<Image>::SharedPtr sub_img_;
  rclcpp::Subscription<CImage>::SharedPtr sub_c_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_info_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace limo_depth_codec

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<limo_depth_codec::DepthCodecNode>();
    rclcpp::spin(node);
  }  // 노드 소멸자가 작업 스레드를 멈추고 join한다(RAII)
  rclcpp::shutdown();
  return 0;
}
