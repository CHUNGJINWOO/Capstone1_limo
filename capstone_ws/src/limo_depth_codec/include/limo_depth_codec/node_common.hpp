/**
 * @file node_common.hpp
 * @brief 압축/복원 노드가 함께 쓰는 "최신 1개 우편함(LatestSlot)"과 지연 통계(RollingStats).
 *
 * ## 왜 큐가 아니라 슬롯 1개인가
 * Depth는 최신 프레임만 의미가 있다(장애물은 지금 위치가 중요). 큐에 쌓아 두면 연산이 밀릴 때 오래된 프레임을 계속 처리하며
 * 지연이 누적된다. 그래서 콜백은 슬롯에 넣기만 하고(덮어쓰면 이전 프레임은 "drop_overwrite"로 집계), 작업 스레드가 꺼내 처리한다.
 * - 콜백(executor 스레드)과 작업 스레드가 같은 슬롯을 만지므로 std::mutex로 보호하고, 새 프레임은 condition_variable로 깨운다.
 * - 꺼낸 프레임이 슬롯에 머문 시간(로컬 단조 시계)이 max_age를 넘으면 처리하지 않고 "drop_age"로 집계한다.
 *   서로 다른 호스트의 header.stamp를 지금 시각과 비교하지 않는다(시계 동기 불확실) — 큐 체류 시간만 본다.
 * 메모리: 슬롯에는 shared_ptr 하나만 담는다(프레임 복사 없음). 슬롯이 1개라 메모리 상한이 프레임 1~2장으로 고정된다.
 */
#pragma once

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace limo_depth_codec
{

template<typename T>
class LatestSlot
{
public:
  using Clock = std::chrono::steady_clock;

  /// 새 항목을 넣는다. 아직 처리되지 않은 이전 항목을 덮어썼으면 true(= 버려진 프레임 1개).
  bool put(std::shared_ptr<const T> item)
  {
    bool overwritten = false;
    {
      std::lock_guard<std::mutex> lk(m_);
      overwritten = static_cast<bool>(item_);
      item_ = std::move(item);
      put_at_ = Clock::now();
    }
    cv_.notify_one();
    return overwritten;
  }

  /// 항목이 올 때까지(또는 stop/timeout까지) 기다려 꺼낸다. 반환: (항목, 슬롯 체류 시간).
  std::optional<std::pair<std::shared_ptr<const T>, std::chrono::nanoseconds>> take(std::chrono::milliseconds timeout)
  {
    std::unique_lock<std::mutex> lk(m_);
    cv_.wait_for(lk, timeout, [this] {return stop_ || static_cast<bool>(item_);});
    if (stop_ || !item_) {return std::nullopt;}
    auto age = std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now() - put_at_);
    return std::make_pair(std::exchange(item_, nullptr), age);
  }

  void stop()
  {
    {
      std::lock_guard<std::mutex> lk(m_);
      stop_ = true;
    }
    cv_.notify_all();
  }

private:
  std::mutex m_;
  std::condition_variable cv_;
  std::shared_ptr<const T> item_;
  Clock::time_point put_at_;
  bool stop_{false};
};

/// 최근 N개 값의 p50/p95/max. 상태 보고용(정밀 통계는 별도 벤치에서).
class RollingStats
{
public:
  explicit RollingStats(std::size_t n = 200) : n_(n) {}
  void add(double v)
  {
    std::lock_guard<std::mutex> lk(m_);
    v_.push_back(v);
    if (v_.size() > n_) {v_.pop_front();}
  }
  /// (p50, p95, max). 값이 없으면 모두 -1.
  std::tuple<double, double, double> summary()
  {
    std::lock_guard<std::mutex> lk(m_);
    if (v_.empty()) {return {-1, -1, -1};}
    std::vector<double> s(v_.begin(), v_.end());
    std::sort(s.begin(), s.end());
    auto at = [&](double q) {return s[static_cast<std::size_t>(q * static_cast<double>(s.size() - 1))];};
    return {at(0.5), at(0.95), s.back()};
  }

private:
  std::size_t n_;
  std::mutex m_;
  std::deque<double> v_;
};

}  // namespace limo_depth_codec
