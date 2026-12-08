// [12-03 후보 B] 탐색 목표 유지·교체 판단. ROS에 의존하지 않는 순수 논리라 g++만으로 단위시험할 수 있다.
//
// 학습 메모
//  * 문제: 원래 explore_lite는 주기마다 비용이 가장 낮은 프런티어를 새로 고르고, 중심이 1 cm만 달라도 새 목표를 보낸다.
//    비용은 프런티어 크기(칸 수)에 크게 좌우되어 매 갱신마다 순위가 뒤집힌다 → A→B→A 왕복.
//    게다가 목표가 바뀔 때마다 진행 제한 시간이 처음부터 다시 시작해, 못 가는 곳이 영영 제외되지 않는다.
//  * 해결: '목표 좌표'가 아니라 '영역(Region)'을 기억한다. 영역마다 진행 없이 보낸 시간·누적 시간·실패 횟수를 갖고 있어
//    다른 곳에 갔다가 돌아와도 시계가 이어진다.
//  * 교체(hysteresis)는 새 후보가 '확실히' 싸고, 최소 유지 시간이 지났을 때만. 실패·위험·소멸은 기다리지 않는다.
//  * 영구 고착 방지: 진행 시한, 누적 상한, 실패 시한 제외(점점 길게), 아무것도 고를 수 없는 상태의 종료 시한.
#ifndef EXPLORE_GOAL_POLICY_HPP_
#define EXPLORE_GOAL_POLICY_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace explore
{
struct Pt {
  double x{0.0}, y{0.0};
};

inline double dist(const Pt& a, const Pt& b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

struct Candidate {
  Pt target;               // 보낼 목표(프런티어 middle)
  std::vector<Pt> points;  // 프런티어 칸들(같은 영역인지 판단)
  double cost{0.0};        // explore_lite 비용(낮을수록 좋음)
  double size{0.0};        // 칸 수
  bool blocked{false};     // 목표 주변이 모두 장애물(위험·도달 불가)
};

struct PolicyParams {
  double region_radius{0.8};
  double switch_margin{1.0};
  double switch_ratio{0.3};
  double min_hold{10.0};
  double retarget_dist{1.0};
  double progress_timeout{30.0};
  double progress_dist{0.15};      // 목표까지 거리가 이만큼 줄면 진행
  double travel_progress{0.8};     // 또는 기준점에서 순이동이 이만큼(돌아가는 길). 제자리 회전·왕복은 쌓이지 않는다
  double max_goal_time{120.0};
  double fail_ttl{90.0};
  int max_fails{3};
  double give_up_after{180.0};     // 고를 수 있는 영역이 이 시간 동안 하나도 없으면 탐색 종료
  double max_tick{15.0};           // 한 주기로 인정하는 최대 시간(일시정지 시간이 시한에 들어가지 않게)
};

enum class Action { KEEP, SEND, WAIT, COMPLETE };

struct Decision {
  Action action{Action::WAIT};
  Pt target;
  std::string reason;
  bool cancel{false};  // WAIT인데 지금 목표를 취소해야 함
};

struct Region {
  Pt pos;
  double stale{0.0};       // 진행 없이 이 영역에 쓴 시간
  double total{0.0};       // 이 영역에 쓴 누적 시간
  double banned_until{0.0};
  double size_at_ban{0.0};
  double left_at{-1e18};   // 스스로 다른 곳으로 바꾼 시각
  int fails{0};
  int successes{0};
};

class GoalPolicy
{
public:
  explicit GoalPolicy(const PolicyParams& p = PolicyParams()) : p_(p) {}

  bool active() const { return current_ >= 0; }
  Pt goal() const { return goal_; }
  const std::vector<Region>& regions() const { return regions_; }

  // 정지·재개 때 현재 목표만 버린다(영역 기억은 남긴다)
  void suspend()
  {
    current_ = -1;
    have_tick_ = false;
    idle_since_ = -1.0;
  }

  Decision tick(double now, const Pt& robot, const std::vector<Candidate>& cands)
  {
    double dt = have_tick_ ? now - last_tick_ : 0.0;
    dt = std::max(0.0, std::min(dt, p_.max_tick));
    last_tick_ = now;
    have_tick_ = true;
    release_changed(cands);

    if (cands.empty()) {
      const bool had = current_ >= 0;
      current_ = -1;
      return {Action::COMPLETE, Pt{}, "NO_FRONTIER", had};
    }
    if (current_ < 0) return choose(now, robot, cands, "NEW", false);

    Region& r = regions_[static_cast<std::size_t>(current_)];
    r.total += dt;
    const double d = dist(robot, goal_);
    if (d < best_dist_ - p_.progress_dist) {
      best_dist_ = d;
      anchor_ = robot;
      r.stale = 0.0;
    } else if (dist(robot, anchor_) >= p_.travel_progress) {
      anchor_ = robot;
      r.stale = 0.0;
    } else {
      r.stale += dt;
    }

    const int match = matching(goal_, cands);
    if (match >= 0 && cands[static_cast<std::size_t>(match)].blocked) {
      fail_current(now, cands[static_cast<std::size_t>(match)].size);
      return choose(now, robot, cands, "BLOCKED", true);
    }
    if (r.stale >= p_.progress_timeout || r.total >= p_.max_goal_time) {
      const std::string why = r.stale >= p_.progress_timeout ? "NO_PROGRESS" : "REGION_TIME_LIMIT";
      fail_current(now, match >= 0 ? cands[static_cast<std::size_t>(match)].size : 0.0);
      return choose(now, robot, cands, why, true);
    }
    if (match < 0) {  // 영역이 지도에서 사라짐 = 탐색됨(실패가 아니다)
      r.stale = 0.0;
      r.total = 0.0;
      current_ = -1;
      return choose(now, robot, cands, "EXPLORED", true);
    }

    const Candidate& cur = cands[static_cast<std::size_t>(match)];
    const double held = now - sent_at_;
    if (held >= p_.min_hold) {
      const int best = cheapest(now, cands, current_);
      if (best >= 0) {
        const Candidate& b = cands[static_cast<std::size_t>(best)];
        double need = std::max(p_.switch_margin, p_.switch_ratio * std::fabs(cur.cost));
        const int br = find_region(b.target);
        // 방금 스스로 떠난 영역으로 되돌아가려면 두 배의 이득이 필요(A→B→A 억제)
        if (br >= 0 && now - regions_[static_cast<std::size_t>(br)].left_at < p_.progress_timeout) need *= 2.0;
        if (b.cost < cur.cost - need) {
          r.left_at = now;
          return send(now, robot, b, "BETTER");
        }
      }
      // 같은 영역인데 프런티어가 물러나 지금 목표가 가장자리에서 벗어난 경우만 목표를 옮긴다. 시계(stale·total)는 이어진다.
      if (dist(goal_, cur.target) > p_.retarget_dist && nearest(goal_, cur) > p_.region_radius / 2.0) {
        goal_ = cur.target;
        r.pos = goal_;
        best_dist_ = dist(robot, goal_);
        sent_at_ = now;
        return {Action::SEND, goal_, "RETARGET_SAME_REGION", false};
      }
    }
    return {Action::KEEP, goal_, "HOLD", false};
  }

  // Nav2가 현재 목표를 중단(계획·추종 실패) 또는 거부
  void failed(double now, double size = 0.0)
  {
    if (current_ >= 0) fail_current(now, size);
  }

  // Nav2가 도착을 알림. 같은 영역이 도착 뒤에도 계속 남으면 실패로 본다(도착→재전송 무한 반복 방지).
  void succeeded(double now, double size = 0.0)
  {
    if (current_ < 0) return;
    Region& r = regions_[static_cast<std::size_t>(current_)];
    r.stale = 0.0;
    if (++r.successes >= 2) {
      r.successes = 0;
      fail_current(now, size);
    } else {
      current_ = -1;
    }
  }

private:
  double nearest(const Pt& q, const Candidate& c) const
  {
    double best = dist(q, c.target);
    for (const Pt& pt : c.points) best = std::min(best, dist(q, pt));
    return best;
  }

  int matching(const Pt& q, const std::vector<Candidate>& cands) const
  {
    int best = -1;
    for (std::size_t i = 0; i < cands.size(); ++i) {
      if (nearest(q, cands[i]) <= p_.region_radius &&
          (best < 0 || cands[i].cost < cands[static_cast<std::size_t>(best)].cost))
        best = static_cast<int>(i);
    }
    return best;
  }

  int find_region(const Pt& q) const
  {
    int best = -1;
    double bd = p_.region_radius;
    for (std::size_t i = 0; i < regions_.size(); ++i) {
      const double d = dist(q, regions_[i].pos);
      if (d <= bd) {
        bd = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  }

  bool eligible(double now, const Candidate& c) const
  {
    if (c.blocked) return false;
    // 겹치는 제외 영역이 하나라도 있으면 고르지 않는다(가장 가까운 영역만 보면 경계에서 빠져나간다)
    for (const Region& r : regions_)
      if (now < r.banned_until && dist(c.target, r.pos) <= p_.region_radius) return false;
    return true;
  }

  int cheapest(double now, const std::vector<Candidate>& cands, int exclude_region) const
  {
    int best = -1;
    for (std::size_t i = 0; i < cands.size(); ++i) {
      if (!eligible(now, cands[i])) continue;
      if (exclude_region >= 0 && nearest(goal_, cands[i]) <= p_.region_radius) continue;
      if (best < 0 || cands[i].cost < cands[static_cast<std::size_t>(best)].cost) best = static_cast<int>(i);
    }
    return best;
  }

  // 지도 변화(장애물 해소 등)로 프런티어 크기가 크게 달라지면 제외를 일찍 푼다. 실패 횟수는 남아 다시 실패하면 더 오래 제외된다.
  void release_changed(const std::vector<Candidate>& cands)
  {
    for (Region& r : regions_) {
      if (r.banned_until <= 0.0 || r.size_at_ban <= 0.0) continue;
      const int m = matching(r.pos, cands);
      if (m < 0) continue;
      const double change = std::fabs(cands[static_cast<std::size_t>(m)].size - r.size_at_ban);
      const double need = r.fails >= p_.max_fails ? r.size_at_ban : std::max(10.0, 0.5 * r.size_at_ban);
      if (change > need) {
        r.banned_until = 0.0;
        r.size_at_ban = 0.0;
        r.stale = 0.0;
        r.total = 0.0;
      }
    }
  }

  void fail_current(double now, double size)
  {
    Region& r = regions_[static_cast<std::size_t>(current_)];
    ++r.fails;
    r.banned_until = r.fails >= p_.max_fails ? std::numeric_limits<double>::max()
                                             : now + p_.fail_ttl * std::pow(2.0, r.fails - 1);
    r.size_at_ban = size;
    r.stale = 0.0;
    r.total = 0.0;
    current_ = -1;
  }

  Decision send(double now, const Pt& robot, const Candidate& c, const std::string& why)
  {
    int i = find_region(c.target);
    if (i < 0) {
      regions_.push_back(Region{});
      i = static_cast<int>(regions_.size()) - 1;
    }
    Region& r = regions_[static_cast<std::size_t>(i)];
    r.pos = c.target;  // stale·total은 지우지 않는다: 돌아온 영역의 시계는 이어진다
    current_ = i;
    goal_ = c.target;
    sent_at_ = now;
    best_dist_ = dist(robot, goal_);
    anchor_ = robot;
    idle_since_ = -1.0;
    return {Action::SEND, goal_, why, false};
  }

  Decision choose(double now, const Pt& robot, const std::vector<Candidate>& cands, const std::string& why, bool cancel)
  {
    current_ = -1;
    const int best = cheapest(now, cands, -1);
    if (best >= 0) return send(now, robot, cands[static_cast<std::size_t>(best)], why);
    if (idle_since_ < 0.0) idle_since_ = now;
    if (now - idle_since_ >= p_.give_up_after) return {Action::COMPLETE, Pt{}, "NOTHING_REACHABLE", cancel};
    return {Action::WAIT, Pt{}, why + ":NO_ELIGIBLE", cancel};
  }

  PolicyParams p_;
  std::vector<Region> regions_;
  int current_{-1};
  Pt goal_, anchor_;
  double best_dist_{0.0}, sent_at_{0.0}, last_tick_{0.0}, idle_since_{-1.0};
  bool have_tick_{false};
};
}  // namespace explore

#endif
