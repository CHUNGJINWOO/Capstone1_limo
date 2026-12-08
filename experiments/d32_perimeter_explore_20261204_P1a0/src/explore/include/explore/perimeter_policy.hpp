// [12-04 d32] 외곽(벽·장애물 가장자리) 따라 돌기 목표 선택. ROS에 의존하지 않는 순수 논리라 g++만으로 단위시험할 수 있다.
//
// 학습 메모
//  * 프런티어 탐색은 LiDAR가 멀리서 본 벽에는 다가가지 않고, 갱신 때마다 먼 목표로 뛰어 같은 곳을 맴돈다.
//  * 여기서는 '장애물에서 band_min~band_max 떨어진 지나갈 수 있는 칸(띠)'을 훑을 대상으로 삼는다.
//    벽 둘레와 의자·책상 다리 둘레가 모두 띠가 되므로, 띠를 따라가면 외곽을 돌고 장애물 사이를 지난다.
//  * 로봇이 지나간 자리(visit_radius 안)는 '다녀옴'으로 기억해 되돌아가지 않는다.
//  * 목표는 로봇에서 경로 거리 lookahead_min~max 앞의 안 다녀온 띠 칸이며, 벽을 한쪽(기본 오른쪽)에 두는 방향을 선호한다.
//  * 목표는 도착(reach_dist)·막힘·시한 초과 전까지 바꾸지 않는다. 실패한 곳 주변은 제외한다.
//  * 이 코드는 목표만 고른다. 장애물 회피·속도 제한·안전 정지는 Nav2와 안전 계층이 그대로 담당한다.
#ifndef EXPLORE_PERIMETER_POLICY_HPP_
#define EXPLORE_PERIMETER_POLICY_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <string>
#include <utility>
#include <vector>

namespace explore
{
struct PerimeterParams {
  double band_min{0.36};       // 장애물에서 이 거리 이상(로봇 반경 0.18 m + 여유)
  double band_max{0.60};
  double visit_radius{0.70};   // 지나간 자리에서 이 안의 띠는 다녀온 것으로 본다
  double lookahead_min{0.9};
  double lookahead_max{1.8};
  double reach_dist{0.45};     // 이만큼 가까워지면 도착으로 보고 다음 목표(마지막 제자리 정렬을 피하려고 Nav2 허용치보다 크게)
  double turn_weight{0.5};     // 현재 진행 방향에서 크게 꺾는 목표에 주는 벌점(m 단위)
  double side_weight{0.6};     // 벽을 정한 쪽에 두지 않는 방향에 주는 벌점
  int wall_side{-1};           // -1: 벽을 오른쪽에(반시계로 방 안을 돈다), +1: 왼쪽
  double progress_timeout{20.0};
  double progress_dist{0.15};
  double max_goal_time{60.0};
  double exclude_radius{0.6};
  double min_goal_dist{0.55};  // 이보다 가까운 칸은 목표로 보내지 않는다
};

struct Grid {
  int w{0}, h{0};
  double res{0.05}, ox{0.0}, oy{0.0};
  const unsigned char* cost{nullptr};  // nav2 비용: 254 치명, 253 내접, 255 미지
};

struct PGoal {
  enum class Kind { KEEP, SEND, NONE };
  Kind kind{Kind::NONE};
  double x{0.0}, y{0.0}, yaw{0.0};
  std::string reason;
  int band_cells{0}, left_cells{0};
};

class PerimeterPolicy
{
public:
  explicit PerimeterPolicy(const PerimeterParams& p = PerimeterParams()) : p_(p) {}

  bool active() const { return active_; }
  std::size_t excluded() const { return excluded_.size(); }

  // 정지·재개: 현재 목표만 버리고 다녀온 자리·제외 기억은 남긴다
  void suspend() { active_ = false; have_tick_ = false; }

  // Nav2가 현재 목표를 중단·거부
  void failed()
  {
    if (!active_) return;
    excluded_.push_back({gx_, gy_});
    active_ = false;
  }

  void succeeded()
  {
    if (!active_) return;
    visited_.push_back({gx_, gy_});
    active_ = false;
  }

  PGoal tick(double now, double rx, double ry, double ryaw, const Grid& g)
  {
    double dt = have_tick_ ? std::max(0.0, std::min(now - last_tick_, 3.0)) : 0.0;
    last_tick_ = now;
    have_tick_ = true;
    if (visited_.empty() || hyp(visited_.back().first - rx, visited_.back().second - ry) > 0.1) visited_.push_back({rx, ry});

    PGoal out;
    if (g.w <= 0 || g.h <= 0 || !g.cost) { out.reason = "NO_MAP"; return out; }
    const int n = g.w * g.h;
    const std::vector<float> dobs = obstacleDistance(g);
    const int start = nearestTraversable(g, rx, ry);
    if (start < 0) { out.reason = "ROBOT_NOT_IN_FREE_SPACE"; return out; }

    std::vector<float> geo(n, kInf);
    dijkstra(g, dobs, start, geo);

    std::vector<char> seen(n, 0);
    for (const auto& v : visited_) stamp(g, v.first, v.second, p_.visit_radius, seen);
    for (const auto& v : excluded_) stamp(g, v.first, v.second, p_.exclude_radius, seen);

    std::vector<int> left;
    for (int i = 0; i < n; ++i) {
      if (geo[i] >= kInf || dobs[i] < p_.band_min || dobs[i] > p_.band_max) continue;
      ++out.band_cells;
      if (!seen[i]) left.push_back(i);
    }
    out.left_cells = static_cast<int>(left.size());

    if (active_) {
      const double d = hyp(gx_ - rx, gy_ - ry);
      age_ += dt;
      if (d < best_ - p_.progress_dist) { best_ = d; stale_ = 0.0; } else { stale_ += dt; }
      const int gi = cellOf(g, gx_, gy_);
      const bool blocked = gi < 0 || !traversable(g.cost[gi]);
      if (d <= p_.reach_dist) {
        visited_.push_back({gx_, gy_});
        active_ = false;
        out.reason = "REACHED";
      } else if (blocked || stale_ >= p_.progress_timeout || age_ >= p_.max_goal_time) {
        out.reason = blocked ? "BLOCKED" : (stale_ >= p_.progress_timeout ? "NO_PROGRESS" : "TIME_LIMIT");
        excluded_.push_back({gx_, gy_});
        stamp(g, gx_, gy_, p_.exclude_radius, seen);
        left.erase(std::remove_if(left.begin(), left.end(), [&](int i) { return seen[i] != 0; }), left.end());
        active_ = false;
      } else {
        out.kind = PGoal::Kind::KEEP;
        out.x = gx_; out.y = gy_; out.yaw = gyaw_;
        out.reason = "HOLD";
        return out;
      }
    }

    // 다음 목표: 먼저 가까운 앞쪽 고리(lookahead), 없으면 경로상 가장 가까운 남은 띠
    int best = -1;
    double best_score = std::numeric_limits<double>::max();
    for (const int i : left) {
      if (geo[i] < p_.lookahead_min || geo[i] > p_.lookahead_max) continue;
      const double s = score(g, dobs, i, geo[i], rx, ry, ryaw);
      if (s < best_score) { best_score = s; best = i; }
    }
    std::string why = "FOLLOW";
    if (best < 0) {
      for (const int i : left) {
        double x, y;
        center(g, i, x, y);
        if (hyp(x - rx, y - ry) < p_.min_goal_dist) continue;
        const double s = geo[i] + 0.25 * turnCost(x - rx, y - ry, ryaw);
        if (s < best_score) { best_score = s; best = i; }
      }
      why = "NEAREST_LEFT";
    }
    if (best < 0) { out.kind = PGoal::Kind::NONE; out.reason += out.reason.empty() ? "BAND_DONE" : ":BAND_DONE"; return out; }

    center(g, best, gx_, gy_);
    gyaw_ = std::atan2(gy_ - ry, gx_ - rx);
    active_ = true;
    age_ = stale_ = 0.0;
    best_ = hyp(gx_ - rx, gy_ - ry);
    out.kind = PGoal::Kind::SEND;
    out.x = gx_; out.y = gy_; out.yaw = gyaw_;
    out.reason = out.reason.empty() ? why : out.reason + ">" + why;
    return out;
  }

private:
  static constexpr float kInf = 1e9f;
  static double hyp(double a, double b) { return std::hypot(a, b); }
  static bool traversable(unsigned char c) { return c < 253; }

  static int cellOf(const Grid& g, double x, double y)
  {
    const int cx = static_cast<int>(std::floor((x - g.ox) / g.res)), cy = static_cast<int>(std::floor((y - g.oy) / g.res));
    return (cx < 0 || cy < 0 || cx >= g.w || cy >= g.h) ? -1 : cy * g.w + cx;
  }
  static void center(const Grid& g, int i, double& x, double& y)
  {
    x = g.ox + (i % g.w + 0.5) * g.res;
    y = g.oy + (i / g.w + 0.5) * g.res;
  }

  // 치명 칸(254)에서의 거리(m). 가장 가까운 장애물 칸을 함께 전파해 직선거리로 잰다(8방향 걸음 합은 최대 8% 크게 나와
  // 띠가 장애물에 더 가까워진다 — 단위시험 u2 에서 확인). band_max보다 멀면 더 계산하지 않는다.
  std::vector<float> obstacleDistance(const Grid& g) const
  {
    std::vector<float> d(g.w * g.h, kInf);
    std::vector<int> src(g.w * g.h, -1);
    using Q = std::pair<float, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    for (int i = 0; i < g.w * g.h; ++i)
      if (g.cost[i] == 254) { d[i] = 0.f; src[i] = i; q.push({0.f, i}); }
    const float limit = static_cast<float>(p_.band_max + 2 * g.res);
    while (!q.empty()) {
      const Q top = q.top();
      q.pop();
      if (top.first > d[top.second] || top.first > limit) continue;
      const int s = src[top.second];
      forNeighbors(g, top.second, [&](int j, float) {
        const float nd = static_cast<float>(g.res * std::hypot(j % g.w - s % g.w, j / g.w - s / g.w));
        if (nd < d[j]) { d[j] = nd; src[j] = s; q.push({nd, j}); }
      });
    }
    return d;
  }

  // 알려진 지나갈 수 있는 칸을 따라가는 경로 거리. 장애물에 band_min보다 가까운 칸은 비싸게 쳐서 피한다.
  void dijkstra(const Grid& g, const std::vector<float>& dobs, int start, std::vector<float>& geo) const
  {
    using Q = std::pair<float, int>;
    std::priority_queue<Q, std::vector<Q>, std::greater<Q>> q;
    geo[start] = 0.f;
    q.push({0.f, start});
    while (!q.empty()) {
      const Q top = q.top();
      q.pop();
      if (top.first > geo[top.second]) continue;
      forNeighbors(g, top.second, [&](int j, float step) {
        if (!traversable(g.cost[j])) return;
        const float nd = top.first + step * (dobs[j] < p_.band_min ? 1.8f : 1.0f);
        if (nd < geo[j]) { geo[j] = nd; q.push({nd, j}); }
      });
    }
  }

  template <class F>
  static void forNeighbors(const Grid& g, int i, F f)
  {
    const int x = i % g.w, y = i / g.w;
    const float s = static_cast<float>(g.res), dg = s * 1.41421356f;
    for (int dy = -1; dy <= 1; ++dy)
      for (int dx = -1; dx <= 1; ++dx) {
        if (!dx && !dy) continue;
        const int nx = x + dx, ny = y + dy;
        if (nx < 0 || ny < 0 || nx >= g.w || ny >= g.h) continue;
        f(ny * g.w + nx, (dx && dy) ? dg : s);
      }
  }

  int nearestTraversable(const Grid& g, double rx, double ry) const
  {
    const int c = cellOf(g, rx, ry);
    if (c >= 0 && traversable(g.cost[c])) return c;
    int best = -1;
    double bd = 0.5;
    const int r = static_cast<int>(0.5 / g.res) + 1;
    const int cx = static_cast<int>(std::floor((rx - g.ox) / g.res)), cy = static_cast<int>(std::floor((ry - g.oy) / g.res));
    for (int dy = -r; dy <= r; ++dy)
      for (int dx = -r; dx <= r; ++dx) {
        const int x = cx + dx, y = cy + dy;
        if (x < 0 || y < 0 || x >= g.w || y >= g.h || !traversable(g.cost[y * g.w + x])) continue;
        const double d = hyp(dx * g.res, dy * g.res);
        if (d < bd) { bd = d; best = y * g.w + x; }
      }
    return best;
  }

  static void stamp(const Grid& g, double x, double y, double radius, std::vector<char>& m)
  {
    const int cx = static_cast<int>(std::floor((x - g.ox) / g.res)), cy = static_cast<int>(std::floor((y - g.oy) / g.res));
    const int r = static_cast<int>(radius / g.res);
    for (int dy = -r; dy <= r; ++dy)
      for (int dx = -r; dx <= r; ++dx) {
        const int px = cx + dx, py = cy + dy;
        if (px >= 0 && py >= 0 && px < g.w && py < g.h && dx * dx + dy * dy <= r * r) m[py * g.w + px] = 1;
      }
  }

  static double turnCost(double dx, double dy, double yaw)
  {
    return 1.0 - std::cos(std::atan2(dy, dx) - yaw);  // 0(직진) ~ 2(정반대)
  }

  double score(const Grid& g, const std::vector<float>& dobs, int i, float geo, double rx, double ry, double ryaw) const
  {
    double x, y;
    center(g, i, x, y);
    // 장애물 방향 = 거리가 줄어드는 쪽
    const int cx = i % g.w, cy = i / g.w;
    auto at = [&](int px, int py) {
      px = std::max(0, std::min(g.w - 1, px));
      py = std::max(0, std::min(g.h - 1, py));
      const float v = dobs[py * g.w + px];
      return v >= kInf ? static_cast<double>(p_.band_max + 0.2) : static_cast<double>(v);
    };
    double nx = at(cx - 2, cy) - at(cx + 2, cy), ny = at(cx, cy - 2) - at(cx, cy + 2);
    const double nn = hyp(nx, ny);
    double side = 1.0;
    const double mx = x - rx, my = y - ry, mn = hyp(mx, my);
    if (nn > 1e-6 && mn > 1e-6) {
      nx /= nn; ny /= nn;
      // 벽이 오른쪽(wall_side=-1)이면 진행 방향 = 벽 방향을 +90° 돌린 것
      const double tx = p_.wall_side < 0 ? -ny : ny, ty = p_.wall_side < 0 ? nx : -nx;
      side = 1.0 - (mx * tx + my * ty) / mn;
    }
    const double ahead = (p_.lookahead_min + p_.lookahead_max) / 2.0;
    return std::fabs(geo - ahead) + p_.turn_weight * turnCost(mx, my, ryaw) + p_.side_weight * side;
  }

  PerimeterParams p_;
  std::vector<std::pair<double, double>> visited_, excluded_;
  bool active_{false}, have_tick_{false};
  double gx_{0.0}, gy_{0.0}, gyaw_{0.0}, best_{0.0}, age_{0.0}, stale_{0.0}, last_tick_{0.0};
};
}  // namespace explore

#endif
