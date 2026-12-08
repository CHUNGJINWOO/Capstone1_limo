// [12-04 d32] 외곽 목표 선택 단위시험: 합성 방(8x6 m, 가운데 책상 다리 묶음)에서 로봇이 목표로 순간이동한다고 보고 반복한다.
#include <explore/perimeter_policy.hpp>
#include <cstdio>
using namespace explore;
static int fails = 0, total = 0;
#define CHECK(c, m) do { ++total; if (!(c)) { ++fails; std::printf("FAIL %s\n", m); } else std::printf("ok   %s\n", m); } while (0)
struct Room {
  int w = 160, h = 120; std::vector<unsigned char> c;
  Room() : c(160 * 120, 0) {
    for (int x = 0; x < w; ++x) { set(x, 0); set(x, h - 1); }
    for (int y = 0; y < h; ++y) { set(0, y); set(w - 1, y); }
    for (int x : {60, 80, 100}) for (int y : {50, 70}) set(x, y);  // 다리 6개(1 m 간격)
    inflate();
  }
  void set(int x, int y) { c[y * w + x] = 254; }
  void inflate() { auto s = c; for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) if (s[y * w + x] == 254)
    for (int dy = -3; dy <= 3; ++dy) for (int dx = -3; dx <= 3; ++dx) { int px = x + dx, py = y + dy;
      if (px < 0 || py < 0 || px >= w || py >= h || dx * dx + dy * dy > 12 || c[py * w + px] == 254) continue; c[py * w + px] = 253; } }
  Grid grid() const { Grid g; g.w = w; g.h = h; g.res = 0.05; g.cost = c.data(); return g; }
  double clearance(double x, double y) const { double b = 1e9; for (int i = 0; i < w * h; ++i) if (c[i] == 254)
      b = std::min(b, std::hypot(x - (i % w + .5) * .05, y - (i / w + .5) * .05)); return b; }
};
int main() {
  Room room; Grid g = room.grid(); PerimeterPolicy p; double x = 1.0, y = 0.8, yaw = 0.0, t = 0;
  double min_clear = 1e9, maxjump = 0; int goals = 0, reversals = 0; bool done = false; double lastyaw = 0;
  double minx = x, maxx = x, miny = y, maxy = y; int quad[4] = {0, 0, 0, 0}; std::string first; double area = 0, px = x, py = y;
  PGoal a = p.tick(t, x, y, yaw, g);
  CHECK(a.kind == PGoal::Kind::SEND, "first goal sent");
  PGoal b = p.tick(t + 1, x, y, yaw, g);
  CHECK(b.kind == PGoal::Kind::KEEP && b.x == a.x && b.y == a.y, "goal held while not reached");
  for (int k = 0; k < 400 && !done; ++k) {
    t += 1;
    PGoal d = p.tick(t, x, y, yaw, g);
    if (d.kind == PGoal::Kind::NONE) { done = true; break; }
    ++goals; double nyaw = std::atan2(d.y - y, d.x - x);
    if (goals > 1 && std::cos(nyaw - lastyaw) < -0.5) ++reversals; lastyaw = nyaw;
    min_clear = std::min(min_clear, room.clearance(d.x, d.y)); maxjump = std::max(maxjump, std::hypot(d.x - x, d.y - y));
    if (goals <= 25) area += (x * d.y - d.x * y);
    x = d.x; y = d.y; yaw = nyaw;
    minx = std::min(minx, x); maxx = std::max(maxx, x); miny = std::min(miny, y); maxy = std::max(maxy, y);
    quad[(x > 4) + 2 * (y > 3)]++;
  }
  std::printf("goals=%d reversals=%d min_clear=%.2f extent x %.2f..%.2f y %.2f..%.2f quad %d %d %d %d done=%d excluded=%zu signed_area=%.1f\n",
              goals, reversals, min_clear, minx, maxx, miny, maxy, quad[0], quad[1], quad[2], quad[3], done, p.excluded(), area / 2);
  CHECK(done, "band exhausts (terminates)");
  CHECK(min_clear >= 0.355, "every goal keeps clearance (band_min 0.36)");
  CHECK(minx < 0.8 && maxx > 7.2 && miny < 0.8 && maxy > 5.2, "reaches all four walls");
  CHECK(quad[0] && quad[1] && quad[2] && quad[3], "visits all quadrants");
  CHECK(area / 2 > 0, "first lap goes counter-clockwise (wall on right)");
  CHECK(reversals * 5 < goals, "few reversals");
  // 막힘·시한
  PerimeterPolicy q; PGoal f = q.tick(0, 1.0, 0.8, 0, g); PGoal s = f;
  for (int i = 1; i <= 25; ++i) { s = q.tick(i, 1.0, 0.8, 0, g); if (s.kind == PGoal::Kind::SEND) break; }
  CHECK(s.kind == PGoal::Kind::SEND && std::hypot(s.x - f.x, s.y - f.y) > 0.5 && q.excluded() == 1, "no progress -> exclude and pick elsewhere");
  PGoal z = q.tick(100, 1.0, 0.8, 0, g); q.failed(); PGoal n = q.tick(101, 1.0, 0.8, 0, g);
  CHECK(n.kind == PGoal::Kind::SEND && std::hypot(n.x - z.x, n.y - z.y) > 0.5, "nav2 abort -> different goal");
  std::vector<unsigned char> unk(100, 255); Grid u; u.w = u.h = 10; u.res = .05; u.cost = unk.data();
  PerimeterPolicy r; CHECK(r.tick(0, .2, .2, 0, u).kind == PGoal::Kind::NONE, "unknown map -> no goal");
  std::printf("%d/%d passed\n", total - fails, total);
  return fails ? 1 : 0;
}
