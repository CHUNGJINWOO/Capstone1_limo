// goal_policy.hpp 단위시험(ROS 불필요). 사용: g++ -std=c++17 -I ../src/explore/include test_goal_policy.cpp && ./a.out
// 학습 메모: 시각을 숫자로 직접 넣으므로 30초 시한도 기다리지 않고 시험할 수 있다.
#include <explore/goal_policy.hpp>

#include <cstdio>
#include <string>

using namespace explore;

static int fails = 0, total = 0;
#define CHECK(name, cond)                     \
  do {                                        \
    ++total;                                  \
    const bool ok_ = (cond);                  \
    if (!ok_) ++fails;                        \
    std::printf("%s %s\n", ok_ ? "PASS" : "FAIL", name); \
  } while (0)

static Candidate C(double x, double y, double cost, double size = 40, bool blocked = false)
{
  Candidate c;
  c.target = Pt{x, y};
  c.points = {Pt{x - 0.2, y}, Pt{x, y}, Pt{x + 0.2, y}};
  c.cost = cost;
  c.size = size;
  c.blocked = blocked;
  return c;
}

int main()
{
  const Pt origin{0, 0};
  const double T = 6.7;
  {  // 첫 선택, 작은 좌표 변화는 재전송하지 않음
    GoalPolicy p;
    auto d = p.tick(0, origin, {C(3, 0, -2), C(-3, 0, -1)});
    CHECK("첫 목표는 가장 싼 것", d.action == Action::SEND && d.target.x == 3);
    int sends = 0;
    for (int i = 1; i <= 3; ++i) {
      auto e = p.tick(i * T, Pt{0.3 * i, 0}, {C(3 + 0.05 * i, 0.05, -2), C(-3, 0, -1)});
      sends += e.action == Action::SEND;
    }
    CHECK("같은 영역의 작은 좌표 변화는 재전송 0회", sends == 0);
  }
  {  // 이력: 조금 더 싼 후보로는 안 바꾸고, 충분히 싸면 최소 유지 뒤에 바꿈
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2), C(-3, 0, -1)});
    auto d = p.tick(T, Pt{0.3, 0}, {C(3, 0, -2), C(-3, 0, -5)});
    CHECK("최소 유지 시간 전에는 훨씬 싸도 유지", d.action == Action::KEEP);
    auto e = p.tick(2 * T, Pt{0.6, 0}, {C(3, 0, -2), C(-3, 0, -2.5)});
    CHECK("이득이 문턱보다 작으면 유지", e.action == Action::KEEP);
    auto f = p.tick(3 * T, Pt{0.9, 0}, {C(3, 0, -2), C(-3, 0, -5)});
    CHECK("충분히 유리하면 교체", f.action == Action::SEND && f.reason == "BETTER" && f.target.x == -3);
    // 곧바로 되돌아가기: 처음 문턱(1.0)은 넘지만 두 배 문턱은 못 넘는 이득
    auto g = p.tick(5 * T, Pt{0.5, 0}, {C(3, 0, -6.6), C(-3, 0, -5)});
    CHECK("방금 떠난 영역으로의 복귀는 두 배 이득 필요(A→B→A 억제)", g.action == Action::KEEP);
  }
  {  // 비용 순위가 매번 뒤집혀도 왕복하지 않음
    GoalPolicy p;
    int sends = 0;
    for (int i = 0; i < 12; ++i) {
      const double a = i % 2 ? -3.0 : -2.2, b = i % 2 ? -2.2 : -3.0;
      sends += p.tick(i * T, Pt{0.4 * i, 0}, {C(8, 0, a), C(-8, 0, b)}).action == Action::SEND;
    }
    CHECK("흔들리는 비용에서도 전송 1회", sends == 1);
  }
  {  // 진행 없음 → 제외, 목표가 흔들려도 시계가 초기화되지 않음, 제자리 회전(위치 불변)은 진행 아님
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2), C(-3, 0, -1)});
    Decision d{};
    double t = 0;
    for (int i = 1; i <= 6 && d.reason != "NO_PROGRESS"; ++i) {
      t = i * T;
      d = p.tick(t, origin, {C(3 + 0.1 * (i % 2), 0.1, -2), C(-3, 0, -1)});
    }
    CHECK("진행 없으면 약 30 s 뒤 다른 영역", d.action == Action::SEND && d.target.x == -3 && t >= 30 && t <= 41);
    auto e = p.tick(t + T, origin, {C(3, 0, -20), C(-3, 0, -1)});
    CHECK("실패 영역은 싸져도(같은 크기) 다시 고르지 않음", !(e.action == Action::SEND && e.target.x == 3));
  }
  {  // 시한 뒤 재평가, 지도 변화로 조기 재평가
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2, 40)});
    p.failed(1, 40);
    CHECK("실패 직후 그 영역뿐이면 대기", p.tick(2, origin, {C(3, 0, -2, 40)}).action == Action::WAIT);
    CHECK("크기가 크게 변하면(장애물 해소·지도 변화) 다시 후보", p.tick(8, origin, {C(3, 0, -4, 90)}).action == Action::SEND);
    p.failed(9, 90);
    CHECK("두 번째 실패는 더 오래 제외(90 s 뒤 아직)", p.tick(100, origin, {C(3, 0, -4, 90)}).action == Action::WAIT);
    CHECK("시한이 지나면 재평가(180 s)", p.tick(190, origin, {C(3, 0, -4, 90)}).action == Action::SEND);
    p.failed(191, 90);
    Decision d{};
    for (double t = 192; t < 600 && d.action != Action::COMPLETE; t += T) d = p.tick(t, origin, {C(3, 0, -4, 90)});
    CHECK("3회 실패면 영구 고착 없이 종료 판정", d.action == Action::COMPLETE && d.reason == "NOTHING_REACHABLE");
  }
  {  // 위험 목표 즉시 취소
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2), C(-3, 0, -1)});
    auto d = p.tick(1, origin, {C(3, 0, -2, 40, true), C(-3, 0, -1)});
    CHECK("목표가 막히면 최소 유지와 무관하게 즉시 교체", d.action == Action::SEND && d.target.x == -3);
    auto e = p.tick(2, origin, {C(-3, 0, -1, 40, true)});
    CHECK("남은 것도 막히면 취소하고 대기", e.action == Action::WAIT && e.cancel);
  }
  {  // 영역 소멸은 실패가 아님, 프런티어 없음은 종료
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2), C(-3, 0, -1)});
    auto d = p.tick(1, origin, {C(-3, 0, -1)});
    CHECK("목표 영역이 탐색되면 즉시 다음", d.action == Action::SEND && d.reason == "EXPLORED");
    CHECK("프런티어가 없으면 종료", p.tick(2, origin, {}).action == Action::COMPLETE);
  }
  {  // 돌아가는 길(목표 거리는 늘지만 순이동) = 진행, 누적 상한
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2), C(-9, 0, -1)});
    Decision d{};
    bool no_progress = false;
    double t = 0;
    for (int i = 1; i <= 25 && d.reason != "REGION_TIME_LIMIT"; ++i) {
      t = i * T;
      d = p.tick(t, Pt{0, 1.0 * i}, {C(3, 0, -2), C(-9, 0, -1)});
      no_progress |= d.reason == "NO_PROGRESS";
    }
    CHECK("우회 이동은 진행으로 인정", !no_progress);
    CHECK("한 영역 누적 상한 약 120 s", d.reason == "REGION_TIME_LIMIT" && t >= 120 && t <= 135);
  }
  {  // 도착했는데 같은 영역이 계속 남음
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2)});
    p.succeeded(1, 40);
    CHECK("첫 도착 뒤에는 재시도 가능", p.tick(2, Pt{3, 0}, {C(3, 0, -2)}).action == Action::SEND);
    p.succeeded(3, 40);
    CHECK("두 번 도착해도 남으면 제외(재전송 무한 반복 방지)", p.tick(4, Pt{3, 0}, {C(3, 0, -2)}).action == Action::WAIT);
  }
  {  // 일시정지 시간은 시한에 넣지 않음
    GoalPolicy p;
    p.tick(0, origin, {C(3, 0, -2)});
    p.suspend();
    auto d = p.tick(500, origin, {C(3, 0, -2)});
    auto e = p.tick(500 + T, origin, {C(3, 0, -2)});
    CHECK("재개 직후 같은 영역을 다시 보내고 바로 실패시키지 않음", d.action == Action::SEND && e.action == Action::KEEP);
  }
  std::printf("%d/%d PASS\n", total - fails, total);
  return fails ? 1 : 0;
}
