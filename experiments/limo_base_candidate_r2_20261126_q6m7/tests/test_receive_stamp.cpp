// receive_stamp.h 단위 시험 (ROS 없이, -fsanitize=undefined,address로 빌드해 실행)
//
// 검사 내용
//  1) 정상 범위: 현재 epoch 근처 나노초 값이 (sec, nanosec)로 손실 없이 나뉘고 다시 합치면 같은 값(정밀도 보존)
//  2) 경계: 1 ns, INT32_MAX 초 + 999,999,999 ns는 통과 / 0, 음수, 최대값+1, INT64_MAX/MIN은 거부
//  3) 간격: 첫 프레임(이전 없음) 0, 시계 역행 0 + 표시, 정상 간격은 정수 뺄셈 후 변환(대형 epoch에서도 1 ns 해상도)
//  4) NaN·Inf: 새 경로의 입력 타입이 int64라 들어올 수 없음을 컴파일 시점에 확인(static_assert)
//  5) 비교 기록: 1차 후보의 double 초 경로가 현재 epoch에서 잃는 정밀도(값만 출력, 판정 아님)
#include "limo_base/receive_stamp.h"

#include <cinttypes>
#include <cmath>
#include <cstdio>
#include <limits>
#include <type_traits>

using namespace AgileX::receive_stamp;

static int g_fail = 0;
#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      std::printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #cond);        \
      ++g_fail;                                                         \
    }                                                                   \
  } while (0)

// toSecNsec의 첫 인자가 정수(int64)임을 고정 — double이 다시 끼어들면 컴파일이 깨진다.
static_assert(std::is_same<decltype(&toSecNsec), Status (*)(int64_t, SecNsec *)>::value,
              "receive stamp path must stay integer nanoseconds");

int main() {
  SecNsec t;
  // 1) 정상·정밀도
  const int64_t samples[] = {1795673286123456789LL, 1795673289622030080LL, 1795673289622030081LL, 1000000000LL,
                             999999999LL, 1LL};
  for (int64_t ns : samples) {
    CHECK(toSecNsec(ns, &t) == Status::kOk);
    CHECK(static_cast<int64_t>(t.sec) * kNsPerSec + t.nanosec == ns);
    CHECK(t.nanosec < 1000000000u);
  }
  // 2) 경계
  CHECK(toSecNsec(kMaxStampNs, &t) == Status::kOk);
  CHECK(t.sec == std::numeric_limits<int32_t>::max() && t.nanosec == 999999999u);
  CHECK(toSecNsec(kMaxStampNs + 1, &t) == Status::kOutOfRange);
  CHECK(toSecNsec(std::numeric_limits<int64_t>::max(), &t) == Status::kOutOfRange);
  CHECK(toSecNsec(0, &t) == Status::kNotPositive);
  CHECK(toSecNsec(-1, &t) == Status::kNotPositive);
  CHECK(toSecNsec(std::numeric_limits<int64_t>::min(), &t) == Status::kNotPositive);
  // 실패해도 출력값을 건드리지 않는다(호출자가 이전 값을 "새 시각"으로 오인하지 않도록 발행 자체를 하지 않음)
  t.sec = 7;
  t.nanosec = 8;
  CHECK(toSecNsec(0, &t) == Status::kNotPositive && t.sec == 7 && t.nanosec == 8);

  // 3) 간격
  bool back = true;
  CHECK(intervalSeconds(0, 1795673286000000000LL, &back) == 0.0 && !back);
  CHECK(intervalSeconds(1795673286000000000LL, 1795673285999999999LL, &back) == 0.0 && back);
  CHECK(intervalSeconds(1795673286000000000LL, 1795673286000000001LL, &back) == 1e-9 && !back);
  CHECK(std::fabs(intervalSeconds(1795673286000000000LL, 1795673286020000000LL, &back) - 0.02) < 1e-15 && !back);

  // 5) 비교 기록(판정 아님): 1차 후보 경로 = now().seconds()(double) → RCL_S_TO_NS
  {
    const int64_t ns = 1795673286123456789LL;
    const double sec = static_cast<double>(ns) / 1e9;
    const int64_t back_ns = static_cast<int64_t>(sec * 1e9);
    std::printf("legacy double path: in=%" PRId64 " out=%" PRId64 " error=%" PRId64 " ns (spacing at epoch ~%.0f ns)\n",
                ns, back_ns, back_ns - ns, (std::nextafter(sec, 1e10) - sec) * 1e9);
  }

  if (g_fail == 0) {
    std::printf("test_receive_stamp: all checks passed\n");
    return 0;
  }
  std::printf("test_receive_stamp: %d failure(s)\n", g_fail);
  return 1;
}
