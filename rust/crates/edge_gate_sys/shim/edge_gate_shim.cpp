/**
 * @file edge_gate_shim.cpp
 * @brief C++ `EdgeGateCore`를 C ABI(extern "C")로 감싼 얇은 층 — Rust FFI 전용.
 *
 * Rust는 C++ 클래스를 직접 부를 수 없고 C 함수 호출만 안정적으로 부를 수 있다. 그래서 불투명 포인터(핸들) 하나로
 * 객체를 가리키고 생성/해제/각 메서드를 평면 함수로 노출한다. 로직은 일절 추가하지 않는다(규칙은 코어에만 있다).
 * 예외는 FFI 경계를 넘으면 정의되지 않은 동작이므로 코어가 던질 수 있는 std::bad_alloc 등을 try/catch로 막고 실패 코드를 돌려준다.
 */
#include <cstdint>
#include <cstring>
#include <new>
#include <string>

#include "limo_dist_edge/edge_gate_core.hpp"

using limo_dist_edge::EdgeGateCore;

namespace
{
/// 문자열을 호출자 버퍼에 복사(NUL 종료, 잘림 허용). 버퍼가 없으면 아무것도 하지 않는다.
void copy_out(const std::string & s, char * buf, std::size_t cap)
{
  if (buf == nullptr || cap == 0) {return;}
  const std::size_t n = s.size() < cap - 1 ? s.size() : cap - 1;
  std::memcpy(buf, s.data(), n);
  buf[n] = '\0';
}
}  // namespace

extern "C" {

/// 기본 Config로 코어를 만든다. allow_zero_rearm은 정책 비교용(기본 false = 새 세션 필요). boot_id는 이 인스턴스 식별(승인 대상 구분).
void * eg_new(int allow_zero_rearm, uint64_t boot_id, const uint64_t * issuers, std::size_t n_issuers)
{
  try {
    limo_dist_edge::Config c;
    c.allow_zero_rearm = allow_zero_rearm != 0;
    c.boot_id = boot_id;
    // 승인 출처 allowlist(비어 있으면 아무도 승인할 수 없다)
    for (std::size_t i = 0; issuers != nullptr && i < n_issuers; ++i) {c.approval_issuers.push_back(issuers[i]);}
    return new EdgeGateCore(c);
  } catch (...) {
    return nullptr;
  }
}

void eg_free(void * h) {delete static_cast<EdgeGateCore *>(h);}

uint64_t eg_issue_token(void * h, int64_t now_ns)
{
  return static_cast<EdgeGateCore *>(h)->issue_token(now_ns);
}

/// 반환: 1 수락, 0 거부, -1 내부 오류. generation/reason은 출력 인자.
int eg_open(
  void * h, uint64_t sid, uint64_t nonce, int64_t now_ns, uint32_t * generation, uint64_t * out_nonce, char * reason,
  std::size_t cap)
{
  try {
    const auto r = static_cast<EdgeGateCore *>(h)->open_session(sid, nonce, now_ns);
    *generation = r.generation;
    *out_nonce = r.nonce;  // 멱등 재전송이면 처음 발급한 nonce가 돌아온다(호출자가 준 nonce와 다를 수 있음)
    copy_out(r.reason, reason, cap);
    return r.accepted ? 1 : 0;
  } catch (...) {
    return -1;
  }
}

int eg_on_command(
  void * h, uint64_t sid, uint32_t gen, uint64_t seq, uint64_t echo, uint64_t nonce, uint32_t ttl_ms, double vx,
  double wz, int64_t now_ns, char * reason, std::size_t cap)
{
  try {
    limo_dist_edge::Envelope e;
    e.session_id = sid;
    e.generation = gen;
    e.seq = seq;
    e.echo_token = echo;
    e.nonce = nonce;
    e.ttl_ms = ttl_ms;
    e.twist.vx = vx;
    e.twist.wz = wz;
    const auto d = static_cast<EdgeGateCore *>(h)->on_command(e, now_ns);
    copy_out(d.reason, reason, cap);
    return d.accepted ? 1 : 0;
  } catch (...) {
    return -1;
  }
}

int eg_output(void * h, int64_t now_ns, double * vx, double * wz)
{
  try {
    const auto o = static_cast<EdgeGateCore *>(h)->output(now_ns);
    *vx = o.first;
    *wz = o.second;
    return 0;
  } catch (...) {
    return -1;
  }
}

/// 주행 승인. 반환: 1 수락, 0 거부, -1 내부 오류.
int eg_approve(
  void * h, uint64_t issuer_id, uint64_t boot_id, uint32_t fault_epoch, uint64_t approval_epoch, int64_t valid_ns, int64_t now_ns, char * reason,
  std::size_t cap)
{
  try {
    const auto r = static_cast<EdgeGateCore *>(h)->approve_drive(issuer_id, boot_id, fault_epoch, approval_epoch, valid_ns, now_ns);
    copy_out(r.reason, reason, cap);
    return r.accepted ? 1 : 0;
  } catch (...) {
    return -1;
  }
}

int eg_revoke(void * h, int64_t now_ns)
{
  try {
    return static_cast<EdgeGateCore *>(h)->revoke_drive(now_ns) ? 1 : 0;
  } catch (...) {
    return -1;
  }
}

void eg_poll(void * h, int64_t now_ns)
{
  try {
    static_cast<EdgeGateCore *>(h)->poll(now_ns);
  } catch (...) {
  }
}

uint32_t eg_fault_epoch(void * h) {return static_cast<EdgeGateCore *>(h)->fault_epoch();}
int eg_approved(void * h) {return static_cast<EdgeGateCore *>(h)->approved() ? 1 : 0;}
uint64_t eg_approval_issuer(void * h) {return static_cast<EdgeGateCore *>(h)->approval_issuer();}
uint64_t eg_approval_epoch(void * h) {return static_cast<EdgeGateCore *>(h)->approval_epoch();}
int eg_cause(void * h) {return static_cast<int>(static_cast<EdgeGateCore *>(h)->cause());}

int eg_state(void * h) {return static_cast<int>(static_cast<EdgeGateCore *>(h)->state());}
uint32_t eg_generation(void * h) {return static_cast<EdgeGateCore *>(h)->generation();}

void eg_last_reason(void * h, char * buf, std::size_t cap)
{
  copy_out(static_cast<EdgeGateCore *>(h)->last_reason(), buf, cap);
}

void eg_set_inputs(void * h, int ok) {static_cast<EdgeGateCore *>(h)->set_local_inputs(ok != 0, "LOCAL_INPUT_STALE");}

void eg_fault(void * h, const char * reason)
{
  try {
    static_cast<EdgeGateCore *>(h)->fault(reason ? reason : "FAULT");
  } catch (...) {
  }
}

int eg_reset(void * h)
{
  try {
    std::string why;
    return static_cast<EdgeGateCore *>(h)->reset_latch(&why) ? 1 : 0;
  } catch (...) {
    return -1;
  }
}

}  // extern "C"
