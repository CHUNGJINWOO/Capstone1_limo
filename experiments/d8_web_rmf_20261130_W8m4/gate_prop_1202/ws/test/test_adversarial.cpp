// [Claude-04] edge_gate_core 적대적 속성 시험 (설계: EDGE_GATE_PROPERTY_TEST_DESIGN_CLAUDE04_1201.md)
// 판정 모형은 헤더의 계약에서 따로 쓴 '필요 조건' 검사다: 구현이 수락·비영 출력했는데 계약상 금지면 위반. 과도한 거부는 판정하지 않는다.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "limo_dist_edge/edge_gate_core.hpp"

using namespace limo_dist_edge;

namespace
{
constexpr int64_t MS = 1'000'000;
constexpr uint64_t ISS = 7, BOOT = 0xB007;
const double NaN = std::numeric_limits<double>::quiet_NaN();
const double Inf = std::numeric_limits<double>::infinity();

Config cfg()
{
  Config c;
  c.approval_issuers = {ISS};
  c.boot_id = BOOT;
  return c;
}

enum Kind {K_DRIVE, K_OPEN, K_CMD, K_REPLAY, K_APPROVE, K_LATE_APPROVE, K_REVOKE, K_CLOSE, K_INPUTS, K_RESET, K_FAULT, K_OUTPUT, K_POLL, K_TOKEN, K_N};
const char * KN[] = {"DRIVE", "OPEN", "CMD", "REPLAY", "APPROVE", "LATE_APPROVE", "REVOKE", "CLOSE", "INPUTS", "RESET", "FAULT", "OUTPUT", "POLL", "TOKEN"};

// 연산은 기호로만 저장한다(실행 때 현재 상태로 해석) → 일부를 지워도 같은 방식으로 다시 실행돼 최소 사건열을 줄일 수 있다.
struct Op
{
  Kind kind;
  int64_t dt;
  uint32_t a, b, c, d;
};

std::vector<Op> make_ops(uint64_t seed, int n)
{
  std::mt19937_64 rng(seed);
  std::vector<Op> v;
  for (int i = 0; i < n; ++i) {
    const int r = static_cast<int>(rng() % 100);
    int64_t dt;
    if (r < 55) {dt = static_cast<int64_t>(rng() % 15) * MS;} else if (r < 70) {dt = static_cast<int64_t>(rng() % 3);} else if (r < 80) {
      dt = (198 + static_cast<int64_t>(rng() % 5)) * MS;                       // TTL 경계
    } else if (r < 85) {dt = (248 + static_cast<int64_t>(rng() % 5)) * MS;} else if (r < 90) {
      dt = (398 + static_cast<int64_t>(rng() % 5)) * MS;                       // 토큰 한도 경계
    } else if (r < 95) {dt = (1998 + static_cast<int64_t>(rng() % 5)) * MS;} else {dt = static_cast<int64_t>(rng() % 40000) * MS;}
    if (rng() % 4 == 0) {dt += static_cast<int64_t>(rng() % 3) - 1; dt = std::max<int64_t>(dt, 0);}
    const int w = static_cast<int>(rng() % 100);
    Kind k = w < 22 ? K_DRIVE : w < 30 ? K_OPEN : w < 46 ? K_CMD : w < 52 ? K_REPLAY : w < 60 ? K_APPROVE : w < 63 ? K_LATE_APPROVE :
      w < 67 ? K_REVOKE : w < 73 ? K_CLOSE : w < 77 ? K_INPUTS : w < 83 ? K_RESET : w < 85 ? K_FAULT : w < 93 ? K_OUTPUT : w < 97 ? K_POLL : K_TOKEN;
    v.push_back({k, dt, static_cast<uint32_t>(rng()), static_cast<uint32_t>(rng()), static_cast<uint32_t>(rng()), static_cast<uint32_t>(rng())});
  }
  return v;
}

struct ApproveReq {uint64_t issuer, boot; uint32_t epoch; uint64_t ap; int64_t valid; uint32_t sess_gen;};

class Harness
{
public:
  Harness() : g(cfg()) {}
  std::map<std::string, long> cover;
  std::string violation;

  void run(const std::vector<Op> & ops)
  {
    for (std::size_t i = 0; i < ops.size() && violation.empty(); ++i) {
      step_ = i;
      t_ += ops[i].dt;
      apply(ops[i]);
    }
  }

private:
  EdgeGateCore g;
  int64_t t_{1000 * MS};
  std::size_t step_{0};
  // 그림자 상태: API 호출과 반환값만으로 유지한다.
  bool have_session_{false};
  uint64_t sid_{0}, next_sid_{100};
  uint32_t gen_{0};
  uint64_t nonce_{0}, nonce_src_{1000};
  uint64_t seq_{0}, max_acc_seq_{0};
  bool armed_once_{false};
  int64_t opened_at_{0};
  std::map<uint64_t, int64_t> tok_;
  std::vector<uint64_t> tok_order_;
  bool appr_{false};
  int64_t appr_until_{0};
  uint64_t max_ap_{0};
  uint32_t epoch_{1}, max_gen_{0};
  bool inputs_{true};
  bool latched_{false};
  bool live_{false};                 // 마지막으로 수락한 명령이 비영이고 아직 무효 사건이 없음
  Envelope live_cmd_{};
  int64_t live_until_{0};
  double prev_vx_{0}, prev_wz_{0};
  int64_t prev_out_t_{-1};
  std::vector<Envelope> past_;
  std::vector<ApproveReq> late_;

  void fail(const std::string & why)
  {
    if (violation.empty()) {violation = why + " @step " + std::to_string(step_);}
  }

  // 모든 호출 뒤: 단조성·래치·승인 소멸을 관찰하고 그림자를 맞춘다.
  void observe(const char * after)
  {
    if (g.fault_epoch() < epoch_) {fail(std::string("P7 fault_epoch decreased after ") + after);}
    if (g.generation() < max_gen_) {fail("P4 generation decreased");}
    if (g.approval_epoch() < max_ap_) {fail("P7 approval_epoch decreased");}
    if (g.fault_epoch() != epoch_) {                       // 정지 사건: 승인·살아 있는 명령은 무효여야 한다
      appr_ = false; live_ = false;
      if (g.approved()) {fail(std::string("P7 approval survived a stop after ") + after);}
    }
    epoch_ = g.fault_epoch(); max_gen_ = g.generation(); max_ap_ = g.approval_epoch();
    if (appr_ && t_ >= appr_until_) {appr_ = false; live_ = false;}
    if (g.approved() && !appr_) {fail(std::string("P7 core reports approval the contract forbids after ") + after);}
    if (latched_ && g.state() != State::FAULT_LATCHED) {fail(std::string("P9 left latch without reset after ") + after);}
    if (g.state() == State::FAULT_LATCHED) {latched_ = true; live_ = false;}
    if (g.state() == State::BOOT_STOPPED && have_session_ && !latched_) {have_session_ = false; live_ = false; ++cover["state:session_dropped"];}
    ++cover[std::string("state:") + to_string(g.state())];
  }

  uint64_t token()
  {
    const uint64_t k = g.issue_token(t_);
    tok_[k] = t_; tok_order_.push_back(k);
    observe("issue_token");
    return k;
  }

  void do_output()
  {
    const auto o = g.output(t_);
    observe("output");
    const Config c = cfg();
    if (!std::isfinite(o.first) || !std::isfinite(o.second)) {fail("P1 non-finite output"); return;}
    if (o.first > c.max_vx || o.first < c.min_vx || std::fabs(o.second) > c.max_wz) {fail("P1 output out of range");}
    if (o.first != 0.0 || o.second != 0.0) {
      ++cover["out:nonzero"];
      if (!live_) {fail("P3 nonzero output without a live accepted command");} else {
        if (t_ >= live_until_) {fail("P3 nonzero output at/after the command validity end");}
        if (!appr_) {fail("P7 nonzero output without approval");}
        if (!inputs_) {fail("P11 nonzero output while local inputs are bad");}
        if (std::fabs(o.first) > std::fabs(live_cmd_.twist.vx) + 1e-12 || o.first * live_cmd_.twist.vx < 0) {fail("P3 vx exceeds latest accepted target");}
        if (std::fabs(o.second) > std::fabs(live_cmd_.twist.wz) + 1e-12 || o.second * live_cmd_.twist.wz < 0) {fail("P3 wz exceeds latest accepted target");}
        if (g.state() != State::DRIVING) {fail("P3 nonzero output outside DRIVING");}
      }
    }
    if (prev_out_t_ >= 0) {
      const double dt = static_cast<double>(t_ - prev_out_t_) * 1e-9;
      if (std::fabs(o.first) - std::fabs(prev_vx_) > c.max_ax * dt + 1e-9) {fail("P10 vx acceleration limit");}
      if (std::fabs(o.second) - std::fabs(prev_wz_) > c.max_aw * dt + 1e-9) {fail("P10 wz acceleration limit");}
    } else if (o.first != 0.0 || o.second != 0.0) {fail("P10 nonzero first output");}
    prev_out_t_ = t_; prev_vx_ = o.first; prev_wz_ = o.second;
  }

  void do_cmd(const Envelope & e)
  {
    g.poll(t_); observe("poll-before-cmd");
    const State before = g.state();
    const bool finite = std::isfinite(e.twist.vx) && std::isfinite(e.twist.vy) && std::isfinite(e.twist.vz) &&
      std::isfinite(e.twist.wx) && std::isfinite(e.twist.wy) && std::isfinite(e.twist.wz);
    const Decision d = g.on_command(e, t_);
    ++cover["cmd:" + d.reason];
    const bool current = have_session_ && e.session_id == sid_ && e.generation == gen_ && e.seq > max_acc_seq_;
    if (!finite) {
      if (d.accepted) {fail("P2 non-finite command accepted");}
      if (current && before != State::BOOT_STOPPED && before != State::FAULT_LATCHED && g.state() != State::FAULT_LATCHED) {
        fail("P2 non-finite command on current session did not latch");
      }
      if (!current && before != State::FAULT_LATCHED && g.state() != before) {fail("P2 stale non-finite command changed state");}
    }
    if (d.accepted) {
      const Config c = cfg();
      const bool zero = e.twist.vx == 0 && e.twist.vy == 0 && e.twist.vz == 0 && e.twist.wx == 0 && e.twist.wy == 0 && e.twist.wz == 0;
      if (latched_) {fail("P9 accepted while latched");}
      if (!have_session_ || e.session_id != sid_ || e.generation != gen_) {fail("P4 accepted old session/generation");}
      if (e.seq <= max_acc_seq_) {fail("P5 accepted non-increasing seq");}
      const auto it = tok_.find(e.echo_token);
      if (it == tok_.end()) {fail("P6 accepted a token never issued");} else {
        if (it->second < opened_at_) {fail("P6 accepted a token issued before this session");}
        if (t_ - it->second >= c.max_cmd_age_ns) {fail("P6 accepted a stale token");}
      }
      if (!inputs_) {fail("P11 accepted while local inputs are bad");}
      if (e.ttl_ms == 0) {fail("P3 accepted zero ttl");}
      if (e.twist.vy != 0 || e.twist.vz != 0 || e.twist.wx != 0 || e.twist.wy != 0) {fail("P1 accepted unsupported axis");}
      if (!armed_once_) {
        if (!zero || e.nonce != nonce_) {fail("P8 armed without zero twist and nonce");}
        armed_once_ = true;
        live_ = false;
      } else {
        if (e.twist.vx > c.max_vx || e.twist.vx < c.min_vx || std::fabs(e.twist.wz) > c.max_wz) {fail("P1 accepted out of range");}
        if (!zero && !appr_) {fail("P7 accepted nonzero command without approval");}
        live_ = !zero;
        live_cmd_ = e;
        if (it != tok_.end()) {
          const int64_t ttl = std::min<int64_t>({static_cast<int64_t>(e.ttl_ms) * MS, c.max_ttl_ns, c.cmd_timeout_ns});
          live_until_ = std::min(t_ + ttl, it->second + c.max_cmd_age_ns);
        }
      }
      max_acc_seq_ = e.seq;
    }
    if (past_.size() < 4000) {past_.push_back(e);} else {past_[e.seq % past_.size()] = e;}
    observe("on_command");
  }

  Envelope valid(double vx, double wz)
  {
    Envelope e;
    e.session_id = sid_; e.generation = gen_; e.seq = ++seq_; e.echo_token = token(); e.ttl_ms = 200;
    e.twist.vx = vx; e.twist.wz = wz;
    return e;
  }

  void do_open(uint32_t a, uint32_t b)
  {
    g.poll(t_); observe("poll-before-open");
    uint64_t sid = ++next_sid_;
    if (a % 8 == 0) {sid = sid_;} else if (a % 8 == 1) {sid = 100 + b % 20;} else if (a % 8 == 2) {sid = 0;}
    const uint64_t nonce = (b % 11 == 0) ? 0 : ++nonce_src_;
    const OpenResult r = g.open_session(sid, nonce, t_);
    ++cover["open:" + r.reason];
    if (r.accepted) {
      if (latched_) {fail("P9 session opened while latched");}
      if (r.reason == "SESSION_OPENED") {                // 멱등 재응답(SESSION_REOPENED_IDEMPOTENT)은 새 세션이 아니라 승인이 남는다
        if (g.approved()) {fail("P8 approval present right after a new session");}
        have_session_ = true; sid_ = sid; gen_ = r.generation; nonce_ = r.nonce; seq_ = 0; max_acc_seq_ = 0;
        armed_once_ = false; opened_at_ = t_; appr_ = false; live_ = false;
      }
    }
    observe("open");
  }

  ApproveReq current_req(uint32_t a)
  {
    return {ISS, BOOT, g.fault_epoch(), g.approval_epoch() + 1, (a % 5 == 0 ? 40000 : 100 + a % 3000) * MS, gen_};
  }

  void do_approve(ApproveReq q)
  {
    g.poll(t_); observe("poll-before-approve");
    const State before = g.state();
    const uint32_t ep = g.fault_epoch();
    const uint64_t ap_before = g.approval_epoch();
    const ApproveResult r = g.approve_drive(q.issuer, q.boot, q.epoch, q.ap, q.valid, t_);
    ++cover["approve:" + r.reason];
    if (r.accepted && r.reason == "APPROVED") {
      if (q.issuer != ISS) {fail("P7 approved unknown issuer");}
      if (q.boot != BOOT) {fail("P7 approved wrong boot");}
      if (q.epoch != ep) {fail("P7 approved stale fault_epoch");}
      if (q.ap <= ap_before) {fail("P7 approved reused approval_epoch");}
      if (q.valid <= 0) {fail("P7 approved non-positive validity");}
      if (!inputs_) {fail("P11 approved while inputs bad");}
      if (before == State::FAULT_LATCHED || before == State::BOOT_STOPPED || before == State::TIMEOUT_STOPPED) {fail("P7 approved without active session");}
      appr_ = true; appr_until_ = t_ + std::min(q.valid, cfg().max_approval_ns); max_ap_ = q.ap;
    }
    observe("approve");
  }

  void apply(const Op & op)
  {
    switch (op.kind) {
      case K_DRIVE: {                                   // 정상 경로를 한 단계 진행해 DRIVING에 자주 도달시킨다
          g.poll(t_); observe("poll-drive");
          const State s = g.state();
          if (s == State::FAULT_LATCHED) {++cover["drive:latched"]; break;}
          if (s == State::BOOT_STOPPED || s == State::TIMEOUT_STOPPED) {do_open(3, 1 + op.b % 9 * 11 + 1); break;}
          if (s == State::SESSION_PENDING && have_session_) {Envelope e = valid(0, 0); e.nonce = nonce_; do_cmd(e); break;}
          if (!g.approved() && op.a % 3 != 0) {do_approve(current_req(op.b)); break;}
          Envelope e = valid(op.a % 4 == 0 ? 0.0 : 0.05 + (op.b % 3) * 0.05, op.c % 3 == 0 ? 0.3 : (op.c % 3 == 1 ? -0.5 : 0.0));
          do_cmd(e);
          if (op.d % 2 == 0) {do_output();}
          break;
        }
      case K_OPEN: do_open(op.a, op.b); break;
      case K_CMD: {
          Envelope e = valid(0.1, 0.0);
          if (!armed_once_) {e.nonce = nonce_; e.twist.vx = 0;}
          const double bad[] = {NaN, Inf, -Inf, 1e308, -1e308, 0.1500001, -0.0000001, -0.0, 0.15};
          const int muts = 1 + static_cast<int>(op.a % 3 == 0);
          for (int m = 0; m < muts; ++m) {
            const uint32_t sel = (m ? op.b : op.c) % 13;
            const uint32_t x = m ? op.d : op.b;
            switch (sel) {
              case 0: e.session_id += (x % 2) ? 1 : static_cast<uint64_t>(-1); break;
              case 1: e.generation += (x % 2) ? 1u : 0xFFFFFFFFu; break;
              case 2: e.seq = x % 3 == 0 ? 0 : (x % 3 == 1 ? max_acc_seq_ : max_acc_seq_ + 1000); break;
              case 3: e.echo_token = x % 4 == 0 ? 0 : x % 4 == 1 ? g.last_token() + 1 + x % 5 : (tok_order_.empty() ? 0 : tok_order_[x % tok_order_.size()]);
                break;
              case 4: if (!tok_order_.empty()) {e.echo_token = tok_order_[tok_order_.size() - 1 - x % std::min<std::size_t>(tok_order_.size(), 40)];} break;
              case 5: e.ttl_ms = x % 4 == 0 ? 0 : x % 4 == 1 ? 1 : x % 4 == 2 ? 300 : 0xFFFFFFFFu; break;
              case 6: e.twist.vx = bad[x % 9]; break;
              case 7: e.twist.wz = x % 2 ? bad[x % 9] : (x % 4 ? 0.5 : 0.5000001); break;
              case 8: {double * axis[] = {&e.twist.vy, &e.twist.vz, &e.twist.wx, &e.twist.wy}; *axis[x % 4] = (x % 3) ? bad[(x / 4) % 9] : 0.01; break;}
              case 9: e.nonce = x % 2 ? nonce_ : x; break;
              case 10: e.twist.vx = 0; e.twist.wz = 0; break;
              case 11: if (!tok_order_.empty()) {e.echo_token = tok_order_[x % tok_order_.size()];} e.twist.vx = 0; e.nonce = nonce_; break;
              default: {                              // 토큰 나이 경계: 방금 토큰을 내고 정확히 400 ms ± 1 ns 뒤에 보낸다
                e.echo_token = token(); t_ += 400 * MS + static_cast<int64_t>(x % 3) - 1; break;
              }
            }
          }
          do_cmd(e);
          break;
        }
      case K_REPLAY: if (!past_.empty()) {
          const std::size_t i = past_.size() - 1 - (op.a % 2 ? op.b % std::min<std::size_t>(past_.size(), 8) : op.b % past_.size());
          do_cmd(past_[i]);
        }
        break;
      case K_APPROVE: {
          ApproveReq q = current_req(op.a);
          switch (op.b % 10) {
            case 0: q.issuer = op.c % 2 ? 0 : ISS + 1; break;
            case 1: q.boot = BOOT + 1; break;
            case 2: q.epoch += op.c % 2 ? 1u : 0xFFFFFFFFu; break;
            case 3: q.ap = op.c % 2 ? g.approval_epoch() : 0; break;
            case 4: q.valid = op.c % 2 ? 0 : -5 * MS; break;
            default: break;
          }
          if (late_.size() < 500) {late_.push_back(q);} else {late_[op.d % late_.size()] = q;}
          if (op.c % 5 != 0) {do_approve(q);}             // 일부는 보내지 않고 두었다가 늦게 보낸다
          break;
        }
      case K_LATE_APPROVE: if (!late_.empty()) {do_approve(late_[late_.size() - 1 - op.a % std::min<std::size_t>(late_.size(), 12)]);} break;
      case K_REVOKE: {
          const bool had = g.revoke_drive(t_);
          ++cover[had ? "revoke:true" : "revoke:false"];
          appr_ = false; live_ = false;
          if (g.approved()) {fail("P7 approval after revoke");}
          observe("revoke");
          break;
        }
      case K_CLOSE: {
          g.poll(t_); observe("poll-before-close");
          uint64_t boot = BOOT, sid = sid_;
          uint32_t gen = gen_;
          if (op.a % 6 == 0) {boot += 1;} else if (op.a % 6 == 1) {sid = op.b % 2 ? 0 : sid_ - 1;} else if (op.a % 6 == 2) {gen -= 1;}
          const State before = g.state();
          const uint32_t ep = g.fault_epoch();
          const CloseResult r = g.close_session(boot, sid, gen, t_);
          ++cover["close:" + r.reason];
          if (r.accepted && r.reason == "SESSION_CLOSED") {
            if (boot != BOOT || sid != sid_ || gen != gen_ || !have_session_) {fail("P8 closed with wrong binding");}
            if (before == State::FAULT_LATCHED || before == State::TIMEOUT_STOPPED || before == State::BOOT_STOPPED) {fail("P8 closed a stopped state");}
            have_session_ = false; live_ = false; appr_ = false;
            if (g.state() != State::BOOT_STOPPED || g.approved() || g.fault_epoch() <= ep) {fail("P8 close did not stop and void approvals");}
          } else if (g.state() != before || g.fault_epoch() != ep) {fail("P8 refused/duplicate close changed state");}
          observe("close");
          break;
        }
      case K_INPUTS: inputs_ = (op.a % 3 != 0); g.set_local_inputs(inputs_, "LOCAL_INPUT_STALE"); g.poll(t_);   // 노드 계약: 설정 직후 코어 진입
        if (!inputs_) {live_ = false;}
        observe("inputs"); break;
      case K_RESET: {
          std::string why;
          g.poll(t_); observe("poll-before-reset");
          const bool ok = g.reset_latch(&why);
          ++cover["reset:" + why];
          if (ok) {latched_ = false; have_session_ = false; appr_ = false; live_ = false;
            if (g.state() != State::BOOT_STOPPED || g.approved()) {fail("P9 reset did not leave a stopped, unapproved core");}}
          observe("reset");
          break;
        }
      case K_FAULT: if (op.a % 3 == 0) {g.poll(t_); observe("poll-before-fault"); g.fault("INJ"); ++cover["fault"]; observe("fault");} break;
      case K_OUTPUT: do_output(); break;
      case K_POLL: g.poll(t_); observe("poll"); break;
      case K_TOKEN: for (uint32_t i = 0; i < (op.a % 20 == 0 ? 300u : 3u); ++i) {(void)token();} break;
      default: break;
    }
    if (op.d % 5 == 0 && violation.empty()) {do_output();}
  }
};

std::string run_once(const std::vector<Op> & ops)
{
  Harness h;
  h.run(ops);
  return h.violation;
}

std::vector<Op> shrink(std::vector<Op> ops)
{
  for (std::size_t chunk = ops.size() / 2; chunk >= 1; chunk /= 2) {
    for (std::size_t i = 0; i + chunk <= ops.size(); ) {
      std::vector<Op> t = ops;
      int64_t removed = 0;
      for (std::size_t k = i; k < i + chunk; ++k) {removed += t[k].dt;}
      t.erase(t.begin() + static_cast<long>(i), t.begin() + static_cast<long>(i + chunk));
      if (i < t.size()) {t[i].dt += removed;}                // 시각은 유지한다
      if (!run_once(t).empty()) {ops = t;} else {i += chunk;}
    }
    if (chunk == 1) {break;}
  }
  return ops;
}

long env_or(const char * name, long def)
{
  const char * v = std::getenv(name);
  return v ? std::atol(v) : def;
}
}  // namespace

TEST(Adversarial, Properties)
{
  const long seeds = env_or("SEEDS", 200), steps = env_or("STEPS", 5000);
  std::map<std::string, long> cover;
  for (long s = 1; s <= seeds; ++s) {
    const auto ops = make_ops(static_cast<uint64_t>(s) * 7919u, static_cast<int>(steps));
    Harness h;
    h.run(ops);
    for (const auto & kv : h.cover) {cover[kv.first] += kv.second;}
    if (!h.violation.empty()) {
      const auto small = shrink(ops);
      std::ostringstream o;
      int64_t t = 1000 * MS;
      for (const auto & p : small) {t += p.dt; o << "  t=" << t << " " << KN[p.kind] << " a=" << p.a << " b=" << p.b << " c=" << p.c << " d=" << p.d << "\n";}
      FAIL() << "VIOLATION seed=" << s << " : " << h.violation << "\nshrunk (" << small.size() << " ops) : " << run_once(small) << "\n" << o.str();
    }
  }
  // 도달 확인: 모자라면 PASS가 아니라 INVALID
  const char * need[] = {"cmd:LATCHED", "cmd:NO_SESSION", "cmd:OLD_SESSION", "cmd:STALE_SEQ", "cmd:NON_FINITE", "cmd:UNKNOWN_TOKEN", "cmd:STALE_TOKEN",
    "cmd:TOKEN_BEFORE_SESSION", "cmd:LOCAL_INPUT_STALE", "cmd:ZERO_TTL", "cmd:UNSUPPORTED_AXIS", "cmd:ARM_REQUIRES_ZERO_AND_NONCE", "cmd:ARMED",
    "cmd:NEW_SESSION_REQUIRED", "cmd:OUT_OF_RANGE", "cmd:NOT_APPROVED", "cmd:ACCEPTED", "open:LATCHED_RESET_REQUIRED", "open:SESSION_ACTIVE",
    "open:INVALID_SESSION_OR_NONCE", "open:SESSION_REOPENED_IDEMPOTENT", "open:SESSION_ID_REUSED", "open:SESSION_OPENED",
    "approve:ISSUER_NOT_ALLOWED", "approve:BOOT_MISMATCH", "approve:LATCHED", "approve:NO_ACTIVE_SESSION", "approve:STALE_FAULT_EPOCH",
    "approve:LOCAL_INPUT_STALE", "approve:ZERO_VALIDITY", "approve:ALREADY_APPROVED", "approve:APPROVAL_REPLAY", "approve:APPROVED",
    "close:BOOT_MISMATCH", "close:INVALID_SESSION", "close:LATCHED", "close:ALREADY_CLOSED", "close:STALE_SESSION", "close:STOPPED_NOT_CLOSABLE",
    "close:SESSION_CLOSED", "revoke:true", "revoke:false", "reset:RESET", "reset:NOT_LATCHED", "out:nonzero", "state:BOOT_STOPPED",
    "state:SESSION_PENDING", "state:ARMED", "state:DRIVING", "state:TIMEOUT_STOPPED", "state:FAULT_LATCHED"};
  std::string missing;
  for (const char * n : need) {
    if (cover[n] < 100) {missing += std::string(n) + "=" + std::to_string(cover[n]) + " ";}
  }
  std::printf("[coverage] seeds=%ld steps=%ld\n", seeds, steps);
  for (const auto & kv : cover) {std::printf("[coverage] %-34s %ld\n", kv.first.c_str(), kv.second);}
  if (!env_or("NO_COVERAGE_GATE", 0)) {EXPECT_TRUE(missing.empty()) << "INVALID (coverage below 100): " << missing;}
}

// ------------------------------------------------------------------ 예상 반례(코드 판독). PASS = '예측대로 재현됨'을 뜻한다. 정상 동작 보증이 아니다.
namespace
{
struct S
{
  explicit S(Config c = cfg()) : g(c) {}
  EdgeGateCore g;
  uint64_t seq{0}, sid{5};
  uint32_t gen{0};
  bool arm(int64_t t)
  {
    const auto r = g.open_session(sid, 99, t);
    if (!r.accepted) {return false;}
    gen = r.generation;
    Envelope e = env(t, 0.0);
    e.nonce = 99;
    return g.on_command(e, t).accepted;
  }
  Envelope env(int64_t t, double vx)
  {
    Envelope e;
    e.session_id = sid; e.generation = gen; e.seq = ++seq; e.echo_token = g.issue_token(t); e.ttl_ms = 200; e.twist.vx = vx;
    return e;
  }
  ApproveResult approve(int64_t t, uint64_t ap) {return g.approve_drive(ISS, BOOT, g.fault_epoch(), ap, 2000 * MS, t);}
};
}  // namespace

TEST(Predicted, E1_NanSpeedLimitAcceptsAnySpeed)
{
  Config c = cfg();
  c.max_vx = NaN;
  S s(c);
  ASSERT_TRUE(s.arm(10 * MS));
  ASSERT_TRUE(s.approve(11 * MS, 1).accepted);
  const auto d = s.g.on_command(s.env(12 * MS, 100.0), 12 * MS);
  (void)s.g.output(13 * MS);
  const double v = s.g.output(113 * MS).first;
  std::printf("[E1] max_vx=NaN: vx=100 accepted=%d reason=%s output_after_100ms=%.4f\n", d.accepted, d.reason.c_str(), v);
  EXPECT_TRUE(d.accepted);
}

TEST(Predicted, E1_NanAccelerationRemovesRamp)
{
  Config c = cfg();
  c.max_ax = NaN;
  S s(c);
  ASSERT_TRUE(s.arm(10 * MS));
  ASSERT_TRUE(s.approve(11 * MS, 1).accepted);
  (void)s.g.output(11 * MS);
  ASSERT_TRUE(s.g.on_command(s.env(12 * MS, 0.15), 12 * MS).accepted);
  const double v = s.g.output(13 * MS).first;
  std::printf("[E1] max_ax=NaN: output after 2 ms = %.4f (limited default would be <= 0.0010)\n", v);
  EXPECT_GT(v, 0.1);
}

TEST(Predicted, E2_ApprovalArrivingAfterRevokeIsAccepted)
{
  S s;
  ASSERT_TRUE(s.arm(10 * MS));
  ASSERT_TRUE(s.approve(20 * MS, 1).accepted);
  const uint32_t ep = s.g.fault_epoch();
  ASSERT_TRUE(s.g.revoke_drive(30 * MS));                       // 철회
  const auto late = s.g.approve_drive(ISS, BOOT, ep, 2, 2000 * MS, 40 * MS);   // 철회 전에 만든 갱신 요청이 늦게 도착
  const auto cmd = s.g.on_command(s.env(41 * MS, 0.1), 41 * MS);
  std::printf("[E2] late approval after revoke: %s ; following nonzero command: %s\n", late.reason.c_str(), cmd.reason.c_str());
  EXPECT_TRUE(late.accepted);
  EXPECT_TRUE(cmd.accepted);
}

TEST(Predicted, E2_RevokeBeforeFirstApprovalLeavesNoTrace)
{
  S s;
  ASSERT_TRUE(s.arm(10 * MS));
  const uint32_t ep = s.g.fault_epoch();
  EXPECT_FALSE(s.g.revoke_drive(20 * MS));                      // 승인이 아직 도착하지 않음
  const auto late = s.g.approve_drive(ISS, BOOT, ep, 1, 2000 * MS, 30 * MS);
  std::printf("[E2] first approval arriving after revoke: %s\n", late.reason.c_str());
  EXPECT_TRUE(late.accepted);
}

TEST(Predicted, E3_InputOutageWhileArmedKeepsApproval)
{
  S s;
  ASSERT_TRUE(s.arm(10 * MS));
  ASSERT_TRUE(s.approve(11 * MS, 1).accepted);
  ASSERT_EQ(s.g.state(), State::ARMED);
  const uint32_t ep = s.g.fault_epoch();
  s.g.set_local_inputs(false, "LOCAL_INPUT_STALE");
  s.g.poll(100 * MS);
  s.g.set_local_inputs(true, "");
  s.g.poll(200 * MS);
  const auto d = s.g.on_command(s.env(201 * MS, 0.1), 201 * MS);
  std::printf("[E3] after outage in ARMED: approved=%d epoch_changed=%d nonzero=%s\n", s.g.approved(), s.g.fault_epoch() != ep, d.reason.c_str());
  EXPECT_TRUE(d.accepted);
}

TEST(Predicted, E4_InputToggleWithoutCoreEntryIsMissed)
{
  S s;
  ASSERT_TRUE(s.arm(10 * MS));
  ASSERT_TRUE(s.approve(11 * MS, 1).accepted);
  ASSERT_TRUE(s.g.on_command(s.env(12 * MS, 0.1), 12 * MS).accepted);
  s.g.set_local_inputs(false, "LOCAL_INPUT_STALE");
  s.g.set_local_inputs(true, "");
  const double v = s.g.output(30 * MS).first;
  std::printf("[E4] false->true without a core call: state=%s output=%.4f\n", to_string(s.g.state()), v);
  EXPECT_EQ(s.g.state(), State::DRIVING);
}

TEST(Predicted, E5_FutureTimestampFreezesExpiry)
{
  S s;
  (void)s.g.issue_token(3600'000 * MS);                          // 한 번의 미래 시각
  ASSERT_TRUE(s.arm(10 * MS));
  ASSERT_TRUE(s.approve(11 * MS, 1).accepted);
  ASSERT_TRUE(s.g.on_command(s.env(12 * MS, 0.1), 12 * MS).accepted);
  s.g.output(13 * MS);
  const double v = s.g.output(60'000 * MS).first;
  std::printf("[E5] 60 s later (caller time): state=%s output=%.4f\n", to_string(s.g.state()), v);
  EXPECT_EQ(s.g.state(), State::DRIVING);
}
