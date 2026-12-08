/**
 * @file edge_gate_oracle.cpp
 * @brief 실제 C++ `EdgeGateCore`를 줄 단위 텍스트 명령으로 구동하는 "기준 판정기(oracle)" — 시험 전용 도구.
 *
 * ## 왜 만들었나
 * Rust `limo_link`의 `EdgeGateMock`은 C++ Edge Command Gate의 규칙을 "흉내" 낸 것이다. 흉내는 시간이 지나면 실제와 달라진다
 * (토큰 나이 상한, ttl 처리, 래치 뒤 재개 조건 …). 이 도구는 **진짜 `EdgeGateCore` 코드**를 ROS 없이 그대로 불러
 * 같은 시나리오를 두 구현에 넣고 판정을 비교(차등 시험, differential test)할 수 있게 한다.
 *
 * ## 시스템 안에서의 위치
 *   Rust 시험(tests/gate_conformance.rs) ──stdin 명령──▶ [이 프로세스: EdgeGateCore] ──stdout 판정──▶ Rust 시험
 * 모터·ROS·네트워크에 연결되지 않는다. 실차 안전 계층이 아니라 **판정 규칙 비교 장치**다.
 *
 * ## 시간
 * 모든 명령에 가상 시간 `t_ns`(나노초)를 호출자가 넣는다. 실제 시계를 읽지 않으므로 결과가 결정적이다(재현 가능).
 *
 * ## 2026-11-26 갱신: 이 도구의 남은 용도
 * Rust 시험은 이제 FFI(edge_gate_sys)로 같은 코어를 직접 부른다. 이 별도 프로세스 판은 **FFI 래퍼(shim·Rust 경계) 자체가 판정을 왜곡하지
 * 않는지 독립적으로 교차 확인**하는 용도로 남긴다: tests/gate_conformance.rs의 `ffi_core_equals_process_oracle`(기본 무시, 환경 변수
 * LIMO_EDGE_ORACLE로 실행)가 같은 시나리오를 두 경로로 돌려 53단계 결과가 같은지 비교한다. 설정은 시험과 같다(boot_id 9, 승인 출처 {9}).
 *
 * ## 입력 형식 (한 줄 = 한 명령, 공백 구분)
 *   tok   <t>                         → "tok <토큰>"
 *   open  <t> <session_id> <nonce>    → "open <accepted 0|1> <generation> <reason>"
 *   cmd   <t> <sid> <gen> <seq> <echo> <nonce> <ttl_ms> <vx> <wz>  → "cmd <accepted 0|1> <reason>"
 *   out   <t>                         → "out <vx> <wz> <state 이름> <reason>"
 *   approve <t> <issuer> <boot> <fault_epoch> <approval_epoch> <valid_ms> → "approve <accepted 0|1> <reason>"
 *   poll  <t>                         → "ok"
 *   epoch                             → "epoch <fault_epoch>"
 *   inputs <ok 0|1>                   → "ok"      (로컬 필수 센서 신선도)
 *   reset                             → "reset <성공 0|1> <사유>"
 *   fault <reason>                    → "ok"      (외부 고장 주입)
 *   quit
 */
#include <cstdint>
#include <iostream>
#include <sstream>
#include <string>

#include "limo_dist_edge/edge_gate_core.hpp"

int main()
{
  // 기본 설정 = 노드(edge_command_gate_node)가 쓰는 파라미터 기본값과 같다(Config 구조체 기본값).
  limo_dist_edge::Config cfg;
  cfg.boot_id = 9;
  cfg.approval_issuers = {9};
  limo_dist_edge::EdgeGateCore gate{cfg};
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream in(line);
    std::string op;
    in >> op;
    if (op == "tok") {
      int64_t t = 0;
      in >> t;
      std::cout << "tok " << gate.issue_token(t) << "\n";
    } else if (op == "open") {
      int64_t t = 0;
      uint64_t sid = 0, nonce = 0;
      in >> t >> sid >> nonce;
      const auto r = gate.open_session(sid, nonce, t);
      std::cout << "open " << (r.accepted ? 1 : 0) << " " << r.generation << " " << r.nonce << " " << r.reason << "\n";
    } else if (op == "cmd") {
      int64_t t = 0;
      limo_dist_edge::Envelope e;
      in >> t >> e.session_id >> e.generation >> e.seq >> e.echo_token >> e.nonce >> e.ttl_ms >> e.twist.vx >> e.twist.wz;
      const auto d = gate.on_command(e, t);
      std::cout << "cmd " << (d.accepted ? 1 : 0) << " " << d.reason << "\n";
    } else if (op == "out") {
      int64_t t = 0;
      in >> t;
      const auto o = gate.output(t);
      std::cout << "out " << o.first << " " << o.second << " " << limo_dist_edge::to_string(gate.state()) << " "
                << gate.last_reason() << "\n";
    } else if (op == "approve") {
      int64_t t = 0, valid_ms = 0;
      uint64_t issuer = 0, boot = 0, ap = 0;
      uint32_t fe = 0;
      in >> t >> issuer >> boot >> fe >> ap >> valid_ms;
      const auto r = gate.approve_drive(issuer, boot, fe, ap, valid_ms * 1'000'000, t);
      std::cout << "approve " << (r.accepted ? 1 : 0) << " " << r.reason << "\n";
    } else if (op == "epoch") {
      std::cout << "epoch " << gate.fault_epoch() << "\n";
    } else if (op == "poll") {
      int64_t t = 0;
      in >> t;
      gate.poll(t);
      std::cout << "ok\n";
    } else if (op == "inputs") {
      int ok = 1;
      in >> ok;
      gate.set_local_inputs(ok != 0, "LOCAL_INPUT_STALE");
      std::cout << "ok\n";
    } else if (op == "reset") {
      std::string why;
      const bool r = gate.reset_latch(&why);
      std::cout << "reset " << (r ? 1 : 0) << " " << why << "\n";
    } else if (op == "fault") {
      std::string why;
      in >> why;
      gate.fault(why);
      std::cout << "ok\n";
    } else if (op == "quit") {
      break;
    } else {
      std::cout << "err unknown_op\n";
    }
    std::cout.flush();  // 상대(Rust)가 응답 한 줄을 기다리므로 매번 비운다
  }
  return 0;
}
