"""CentralSession 단위 시험 (ROS·네트워크 없음). 가짜 시간으로 단절·재승인·오래된 입력 시나리오를 결정론적으로 확인한다.
검증 수준: unit. Edge 실제 수락 여부는 격리 ROS 시험(run_isolated.sh)에서 따로 본다."""
import sys as _s; _s.dont_write_bytecode = True  # 하네스 범위 안에 __pycache__를 만들지 않음

import random, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from central_session import ACTIVE, APPROVING, ARMING, HOLD, OPENING, CentralSession, Config

R = []
def check(name, ok, detail=""):
    R.append(bool(ok)); print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")

class Sim:
    """가짜 Edge+시계. hb()로 Edge 하트비트를 흉내내고 run()으로 시간을 진행한다."""
    def __init__(self):
        self.t, self.tok = 100.0, 0
        self.s = CentralSession(Config(issuer_id=9192), random.Random(1))
        # 가짜 Edge: 2026-11-26 계약(주행 승인·정지 세대) 포함. reject_approval=True면 승인 요청을 거부한다.
        self.edge = dict(state=0, gen=0, sid=0, reason="", boot=4242, fe=0, approved=False, ae=0)
        self.events = []
        self.sent, self.approvals, self.revokes, self.reject_approval, self._last_state = [], [], 0, False, 0
    def hb(self):
        e = self.edge
        if e["state"] in (4, 5) and self._last_state not in (4, 5):
            e["fe"] += 1; e["approved"] = False     # 정지마다 정지 세대 증가 → 승인 소멸(Edge 규칙)
        self._last_state = e["state"]
        self.tok += 1
        self.s.on_heartbeat(self.t, self.tok, e["gen"], e["sid"], e["state"], e["reason"], e["boot"], e["fe"], e["approved"], e["ae"])
    def run(self, secs, hb=True, twist=None):
        end = self.t + secs
        while self.t < end:
            self.t += 0.05
            if hb: self.hb()
            if twist: self.s.on_twist(self.t, *twist)
            for kind, arg in self.s.tick(self.t):
                if kind == "open_session":
                    self.edge.update(sid=arg, gen=self.edge["gen"] + 1, state=1); self.s.on_open_result(self.t, True, self.edge["gen"], 777)
                elif kind == "approve_drive":
                    self.approvals.append(arg); self.events.append("approve"); e = self.edge
                    ok = (not self.reject_approval and arg.get("issuer_id") == 9192 and arg["boot_id"] == e["boot"] and arg["fault_epoch"] == e["fe"] and arg["approval_epoch"] > e["ae"])
                    if ok: e.update(approved=True, ae=arg["approval_epoch"])
                    self.s.on_approve_result(self.t, ok, "" if ok else "REJECTED")
                elif kind == "revoke_drive":
                    self.revokes += 1; self.edge["approved"] = False
                elif kind == "send":
                    self.sent.append(arg); self.events.append("nonzero" if arg["vx"] or arg["wz"] else "zero")
                    if arg["nonce"] == 777 and self.edge["state"] == 1: self.edge["state"] = 2   # 무장
                    elif self.edge["state"] in (2, 3) and arg["vx"] != 0 and self.edge["approved"]: self.edge["state"] = 3

def drive_to_active(sim):
    sim.run(0.2); assert sim.s.approve(sim.t) == "OK"; sim.run(1.0, twist=(0.1, 0.0))

sim = Sim(); sim.run(0.3)
check("starts_unapproved_sends_nothing", sim.s.state == HOLD and not sim.sent and sim.s.reason == "NOT_APPROVED")
check("approve_needs_edge_heartbeat", Sim().s.approve(0.0) == "NO_EDGE_HEARTBEAT")
drive_to_active(sim)
check("approve_opens_arms_drives", sim.s.state == ACTIVE and sim.s.sent_nonzero > 5, str(sim.s.snapshot(sim.t)))
check("arm_command_is_zero_with_nonce", sim.sent[0]["nonce"] == 777 and sim.sent[0]["vx"] == 0.0, str(sim.sent[0]))
check("seq_monotonic", all(b["seq"] > a["seq"] for a, b in zip(sim.sent, sim.sent[1:])))
check("clamped_to_central_limit", all(abs(e["vx"]) <= 0.15 for e in sim.sent))
n = len(sim.sent); sim.run(0.8, twist=None)
last = sim.sent[-1]
check("stale_twist_becomes_zero", last["vx"] == 0.0 and sim.s.state == ACTIVE, f"vx={last['vx']}")
# Edge 하트비트 단절 → HOLD, 복구돼도 자동 재개 안 함
sim.run(1.0, hb=False)
check("heartbeat_loss_holds", sim.s.state == HOLD and sim.s.reason == "EDGE_HEARTBEAT_LOST", sim.s.reason)
n = len(sim.sent); sim.run(1.0, twist=(0.1, 0))
check("recovery_does_not_resume_automatically", sim.s.state == HOLD and len(sim.sent) == n)
# 같은 세션 ID 재사용 금지·재승인 시 새 ID
old = sim.s.session_id; sim.edge["state"] = 0
assert sim.s.approve(sim.t) == "OK"; sim.run(1.0, twist=(0.1, 0))
check("reapprove_new_session_id", sim.s.state == ACTIVE and sim.s.session_id != old and sim.s.approved_count == 2)
# Edge가 TIMEOUT_STOPPED/FAULT_LATCHED를 보고 → HOLD + 사유 보존
sim.edge.update(state=5, reason="LINK_LOST"); sim.run(0.2)
check("edge_fault_holds_with_reason", sim.s.state == HOLD and "FAULT_LATCHED" in sim.s.reason and "LINK_LOST" in sim.s.reason, sim.s.reason)
sim.edge.update(state=0, reason="")
# 열기 거부 → HOLD
sim2 = Sim(); sim2.run(0.2); sim2.s.approve(sim2.t)
for k, a in sim2.s.tick(sim2.t): pass
sim2.s.on_open_result(sim2.t, False, 0, 0, "SESSION_ID_REUSED")
check("open_rejected_holds", sim2.s.state == HOLD and "SESSION_ID_REUSED" in sim2.s.reason, sim2.s.reason)
# 무장 시간 초과
sim3 = Sim(); sim3.run(0.2); sim3.s.approve(sim3.t)
for k, a in sim3.s.tick(sim3.t): sim3.edge.update(sid=a, gen=1, state=1); sim3.s.on_open_result(sim3.t, True, 1, 5)
sim3.edge["state"] = 1; t0 = sim3.t
while sim3.t < t0 + 1.5:   # Edge가 무장 명령을 무시하는 상황(상태가 계속 SESSION_PENDING)
    sim3.t += 0.05; sim3.hb(); sim3.s.tick(sim3.t)
check("arm_timeout_holds", sim3.s.state == HOLD and sim3.s.reason == "ARM_TIMEOUT", sim3.s.reason)
# 세대 불일치 → HOLD
sim4 = Sim(); drive_to_active(sim4); sim4.edge["gen"] += 1; sim4.run(0.2, twist=(0.1, 0))
check("generation_mismatch_holds", sim4.s.state == HOLD and "MISMATCH" in sim4.s.reason, sim4.s.reason)
# 재승인 직후 이전 세션의 낡은 TIMEOUT 하트비트가 늦게 도착해도 HOLD로 떨어지지 않아야 한다(경쟁 회귀 시험)
sim6 = Sim(); drive_to_active(sim6); old_sid = sim6.s.session_id
sim6.edge.update(state=4, reason="CMD_TIMEOUT"); sim6.run(0.2)            # Edge 정지 → HOLD
assert sim6.s.state == HOLD
assert sim6.s.approve(sim6.t) == "OK"
for k, a in sim6.s.tick(sim6.t):                                           # open 요청만 처리하고 응답은 받았다고 가정
    sim6.edge.update(sid=a, gen=sim6.edge["gen"] + 1, state=1); sim6.s.on_open_result(sim6.t, True, sim6.edge["gen"], 777)
sim6.tok += 1; sim6.s.on_heartbeat(sim6.t, sim6.tok, sim6.edge["gen"] - 1, old_sid, 4, "CMD_TIMEOUT")   # 낡은 하트비트
sim6.t += 0.05; sim6.s.tick(sim6.t)
check("stale_old_session_heartbeat_ignored_in_arming", sim6.s.state == ARMING, f"{sim6.s.state} {sim6.s.reason}")
sim6.run(1.0, twist=(0.1, 0))
check("arming_completes_after_stale_heartbeat", sim6.s.state == ACTIVE, f"{sim6.s.state} {sim6.s.reason}")
# 새 세션 ID의 하트비트가 FAULT이면 ARMING에서도 HOLD
sim7 = Sim(); sim7.run(0.2); sim7.s.approve(sim7.t)
for k, a in sim7.s.tick(sim7.t): sim7.edge.update(sid=a, gen=1, state=1); sim7.s.on_open_result(sim7.t, True, 1, 5)
sim7.edge.update(state=5, reason="FOREIGN_WRITER_ON_OUTPUT"); sim7.run(0.1)
check("new_session_fault_in_arming_holds", sim7.s.state == HOLD and "FOREIGN_WRITER" in sim7.s.reason, sim7.s.reason)
# --- 2026-11-26 Edge 주행 승인 계약 ---
sim8 = Sim(); drive_to_active(sim8)
a0 = sim8.approvals[0]
check("approval_requested_with_edge_boot_and_epoch", a0["boot_id"] == 4242 and a0["fault_epoch"] == sim8.edge["fe"] and a0["approval_epoch"] == 1, str(a0))
ev = sim8.events
check("no_nonzero_before_approval", "nonzero" in ev and ev.index("approve") < ev.index("nonzero"), str(ev[:4]))
sim8.run(6.0, twist=(0.1, 0))
check("approval_renewed_with_increasing_epoch", len(sim8.approvals) >= 2 and sim8.approvals[-1]["approval_epoch"] > a0["approval_epoch"] and sim8.s.state == ACTIVE,
      f"n={len(sim8.approvals)} last={sim8.approvals[-1]['approval_epoch']}")
sim8.edge["approved"] = False; sim8.run(0.6, twist=(0.1, 0))      # Edge가 승인을 잃음(만료·철회)
check("edge_approval_lost_holds", sim8.s.state == HOLD and sim8.s.reason == "EDGE_APPROVAL_LOST", sim8.s.reason)
check("hold_sends_revoke_once", sim8.revokes == 1, str(sim8.revokes))
sim9 = Sim(); sim9.reject_approval = True; sim9.run(0.2); sim9.s.approve(sim9.t); sim9.run(1.0, twist=(0.1, 0))
check("approval_rejected_holds_no_motion", sim9.s.state == HOLD and sim9.s.reason.startswith("APPROVE_REJECTED") and sim9.s.sent_nonzero == 0, sim9.s.reason)
sim10 = Sim(); sim10.run(0.2); sim10.s.approve(sim10.t)
for k, a in sim10.s.tick(sim10.t): sim10.edge.update(sid=a, gen=1, state=1); sim10.s.on_open_result(sim10.t, True, 1, 777)
t0 = sim10.t
while sim10.t < t0 + 2.0:   # Edge가 승인 응답을 주지 않는 상황(응답 유실)
    sim10.t += 0.05; sim10.hb()
    for k, a in sim10.s.tick(sim10.t):
        if k == "send" and a["nonce"] == 777: sim10.edge["state"] = 2
check("approve_timeout_holds", sim10.s.state == HOLD and sim10.s.reason == "APPROVE_TIMEOUT", sim10.s.reason)
sim11 = Sim(); sim11.s.cfg.issuer_id = 1; sim11.run(0.2); sim11.s.approve(sim11.t); sim11.run(1.0, twist=(0.1, 0))
check("unregistered_issuer_rejected_no_motion", sim11.s.state == HOLD and sim11.s.sent_nonzero == 0 and sim11.approvals[0]["issuer_id"] == 1, sim11.s.reason)
# revoke
sim5 = Sim(); drive_to_active(sim5); sim5.s.revoke(sim5.t); n = len(sim5.sent); sim5.run(0.5, twist=(0.1, 0))
check("revoke_stops_sending", sim5.s.state == HOLD and len(sim5.sent) == n and sim5.s.reason == "OPERATOR_REVOKE")
print("ALL_PASS" if all(R) else "SOME_FAIL", sum(R), "/", len(R)); sys.exit(0 if all(R) else 1)
