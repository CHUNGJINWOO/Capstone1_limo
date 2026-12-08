"""독립 탐침 B: 전환 단계별 불변 조건·장애 복구. 후보의 test_*.py를 쓰지 않고 CLI 경계만 호출한다. 검증 수준: isolated(/tmp 임시 저장소)."""
import json, os, signal, subprocess, sys, threading, time
sys.path.insert(0, os.path.dirname(__file__))
from probe_lib import *

# ---- B1: 정상 경로 + 구버전 CLI 차단 + 동시 writer 중 동결 ----
tmp, repo, ctl, legacy = make_fixture(); seed_legacy(repo, legacy)
before = tree_hash(legacy)
check("B1.init", cut(ctl, repo, "init").returncode == 0)
# 동결 중 동시 writer: route로 heartbeat 반복(구버전 JSON 경로)
stop = threading.Event(); results = []
def writer():
    while not stop.is_set():
        r = cut(ctl, repo, "route", "task", "heartbeat", "t-0", "--agent", "agent-a"); results.append((time.time(), r.returncode)); time.sleep(0.02)
ts = [threading.Thread(target=writer) for _ in range(4)]; [t.start() for t in ts]; time.sleep(1.0)
t_f = time.time(); r = cut(ctl, repo, "freeze", "--writers-drained"); t_done = time.time()
time.sleep(0.8); stop.set(); [t.join() for t in ts]
check("B1.freeze_ok", r.returncode == 0, r.stderr.strip()[:120])
ok_after = [x for x in results if x[0] > t_done and x[1] == 0]
check("B1.writes_succeeded_before_freeze", any(ts < t_f and rc == 0 for ts, rc in results))
check("B1.no_routed_write_succeeds_after_freeze", not ok_after, f"routed_ok_after={len(ok_after)} total={len(results)}")
sel = json.loads((ctl / "selector.json").read_text()); arch = tree_hash(ctl / "legacy-frozen")
check("B1.archive_equals_recorded_fingerprint", arch == sel["files"], f"files={len(arch)}")
check("B1.legacy_path_is_tombstone_file", (ctl / "legacy").is_file())
# 구버전 CLI가 동결 경로를 가리키면 거부
r = old_cli(repo, ctl / "legacy", "task", "list"); r2 = old_cli(repo, ctl / "legacy", "task", "heartbeat", "t-0", "--agent", "agent-a")
check("B1.old_cli_on_tombstone_refused", r2.returncode != 0 and (ctl / "legacy").is_file(), f"rc={r2.returncode} {r2.stderr.strip()[:80]}")
check("B1.archive_unchanged_after_old_cli_attempt", tree_hash(ctl / "legacy-frozen") == arch)
# 구버전 CLI의 *기본* 상태 경로(<git-common-dir>/agent_harness)는 컨트롤러와 무관 → 막히지 않음(운영 경로와 컨트롤러 경로가 다르면 우회)
r3 = run([sys.executable, "-B", OLD, "--repo", repo, "task", "list"])
obs("B1.old_cli_default_state_dir", f"rc={r3.returncode} (컨트롤러가 가리키지 않는 기본 경로는 컨트롤러가 차단하지 못함: 운영 전환 시 기본 경로 이관 필요)")
# 같은 UID 직접 쓰기는 사전 차단 불가 → 사후 탐지(activate가 fingerprint 비교)로 확인
assert sq(ctl / "sqlite", "db", "init").returncode == 0
assert sq(ctl / "sqlite", "legacy", "import", "--source", ctl / "legacy-frozen").returncode == 0
(ctl / "legacy-frozen" / "tasks" / "t-0" / "events.jsonl").open("a").write('{"tamper":1}\n')
r = cut(ctl, repo, "activate")
check("B1.direct_write_to_archive_detected_not_prevented", r.returncode != 0 and "validation" in r.stderr, r.stderr.strip()[:100])
r = cut(ctl, repo, "abort")
check("B1.abort_refuses_when_archive_tampered", r.returncode != 0 and "archive changed" in r.stderr, r.stderr.strip()[:100])
shutil.rmtree(tmp)

# ---- B2: freeze 중간 강제 종료 지점별 복구 ----
INJECT = r'''
import os, sys
sys.path.insert(0, "%s"); sys.argv = ["cutover.py"] + sys.argv[1:]
import cutover
point = os.environ["KILLPOINT"]; n = {"fsync": 0}
real_rename, real_fsync = os.rename, cutover.fsync_dir
def rename(a, b):
    if point == "before_rename": os._exit(9)
    return real_rename(a, b)
def fsync_dir(p):
    n["fsync"] += 1; real_fsync(p)
    if (point == "after_rename" and n["fsync"] == 1) or (point == "after_tombstone" and n["fsync"] == 3): os._exit(9)
os.rename = rename; cutover.fsync_dir = fsync_dir
sys.exit(cutover.main())
''' % CAND
for point in ("before_rename", "after_rename", "after_tombstone"):
    tmp, repo, ctl, legacy = make_fixture(); seed_legacy(repo, legacy); orig = tree_hash(legacy); cut(ctl, repo, "init")
    r = run([sys.executable, "-B", "-c", INJECT, "--root", ctl, "--repo", repo, "freeze", "--writers-drained"], env={"KILLPOINT": point})
    check(f"B2.{point}.killed", r.returncode == 9, f"rc={r.returncode}")
    mode = json.loads((ctl / "selector.json").read_text())["mode"]
    rt = cut(ctl, repo, "route", "task", "list")
    check(f"B2.{point}.routing_paused", rt.returncode != 0, f"mode={mode}")
    # 재동결 시도는 멱등으로 진행하거나 거부(데이터 파괴 금지)
    ab = cut(ctl, repo, "abort")
    restored = (ctl / "legacy").is_dir() and tree_hash(ctl / "legacy") == orig
    check(f"B2.{point}.abort_restores_exact_json", ab.returncode == 0 and restored and json.loads((ctl / "selector.json").read_text())["mode"] == "json", ab.stderr.strip()[:100])
    rt = cut(ctl, repo, "route", "task", "list"); check(f"B2.{point}.route_works_after_abort", rt.returncode == 0)
    shutil.rmtree(tmp)
print("B_DONE"); sys.exit(finish())
