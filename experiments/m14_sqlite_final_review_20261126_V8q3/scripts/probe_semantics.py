"""독립 탐침 D: 활성화된 SQLite 상태에서 권한(Agent·Session·Epoch·Revision), DONE 봉인, FAIL 증거 보존, 동시 쓰기·강제 종료, 구버전 CLI 호환 행렬.
검증 수준: isolated(/tmp). 후보의 test_*.py 미사용, cutover.py route 경계만 호출."""
import json, os, random, signal, subprocess, sys, time
sys.path.insert(0, os.path.dirname(__file__))
from probe_lib import *
import shutil

def build():
    tmp, repo, ctl, legacy = make_fixture(); seed_legacy(repo, legacy)
    # 실제 공용 상태의 21/25 Task는 worktree=null이라 전환 후 인수 불가(probe_null_worktree.log). 아래 권한 시험을 계속하려면 고정 필요 → 시험 준비 단계에서만 worktree를 채운다.
    for i in range(3):
        f = legacy / f"tasks/t-{i}/task.json"; t = json.loads(f.read_text()); t["worktree"] = str(repo); f.write_text(json.dumps(t, indent=1))
    ext = repo / "fail.md"; ext.write_text("fail record\n")
    r = old_cli(repo, legacy, "evidence", "attach", "t-1", "--agent", "agent-a", "--criteria", "c", "--level", "static", "--status", "FAIL", "--note", "recorded failure")
    assert r.returncode == 0, r.stdout + r.stderr
    orig = tree_hash(legacy); cut(ctl, repo, "init"); cut(ctl, repo, "freeze", "--writers-drained")
    sdir = ctl / "sqlite"; sq(sdir, "db", "init"); assert sq(sdir, "legacy", "import", "--source", ctl / "legacy-frozen").returncode == 0
    assert cut(ctl, repo, "activate").returncode == 0
    return tmp, repo, ctl, sdir, orig
def R(ctl, repo, *a, timeout=60):
    return run([sys.executable, "-B", CAND / "cutover.py", "--root", ctl, "--repo", repo, "--json", "route", *a], timeout=timeout)
def J(r):
    try: return json.loads(r.stdout)
    except Exception: return {}

tmp, repo, ctl, sdir, orig = build()
for ag in ("agent-a", "agent-b"): R(ctl, repo, "agent", "register", ag, "--name", ag, "--provider", "p", "--client", "c")
sa = J(R(ctl, repo, "start", "--agent", "agent-a"))["session_id"]; sb = J(R(ctl, repo, "start", "--agent", "agent-b"))["session_id"]
# 가져온 직후: 활성 세션/lease 없음 → 소유자라도 새 세션으로 인수해야 쓰기 가능
r = R(ctl, repo, "task", "update", "t-0", "--agent", "agent-a", "--session", sa, "--rev", "1", "--set-json", '{"notes":"x"}')
check("D1.imported_task_write_requires_takeover", r.returncode != 0, r.stderr.strip()[:110])
r = R(ctl, repo, "task", "takeover", "t-0", "--agent", "agent-a", "--session", sa, "--reason", "post-cutover resume"); check("D1.same_agent_takeover_ok", r.returncode == 0, r.stderr.strip()[:110])
ep = J(R(ctl, repo, "task", "show", "t-0")).get("lease_epoch")
r = R(ctl, repo, "task", "update", "t-0", "--agent", "agent-b", "--session", sb, "--epoch", str(ep), "--rev", "2", "--set-json", '{"notes":"x"}'); check("D1.non_owner_write_refused", r.returncode != 0, r.stderr.strip()[:100])
r = R(ctl, repo, "task", "update", "t-0", "--agent", "agent-a", "--epoch", str(ep), "--rev", "2", "--set-json", '{"notes":"x"}'); check("D1.missing_session_refused", r.returncode != 0, r.stderr.strip()[:100])
r = R(ctl, repo, "task", "update", "t-0", "--agent", "agent-a", "--session", sa, "--rev", "2", "--set-json", '{"notes":"x"}'); obs("D1.missing_epoch", f"rc={r.returncode} — 설계상 생략 epoch는 현재 소유 세션일 때만 관찰값으로 대체(HANDOFF 명시). 이전 후보(29개)의 test_missing_epoch_rejected와 다른 동작: 호환 대가로 펜싱이 약해짐(명시 epoch 권장)")
rev = J(R(ctl, repo, "task", "show", "t-0"))["revision"]
r = R(ctl, repo, "task", "update", "t-0", "--agent", "agent-a", "--session", sa, "--epoch", str(ep), "--rev", str(rev + 5), "--set-json", '{"notes":"x"}'); check("D1.stale_revision_conflict", r.returncode != 0, r.stderr.strip()[:100])
r = R(ctl, repo, "task", "update", "t-0", "--agent", "agent-a", "--session", sa, "--epoch", str(ep), "--rev", str(rev), "--set-json", '{"notes":"ok"}'); check("D1.valid_update_ok", r.returncode == 0, r.stderr.strip()[:100])
# 새 세션(창 교체) → 옛 세션 거부
r = R(ctl, repo, "start", "--agent", "agent-a", "--force-new-session"); sa2 = J(r).get("session_id")
rev = J(R(ctl, repo, "task", "show", "t-0"))["revision"]
r = R(ctl, repo, "task", "update", "t-0", "--agent", "agent-a", "--session", sa, "--epoch", str(ep), "--rev", str(rev), "--set-json", '{"notes":"old"}'); check("D1.superseded_session_refused", sa2 and sa2 != sa and r.returncode != 0, r.stderr.strip()[:100])
# DONE 봉인: 검증 없이 done 불가 / 증거가 FAIL이면 불가
r = R(ctl, repo, "task", "takeover", "t-1", "--agent", "agent-a", "--session", sa2, "--reason", "resume"); ep1 = J(R(ctl, repo, "task", "show", "t-1")).get("lease_epoch"); rev1 = J(R(ctl, repo, "task", "show", "t-1"))["revision"]
r = R(ctl, repo, "task", "state", "t-1", "--agent", "agent-a", "--session", sa2, "--epoch", str(ep1), "--rev", str(rev1), "--to", "done"); check("D2.done_without_verification_refused", r.returncode != 0, r.stderr.strip()[:110])
r = R(ctl, repo, "verify", "t-1", "--agent", "agent-a", "--session", sa2, "--epoch", str(ep1)); v = J(r)
check("D2.preserved_FAIL_evidence_drives_not_verified", r.returncode != 0 or v.get("overall") != "VERIFIED", f"overall={v.get('overall')}")
ev = J(R(ctl, repo, "evidence", "list", "t-1")); evs = ev if isinstance(ev, list) else ev.get("evidence", [])
check("D2.legacy_FAIL_evidence_listed", any(e.get("status") == "FAIL" for e in evs), f"n={len(evs)}")
check("D2.legacy_raw_files_byte_identical", tree_hash(ctl / "legacy-frozen") == orig)
r = R(ctl, repo, "task", "state", "t-1", "--agent", "agent-a", "--session", sa2, "--epoch", str(ep1), "--rev", str(rev1), "--to", "done"); check("D2.done_still_refused_after_failed_verify", r.returncode != 0)

# D3 동시 쓰기 + SIGKILL
db = None
def killer_round(seconds=12):
    procs, end = [], time.time() + seconds
    rv = [J(R(ctl, repo, "task", "show", "t-0"))["revision"]]
    def spawn(i):
        code = ("import subprocess,sys,json,time\n"
                f"end={end}\n"
                "while time.time()<end:\n"
                f"  r=subprocess.run([sys.executable,'-B','{CAND/'cutover.py'}','--root','{ctl}','--repo','{repo}','--json','route','task','show','t-0'],capture_output=True,text=True)\n"
                "  try: rev=json.loads(r.stdout)['revision']\n"
                "  except Exception: continue\n"
                f"  subprocess.run([sys.executable,'-B','{CAND/'cutover.py'}','--root','{ctl}','--repo','{repo}','--json','route','task','update','t-0','--agent','agent-a','--session','{sa2}','--epoch','{ep}','--rev',str(rev),'--set-json','{{\"notes\":\"w{i}\"}}'],capture_output=True,text=True)\n")
        return subprocess.Popen([sys.executable, "-c", code], start_new_session=True)
    procs = [spawn(i) for i in range(4)]
    kills = 0
    while time.time() < end:
        time.sleep(random.uniform(0.15, 0.5))
        # 쓰기 중인 하위 프로세스(harness_sqlite.py)를 무작위로 SIGKILL
        out = subprocess.run(["pgrep", "-f", f"harness_sqlite.py.*{sdir}"], capture_output=True, text=True).stdout.split()
        if out: 
            try: os.kill(int(random.choice(out)), signal.SIGKILL); kills += 1
            except ProcessLookupError: pass
    for p in procs: p.wait(timeout=30)
    return kills
random.seed(3); kills = sum(killer_round() for _ in range(3))
chk = sq(sdir, "db", "check"); cj = J(chk)
check("D3.integrity_after_kills", chk.returncode == 0 and cj.get("integrity") == "ok" and not cj.get("foreign_keys"), f"kills={kills} {chk.stdout.strip()[:80]}")
import sqlite3
dbf = [p for p in sdir.rglob("*.db")][0] if list(sdir.rglob("*.db")) else None
if dbf:
    c = sqlite3.connect(f"file:{dbf}?mode=ro", uri=True)
    tabs = [r[0] for r in c.execute("select name from sqlite_master where type='table'")]
    obs("D3.tables", ",".join(tabs)[:200])
    if "events" in tabs:
        cols = [r[1] for r in c.execute("pragma table_info(events)")]
        obs("D3.events_cols", ",".join(cols))
rv = J(R(ctl, repo, "task", "show", "t-0", "--events")); tk = rv.get("task", {}); evl = rv.get("events") or []
revs = [e["revision"] for e in evl if isinstance(e.get("revision"), int)]
obs("D3.revision_events", f"final_rev={tk.get('revision')} event_revs={revs[:3]}..{revs[-3:]} n={len(revs)}")
uniq = len(revs) == len(set(revs)); mono = revs == sorted(revs)
check("D3.final_revision_matches_last_event_no_dups", isinstance(tk.get("revision"), int) and uniq and mono and (not revs or revs[-1] <= tk["revision"]), f"uniq={uniq} mono={mono}")
gaps = [b - a for a, b in zip(revs, revs[1:]) if b - a != 1]
check("D3.revision_events_contiguous", not gaps, f"gaps={gaps[:5]}")
# D6 CLI 호환 행렬(구버전 JSON vs 후보 SQLite route)
legacy_copy = tmp / "oldjson"; shutil.copytree(ctl / "legacy-frozen", legacy_copy)
matrix = [["task", "list"], ["task", "show", "t-0"], ["agent", "list"], ["agent", "show", "agent-a"], ["identity", "show"], ["skills"], ["resource", "search", "--text", "x"],
          ["context", "t-1", "--level", "L1"], ["resume", "t-0"], ["evidence", "list", "t-1"], ["preflight", "--help"], ["agent", "status", "agent-a", "--status", "RUNNING"],
          ["resource", "register", "--name", "n", "--category", "c", "--type", "t", "--tasks", "t-0"], ["resource", "search", "--agent", "agent-a"]]
rows = []
for m in matrix:
    o = old_cli(repo, legacy_copy, *m); n = R(ctl, repo, *m)
    rows.append({"cmd": " ".join(m), "old_rc": o.returncode, "new_rc": n.returncode, "new_err": n.stderr.strip().splitlines()[-1][:90] if n.returncode else ""})
json.dump(rows, open(os.path.join(os.path.dirname(__file__), "..", "logs", "cli_compat_matrix.json"), "w"), ensure_ascii=False, indent=1)
for x in rows: obs("D6.compat", f"{x['cmd']:70s} old={x['old_rc']} new={x['new_rc']} {x['new_err']}")
check("D6.read_commands_equivalent_rc", all(x["new_rc"] == 0 for x in rows if x["old_rc"] == 0 and x["cmd"].split()[0] in ("task", "agent", "identity", "skills", "context", "resume") and "status" not in x["cmd"]), "")
import shutil as _s; _s.rmtree(tmp)
print("D_DONE"); sys.exit(finish())
