"""독립 탐침 공통: /tmp 임시 저장소·컨트롤러를 만들고 구버전 JSON CLI로 '정상적인' 구버전 상태를 생성한다(후보 시험 코드 미사용)."""
import json, os, subprocess, sys, tempfile, hashlib, shutil
from pathlib import Path
D = Path("/home/USER_NAME/school/2026-2/Capstone1_limo_distributed_20261126")
CAND = D / "experiments/agent_harness_m14_cutover_20261126"
OLD = D / "scripts/agent_harness/harness.py"
R = []
def check(name, ok, detail=""):
    R.append((name, bool(ok), detail)); print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
def obs(name, detail): print(f"[OBS ] {name} {detail}", flush=True)
def run(args, cwd=None, env=None, timeout=60):
    e = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PYTHONNOUSERSITE="1"); e.update(env or {})
    return subprocess.run([str(a) for a in args], cwd=cwd, env=e, capture_output=True, text=True, timeout=timeout)
def tree_hash(root):
    root = Path(root); h = {}
    for p in sorted(root.rglob("*")):
        if p.is_file(): h[str(p.relative_to(root))] = hashlib.sha256(p.read_bytes()).hexdigest()
    return h
def make_fixture(prefix="m14v-"):
    tmp = Path(tempfile.mkdtemp(prefix=prefix, dir="/tmp"))
    repo = tmp / "repo"; repo.mkdir()
    for c in (["init", "-q"], ["config", "user.email", "t@t"], ["config", "user.name", "t"]):
        subprocess.run(["git", "-C", repo, *c], check=True)
    (repo / "a.txt").write_text("x"); subprocess.run(["git", "-C", repo, "add", "."], check=True)
    subprocess.run(["git", "-C", repo, "commit", "-qm", "i"], check=True)
    ctl = tmp / "controller"; legacy = ctl / "legacy"; legacy.mkdir(parents=True)
    return tmp, repo, ctl, legacy
def old_cli(repo, state, *a, **kw):
    return run([sys.executable, "-B", OLD, "--repo", repo, "--state-dir", state, *a], **kw)
def seed_legacy(repo, legacy, n=3):
    spec = {"title": "t", "goal": "g", "scope_paths": [], "criteria": [{"id": "c", "accept_levels": ["static"]}], "test_commands": []}
    for i in range(n):
        s = dict(spec, task_id=f"t-{i}", scope_paths=[f"area{i}"]); f = legacy.parent / f"spec{i}.json"; f.write_text(json.dumps(s))
        r = old_cli(repo, legacy, "task", "create", "--spec", f, "--agent", "agent-a")
        assert r.returncode == 0, r.stderr + r.stdout
        r = old_cli(repo, legacy, "snapshot", f"t-{i}", "--agent", "agent-a")   # 실제 운영 Task처럼 작업트리 기록(스냅샷)을 갖게 한다
        assert r.returncode == 0, r.stderr + r.stdout
def cut(ctl, repo, *a, **kw):
    return run([sys.executable, "-B", CAND / "cutover.py", "--root", ctl, "--repo", repo, *a], **kw)
def sq(state, *a, repo=None, **kw):
    args = [sys.executable, "-B", CAND / "harness_sqlite.py", "--state-dir", state]
    if repo: args += ["--repo", repo]
    return run(args + [*a], **kw)
def finish():
    ok = all(r[1] for r in R); print("RESULT", "ALL_PASS" if ok else "SOME_FAIL", sum(r[1] for r in R), "/", len(R)); return 0 if ok else 1
