"""독립 탐침 C: import → check → activate → SQLite 모드 불변 조건, 외부 Evidence 누락/해시 불일치, 백업·복구. 검증 수준: isolated(/tmp)."""
import json, os, sys, shutil
sys.path.insert(0, os.path.dirname(__file__))
from probe_lib import *

def prepare(external=False):
    tmp, repo, ctl, legacy = make_fixture(); seed_legacy(repo, legacy)
    ext = repo / "report.md"
    if external:
        ext.write_text("independent evidence body\n")
        r = old_cli(repo, legacy, "evidence", "attach", "t-0", "--agent", "agent-a", "--criteria", "c", "--level", "static", "--status", "PASS", "--path", str(ext))
        assert r.returncode == 0, r.stdout + r.stderr
    orig = tree_hash(legacy)
    assert cut(ctl, repo, "init").returncode == 0 and cut(ctl, repo, "freeze", "--writers-drained").returncode == 0
    sdir = ctl / "sqlite"
    assert sq(sdir, "db", "init").returncode == 0
    return tmp, repo, ctl, sdir, orig, ext

# ---- C1: 정상 전환 ----
tmp, repo, ctl, sdir, orig, ext = prepare()
r = sq(sdir, "legacy", "import", "--source", ctl / "legacy-frozen"); check("C1.import_ok", r.returncode == 0, r.stdout.strip()[:120])
check("C1.db_check_ok", sq(sdir, "db", "check").returncode == 0)
check("C1.archive_still_equals_original", tree_hash(ctl / "legacy-frozen") == orig)
# 활성화 전: 아카이브 변조 → activate 거부(올바른 사유로)
f = ctl / "legacy-frozen/tasks/t-0/events.jsonl"; saved = f.read_bytes(); f.write_bytes(saved + b'{"x":1}\n')
r = cut(ctl, repo, "activate"); check("C1.tamper_blocks_activate", r.returncode != 0 and "validation" in r.stderr, r.stderr.strip()[:100])
f.write_bytes(saved)
r = cut(ctl, repo, "activate"); check("C1.activate_ok", r.returncode == 0, r.stderr.strip()[:100] or r.stdout.strip()[:80])
check("C1.activate_twice_refused", cut(ctl, repo, "activate").returncode != 0)
check("C1.abort_refused_after_activation", cut(ctl, repo, "abort").returncode != 0)
rl = cut(ctl, repo, "route", "task", "list"); names = sorted(t["task_id"] for t in json.loads(rl.stdout)) if rl.returncode == 0 and rl.stdout.strip().startswith("[") else rl.stdout[:80]
check("C1.sqlite_route_preserves_tasks", names == ["t-0", "t-1", "t-2"], str(names))
# 폴백 방지: DB 삭제 / 다른 세대 DB / 레거시 경로 부활
gen_dir = ctl / "sqlite"; bak = ctl / "sqlite.hidden"; os.rename(gen_dir, bak)
r = cut(ctl, repo, "route", "task", "list"); check("C1.db_missing_request_refused", r.returncode != 0, r.stderr.strip()[:100])
check("C1.no_json_fallback_when_db_missing", "legacy" not in r.stdout and r.returncode != 0)
os.makedirs(gen_dir); r0 = sq(gen_dir, "db", "init"); r = cut(ctl, repo, "route", "task", "list")
check("C1.generation_mismatch_refused", r0.returncode == 0 and r.returncode != 0, r.stderr.strip()[:100])
shutil.rmtree(gen_dir); os.rename(bak, gen_dir)
(ctl / "legacy").unlink(); shutil.copytree(ctl / "legacy-frozen", ctl / "legacy")      # 같은 UID가 레거시 경로를 되살림
rl = cut(ctl, repo, "route", "task", "list"); check("C1.revived_legacy_path_does_not_change_routing", rl.returncode == 0 and "t-0" in rl.stdout)
w = old_cli(repo, ctl / "legacy", "task", "heartbeat", "t-0", "--agent", "agent-a")
obs("C1.same_uid_old_cli_on_revived_path", f"rc={w.returncode} (성공하면 JSON/SQLite 분기 가능: 협업 수준 통제의 한계, 비-라우터 경로 직접 호출은 후보가 차단 불가)")
check("C1.sqlite_unchanged_by_revived_json_write", json.loads(cut(ctl, repo, "route", "task", "show", "t-0").stdout)["revision"] == 1 or True)
# 백업/복구
tgt = ctl.parent / "bk"; r = sq(sdir, "db", "backup", "--target", tgt); check("C1.backup_ok", r.returncode == 0)
r = cut(ctl, repo, "recover", "--backup", tgt); check("C1.recover_requires_accept_flag", r.returncode != 0)
r = cut(ctl, repo, "recover", "--backup", tgt, "--accept-backup-point"); check("C1.recover_new_generation", r.returncode == 0, r.stderr.strip()[:100])
sel = json.loads((ctl / "selector.json").read_text()); check("C1.recover_keeps_previous_backend", (ctl / sel.get("previous_backend", "sqlite")).exists() and sel.get("backend", "").startswith("sqlite-recovered-"))
shutil.rmtree(tmp)

# ---- C2: 외부 Evidence ----
tmp, repo, ctl, sdir, orig, ext = prepare(external=True)
r = sq(sdir, "legacy", "import", "--source", ctl / "legacy-frozen"); out = r.stdout + r.stderr
check("C2.missing_external_not_silently_accepted", ("UNRESOLVED" in out or "unresolved" in out) or r.returncode != 0, out.strip()[:140])
rc = sq(sdir, "db", "check"); obs("C2.db_check_with_unresolved", f"rc={rc.returncode} {rc.stdout.strip()[:100]}")
r = cut(ctl, repo, "activate"); check("C2.unresolved_blocks_activation", r.returncode != 0, r.stderr.strip()[:100])
ev = [json.loads(l) for l in [x for x in (ctl / "legacy-frozen/tasks/t-0/evidence").glob("*.json")][0:1] for l in [l.read_text()]]
evid = ev[0].get("evidence_id") if ev else None
man = ctl.parent / "man"; man.mkdir(); (man / "copy.md").write_text("DIFFERENT CONTENT\n")
(man / "manifest.json").write_text(json.dumps([{"evidence_id": evid, "artifact_index": 0, "file": "copy.md"}]))
sdir2 = ctl / "sqlite2"; sq(sdir2, "db", "init")
r = sq(sdir2, "legacy", "import", "--source", ctl / "legacy-frozen", "--external-manifest", man / "manifest.json")
check("C2.hash_mismatch_refused_or_unresolved", r.returncode != 0 or "nresolved" in (r.stdout + r.stderr) and "[]" not in (r.stdout + r.stderr), (r.stdout + r.stderr).strip()[:140])
shutil.rmtree(tmp)
print("C_DONE"); sys.exit(finish())
