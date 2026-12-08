#!/usr/bin/env python3
"""Hook이 지정한 제한된 명령을 작업 권한 안에서 처리한다."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
from types import SimpleNamespace

from agent_hook import adapter_pin, configuration
from profiled import RegistryError, allocate, authority, bound_registry
from hlib.common import atomic_write_json, redact
from hlib.evidence import Evidence, verify
from hlib.resources import ResourceRegistry
from hlib.write_sandbox import restrict


def build(prof, reg, spec, cfg, sid, epoch):
    # 임의 셸 입력 대신 운영자가 격리 설정에 적어 둔 argv만 전달한다.
    args = cfg["build_argv"]
    if (not isinstance(args, list) or not args or any(not isinstance(a, str) for a in args)
            or not Path(args[0]).is_absolute()):
        raise ValueError("검토한 절대 실행 파일로 구성된 argv가 필요합니다")
    tid, actor = spec["task_id"], cfg["agent_id"]
    fingerprint = hashlib.sha256(json.dumps(args).encode()).hexdigest()
    path = reg.task_dir(tid) / f"h6-build-{fingerprint}.json"
    if path.is_symlink():
        raise ValueError("실행 기록 경로 오류")
    records = json.loads(path.read_text()) if path.exists() else []
    if len(records) >= 4:
        raise ValueError("동일 실행의 최초 1회와 재시도 3회를 모두 사용했습니다")
    roots = [prof.roots[k] for k in ("build", "cache", "runtime")]
    env = {"PATH": "/usr/bin:/bin", "LANG": "C.UTF-8", "TMPDIR": str(roots[2]),
           "XDG_CACHE_HOME": str(roots[1]), "PYTHONDONTWRITEBYTECODE": "1",
           "HARNESS_BUILD_DIR": str(roots[0])}
    entry = {"status": "INCOMPLETE", "protected_execution": False}
    records.append(entry)
    atomic_write_json(path, records)
    try:
        # 초기화가 실패하면 exec에 도달하지 않는다. 제한은 자식 프로세스에 상속된다.
        child = subprocess.Popen(args, cwd=prof.repo, env=env, start_new_session=True,
                                 preexec_fn=lambda: restrict(roots), stdout=subprocess.DEVNULL,
                                 stderr=subprocess.DEVNULL)
        entry["protected_execution"] = True
        try:
            code = child.wait(timeout=30)
            entry.update(exit_code=code, status="PASS" if code == 0 else "FAIL")
        except subprocess.TimeoutExpired:
            entry["status"] = "TIMEOUT"
        finally:
            # 같은 그룹의 잔류 프로세스를 정리한다. 별도 세션으로 분리한 자식은 범위 밖이다.
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait()
        authority(reg, tid, actor, sid, epoch)
    except (OSError, subprocess.SubprocessError):
        entry.update(status="INIT_FAILED", protected_execution=False)
    except (ValueError, RuntimeError, RegistryError):
        entry["status"] = "INVALID"
    finally:
        atomic_write_json(path, records)
    return entry, 0 if entry["status"] == "PASS" else 2


def execute(settings, sid, epoch, action):
    cfg, prof, spec = configuration(settings)
    actor, tid = cfg["agent_id"], spec["task_id"]
    with bound_registry(prof) as reg:
        adapter_pin(reg, cfg, spec)
        authority(reg, tid, actor, sid, epoch)
        if action == "search":
            rows = ResourceRegistry(reg.root, prof.repo).search(text=cfg["purpose"])
            return [{"resource_id": row["resource_id"], "path": row["path"]} for row in rows], 0
        if action == "allocate":
            return allocate(prof, reg, SimpleNamespace(task=tid, agent=actor, session=sid, epoch=epoch,
                kind="experiment", purpose=cfg["purpose"], new_reason=None, replaces=None, depends_on=[]))
        if action == "verify":
            # 기존 Evidence가 git 검사 계약, 기록, 지문과 최종 판정을 처리한다.
            evidence = Evidence(reg, prof.repo, profile=prof).run(tid, actor, cfg["check_id"], session=sid)
            result = verify(reg, prof.repo, tid, actor)
            return {"evidence": evidence["status"], "overall": result["overall"]}, 0 if result["overall"] == "VERIFIED" else 2
        return build(prof, reg, spec, cfg, sid, epoch)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("settings", type=Path)
    parser.add_argument("session")
    parser.add_argument("epoch", type=int)
    parser.add_argument("action", choices=["search", "allocate", "verify", "build"])
    opts = parser.parse_args()
    try:
        result, rc = execute(opts.settings, opts.session, opts.epoch, opts.action)
        print(redact(json.dumps(result, ensure_ascii=False))[0])
        return rc
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, RegistryError):
        print("하네스 작업 권한 또는 실행 계약에 실패했습니다", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
