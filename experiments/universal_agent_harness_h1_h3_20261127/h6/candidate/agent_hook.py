#!/usr/bin/env python3
"""Claude/Codex의 JSON Hook을 기존 프로파일·세션·검증 API에 연결한다."""
import argparse
import hashlib
import json
from pathlib import Path
import shlex
import sys

if __package__:
    from . import profiled as p
    from .hlib.agents import AgentRegistry
    from .hlib.common import atomic_write_json, path_in_prefixes
    from .hlib.evidence import verify
    from .hlib.handoff import generate
    from .hlib.postflight import postflight, take_snapshot
    from .hlib.profile import KEY, Profile, read
else:
    import profiled as p
    from hlib.agents import AgentRegistry
    from hlib.common import atomic_write_json, path_in_prefixes
    from hlib.evidence import verify
    from hlib.handoff import generate
    from hlib.postflight import postflight, take_snapshot
    from hlib.profile import KEY, Profile, read

EVENTS = {"SessionStart", "SessionEnd", "PreToolUse", "PostToolUse", "Stop"}


def respond(event, message, *, blocked=False):
    # 허용일 때는 클라이언트의 원래 승인 정책을 그대로 통과시킨다.
    if event == "PreToolUse":
        return {"hookSpecificOutput": {"hookEventName": event, "permissionDecision": "deny",
                                      "permissionDecisionReason": message}} if blocked else {}
    if event == "Stop" and blocked:
        return {"decision": "block", "reason": message}
    if event == "SessionStart":
        return {"hookSpecificOutput": {"hookEventName": event, "additionalContext": message}}
    return {"systemMessage": message} if message else {}


def patch_paths(command):
    # Codex patch에서 실제 파일 헤더만 읽는다. 삭제·이동을 포함하면 전체 요청을 막는다.
    if not isinstance(command, str):
        raise ValueError("패치 문자열이 없습니다")
    lines = command.splitlines()
    if not lines or lines[0] != "*** Begin Patch" or lines[-1] != "*** End Patch":
        raise ValueError("지원하지 않는 패치 형식")
    paths = []
    for line in lines[1:-1]:
        if line.startswith("*** "):
            if line == "*** End of File":
                continue
            for prefix in ("*** Add File: ", "*** Update File: "):
                if line.startswith(prefix):
                    paths.append(line[len(prefix):])
                    break
            else:
                raise ValueError("이동·삭제 또는 미지원 patch 헤더")
    if not paths:
        raise ValueError("패치 경로 없음")
    return paths


def check_edit(prof, task, raw):
    if not isinstance(raw, str) or not raw or ".." in raw.split("/"):
        raise ValueError("정규 파일 경로가 필요합니다")
    supplied = Path(raw)
    rel = str(supplied.relative_to(prof.repo) if supplied.is_absolute() else supplied)
    rel = prof.check(rel, write=True)
    source = prof.directories["source"]
    # 관리형 결과 폴더 생성은 기존 allocate 명령으로만 수행한다.
    if not path_in_prefixes(rel, [source]) or not path_in_prefixes(rel, task["scope_paths"]):
        raise ValueError("해당 작업의 소스 수정 범위가 아닙니다")
    if (any(part.startswith(".") for part in Path(rel).parts)
            or Path(rel).name in {"AGENTS.md", "CLAUDE.md", "hooks.json"}):
        raise ValueError("숨김 파일 및 도구 정책은 직접 수정할 수 없습니다")
    target = prof.repo / rel
    if target.exists() and (not target.is_file() or target.stat().st_nlink != 1):
        raise ValueError("일반 파일만 수정할 수 있습니다")
    return rel


def configuration(file):
    file = file.resolve(strict=True)
    cfg = read(file)
    prof = Profile(Path(cfg["profile"]), Path(cfg["host_file"]), cfg["host_id"])
    if any(file.is_relative_to(root) for root in prof.roots.values()):
        raise ValueError("어댑터 설정을 쓰기 루트 밖에 두어야 합니다")
    if not KEY.fullmatch(cfg["agent_id"]) or cfg["client"] not in {"claude", "codex"}:
        raise ValueError("클라이언트 및 에이전트 설정 오류")
    spec_file = Path(cfg["task_spec"]).resolve(strict=True)
    if any(spec_file.is_relative_to(root) for root in prof.roots.values()):
        raise ValueError("작업 명세를 쓰기 루트 밖에 두어야 합니다")
    spec = read(spec_file)
    prof.check_spec(spec)
    if not KEY.fullmatch(spec["task_id"]):
        raise ValueError("잘못된 작업 ID")
    return cfg, prof, spec


def adapter_pin(reg, cfg, spec, *, initialize=False):
    # 승인된 작업 명세와 실행 설정이 세션 도중 바뀌면 다음 호출부터 차단한다.
    path = reg.task_dir(spec["task_id"]) / "h6-adapter.json"
    digest = hashlib.sha256(json.dumps([cfg, spec], sort_keys=True).encode()).hexdigest()
    if path.is_symlink():
        raise ValueError("연동 설정 표식이 링크입니다")
    if initialize and not path.exists():
        atomic_write_json(path, {"sha256": digest})
    if read(path) != {"sha256": digest}:
        raise ValueError("등록된 연동 설정 또는 작업 명세가 변경됐습니다")


def activate(reg, prof, ar, cfg, spec, key):
    actor = cfg["agent_id"]
    agents = {a["agent_id"]: a for a in ar.list()}
    if actor not in agents:
        ar.register(actor, actor, "local", cfg["client"], worktree=str(prof.repo))
    current = ar.load(actor).get("current_session")
    if current and ar.session_active(current):
        if ar.session(current).get("external_key") != key:
            raise ValueError("이 에이전트에 다른 활성 세션이 있습니다")
        sid = current
    else:
        # 같은 작업이 이미 남아 있으면 자동 인수하지 않는다.
        if (reg.task_dir(spec["task_id"]) / "task.json").exists():
            raise ValueError("작업 ID가 이미 존재합니다. 기존 작업의 인수를 별도로 확인하세요")
        sid = ar.start_session(actor, external_key=key, worktree=str(prof.repo))["session_id"]
    try:
        if not (reg.task_dir(spec["task_id"]) / "task.json").exists():
            reg.create(dict(spec, worktree=str(prof.repo)), actor, session=sid)
            take_snapshot(reg, prof.repo, spec["task_id"], actor)
    except Exception:
        # 생성 도중 실패해도 차단 근거를 남기고 세션은 종료한다.
        ar.end_session(sid, "h6-start-failed")
        raise
    return sid


def command_for(settings, sid, epoch, action):
    runner = str(Path(__file__).with_name("agent_run.py"))
    return shlex.join(["/usr/bin/python3", "-B", runner, str(settings.resolve()), sid, str(epoch), action])


def handle(settings, data):
    event = data["hook_event_name"]
    if event not in EVENTS:
        raise ValueError("미지원 이벤트")
    cfg, prof, spec = configuration(settings)
    if Path(data["cwd"]).resolve(strict=True) != prof.repo:
        raise ValueError("클라이언트 작업 경로 불일치")
    # 원본 클라이언트 세션과 대화·도구 내용은 저장하지 않는다.
    raw = data["session_id"]
    if not isinstance(raw, str) or not raw or len(raw) > 1024:
        raise ValueError("클라이언트 세션 누락")
    key = hashlib.sha256((cfg["client"] + ":" + raw).encode()).hexdigest()
    actor, tid = cfg["agent_id"], spec["task_id"]
    with p.bound_registry(prof) as reg:
        ar = AgentRegistry(reg.root)
        if event == "SessionStart":
            sid = activate(reg, prof, ar, cfg, spec, key)
        else:
            sid = ar.load(actor).get("current_session")
            if not sid or ar.session(sid).get("external_key") != key:
                raise ValueError("연결된 세션 없음")
        adapter_pin(reg, cfg, spec, initialize=event == "SessionStart")
        task = reg.load(tid)
        if task.get("owner_session") != sid:
            raise ValueError("이 작업의 소유 세션이 아닙니다")
        epoch = task["lease_epoch"]
        audit = reg.task_dir(tid) / "h6-hooks.jsonl"
        with audit.open("a", encoding="utf-8") as out:
            out.write(json.dumps({"event": event, "client": cfg["client"]}) + "\n")
        if event == "SessionStart":
            p.authority(reg, tid, actor, sid, epoch)
            commands = [command_for(settings, sid, epoch, a) for a in ("search", "allocate", "build", "verify")]
            return respond(event, "승인된 작업 " + tid + "\n" + "\n".join(commands))
        if event == "SessionEnd":
            try:
                p.authority(reg, tid, actor, sid, epoch)
                generate(reg, prof.repo, tid, actor, source_prefixes=prof.data["handoff"]["source_prefixes"])
                reg.release(tid, actor, session=sid, epoch=epoch)
            finally:
                ar.end_session(sid, "h6-session-end")
            return {}
        p.authority(reg, tid, actor, sid, epoch)
        if event == "PreToolUse":
            tool, inp = data["tool_name"], data["tool_input"]
            if inp.get("workdir") and Path(inp["workdir"]).resolve() != prof.repo:
                raise ValueError("도구 작업 경로가 프로젝트와 다릅니다")
            if tool in {"Read", "Glob", "Grep"} and cfg["client"] == "claude":
                # 읽기 도구도 명시된 프로젝트 위치에서만 요청을 받는다.
                root = inp.get("file_path", inp.get("path"))
                if not isinstance(root, str) or not root:
                    raise ValueError("명시적 읽기 기준 경로가 필요합니다")
                path = Path(root)
                if ".." in path.parts:
                    raise ValueError("읽기 상위 경로를 허용하지 않습니다")
                rel = str(path.relative_to(prof.repo) if path.is_absolute() else path)
                prof.check(rel, write=False)
                if any(part.startswith(".") for part in Path(rel).parts):
                    raise ValueError("숨김 자료 요청은 제한됩니다")
            elif tool in {"Write", "Edit", "MultiEdit"} and cfg["client"] == "claude":
                check_edit(prof, task, inp["file_path"])
            elif tool == "apply_patch" and cfg["client"] == "codex":
                for path in patch_paths(inp["command"]):
                    check_edit(prof, task, path)
            elif tool == "Bash":
                allowed = {command_for(settings, sid, epoch, a) for a in ("search", "allocate", "build", "verify")}
                if inp["command"] not in allowed:
                    raise ValueError("등록한 하네스 실행 명령만 사용할 수 있습니다")
            else:
                raise ValueError("미지원 도구는 격리 프로파일에서 차단합니다")
        elif event == "PostToolUse":
            result = postflight(reg, prof.repo, tid, actor, persist=False)
            return respond(event, "Postflight에서 범위 이탈을 탐지했습니다" if result["status"] == "BLOCKED" else "")
        elif event == "Stop":
            ver = verify(reg, prof.repo, tid, actor, persist=False)
            pf = postflight(reg, prof.repo, tid, actor, persist=False)
            if ver["overall"] != "VERIFIED" or pf["status"] == "BLOCKED":
                # 루프를 강제하지 않는다. 두 번째 Stop에서도 작업의 검증 상태는 그대로 유지된다.
                stop = reg.task_dir(tid) / "h6-stop.json"
                if not data.get("stop_hook_active") and not stop.exists():
                    atomic_write_json(stop, {"requested_continuation": True})
                    return respond(event, "검증·Postflight 조건 미충족. 기록하고 미완료 상태로 인계하세요.", blocked=True)
                return respond(event, "작업이 미검증 상태로 남습니다")
        return {}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("settings", type=Path)
    args = parser.parse_args()
    event = None
    try:
        source = sys.stdin.read(1_000_001)
        if len(source) > 1_000_000:
            raise ValueError("Hook 입력이 너무 큽니다")
        data = json.loads(source)
        event = data.get("hook_event_name")
        print(json.dumps(handle(args.settings, data), ensure_ascii=False))
        return 0
    except (ValueError, RuntimeError, OSError, KeyError, TypeError, p.RegistryError):
        if event == "PreToolUse":
            print(json.dumps(respond(event, "하네스 권한 또는 입력 검사에 실패했습니다", blocked=True), ensure_ascii=False))
            return 0
        if event == "Stop":
            print(json.dumps(respond(event, "하네스 완료 검사 실패. 작업 상태를 확인하세요.", blocked=False), ensure_ascii=False))
            return 0
        print("하네스 Hook 초기화 또는 정리 실패", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
