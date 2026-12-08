#!/usr/bin/env python3
"""기존 CLI 위에서 프로젝트 설정과 관리형 쓰기 계약을 적용한다."""
import argparse
from contextlib import contextmanager
import fcntl
import json
import os
import sys
import uuid
from pathlib import Path

# 설치 실행과 저장소 내 직접 실행에 같은 프로파일을 적용한다.
if __package__:
    from . import harness
    from .hlib.agents import AgentRegistry
    from .hlib.profile import KEY, Profile, read
    from .hlib.resources import ResourceRegistry
    from .hlib.state import HarnessError as RegistryError, Registry
    from .hlib.common import find_secrets, git_head, now_iso, path_in_prefixes, sha256_file
else:
    import harness
    from hlib.agents import AgentRegistry
    from hlib.profile import KEY, Profile, read
    from hlib.resources import ResourceRegistry
    from hlib.state import HarnessError as RegistryError, Registry
    from hlib.common import find_secrets, git_head, now_iso, path_in_prefixes, sha256_file


def session(reg, agent, session_id):
    # 레거시의 선택 인자와 달리 신규 진입점은 실제 등록된 활성 세션을 요구한다.
    ar = AgentRegistry(reg.root)
    if not session_id or ar.session(session_id).get("agent_id") != agent or not ar.session_active(session_id):
        raise ValueError("활성 소유 세션이 필요합니다")


def authority(reg, task, agent, sid, epoch):
    session(reg, agent, sid)
    if not epoch or epoch < 1:
        raise ValueError("lease_epoch가 필요합니다")
    result = reg.check_owner(task, agent, epoch, session=sid, require_active_lease=True)
    if result.get("owner_session") != sid:
        raise ValueError("작업과 소유 세션이 일치해야 합니다")
    return result


def allocate(prof, reg, args):
    task = authority(reg, args.task, args.agent, args.session, args.epoch)
    if not KEY.fullmatch(args.task) or not args.purpose.strip():
        raise ValueError("작업 ID와 생성 목적을 확인하세요")
    if find_secrets(json.dumps([args.purpose, args.new_reason], ensure_ascii=False)):
        raise ValueError("리소스 설명에서 비밀정보 패턴이 발견됐습니다")
    directory = prof.check(prof.directories[args.kind], write=True)
    run = uuid.uuid4().hex
    path = prof.check(f"{directory}/{args.task}--{run}", write=True)
    if not path_in_prefixes(path, task["scope_paths"]):
        raise ValueError("작업에 할당된 경로가 아닙니다")
    rr = ResourceRegistry(reg.root, prof.repo)
    # 같은 목적의 공백 차이는 검색 결과를 회피하는 새 리소스 사유가 되지 않는다.
    purpose = " ".join(args.purpose.split())
    matches = rr.search(text=purpose, include_archived=True)
    if matches and not (args.new_reason or "").strip():
        return {"status": "REUSE_REVIEW", "matches": [x["resource_id"] for x in matches]}, 2
    if args.replaces and not rr.load(args.replaces):
        raise ValueError("대체할 리소스가 없습니다")
    for dep in args.depends_on:
        rr.load(dep)
    kind = {"experiment": ("04", "EXPERIMENT"), "report": ("05", "EVIDENCE"),
            "deployment": ("10", "DEPLOYMENT"), "evidence": ("05", "EVIDENCE")}[args.kind]
    # 생성 순간의 상태만 남긴다. 시험 결과는 기존 Evidence에서 별도로 판정한다.
    lifecycle, verification = "ACTIVE", "UNKNOWN"
    root = os.open(prof.repo, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    fd = root
    try:
        # 디렉터리 FD 기준으로 내려가므로 검사 후 링크로 바뀌어도 따라가지 않는다.
        for part in directory.split("/"):
            nxt = os.open(part, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=fd)
            os.close(fd)
            fd = nxt
        leaf = path.split("/")[-1]
        os.mkdir(leaf, dir_fd=fd)
        child = os.open(leaf, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW, dir_fd=fd)
        try:
            with os.fdopen(os.open("manifest.json", os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW,
                                  0o600, dir_fd=child), "w") as manifest:
                json.dump({"project_id": prof.project_id, "host_id": prof.host_id, "task_id": args.task,
                           "agent_id": args.agent, "run_id": run, "kind": args.kind, "path": path,
                           "purpose": purpose, "created_at": now_iso(), "profile_sha256": prof.digest,
                           "allowed_directory": directory, "resource_type": kind[1],
                           "lifecycle_at_creation": lifecycle, "verification_at_creation": verification,
                           "head_at_creation": git_head(prof.repo),
                           "base_commit": task.get("base_commit"), "replaces": args.replaces,
                           "depends_on": args.depends_on, "new_reason": args.new_reason,
                           "retention": prof.data["retention"]}, manifest, ensure_ascii=False, indent=2)
        finally:
            os.close(child)
    finally:
        os.close(fd)
    record = rr.register(path, purpose, *kind, [], description=purpose,
                         task_ids=[args.task], agent_ids=[args.agent], depends_on=args.depends_on,
                         status=lifecycle, verification=verification)
    return {"status": "CREATED", "run_id": run, "path": path, "resource": record,
            "manifest_sha256": sha256_file(prof.repo / path / "manifest.json")}, 0


@contextmanager
def bound_registry(prof):
    # 프로파일 호출끼리 상태 선택과 소유 확인부터 변경까지 직렬화한다.
    lock = os.open(prof.state, os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX)
        marker = prof.state / "profile.json"
        expected = {"project_id": prof.project_id, "host_id": prof.host_id,
                    "repo": str(prof.repo), "profile_sha256": prof.digest, "roots": {k: str(v) for k, v in prof.roots.items()}}
        if marker.is_symlink():
            raise ValueError("상태 표식이 링크입니다")
        if marker.exists():
            if read(marker) != expected:
                raise ValueError("프로젝트 상태 또는 정책 지문이 다릅니다")
        elif list(prof.state.iterdir()):
            raise ValueError("기존 상태를 자동으로 채택하지 않습니다")
        else:
            with marker.open("x") as out:
                json.dump(expected, out)
        yield Registry(prof.state, prof.repo)
    finally:
        os.close(lock)


def run(args, rest):
    prof = Profile(args.profile, args.host_file, args.host_id)
    if not rest or rest == ["check"]:
        print(json.dumps({"project_id": prof.project_id, "host_id": prof.host_id, "status": "OK"}))
        return 0
    if rest[0].startswith("-") or any(x.split("=")[0] in {"--repo", "--state-dir"} for x in rest):
        raise ValueError("경로는 프로파일에서 선택합니다")
    with bound_registry(prof) as reg:
        if rest[0] == "allocate":
            p = argparse.ArgumentParser()
            p.add_argument("kind", choices=["experiment", "report", "deployment", "evidence"])
            p.add_argument("--task", required=True)
            p.add_argument("--agent", required=True)
            p.add_argument("--session", required=True)
            p.add_argument("--epoch", required=True, type=int)
            p.add_argument("--purpose", required=True)
            p.add_argument("--new-reason")
            p.add_argument("--replaces")
            p.add_argument("--depends-on", action="append", default=[])
            result, rc = allocate(prof, reg, p.parse_args(rest[1:]))
            print(json.dumps(result, ensure_ascii=False))
            return rc
        if rest == ["preflight"]:
            if not prof.scopes:
                raise ValueError("이 프로파일에는 별도 Preflight 설정이 없습니다")
            return harness.main(["preflight", "--repo", str(prof.repo), "--config", str(prof.scopes),
                                 "--skip-ros", "--json"])
        if rest == ["skills"]:
            print(json.dumps(read(prof.skills)["skills"], ensure_ascii=False))
            return 0
        parsed = harness.build_parser().parse_args(rest)
        if parsed.repo != "." or parsed.state_dir is not None:
            raise ValueError("레거시 경로 옵션을 함께 사용할 수 없습니다")
        command = parsed.command
        if command == "task" and parsed.tcmd == "create":
            session(reg, parsed.agent, parsed.session)
            prof.check_spec(read(Path(parsed.spec)))
            if parsed.allow_shared_scope:
                raise ValueError("격리 후보에서 공유 쓰기 범위는 비활성입니다")
        elif command == "task" and parsed.tcmd in {"update", "state", "heartbeat", "release"}:
            authority(reg, parsed.id, parsed.agent, parsed.session, parsed.epoch)
            if parsed.tcmd == "update":
                prof.check_spec(json.loads(parsed.set_json))
        elif command == "task" and parsed.tcmd == "takeover":
            session(reg, parsed.agent, parsed.session)
            if parsed.allow_shared_scope or parsed.user_approval_note:
                raise ValueError("강제 인수 및 공유 범위는 격리 후보에서 비활성입니다")
        elif command == "agent" and parsed.acmd in {"register", "list", "show", "session-start", "session-end"}:
            pass
        elif (command == "task" and parsed.tcmd in {"list", "show"}) or command in {"resume", "start"}:
            pass
        elif command == "identity" or (command == "resource" and parsed.rcmd in {"search", "check"}):
            pass
        elif command in {"snapshot", "verify", "postflight", "handoff", "evidence"}:
            # 기존 파서에 epoch가 없는 호출은 별도 프로파일 인자로 보호한다.
            if command != "evidence" or parsed.ecmd != "list":
                authority(reg, parsed.id, parsed.agent, args.session, args.epoch)
                if command == "evidence" and parsed.ecmd == "run" and parsed.session != args.session:
                    raise ValueError("시험 세션이 작업 소유 세션과 다릅니다")
                if command == "evidence" and parsed.ecmd == "attach":
                    for path in parsed.path:
                        prof.check(path, write=False)
                    if parsed.session != args.session or parsed.attestation != "agent_claim":
                        raise ValueError("같은 세션의 관찰 자료만 첨부할 수 있습니다")
        else:
            raise ValueError("이 명령은 격리 프로파일에서 지원하지 않습니다")
        return harness.main(["--repo", str(prof.repo), "--state-dir", str(prof.state), *rest], profile=prof)


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--profile", required=True, type=Path)
    p.add_argument("--host-file", required=True, type=Path)
    p.add_argument("--host-id", required=True)
    p.add_argument("--session")
    p.add_argument("--epoch", type=int)
    p.add_argument("command", nargs=argparse.REMAINDER)
    args = p.parse_args()
    try:
        return run(args, args.command)
    except (ValueError, KeyError, TypeError, OSError, RegistryError) as err:
        print(f"BLOCKED: {err}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
