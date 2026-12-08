"""하네스 공통 도구(표준 라이브러리만 사용).

  * 검증 수준(LEVELS)·증언 종류(ATTESTATIONS)·작업 상태(TASK_STATES) 상수 — 모든 모듈이 같은 어휘를 쓰게 한다.
  * redact/find_secrets: 토큰·비밀번호처럼 보이는 문자열을 정규식으로 가린다. 패턴 기반이라 완전하지 않다.
  * git 읽기 도우미: 호출자는 읽기 전용 하위 명령만 넘겨야 한다(이 함수 자체는 막지 않는다).
  * atomic_write_json / write_new_file_atomic: "임시 파일에 끝까지 쓰고 fsync → rename/link" 방식.
    도중에 프로세스가 강제 종료돼도 반쯤 쓴 파일이 원래 이름으로 보이지 않는다(원자성 atomicity).
    디렉터리도 fsync해야 정전 후에도 이름 변경이 디스크에 남는다.
  * normalize_rel_paths: 작업 범위 경로를 정규화한다. 절대 경로·'..'·저장소 전체·glob·심볼릭 링크 구성요소를 거부해,
    범위 검사가 "pkg/../other" 같은 우회나 링크를 통한 범위 밖 쓰기로 무력화되지 않게 한다.
"""
from __future__ import annotations

import datetime as _dt
import hashlib
import json
import os
import re
import subprocess
import tempfile
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

SCHEMA_VERSION = 1

# Verification levels are categories, not a strict order. A criterion lists which ones it accepts.
LEVELS = ["static", "unit", "mock", "rosbag", "isolated_ros2", "virtual_network", "gazebo", "real_limo"]
# Who produced the judgement.
ATTESTATIONS = ["agent_claim", "harness_run", "independent_review", "user_observed"]

TASK_STATES = ["proposed", "design", "implementing", "verifying", "review", "integrating", "done", "blocked", "abandoned"]
TERMINAL_STATES = {"done", "abandoned"}

# 비밀값 패턴. 처음 판은 `token\s*[:=]\s*\S+`처럼 넓어서 코드의 `token: u64`, `token=None`까지 잡았다(실사용에서 발견).
# 이제는 "값처럼 생긴 것"만 잡는다: 따옴표 문자열 리터럴, 숫자를 포함한 긴 영숫자 토큰, password 계열의 비식별자 값.
_SECRET_PATTERNS = [
    re.compile(r"""(?i)\b(token|secret|password|passwd|api[_-]?key|auth[_-]?token)\b["']?\s*[:=]\s*["'][^"'\s]{6,}["']"""),
    re.compile(r"(?i)\b(token|secret|api[_-]?key)\b\s*[:=]\s*(?=[A-Za-z_\-]*\d)[A-Za-z0-9_\-]{12,}(?![\w(])"),
    re.compile(r"(?i)\b(password|passwd)\b\s*[:=]\s*(?!(None|null|true|false|self|os|getpass)\b)[A-Za-z0-9!@#$%^&*_\-]{6,}(?![\w(.])"),
    re.compile(r"(?i)\bauthorization\b\s*[:=]\s*bearer\s+[A-Za-z0-9._\-]{16,}"),
    re.compile(r"tskey-[A-Za-z0-9\-_]+"),
    re.compile(r"\bgh[pousr]_[A-Za-z0-9]{20,}"),
    re.compile(r"\bsk-[A-Za-z0-9\-_]{20,}"),
    re.compile(r"-----BEGIN [A-Z ]*PRIVATE KEY-----"),
    re.compile(r"\bAKIA[0-9A-Z]{16}\b"),
]


def now_iso() -> str:
    return _dt.datetime.now().astimezone().isoformat(timespec="seconds")


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def sha256_text(text: str) -> str:
    return hashlib.sha256(text.encode()).hexdigest()


def redact(text: str) -> Tuple[str, int]:
    """Mask secret-looking substrings. Returns (text, number_of_redactions)."""
    n = 0
    for pat in _SECRET_PATTERNS:
        text, k = pat.subn("<REDACTED>", text)
        n += k
    return text, n


def find_secrets(text: str) -> List[str]:
    hits = []
    for pat in _SECRET_PATTERNS:
        for m in pat.finditer(text):
            hits.append(m.group(0)[:12] + "…")
    return hits


def git(repo: Path, args: Sequence[str], timeout: float = 15.0) -> Tuple[int, str]:
    """Read-only git invocation helper (callers must only pass read-only subcommands)."""
    try:
        p = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout
    except (OSError, subprocess.TimeoutExpired) as e:
        return 1, str(e)


def git_head(repo: Path) -> Optional[str]:
    rc, out = git(repo, ["rev-parse", "HEAD"])
    return out.strip() if rc == 0 else None


def git_branch(repo: Path) -> Optional[str]:
    rc, out = git(repo, ["rev-parse", "--abbrev-ref", "HEAD"])
    return out.strip() if rc == 0 else None


def git_status(repo: Path) -> Dict[str, str]:
    """path -> porcelain XY code (untracked files listed individually)."""
    rc, out = git(repo, ["status", "--porcelain=v1", "-uall", "-z"])
    res: Dict[str, str] = {}
    if rc != 0:
        return res
    items = out.split("\0")
    i = 0
    while i < len(items):
        it = items[i]
        if len(it) < 4:
            i += 1
            continue
        code, path = it[:2], it[3:]
        if code[0] in "RC":  # rename: next item is the source
            i += 1
        res[path] = code
        i += 1
    return res


def default_state_dir(repo: Path) -> Path:
    """Shared across worktrees and never committed: <git-common-dir>/agent_harness."""
    rc, out = git(repo, ["rev-parse", "--path-format=absolute", "--git-common-dir"])
    if rc == 0 and out.strip():
        return Path(out.strip()) / "agent_harness"
    return repo / ".agent_harness"


def atomic_write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w") as f:
            json.dump(data, f, indent=1, ensure_ascii=False, sort_keys=True)
            f.write("\n")
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
        fsync_dir(path.parent)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


def atomic_write_text(path: Path, text: str) -> None:
    """텍스트 파일(예: handoff.md)을 임시 파일 기록 + fsync + os.replace로 원자적으로 교체한다.
    왜: 직접 write_text를 쓰면 작성 도중 프로세스가 종료되거나 다른 에이전트가 읽을 때 반쯤 써진
    인계 문서가 노출될 수 있다. 한계: OS 수준 접근 제어가 아니라 쓰기 원자성만 보장한다."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
        fsync_dir(path.parent)
    except BaseException:
        if os.path.exists(tmp):
            os.unlink(tmp)
        raise


def fsync_dir(d: Path) -> None:
    try:
        fd = os.open(str(d), os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)
    except OSError:
        pass


def write_new_file_atomic(path: Path, data: str) -> None:
    """Create `path` with full content or not at all, never overwriting (tmp + fsync + link)."""
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, tmp = tempfile.mkstemp(prefix=path.name + ".", suffix=".tmp", dir=str(path.parent))
    try:
        with os.fdopen(fd, "w") as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.link(tmp, path)  # FileExistsError if it already exists
        fsync_dir(path.parent)
    finally:
        os.unlink(tmp)


_GLOB = set("*?[]")


def normalize_rel_paths(paths: Sequence[str], repo: Optional[Path] = None, field: str = "scope_paths") -> List[str]:
    """Canonical repo-relative POSIX prefixes. Rejects absolute, '..', whole-repo, globs and symlinked components."""
    import posixpath
    out: List[str] = []
    for raw in paths or []:
        if not isinstance(raw, str) or not raw.strip():
            raise ValueError(f"{field}: empty path")
        if raw.startswith("/") or (len(raw) > 1 and raw[1] == ":"):
            raise ValueError(f"{field}: absolute path not allowed: {raw}")
        if _GLOB & set(raw):
            raise ValueError(f"{field}: glob characters not supported: {raw}")
        n = posixpath.normpath(raw.replace("\\", "/")).strip("/")
        if n in ("", ".") or n == ".." or n.startswith("../"):
            raise ValueError(f"{field}: path escapes or covers the whole repository: {raw}")
        if repo is not None:
            cur = Path(repo)
            for part in n.split("/"):
                cur = cur / part
                if cur.is_symlink():
                    raise ValueError(f"{field}: symlinked component {cur.relative_to(repo)} (scope must name real paths)")
        out.append(n)
    return sorted(dict.fromkeys(out))


def path_in_prefixes(rel: str, prefixes: Sequence[str]) -> bool:
    rel = rel.strip("/")
    for p in prefixes:
        p = p.strip("/")
        if not p:
            continue
        if rel == p or rel.startswith(p + "/"):
            return True
    return False


def prefixes_overlap(a: Sequence[str], b: Sequence[str]) -> List[Tuple[str, str]]:
    out = []
    for x in a:
        for y in b:
            xs, ys = x.strip("/"), y.strip("/")
            if xs == ys or xs.startswith(ys + "/") or ys.startswith(xs + "/"):
                out.append((x, y))
    return out
