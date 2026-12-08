"""프로젝트 규칙과 호스트의 실제 경로를 결합해 격리 실행 범위를 정한다."""
import hashlib
import json
import re
import subprocess
from pathlib import Path

from .common import normalize_rel_paths, path_in_prefixes, prefixes_overlap

KEY = re.compile(r"[a-z0-9][a-z0-9-]{0,63}")
KINDS = ("source", "experiment", "report", "deployment", "evidence", "build", "cache", "runtime", "state")


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def checked_dir(path):
    # 매핑이 가리키는 디렉터리와 링크를 통한 별칭을 구분한다.
    raw = Path(path)
    if not raw.is_absolute() or raw.resolve(strict=True) != raw or not raw.is_dir():
        raise ValueError("실제 절대 디렉터리가 필요합니다")
    return raw


def overlap(a, b):
    return a == b or a in b.parents or b in a.parents


class Profile:
    def __init__(self, profile, host_file, host_id):
        self.file = profile.resolve(strict=True)
        profile_bytes = self.file.read_bytes()
        self.data = json.loads(profile_bytes)
        host = read(host_file)
        self.project_id = self.data["project_id"]
        if not KEY.fullmatch(self.project_id) or not KEY.fullmatch(host_id):
            raise ValueError("project_id 또는 host_id 형식 오류")
        if self.data["schema_version"] != 1 or host["schema_version"] != 1 or host["host_id"] != host_id:
            raise ValueError("스키마 또는 호스트 불일치")
        self.host_id = host_id
        # 같은 설정에 등록된 프로젝트끼리 상태나 쓰기 루트를 공유하지 않는다.
        projects = host["projects"]
        roots = {}
        for project, mapping in projects.items():
            if not KEY.fullmatch(project) or set(mapping) != {"repo", "state", "build", "cache", "runtime"}:
                raise ValueError("프로젝트의 루트 매핑 형식 오류")
            paths = {k: checked_dir(v) for k, v in mapping.items()}
            values = list(paths.values())
            if any(overlap(a, b) for i, a in enumerate(values) for b in values[i + 1:]):
                raise ValueError("프로젝트 루트가 겹칩니다")
            if any(overlap(a, b) for a in values for other in roots.values() for b in other.values()):
                raise ValueError("다른 프로젝트의 루트와 겹칩니다")
            roots[project] = paths
        self.roots = roots[self.project_id]
        self.repo = self.roots["repo"]
        self.state = self.roots["state"]
        for protected in (self.file, host_file.resolve(strict=True), Path(__file__).resolve().parents[1]):
            if any(overlap(protected, root) for root in self.roots.values()):
                raise ValueError("설치 또는 정책 경로와 프로젝트 루트가 겹칩니다")
        output = subprocess.check_output(["git", "-C", str(self.repo), "rev-parse", "--show-toplevel"], text=True).strip()
        if Path(output).resolve() != self.repo:
            raise ValueError("repo는 Git 작업트리 루트여야 합니다")
        self.common = Path(subprocess.check_output(
            ["git", "-C", str(self.repo), "rev-parse", "--path-format=absolute", "--git-common-dir"], text=True).strip()).resolve()
        if any(overlap(self.common, self.roots[k]) for k in ("state", "build", "cache", "runtime")):
            raise ValueError("Git 공용 디렉터리와 출력이 겹칩니다")
        self.read = normalize_rel_paths(self.data["read"], self.repo)
        self.write = normalize_rel_paths(self.data["write"], self.repo)
        if not self.read or not self.write or any(not path_in_prefixes(p, self.read) for p in self.write):
            raise ValueError("쓰기 범위는 읽기 범위에 속해야 합니다")
        self.protected = normalize_rel_paths(self.data["protected"], self.repo)
        verification = self.data["verification"]
        if (type(verification["retry_limit"]) is not int or not 0 <= verification["retry_limit"] <= 3
                or verification["hardware_retry"] != 0 or self.data["handoff"]["mode"] != "proposal"):
            raise ValueError("재시도 또는 인계 정책이 지원 범위를 벗어났습니다")
        self.directories = self.data["directories"]
        if set(self.directories) != set(KINDS[:5]):
            raise ValueError("리소스 디렉터리 종류가 잘못됐습니다")
        for value in self.directories.values():
            self.check(value, write=False)
        # 규칙 파일뿐 아니라 연결된 카탈로그의 변경도 기존 상태에서 감지한다.
        self.skills = self.file.parent / self.data["skills"]
        if self.skills.is_symlink() or self.skills.resolve(strict=True).parent != self.file.parent:
            raise ValueError("Skill 카탈로그는 프로파일 옆의 실제 파일이어야 합니다")
        self.scopes = self.file.parent / self.data["scopes"] if self.data.get("scopes") else None
        if self.scopes and (self.scopes.is_symlink() or self.scopes.resolve(strict=True).parent != self.file.parent):
            raise ValueError("Preflight 설정은 프로파일 옆의 실제 파일이어야 합니다")
        inputs = [profile_bytes, self.skills.read_bytes()] + ([self.scopes.read_bytes()] if self.scopes else [])
        self.digest = hashlib.sha256(b"".join(hashlib.sha256(data).digest() for data in inputs)).hexdigest()

    def check(self, path, *, write):
        # 정규화 전에 .. 을 거부해 감사 로그와 실제 입력의 의미를 맞춘다.
        if "\\" in path or ".." in path.split("/"):
            raise ValueError("상위 경로 또는 역슬래시를 허용하지 않습니다")
        rel = normalize_rel_paths([path], self.repo)[0]
        allowed = self.write if write else self.read
        if not path_in_prefixes(rel, allowed) or (write and prefixes_overlap([rel], self.protected + [".git"])):
            raise ValueError("승인 범위 밖 경로입니다")
        return rel

    def check_spec(self, spec):
        for key in ("scope_paths", "output_paths"):
            for path in spec.get(key) or []:
                self.check(path, write=True)
        for key in ("dependency_paths", "related_docs", "related_sources"):
            for path in spec.get(key) or []:
                self.check(path, write=False)
        for cmd in spec.get("test_commands") or []:
            if cmd.get("cwd", ".") != ".":
                self.check(cmd["cwd"], write=False)
            if "timeout_s" in cmd and not 0 < float(cmd["timeout_s"]) <= 60:
                raise ValueError("프로파일 시험 제한 시간은 최대 60초입니다")
            if cmd.get("env"):
                raise ValueError("프로파일 시험 명령에서 임의 환경 변경은 허용하지 않습니다")
        if "worktree" in spec and spec["worktree"] not in (None, str(self.repo)):
            raise ValueError("다른 작업트리를 지정할 수 없습니다")
