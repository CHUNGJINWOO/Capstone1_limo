"""Resource Registry: 소스·문서·실험·rosbag·지도·영상·증거·배포본을 "자료 ID + 논리 분류 + 라벨"로 찾게 하는 등록부.

왜 필요한가
  이 저장소에는 미추적 실험 폴더 80여 개, 수천 개의 로컬 데이터, 여러 worktree가 있다. 사람과 에이전트가 매번 폴더를 뒤지면
  시간·토큰이 낭비되고, 오래된 사본을 최신으로 오해한다. 폴더를 옮기지 않고(이동·삭제는 별도 승인) 등록부만으로
  "무엇이 어디 있고, 어떤 상태·검증 수준이며, 바뀌었거나 사라졌는지"를 알 수 있게 한다.

핵심 설계
  * Resource ID(`RES-<분류>-<8자리>`)는 경로와 무관한 난수 기반 → 파일을 옮겨도(move) ID는 그대로, 경로 이력만 쌓인다.
  * 분류(category)는 taxonomy.json의 두 자리 번호(00~99). 라벨은 정해진 어휘만 허용하고 별칭(alias)은 표준 라벨로 바꾼다
    (예: "C++"→CPP). 모르는 라벨은 거부하고 가까운 후보를 알려 준다 → 비슷한 라벨이 난립하지 않게.
    자동 분류가 불확실하면 REVIEW_REQUIRED/UNKNOWN 라벨을 쓴다.
  * 무결성: 파일은 SHA-256(64 MB 초과는 크기+수정시각), 디렉터리는 (상대경로, 크기, 수정시각) 목록의 해시(내용 해시 아님 — 대용량
    rosbag 폴더를 매번 읽지 않기 위함). `check`가 MISSING/CHANGED/OK를 보고한다. 원본 데이터는 복제하지 않고 위치·메타데이터만 둔다.
  * 경로 안전: 저장소 밖 경로·`..`·심볼릭 링크 구성요소는 거부(외부 보관 위치는 `storage` 필드에 문자열로만 기록).
  * Archive는 논리 상태(lifecycle=ARCHIVED, 라벨 ARCHIVED)로만 지원. 실제 이동·삭제는 하지 않는다.
  * 동시성: 자료별 파일 + flock + revision(Task Registry와 같은 방식). 전역 경로 색인은 등록 시 전역 잠금으로 중복 검사.
  * 비밀값: 설명·라벨 등 자유 입력에 토큰·키 패턴이 있으면 거부한다. 계정 정보는 저장하지 않는다.
"""
from __future__ import annotations

import contextlib
import difflib
import fcntl
import hashlib
import json
import uuid
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

from .common import atomic_write_json, find_secrets, git, normalize_rel_paths, now_iso, sha256_file

HERE = Path(__file__).resolve().parent.parent
BIG = 64 << 20
DIR_LIMIT = 20000  # 디렉터리 지문에 포함할 최대 파일 수(초과 시 truncated 표시)


class ResourceError(ValueError):
    pass


def load_taxonomy(path: Optional[Path] = None) -> Dict[str, Any]:
    return json.loads((path or HERE / "taxonomy.json").read_text())


def fingerprint(p: Path) -> Dict[str, Any]:
    """자료의 현재 상태 요약. 파일은 내용 해시, 디렉터리는 목록(크기·mtime) 해시."""
    if p.is_file():
        st = p.stat()
        if st.st_size > BIG:
            return {"kind": "file", "hash": f"stat:{st.st_size}:{st.st_mtime_ns}", "bytes": st.st_size}
        return {"kind": "file", "hash": sha256_file(p), "bytes": st.st_size}
    if p.is_dir():
        h = hashlib.sha256()
        n, total, truncated = 0, 0, False
        for f in sorted(x for x in p.rglob("*") if x.is_file() and not x.is_symlink()):
            if n >= DIR_LIMIT:
                truncated = True
                break
            st = f.stat()
            h.update(f"{f.relative_to(p)}\0{st.st_size}\0{st.st_mtime_ns}\n".encode())
            n += 1
            total += st.st_size
        return {"kind": "dir", "hash": "tree:" + h.hexdigest(), "files": n, "bytes": total, "truncated": truncated}
    return {"kind": "missing", "hash": None}


class ResourceRegistry:
    def __init__(self, state_dir: Path, repo: Path, taxonomy: Optional[Dict[str, Any]] = None):
        self.root = Path(state_dir) / "resources"
        self.root.mkdir(parents=True, exist_ok=True)
        self.repo = Path(repo)
        self.tax = taxonomy or load_taxonomy()
        self.vocab = {l for group in self.tax["labels"].values() for l in group}

    # ------------------------------------------------------------------ 잠금·입출력
    @contextlib.contextmanager
    def _lock(self, name: str) -> Iterator[None]:
        with open(self.root / f".{name}.lock", "a+") as fh:
            fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(fh.fileno(), fcntl.LOCK_UN)

    def _p(self, rid: str) -> Path:
        return self.root / f"{rid}.json"

    def load(self, rid: str) -> Dict[str, Any]:
        if not self._p(rid).exists():
            raise ResourceError(f"unknown resource {rid}")
        return json.loads(self._p(rid).read_text())

    def all(self) -> List[Dict[str, Any]]:
        return [json.loads(p.read_text()) for p in sorted(self.root.glob("RES-*.json"))]

    # ------------------------------------------------------------------ 검증 도우미
    def normalize_labels(self, labels: List[str]) -> List[str]:
        out = []
        for raw in labels or []:
            l = self.tax["aliases"].get(raw.strip().upper(), raw.strip().upper().replace(" ", "_"))
            if l not in self.vocab:
                near = difflib.get_close_matches(l, sorted(self.vocab), n=3)
                raise ResourceError(f"unknown label {raw!r}; use one of the vocabulary (closest: {near}) or REVIEW_REQUIRED")
            out.append(l)
        return sorted(dict.fromkeys(out))

    def _norm_path(self, path: str) -> str:
        try:
            return normalize_rel_paths([path], self.repo, "path")[0]
        except ValueError as e:
            raise ResourceError(str(e))

    def _git_version(self, rel: str) -> str:
        rc, out = git(self.repo, ["log", "-1", "--format=%h %cs", "--", rel])
        if rc == 0 and out.strip():
            rc2, st = git(self.repo, ["status", "--porcelain", "--", rel])
            return out.strip() + (" +uncommitted" if st.strip() else "")
        return "untracked"

    # ------------------------------------------------------------------ 등록·수정
    def register(self, path: str, name: str, category: str, rtype: str, labels: List[str], description: str = "",
                 task_ids: Optional[List[str]] = None, agent_ids: Optional[List[str]] = None, status: str = "ACTIVE",
                 verification: str = "UNKNOWN", depends_on: Optional[List[str]] = None, backup: str = "UNKNOWN",
                 storage: str = "local") -> Dict[str, Any]:
        if category not in self.tax["categories"]:
            raise ResourceError(f"unknown category {category}; one of {sorted(self.tax['categories'])}")
        rtype = rtype.upper()
        if rtype not in self.tax["labels"]["type"]:
            raise ResourceError(f"unknown type {rtype}")
        free = {"name": name, "description": description, "storage": storage, "backup": backup}
        if find_secrets(json.dumps(free, ensure_ascii=False)):
            raise ResourceError("refusing secret-like values in resource metadata")
        rel = self._norm_path(path)
        labs = self.normalize_labels(list(labels) + [rtype, status, verification if verification != "UNKNOWN" else "UNKNOWN"])
        fp = fingerprint(self.repo / rel)
        if fp["kind"] == "missing":
            raise ResourceError(f"path does not exist: {rel}")
        with self._lock("registry"):
            dup_path = [r["resource_id"] for r in self.all() if r["path"] == rel]
            if dup_path:
                raise ResourceError(f"path already registered as {dup_path[0]}")
            same = [r["resource_id"] for r in self.all() if r.get("fingerprint", {}).get("hash") == fp["hash"]]
            rid = f"RES-{category}-{uuid.uuid4().hex[:8]}"
            rec = {"resource_id": rid, "name": name, "description": description, "category": category,
                   "category_name": self.tax["categories"][category]["name"], "type": rtype, "path": rel,
                   "path_history": [{"path": rel, "since": now_iso()}], "labels": labs, "lifecycle": status,
                   "verification": verification, "task_ids": task_ids or [], "agent_ids": agent_ids or [],
                   "depends_on": depends_on or [], "backup": backup, "storage": storage,
                   "version": self._git_version(rel), "fingerprint": fp, "possible_duplicate_of": same,
                   "created_at": now_iso(), "updated_at": now_iso(), "revision": 1}
            atomic_write_json(self._p(rid), rec)
            return rec

    def _update(self, rid: str, fn) -> Dict[str, Any]:
        with self._lock(rid):
            rec = self.load(rid)
            fn(rec)
            rec["revision"] += 1
            rec["updated_at"] = now_iso()
            atomic_write_json(self._p(rid), rec)
            return rec

    def move(self, rid: str, new_path: str) -> Dict[str, Any]:
        """경로 변경 기록(실제 파일 이동은 하지 않음 — 사람이 옮긴 뒤 등록부를 따라가게 하는 기능). ID는 유지."""
        rel = self._norm_path(new_path)
        if not (self.repo / rel).exists():
            raise ResourceError(f"new path does not exist: {rel}")

        def f(r):
            r["path"] = rel
            r["path_history"].append({"path": rel, "since": now_iso()})
            r["fingerprint"] = fingerprint(self.repo / rel)
            r["version"] = self._git_version(rel)
        with self._lock("registry"):
            if any(r["path"] == rel and r["resource_id"] != rid for r in self.all()):
                raise ResourceError(f"{rel} already registered to another resource")
            return self._update(rid, f)

    def set_labels(self, rid: str, add: List[str] = (), remove: List[str] = ()) -> Dict[str, Any]:
        a, r_ = self.normalize_labels(list(add)), self.normalize_labels(list(remove))
        return self._update(rid, lambda r: r.__setitem__("labels", sorted((set(r["labels"]) | set(a)) - set(r_))))

    def archive(self, rid: str, reason: str) -> Dict[str, Any]:
        """논리 Archive: 상태만 바꾼다. 파일은 그대로(물리 이동·삭제는 참조·백업·해시 확인 후 별도 승인)."""
        def f(r):
            r["lifecycle"] = "ARCHIVED"
            r["labels"] = sorted((set(r["labels"]) - {"ACTIVE", "BLOCKED", "COMPLETED"}) | {"ARCHIVED"})
            r["archive_reason"] = reason
        return self._update(rid, f)

    # ------------------------------------------------------------------ 검사·검색
    def check(self) -> List[Dict[str, Any]]:
        """등록 당시와 비교: MISSING(경로 없음) / CHANGED(지문 다름) / OK. 등록부는 고치지 않고 보고만 한다."""
        out = []
        for r in self.all():
            now = fingerprint(self.repo / r["path"])
            state = "MISSING" if now["kind"] == "missing" else ("OK" if now["hash"] == r["fingerprint"]["hash"] else "CHANGED")
            out.append({"resource_id": r["resource_id"], "path": r["path"], "state": state, "lifecycle": r["lifecycle"]})
        return out

    def search(self, labels_all: List[str] = (), labels_any: List[str] = (), text: str = "", category: str = "",
               task_id: str = "", agent_id: str = "", include_archived: bool = False) -> List[Dict[str, Any]]:
        need = set(self.normalize_labels(list(labels_all)))
        anyl = set(self.normalize_labels(list(labels_any)))
        res = []
        for r in self.all():
            if not include_archived and r["lifecycle"] == "ARCHIVED":
                continue
            labs = set(r["labels"])
            if need and not need <= labs:
                continue
            if anyl and not anyl & labs:
                continue
            if category and r["category"] != category:
                continue
            if task_id and task_id not in r["task_ids"]:
                continue
            if agent_id and agent_id not in r["agent_ids"]:
                continue
            if text and text.lower() not in (r["name"] + " " + r["description"] + " " + r["path"]).lower():
                continue
            res.append(r)
        return res
