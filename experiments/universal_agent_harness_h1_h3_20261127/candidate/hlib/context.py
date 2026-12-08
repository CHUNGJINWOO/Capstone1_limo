"""Context Builder: 작업에 필요한 맥락만 골라 출처·버전과 함께 묶고, 크기와 누락을 측정한다 (벡터 DB 없음).

왜 필요한가
  에이전트가 매번 공통 문서 9종(약 520 KB)과 소스를 전부 읽으면 토큰·시간이 낭비되고, 오래된 문서 사본을
  최신 사실로 오해하는 일이 생긴다(실제로 이 프로젝트에서 11-14판 ARCHITECTURE.md 때문에 잘못된 조사 결론이 나왔다).
  그래서 Task Registry의 범위·키워드를 기준으로 필요한 부분만 뽑고, "어디서(파일@버전:줄)" 왔는지와
  "무엇을 뺐는지(OMITTED)"를 항상 함께 보여준다.

단계 (Progressive Disclosure) — 기본 예산(byte)
  L0 (12 KB)  작업 레코드, 필수 안전 조건, 범위의 Git 상태, 규칙 목차, 문서 최신성 표
  L1 (32 KB)  + AGENTS.md 필수 절 본문, CODE_INDEX 키워드 일치 줄, 관련 실험 보고서 경로
  L2 (64 KB)  + 범위·관련 소스의 키워드 주변 코드 조각
  L3 (128 KB) + related_sources 파일 전체(파일당 상한) — 코드 조각만으로 부족할 때
우선순위와 예산 처리
  * 필수(mandatory): 작업 레코드, 안전 조건, AGENTS.md 필수 절. **절대 자르지 않는다.** 필수만으로 예산을 넘으면
    조용히 자르는 대신 오류를 낸다(중요 규칙이 빠진 맥락은 없는 것보다 위험하다).
  * 선택 항목은 낮은 우선순위부터, 그리고 같은 종류 안에서는 관련도가 낮은 파일부터 하나씩 뺀다.
    뺀 항목은 문서 끝 "## OMITTED" 절에 이름과 크기를 적어, 읽는 쪽이 누락 사실을 알게 한다.
측정
  bytes, lines, 고유 줄 비율(중복 측정), 출처 수, 제외 항목. 토큰 수는 측정하지 않는다
  (approx_tokens_chars_div_4는 표시된 근사치일 뿐이며 절감 효과 주장에 쓰지 않는다).
"""
from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from .common import atomic_write_json, git, git_head, git_status, now_iso, path_in_prefixes, redact, sha256_text
from .state import Registry

COMMON_DOCS = ["START_HERE.md", "AGENTS.md", "ARCHITECTURE.md", "CURRENT_STATUS.md", "CODE_INDEX.md",
               "WORKTREES.md", "DECISIONS.md", "VALIDATION.md", "HANDOFF.md"]
# AGENTS.md에서 항상 포함할 절(제목 일부로 매칭). 검증 정직성·저장소 안전·공개 정책·다중 에이전트 보호.
MANDATORY_RULE_HEADINGS = ("Verification Rules", "Do Not Invent", "Repository Safety", "Privacy and Publication",
                           "Multi-Agent Coordination")
# 하네스가 작업과 무관하게 항상 붙이는 안전 조건(필수). 문구는 AGENTS.md·사용자 지시에서 온 것이다.
SAFETY_NOTES = [
    "Harness PASS/VERIFIED is a development check, never real-robot motion-safety approval.",
    "No commit/push/PR, worktree creation, file deletion, system/network change or real LIMO motor/deploy without explicit user approval in chat.",
    "Do not modify other agents' uncommitted work or existing experiment records; new runs go to a new run_id folder.",
    "Report verification levels separately: static/unit/mock/rosbag/isolated_ros2/virtual_network/gazebo/real_limo.",
]
LEVEL_BUDGET = {"L0": 12_000, "L1": 32_000, "L2": 64_000, "L3": 128_000}
L3_FILE_CAP = 24_000
SKIP_DIRS = ("local_data/", "node_modules/", "build/", "install/", "log/", ".git/")
# 선택 항목 제거 순서(앞쪽이 먼저 빠진다)
DROP_ORDER = ["fullfile", "snippet", "experiments", "resources", "code_index"]


class ContextBudgetError(ValueError):
    pass


def _blob(repo: Path, ref: Optional[str], rel: str) -> Tuple[Optional[str], str]:
    """(본문, 출처표시). ref=None이면 작업트리 파일, 아니면 `git show ref:rel`."""
    if ref is None:
        p = repo / rel
        if not p.is_file():
            return None, "WORKTREE(missing)"
        return p.read_text(errors="replace"), "WORKTREE"
    rc, out = git(repo, ["show", f"{ref}:{rel}"])
    return (out, ref) if rc == 0 else (None, f"{ref}(missing)")


def doc_freshness(repo: Path, ref: str) -> List[Dict[str, Any]]:
    """공통 문서마다 작업트리 사본이 기준 ref와 같은지 비교한다. 다르면 발췌는 ref 쪽을 쓴다."""
    st = git_status(repo)
    out = []
    for d in COMMON_DOCS:
        wt, _ = _blob(repo, None, d)
        rf, _ = _blob(repo, ref, d)
        rc, log = git(repo, ["log", "-1", "--format=%cs %h", ref, "--", d])
        state = "missing" if wt is None else ("untracked" if st.get(d) == "??" else ("modified" if d in st else "clean"))
        if wt is None and rf is None:
            verdict = "ABSENT"
        elif rf is None:
            verdict = "WORKTREE_ONLY"
        elif wt is None:
            verdict = "MISSING_IN_WORKTREE"
        elif wt == rf:
            verdict = "SAME_AS_REF"
        else:
            verdict = "DIFFERS_FROM_REF"
        m = re.search(r"기준일\*?\*?\s*[:：]\s*\*?\*?\s*([0-9]{4}-[0-9]{2}-[0-9]{2})", wt or "")
        out.append({"doc": d, "worktree_state": state, "vs_ref": verdict, "ref_last_commit": log.strip(),
                    "stated_baseline_date": m.group(1) if m else None})
    return out


def _sections(md: str) -> List[Tuple[str, int, int]]:
    lines = md.splitlines()
    heads = [(i, l) for i, l in enumerate(lines) if l.startswith("## ")]
    return [(l[3:].strip(), i + 1, heads[k + 1][0] if k + 1 < len(heads) else len(lines)) for k, (i, l) in enumerate(heads)]


def build(reg: Registry, repo: Path, task_id: str, level: str = "L1", keywords: Optional[List[str]] = None,
          ref: str = "origin/main", budget_bytes: Optional[int] = None, max_files: int = 12, persist: bool = True,
          agent: str = "harness") -> Dict[str, Any]:
    if level not in LEVEL_BUDGET:
        raise ValueError(f"level must be one of {list(LEVEL_BUDGET)}")
    budget = budget_bytes or LEVEL_BUDGET[level]
    rank = list(LEVEL_BUDGET).index(level)
    task = reg.load(task_id)
    kws = [k for k in dict.fromkeys([*(task.get("keywords") or []), *(keywords or [])]) if len(k.strip()) >= 3]
    # parts: (kind, mandatory, priority_within_kind(낮을수록 먼저 버림), label, text)
    parts: List[Tuple[str, bool, int, str, str]] = []
    sources: List[Dict[str, Any]] = []

    # ---- L0 (필수: 작업·안전) --------------------------------------------------------------
    t = {k: task.get(k) for k in ("task_id", "title", "goal", "state", "owner", "lease_expires_at", "lease_epoch", "branch",
                                  "worktree", "base_commit", "scope_paths", "output_paths", "dependency_paths", "depends_on",
                                  "approvals_required", "approvals", "open_issues", "next_steps", "blocked_reason",
                                  "last_verification", "last_postflight", "handoff_status")}
    t["criteria"] = [{k: c.get(k) for k in ("id", "description", "accept_levels", "blocked_by", "expect_log_regex", "commands")}
                     for c in task.get("criteria", [])]
    parts.append(("task", True, 0, "task record", "## Task (registry revision %s)\n```json\n%s\n```\n"
                  % (task["revision"], json.dumps(t, ensure_ascii=False, indent=1))))
    blocked = [c["id"] for c in task.get("criteria", []) if c.get("blocked_by")]
    parts.append(("safety", True, 0, "safety notes", "## Mandatory safety conditions\n" + "".join(f"- {n}\n" for n in SAFETY_NOTES)
                  + (f"- Approvals still required for this task: {', '.join(task.get('approvals_required') or [])}\n" if task.get("approvals_required") else "")
                  + (f"- Criteria blocked (do not report as verified): {', '.join(blocked)}\n" if blocked else "")))
    st = git_status(repo)
    in_scope = {p: c for p, c in st.items() if path_in_prefixes(p, task["scope_paths"])}
    rc, log = git(repo, ["log", "-5", "--format=%h %cs %s", "--", *task["scope_paths"]])
    parts.append(("scope_git", True, 0, "scope git", f"## Scope git state (HEAD {git_head(repo)})\n- dirty in scope: {len(in_scope)} "
                  f"(dirty outside scope: {len(st) - len(in_scope)}, not listed)\n"
                  + "".join(f"  - `{c}` {p}\n" for p, c in sorted(in_scope.items())[:40])
                  + (f"  - ... {len(in_scope) - 40} more\n" if len(in_scope) > 40 else "")
                  + "- recent commits touching scope:\n" + "".join(f"  - {l}\n" for l in log.splitlines())))
    fresh = doc_freshness(repo, ref)
    parts.append(("freshness", True, 0, "doc freshness", f"## Common doc freshness (worktree vs `{ref}`)\n| doc | worktree | vs ref | ref last commit | stated date |\n|---|---|---|---|---|\n"
                  + "".join(f"| {f['doc']} | {f['worktree_state']} | {f['vs_ref']} | {f['ref_last_commit']} | {f['stated_baseline_date']} |\n" for f in fresh)
                  + f"\n> DIFFERS_FROM_REF: excerpts are taken from `{ref}`; the local copy may be stale. Re-check facts against source and run records.\n"))
    doc_ref = {f["doc"]: (ref if f["vs_ref"] in ("DIFFERS_FROM_REF", "MISSING_IN_WORKTREE", "SAME_AS_REF") else None) for f in fresh}
    agents_txt, agents_origin = _blob(repo, doc_ref.get("AGENTS.md"), "AGENTS.md")
    if agents_txt:
        parts.append(("rules_index", True, 0, "AGENTS index", f"## AGENTS.md index ({agents_origin})\n"
                      + "".join(f"- L{s}-{e}: {h}\n" for h, s, e in _sections(agents_txt))))

    # ---- L1 -----------------------------------------------------------------------------
    if rank >= 1:
        if agents_txt:
            lines = agents_txt.splitlines()
            for h, s, e in _sections(agents_txt):
                if any(m in h for m in MANDATORY_RULE_HEADINGS):
                    body = "\n".join(lines[s - 1:e]).strip()
                    parts.append(("rules", True, 0, f"AGENTS.md {h}", f"### AGENTS.md@{agents_origin}:L{s}-{e} blob={sha256_text(body)[:10]}\n{body}\n"))
                    sources.append({"path": "AGENTS.md", "origin": agents_origin, "lines": [s, e]})
        ci, ci_origin = _blob(repo, doc_ref.get("CODE_INDEX.md"), "CODE_INDEX.md")
        if ci and kws:
            hits = [(i + 1, l) for i, l in enumerate(ci.splitlines()) if any(k.lower() in l.lower() for k in kws)]
            parts.append(("code_index", False, 0, "CODE_INDEX hits", f"## CODE_INDEX.md@{ci_origin} keyword hits ({len(hits)})\n"
                          + "".join(f"- L{n}: {l[:300]}\n" for n, l in hits[:25])))
            sources.append({"path": "CODE_INDEX.md", "origin": ci_origin, "hits": len(hits)})
        exp_hits = []
        if (repo / "experiments").is_dir() and kws:
            for rp in sorted((repo / "experiments").glob("*/*.md")):
                if rp.name in ("README.md", "RESULTS.md") and any(k.lower() in rp.read_text(errors="replace")[:4000].lower() for k in kws):
                    exp_hits.append(str(rp.relative_to(repo)))
        if exp_hits:
            parts.append(("experiments", False, 0, "experiment reports", "## Related experiment reports (paths only; open on demand)\n"
                          + "".join(f"- {p}\n" for p in exp_hits[:20])))

    # ---- Resource Registry 연동 (L1 이상) ------------------------------------------------------
    # 작업 ID·범위/의존 경로·라벨로 등록 자료를 고른다. 의존 경로 안의 자료와 SAFETY_CRITICAL 자료는 "필수"로 두어
    # 라벨이 없거나 예산이 작다는 이유로 빠지지 않게 한다. 현재 파일 지문과 비교해 OK/CHANGED/MISSING을 함께 표시한다.
    if rank >= 1:
        try:
            from .resources import ResourceRegistry, fingerprint
            rr = ResourceRegistry(reg.root, repo)
            task_labels = set(task.get("labels") or [])
            dep = list(task.get("dependency_paths") or [])
            rows_m, rows_o = [], []
            for r in rr.all():
                linked = task_id in r["task_ids"]
                in_dep = path_in_prefixes(r["path"], dep) or any(path_in_prefixes(d, [r["path"]]) for d in dep)
                in_scope = path_in_prefixes(r["path"], task["scope_paths"])
                lab = bool(task_labels & set(r["labels"]))
                if not (linked or in_dep or in_scope or lab):
                    continue
                now = fingerprint(repo / r["path"])
                state = "MISSING" if now["kind"] == "missing" else ("OK" if now["hash"] == r["fingerprint"]["hash"] else "CHANGED")
                row = (f"- `{r['resource_id']}` [{r['category']} {r['category_name']}] {r['name']} — `{r['path']}` "
                       f"({state}, {r['lifecycle']}, verify={r['verification']}, version={r['version']}) labels={','.join(r['labels'])}\n")
                (rows_m if (in_dep or "SAFETY_CRITICAL" in r["labels"]) else rows_o).append(row)
            if rows_m:
                parts.append(("resources_required", True, 0, "required resources",
                              "## Required resources (dependency / safety-critical — never dropped)\n" + "".join(rows_m)))
            if rows_o:
                parts.append(("resources", False, 0, "related resources", "## Related resources\n" + "".join(rows_o)))
        except Exception as e:  # 등록부 문제로 맥락 생성 전체가 실패하지 않게(대신 명시)
            parts.append(("resources", False, 0, "resources error", f"## Resources\n- resource registry unavailable: {e}\n"))

    # ---- L2: 키워드 주변 코드 조각 (파일별로 따로 두어 하나씩 뺄 수 있게) ---------------------------------
    files: List[str] = []
    if rank >= 2 and kws:
        files = list(task.get("related_sources") or [])
        rc, out = git(repo, ["grep", "-l", "-I", "-i", "--untracked", *sum((["-e", k] for k in kws), []), "--",
                             *task["scope_paths"], *(task.get("related_sources") or [])], timeout=60)
        files += [f for f in out.splitlines() if not any(f.startswith(s) for s in SKIP_DIRS)]
        files = list(dict.fromkeys(files))[:max_files]
        for rank_i, rel in enumerate(files):
            txt, origin = _blob(repo, None, rel)
            if not txt:
                continue
            lines = txt.splitlines()
            idx = [i for i, l in enumerate(lines) if any(k.lower() in l.lower() for k in kws)][:6]
            if not idx:
                continue
            snippet = []
            for i in idx:
                a, b = max(0, i - 2), min(len(lines), i + 3)
                snippet.append(f"L{a + 1}-{b}:\n" + "\n".join(lines[a:b]))
            rc2, blob = git(repo, ["hash-object", "--", rel])
            # priority: 목록 앞쪽(related_sources 먼저, 그다음 검색 결과) 파일이 더 중요 → 뒤쪽부터 버림
            parts.append(("snippet", False, len(files) - rank_i, rel, f"### {rel}@WORKTREE blob={blob.strip()[:10]}\n```\n"
                          + "\n...\n".join(snippet) + "\n```\n"))
            sources.append({"path": rel, "origin": origin, "matches": len(idx)})

    # ---- L3: related_sources 전체 파일 ------------------------------------------------------
    if rank >= 3:
        for rank_i, rel in enumerate(task.get("related_sources") or []):
            txt, origin = _blob(repo, None, rel)
            if txt is None:
                continue
            cut = len(txt.encode()) > L3_FILE_CAP
            body = txt.encode()[:L3_FILE_CAP].decode(errors="ignore")
            parts.append(("fullfile", False, 100 - rank_i, rel, f"### FULL {rel}@WORKTREE{' (truncated to %d B)' % L3_FILE_CAP if cut else ''}\n```\n{body}\n```\n"))
            sources.append({"path": rel, "origin": origin, "full": True, "truncated": cut})

    # ---- 예산 적용 ---------------------------------------------------------------------------
    def size(ps):
        return sum(len(p[4].encode()) for p in ps)
    mandatory = size([p for p in parts if p[1]])
    if mandatory > budget:
        raise ContextBudgetError(f"mandatory context {mandatory} B exceeds budget {budget} B; raise the budget "
                                 "(mandatory rules/safety are never truncated)")
    omitted: List[Tuple[str, str, int]] = []
    for kind in DROP_ORDER:
        while size(parts) > budget:
            cands = [i for i, p in enumerate(parts) if p[0] == kind and not p[1]]
            if not cands:
                break
            k = min(cands, key=lambda i: parts[i][2])  # 같은 종류에서 우선순위가 가장 낮은 것부터
            omitted.append((kind, parts[k][3], len(parts[k][4].encode())))
            parts.pop(k)
    body = "\n".join(p[4] for p in parts)
    if omitted:
        body += "\n## OMITTED (budget %d B — ask for a higher level/budget or open these directly)\n" % budget
        body += "".join(f"- [{k}] {lbl} ({n} B)\n" for k, lbl, n in omitted)
    text = f"# Context bundle — {task_id} ({level}, built {now_iso()})\n\n" + body
    text, nred = redact(text)
    nonempty = [l for l in text.splitlines() if l.strip()]
    metrics = {"level": level, "bytes": len(text.encode()), "lines": len(nonempty), "budget_bytes": budget,
               "mandatory_bytes": mandatory, "unique_line_ratio": round(len(set(nonempty)) / max(1, len(nonempty)), 3),
               "duplicate_lines": len(nonempty) - len(set(nonempty)), "sections": [p[0] for p in parts],
               "sources": len(sources), "omitted": [{"kind": k, "item": l, "bytes": n} for k, l, n in omitted],
               "candidate_files": len(files), "redactions": nred, "keywords": kws,
               "approx_tokens_chars_div_4": len(text) // 4, "token_count_measured": False}
    res = {"text": text, "metrics": metrics, "sources": sources, "freshness": fresh}
    if persist:
        d = reg.task_dir(task_id) / "context"
        d.mkdir(parents=True, exist_ok=True)
        stamp = now_iso().replace(":", "")
        (d / f"{stamp}_{level}.md").write_text(text)
        atomic_write_json(d / f"{stamp}_{level}.metrics.json", {"metrics": metrics, "sources": sources})
        reg.set_internal(task_id, agent, "last_context", {"built_at": now_iso(), "level": level, "bytes": metrics["bytes"],
                                                          "omitted": len(omitted)}, "context")
    return res
