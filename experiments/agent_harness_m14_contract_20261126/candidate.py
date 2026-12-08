"""M1.3 계산을 재사용하는 격리 SQLite CLI의 작업 경계."""
import contextlib
import hashlib
import json
import os
import stat
import sys
import subprocess
import tempfile
import uuid
from pathlib import Path

from hlib import context, handoff, postflight
from hlib.agents import AgentRegistry
from hlib.common import git_head, normalize_rel_paths, now_iso, prefixes_overlap, sha256_file
from hlib.evidence import Evidence, verify
from hlib.resources import ResourceRegistry
from hlib.state import ALLOWED_TRANSITIONS, MUTABLE_FIELDS, TERMINAL_STATES, HarnessError, Registry, TASK_ID_RE

from store import boot, clock, digest, dump, isolated, payload, separate


class Candidate:
    def __init__(self, store, repo):
        self.db = store
        self.repo = isolated(repo)
        separate(store.root, self.repo)
        root = self.git("rev-parse", "--show-toplevel").decode().strip()
        if Path(root).resolve() != self.repo:
            raise HarnessError("--repo must name an isolated Git worktree root")
        common = isolated(self.git("rev-parse", "--path-format=absolute", "--git-common-dir").decode().strip())
        separate(store.root, common)

    def git(self, *argv):
        proc = subprocess.run(["git", "-C", str(self.repo), *argv], capture_output=True, timeout=30)
        if proc.returncode:
            raise HarnessError("Git worktree query failed")
        return proc.stdout

    def task(self, tid):
        with self.db.tx() as c:
            return self.db.task(c, tid)

    def worktree(self, task):
        if task.get("worktree") != str(self.repo):
            raise HarnessError("WORKTREE_MISMATCH")

    def paths(self, spec):
        for field in ("scope_paths", "dependency_paths", "output_paths"):
            if field in spec:
                spec[field] = normalize_rel_paths(spec[field] or [], self.repo, field)
        if "scope_paths" in spec and not spec["scope_paths"]:
            raise HarnessError("scope_paths required")
        return spec

    @staticmethod
    def valid_paths(task):
        scope = task.get("scope_paths") or []
        deps = task.get("dependency_paths") or []
        for output in task.get("output_paths") or []:
            if (not any(output.startswith(path + "/") for path in scope)
                    or prefixes_overlap([output], deps)):
                raise HarnessError("output path must be a strict scope child outside declared dependencies")

    @staticmethod
    def share_key(a, b):
        return digest(sorted((t["task_id"], t["lease_epoch"], sorted(t["scope_paths"])) for t in (a, b)))

    def conflicts(self, c, task, actor):
        applicable = []
        for (raw,) in c.execute("SELECT payload FROM tasks WHERE id<>?", (task["task_id"],)):
            peer = json.loads(raw)
            if (peer.get("worktree") != task["worktree"] or peer["state"] in TERMINAL_STATES
                    or peer["owner"] == actor or not self.db.active(peer)
                    or not prefixes_overlap(peer["scope_paths"], task["scope_paths"])):
                continue
            key = self.share_key(task, peer)
            confirmations = c.execute(
                "SELECT count(*) FROM scope_consents WHERE key=? AND boot=? AND until_ns>?",
                (key, boot(), clock())).fetchone()[0]
            if confirmations != 2:
                raise HarnessError(f"scope conflict with {peer['task_id']}")
            applicable.append(key)
        return applicable

    def consent(self, tid, other, actor, session, epoch, own_scope, other_scope, minutes=60):
        if tid == other or not 0 < minutes <= 120:
            raise HarnessError("invalid scope consent")
        planned = self.paths({"scope_paths": own_scope})["scope_paths"]
        peer_planned = self.paths({"scope_paths": other_scope})["scope_paths"]
        if not prefixes_overlap(planned, peer_planned):
            raise HarnessError("scope consent requires an explicit overlap")
        with self.db.tx(True) as c:
            task, peer = self.db.task(c, tid), self.db.task(c, other)
            self.worktree(task)
            self.worktree(peer)
            self.db.authority(c, peer, peer["owner"], peer["owner_session"], peer["lease_epoch"])
            self.db.authority(c, task, actor, session, epoch)
            key = self.share_key(dict(task, scope_paths=planned), dict(peer, scope_paths=peer_planned))
            c.execute("INSERT INTO scope_consents VALUES(?,?,?,?,?) ON CONFLICT(key,task) "
                      "DO UPDATE SET until_ns=excluded.until_ns,boot=excluded.boot",
                      (key, tid, other, clock() + int(minutes * 60e9), boot()))
            self.db.event(c, tid, actor, "scope_consent", {"peer": other, "key": key,
                                                         "planned": planned, "peer_planned": peer_planned})
        return {"consent": key}

    @staticmethod
    def discard_consents(c, tid, keep=()):
        # 인수 또는 경로 개정 시 더 이상 해당하는 범위가 아닌 이전 동의를 폐기한다.
        keys = c.execute("SELECT DISTINCT key FROM scope_consents WHERE task=? OR peer=?", (tid, tid)).fetchall()
        for key, in keys:
            if key not in keep:
                c.execute("DELETE FROM scope_consents WHERE key=?", (key,))

    def create(self, spec, actor, session, *, lease_minutes=120):
        unknown = set(spec) - MUTABLE_FIELDS - {"task_id", "reviewers"}
        if unknown or not spec.get("title") or not spec.get("goal") or not spec.get("scope_paths"):
            raise HarnessError("invalid task specification")
        if spec.get("worktree") not in (None, str(self.repo)):
            raise HarnessError("WORKTREE_MISMATCH")
        task = self.paths(dict(spec))
        self.valid_paths(task)
        tid = task["task_id"]
        if not TASK_ID_RE.fullmatch(tid or ""):
            raise HarnessError("invalid task id")
        task.update(state="proposed", worktree=str(self.repo), lease_epoch=1, owner=actor,
                    owner_session=session, owner_role="implementer", revision=0, created_by=actor,
                    created_at=now_iso(), schema_version=1, handoff_status="none")
        task["owner_history"] = [dict(agent=actor, session=session, role="implementer", epoch=1, since=now_iso())]
        with self.db.tx(True) as c:
            self.db.session(c, actor, session)
            self.conflicts(c, task, actor)
            self.db.extend(task, lease_minutes)
            return self.db.write_task(c, task, actor, "create", create=True)

    def edit(self, tid, actor, session, epoch, revision, changes):
        if set(changes) - MUTABLE_FIELDS - {"reviewers"} or "worktree" in changes:
            raise HarnessError("unsupported task field")
        changes = self.paths(dict(changes))
        with self.db.tx(True) as c:
            task = self.db.task(c, tid)
            self.worktree(task)
            if task["state"] in TERMINAL_STATES:
                raise HarnessError("terminal task")
            candidate = {**task, **changes}
            if {"scope_paths", "dependency_paths", "output_paths"} & changes.keys():
                self.valid_paths(candidate)
            allowed = self.conflicts(c, candidate, actor)
            self.db.authority(c, task, actor, session, epoch, revision)
            if candidate["scope_paths"] != task["scope_paths"]:
                self.discard_consents(c, tid, allowed)
            return self.db.write_task(c, candidate, actor, "update")

    def adopt_worktree(self, tid, actor, session, revision, expected_worktree, expected_owner, approval):
        """운영자가 확인한 이전 값만 바꾼다. 원본·소유자·Lease는 이 작업에서 옮기지 않는다."""
        if not approval.strip():
            raise HarnessError("worktree adoption requires explicit approval")
        with self.db.tx(True) as conn:
            task = self.db.task(conn, tid)
            self.db.session(conn, actor, session)
            if (task["state"] in TERMINAL_STATES or self.db.active(task) or task.get("owner_session")
                    or not conn.execute("SELECT 1 FROM legacy_files WHERE path=?",
                                        (f"tasks/{tid}/task.json",)).fetchone()):
                raise HarnessError("worktree adoption requires an inactive imported nonterminal task")
            if (task["revision"], task.get("worktree"), task.get("owner")) != (
                    revision, expected_worktree, expected_owner):
                raise HarnessError("legacy task binding or revision changed")
            from hlib.agents import AgentRegistry
            AgentRegistry._no_secrets({"approval": approval})
            task["worktree"] = str(self.repo)
            result = self.db.write_task(conn, task, actor, "worktree_adopted")
            self.db.event(conn, tid, actor, "worktree_approval", {
                "old_worktree": expected_worktree, "new_worktree": str(self.repo),
                "previous_owner": expected_owner, "approval": approval})
            return result

    def takeover(self, tid, actor, session, reason, minutes=120, *, approval="", revision=None):
        if not reason.strip():
            raise HarnessError("takeover requires a reason")
        with self.db.tx(True) as c:
            task = self.db.task(c, tid)
            self.worktree(task)
            self.db.session(c, actor, session)
            if task["state"] in TERMINAL_STATES:
                raise HarnessError("terminal task")
            archived = c.execute("SELECT 1 FROM legacy_files WHERE path=?",
                                 (f"tasks/{tid}/task.json",)).fetchone()
            if archived and task.get("handoff_status") == "historical" and task.get("owner") != actor:
                if not approval.strip() or revision != task["revision"]:
                    raise HarnessError("first handoff of an imported task requires explicit owner approval and --rev")
                from hlib.agents import AgentRegistry
                AgentRegistry._no_secrets({"approval": approval})
                self.db.event(c, tid, actor, "ownership_approval", {
                    "previous_owner": task.get("owner"), "approval": approval, "revision": revision})
            if self.db.active(task):
                try:
                    self.db.session(c, task["owner"], task["owner_session"])
                except HarnessError:
                    pass
                else:
                    raise HarnessError("existing lease is active")
            task["lease_epoch"] += 1
            self.conflicts(c, task, actor)
            self.discard_consents(c, tid)
            task.update(owner=actor, owner_session=session, owner_role="implementer", handoff_status="taken_over")
            task.setdefault("owner_history", []).append(dict(agent=actor, session=session, role="implementer",
                                                              epoch=task["lease_epoch"], reason=reason, since=now_iso()))
            self.db.extend(task, minutes)
            return self.db.write_task(c, task, actor, "takeover")

    def lease(self, tid, actor, session, epoch, *, release=False, handoff_id=None):
        prepared = self.review_view(tid, actor) if release and handoff_id else None
        with self.db.tx(True) as c:
            task = self.unchanged(c, prepared[0]) if prepared else self.db.task(c, tid)
            self.worktree(task)
            self.db.authority(c, task, actor, session, epoch)
            if release:
                if handoff_id is not None:
                    meta = payload(c.execute("SELECT payload FROM handoffs WHERE task=? AND id=?",
                                             (tid, handoff_id)).fetchone())
                    if (not meta or meta["published_revision"] != task["revision"]
                            or meta["evidence_seq"] != self.marker(c, tid)
                            or meta["contract"] != digest(prepared[1])
                            or meta["postflight"] != prepared[4]["status"]):
                        raise HarnessError("handoff missing or stale")
                    task.update(handoff_status="ready", handoff_id=handoff_id, handoff_meta=meta)
                else:
                    task.update(handoff_status="missing_handoff", handoff_id=None)
                self.db.revoke(task)
            else:
                self.db.extend(task, 120)
                c.execute("UPDATE tasks SET payload=? WHERE id=?", (dump(task), tid))
                self.db.event(c, tid, actor, "heartbeat", {"revision": task["revision"]})
                return task
            return self.db.write_task(c, task, actor, "release")

    def view_data(self, tid):
        def all_payload(c, sql, *args):
            return [json.loads(row[0]) for row in c.execute(sql, args)]
        with self.db.tx() as c:
            task = self.db.task(c, tid)
            self.worktree(task)
            return {
                "task": task,
                "generation": self.db.meta(c, "generation"),
                "base": payload(c.execute("SELECT payload FROM snapshots WHERE task=?", (tid,)).fetchone()),
                "evidence": all_payload(c, "SELECT payload FROM evidence WHERE task=? AND historical=0 ORDER BY seq", tid),
                "agents": all_payload(c, "SELECT payload FROM agents"),
                "sessions": all_payload(c, "SELECT payload FROM sessions WHERE ended=0"),
                "resources": all_payload(c, "SELECT payload FROM resources"),
            }

    @contextlib.contextmanager
    def view(self, data, evidence=()):
        # 읽기 전용 DB 시점의 호환 뷰는 이번 명령의 임시 폴더에만 생긴다.
        with tempfile.TemporaryDirectory(prefix="m14-view-") as tmp:
            reg = Registry(Path(tmp), repo=self.repo)
            tid = data["task"]["task_id"]
            td = reg.task_dir(tid)
            td.mkdir()
            (td / "task.json").write_text(dump(data["task"]))
            if data["base"] is not None:
                (td / "start_snapshot.json").write_text(dump(data["base"]))
            ar = AgentRegistry(reg.root)
            active_agents = {s["agent_id"]: s["session_id"] for s in data["sessions"]}
            for a in data["agents"]:
                ar._path(a["agent_id"]).write_text(dump({**a, "current_session": active_agents.get(a["agent_id"])}))
            for s in data["sessions"]:
                (ar.root / "sessions" / (s["session_id"] + ".json")).write_text(dump(s))
            resources = reg.root / "resources"
            resources.mkdir()
            for row in data["resources"]:
                rid = row["resource_id"]
                if Path(rid).name != rid or rid in ("", ".", ".."):
                    raise HarnessError("invalid resource id")
                (resources / (rid + ".json")).write_text(dump(row))
            (td / "evidence").mkdir()
            for order, row in enumerate(evidence, 1):
                projected = dict(row, completed_ns=order, artifacts=[])
                for art in row.get("artifacts", []):
                    projected["artifacts"].append(dict(art, ref="abs", path=str(self.db.blob_path(art["sha256"]))))
                (td / "evidence" / (row["evidence_id"] + ".json")).write_text(dump(projected))
            yield reg

    def seal(self, task, *, keep=False):
        self.valid_paths(task)
        # Git의 색인 파일과 미추적 입력을 함께 해시한다. 삭제·모드·의존 파일 변화도 별도 값이다.
        includes = (task.get("scope_paths") or []) + (task.get("dependency_paths") or [])
        outputs = task.get("output_paths") or []
        raw = self.git("ls-files", "-z", "--cached", "--others", "--exclude-standard", "--", *includes)
        manifest, blobs = [], []
        for name in sorted(set(raw.split(b"\0")) - {b""}):
            rel = os.fsdecode(name)
            if any(rel == p or rel.startswith(p + "/") for p in outputs):
                continue
            f = self.repo / rel
            if f.resolve() != f or not f.is_relative_to(self.repo):
                raise HarnessError("symlinked inputs cannot be sealed")
            if not f.exists():
                manifest.append([rel, "missing"])
                continue
            if not f.is_file():
                raise HarnessError("non-regular file in sealed input")
            mode = stat.S_IMODE(f.stat().st_mode)
            art = self.db.stage_blob(f) if keep else {"sha256": sha256_file(f)}
            if keep:
                blobs.append(art)
            manifest.append([rel, mode, art["sha256"]])
        info = dict(head=git_head(self.repo), worktree=str(self.repo), files=manifest,
                    scope=task.get("scope_paths"), dependencies=task.get("dependency_paths"),
                    outputs=task.get("output_paths"), criteria=task.get("criteria"),
                    commands=task.get("test_commands"), policy_version=1,
                    environment={"python": list(sys.version_info[:3]), "ros_distro": os.getenv("ROS_DISTRO")})
        return info, blobs

    @staticmethod
    def marker(c, tid):
        return c.execute("SELECT COALESCE(MAX(seq),0) FROM evidence WHERE task=?", (tid,)).fetchone()[0]

    def unchanged(self, c, data, *, evidence=True):
        task = self.db.task(c, data["task"]["task_id"])
        if (self.db.meta(c, "generation") != data["generation"]
                or task["revision"] != data["task"]["revision"]):
            raise HarnessError("decision input changed")
        if evidence:
            ids = [r[0] for r in c.execute("SELECT id FROM evidence WHERE task=? AND historical=0 ORDER BY seq",
                                           (task["task_id"],))]
            if ids != [e["evidence_id"] for e in data["evidence"]]:
                raise HarnessError("evidence changed during decision")
        return task

    def snapshot(self, tid, actor, session, epoch):
        data = self.view_data(tid)
        with self.view(data) as view:
            postflight.take_snapshot(view, self.repo, tid, actor)
            snap = json.loads((view.task_dir(tid) / "start_snapshot.json").read_text())
        with self.db.tx(True) as c:
            task = self.unchanged(c, data, evidence=False)
            self.db.authority(c, task, actor, session, epoch)
            c.execute("INSERT INTO snapshots VALUES(?,?)", (tid, dump(snap)))
            self.db.write_task(c, task, actor, "snapshot")
        return snap

    def review_view(self, tid, actor, *, render=False, keep=False):
        data = self.view_data(tid)
        initial_status = self.git("status", "--porcelain=v1", "-z", "--untracked-files=all")
        manifest, blobs = self.seal(data["task"], keep=keep)
        key = digest(manifest)
        implementers = self.implementers(data["task"], data["evidence"])
        eligible = [e for e in data["evidence"] if e.get("input_contract") == key
                    and (e["attestation"] != "independent_review" or e["agent"] not in implementers)]
        with self.view(data, eligible) as view:
            ver = verify(view, self.repo, tid, actor, persist=False)
            post = postflight.postflight(view, self.repo, tid, actor, persist=False)
            body = None
            if render:
                result = handoff.generate(view, self.repo, tid, actor)
                if (result["verification"], result["postflight"]) != (ver["overall"], post["status"]):
                    raise HarnessError("handoff input changed during rendering")
                body = Path(result["path"]).read_text()
        second, _ = self.seal(data["task"])
        if key != digest(second):
            raise HarnessError("worktree inputs changed during decision")
        # 범위 밖의 변화도 이전 Postflight를 재사용해서 통과할 수 없게 확인한다.
        with self.view(data) as view:
            again = postflight.postflight(view, self.repo, tid, actor, persist=False)
        if (initial_status != self.git("status", "--porcelain=v1", "-z", "--untracked-files=all")
                or any(post.get(k) != again.get(k) for k in ("status", "findings", "changed", "head"))):
            raise HarnessError("postflight inputs changed during decision")
        return data, manifest, blobs, ver, post, body

    def transition(self, tid, actor, session, epoch, revision, state, note=""):
        prepared = self.review_view(tid, actor, keep=True) if state == "done" else None
        with self.db.tx(True) as c:
            task = self.unchanged(c, prepared[0]) if prepared else self.db.task(c, tid)
            self.worktree(task)
            if state not in ALLOWED_TRANSITIONS[task["state"]] or state == "blocked" and not note:
                raise HarnessError("invalid transition")
            if prepared:
                _, manifest, blobs, ver, post, _ = prepared
                if ver["overall"] != "VERIFIED" or post["status"] != "PASS":
                    raise HarnessError(f"done requires VERIFIED and PASS; found {ver['overall']}/{post['status']}")
                decision = uuid.uuid4().hex
                for art in blobs:
                    self.db.remember(c, art)
                c.execute("INSERT INTO decisions VALUES(?,?,?)",
                          (decision, tid, dump(dict(contract=digest(manifest), manifest=manifest,
                                                    verification=ver, postflight=post))))
                task["decision_id"] = decision
            self.db.authority(c, task, actor, session, epoch, revision)
            task["state"] = state
            if state == "blocked":
                task["blocked_reason"] = note
            return self.db.write_task(c, task, actor, "transition")

    def handoff(self, tid, actor, session, epoch):
        data, manifest, _, ver, post, body = self.review_view(tid, actor, render=True)
        hid = uuid.uuid4().hex
        with self.db.tx(True) as c:
            task = self.unchanged(c, data)
            self.db.authority(c, task, actor, session, epoch)
            meta = dict(handoff_id=hid, source_revision=task["revision"],
                        published_revision=task["revision"] + 1, contract=digest(manifest),
                        sha256=hashlib.sha256(body.encode()).hexdigest(), verification=ver["overall"],
                        postflight=post["status"], evidence_ids=[e["evidence_id"] for e in data["evidence"]],
                        evidence_seq=self.marker(c, tid))
            c.execute("INSERT INTO handoffs VALUES(?,?,?,?)", (hid, tid, body, dump(meta)))
            task.update(handoff_status="generated", handoff_id=hid, handoff_meta=meta)
            self.db.write_task(c, task, actor, "handoff")
        return meta

    def context(self, tid, level):
        with self.view(self.view_data(tid)) as view:
            return context.build(view, self.repo, tid, level, persist=False)

    def run(self, tid, actor, session, epoch, command):
        data = self.view_data(tid)
        task = data["task"]
        manifest, _ = self.seal(task)
        key = digest(manifest)
        run_id = uuid.uuid4().hex
        with self.db.tx(True) as c:
            current = self.unchanged(c, data, evidence=False)
            self.db.authority(c, current, actor, session, epoch)
            if current["state"] in TERMINAL_STATES:
                raise HarnessError("terminal task")
            if command not in [entry["id"] for entry in task.get("test_commands", [])]:
                raise HarnessError("undeclared test command")
            c.execute("INSERT INTO runs VALUES(?,?,?,?,?,?,?,?)",
                      (run_id, tid, data["generation"], session, epoch, task["revision"], key,
                       dump(dict(state="running", command=command, created_at=now_iso()))))
            self.db.event(c, tid, actor, "run_reserved", {"run_id": run_id})
        # 실제 명령은 새 SQLite 연결이나 쓰기 잠금을 보유하지 않는다.
        with self.view(data) as view:
            runner = Evidence(view, self.repo)
            rec = runner.run(tid, actor, command, session=session)
            rec["artifacts"] = [self.db.stage_blob(runner.resolve(a)) for a in rec["artifacts"]]
            rec.update(evidence_id=run_id, run_id=run_id, input_contract=key)
        try:
            after, _ = self.seal(task)
        except (HarnessError, OSError):
            after = None
        with self.db.tx(True) as c:
            current = self.db.task(c, tid)
            prior = payload(c.execute("SELECT payload FROM runs WHERE id=?", (run_id,)).fetchone())
            try:
                if not prior or prior["state"] != "running":
                    raise HarnessError("run is no longer pending")
                self.unchanged(c, data, evidence=False)
                self.db.authority(c, current, actor, session, epoch)
            except HarnessError:
                rec.update(status="ERROR", ownership_ok=False, note="authority or task revision changed during execution")
            if digest(after) != key:
                rec.update(scope_changed_during_run=True, status="ERROR", note="run input changed")
            for art in rec["artifacts"]:
                self.db.remember(c, art)
            c.execute("INSERT INTO evidence(task,id,payload,historical) VALUES(?,?,?,0)", (tid, run_id, dump(rec)))
            c.execute("UPDATE runs SET payload=? WHERE id=?", (dump(dict(state="recorded", command=command)), run_id))
            self.db.event(c, tid, actor, "evidence", {"run_id": run_id, "status": rec["status"]})
        return rec

    @staticmethod
    def implementers(task, evidence):
        return ({task["created_by"], task["owner"]}
                | {row["agent"] for row in task.get("owner_history", []) if row.get("role") != "reviewer"}
                | {row["agent"] for row in evidence if row["attestation"] == "harness_run"})

    def attach(self, tid, actor, session, epoch, paths, criteria, level, status, attestation,
               note, scope, basis):
        if attestation not in ("agent_claim", "independent_review"):
            raise HarnessError("unsupported attestation for SQLite candidate")
        if status not in ("PASS", "FAIL", "SKIP", "BLOCKED"):
            raise HarnessError("invalid evidence status")
        data = self.view_data(tid)
        task = data["task"]
        if set(criteria) - {row["id"] for row in task.get("criteria", [])}:
            raise HarnessError("unknown criterion")
        with self.view(data) as projected:
            rec = Evidence(projected, self.repo)._base(task, actor, "artifact", criteria, level, attestation, session)
        before, _ = self.seal(task)
        files = [isolated(path) for path in paths]
        arts = [self.db.stage_blob(path) for path in files if path.is_file()]
        if len(arts) != len(files):
            raise HarnessError("missing evidence artifact")
        contract, _ = self.seal(task)
        if digest(before) != digest(contract):
            raise HarnessError("evidence input changed during preparation")
        rec.update(artifacts=arts, status=status, note=note, ownership_ok=True, input_contract=digest(contract))
        with self.db.tx(True) as c:
            current = self.unchanged(c, data)
            if attestation == "independent_review":
                self.db.session(c, actor, session)
                if (actor not in current.get("reviewers", []) or actor in self.implementers(current, data["evidence"])
                        or not scope.strip() or not basis.strip()):
                    raise HarnessError("designated independent reviewer required")
                rec["independence"] = dict(ok=True, reviewer=actor, reviewer_session=session, scope=scope, basis=basis)
            else:
                self.db.authority(c, current, actor, session, epoch)
            for art in arts:
                self.db.remember(c, art)
            c.execute("INSERT INTO evidence(task,id,payload,historical) VALUES(?,?,?,0)",
                      (tid, rec["evidence_id"], dump(rec)))
            self.db.event(c, tid, actor, "evidence", {"id": rec["evidence_id"], "status": status})
        return rec

    def resume(self, tid):
        # DB 본문과 메타데이터를 읽은 뒤 재생성 가능한 버전별 캐시만 공개한다.
        with self.db.tx() as c:
            t = self.db.task(c, tid)
            hid = t.get("handoff_id")
            row = c.execute("SELECT body,payload FROM handoffs WHERE task=? AND id=?", (tid, hid)).fetchone()
            events = [json.loads(raw) for raw, in c.execute(
                "SELECT payload FROM events WHERE task=? ORDER BY seq DESC LIMIT 8", (tid,))]
        path = None
        if row:
            from hlib.common import atomic_write_text
            body, meta = row
            if hashlib.sha256(body.encode()).hexdigest() != json.loads(meta)["sha256"]:
                raise HarnessError("handoff checksum mismatch")
            path = self.db.root / "exports" / tid / (hid + ".md")
            atomic_write_text(path, body)
        return dict(task_id=tid, state=t["state"], owner=t.get("owner"), lease_active=self.db.active(t),
                    handoff=str(path) if path else None, next_steps=t.get("next_steps", []),
                    lease_epoch=t.get("lease_epoch"), lease_expires_at=t.get("lease_expires_at"),
                    open_issues=t.get("open_issues"), last_verification=t.get("last_verification"),
                    last_postflight=t.get("last_postflight"), recent_events=list(reversed(events)),
                    how_to_continue=["Approve a worktree binding if unknown; start a new session and explicitly take over."])

    def resource(self, action, *args, actor=None, session=None, **kwargs):
        # 자료 라벨·경로 검증은 M1.3을 재사용하고 DB에 목록이 바뀌지 않은 경우만 확정한다.
        with self.db.tx() as c:
            originals = [row[0] for row in c.execute("SELECT payload FROM resources ORDER BY id")]
        with tempfile.TemporaryDirectory(prefix="m14-resources-") as tmp:
            rr = ResourceRegistry(Path(tmp), self.repo)
            for raw in originals:
                row = json.loads(raw)
                if action == "check":
                    normalize_rel_paths([row["path"]], self.repo)
                rr._p(row["resource_id"]).write_text(raw)
            result = getattr(rr, action)(*args, **kwargs)
        if action not in ("search", "check"):
            with self.db.tx(True) as c:
                self.db.session(c, actor, session)
                if [row[0] for row in c.execute("SELECT payload FROM resources ORDER BY id")] != originals:
                    raise HarnessError("resource registry changed during preparation")
                c.execute("INSERT INTO resources VALUES(?,?) ON CONFLICT(id) DO UPDATE SET payload=excluded.payload",
                          (result["resource_id"], dump(result)))
        return result
