"""[D8 제출 준비] 후보(V3e 대비 전체 변경)를 단계별 제출로 나눈다. 동결본은 읽기만 한다. 새 폴더만 만든다.

순서: S1 → S3 → S5 → S4 → S6 → S7 (S2는 게이트 패치로 별도). 각 단계 폴더:
  <S>.patch     V3e candidate/ 대비 **누적** 패치(앞 단계 포함, 접수 검사기용)
  stacked.patch 바로 앞 단계 대비 증분(새 통합 사본에 하나씩 적용할 때)
  tree/         V3e 사본에 누적 패치를 적용한 시험 트리(candidate/ tests/ webtests/)
  files.json    파일별 V3e 해시와 새 해시
마지막 단계의 트리가 후보와 바이트까지 같아야 한다.
사용: python3 -I -B tools/build_submissions.py <V3e 폴더> <D8 폴더> <새 출력 폴더>
"""
import difflib
import hashlib
import json
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from split_patches import blocks, build_text, changed  # noqa: E402

FC = 'candidate/fleet_control/'
S = FC + 'server/fleet_server/'
GATE, MAPAPPLY, SAFETY, HTTP = S + 'distributed_gate.py', S + 'map_apply.py', S + 'safety.py', S + 'http_api.py'
PANEL, APP, HELPERS, CSS = (S + 'static/' + n for n in ('distributed_ops_panel.js', 'app.js', 'state_helpers.js', 'style.css'))
ADAPTER = FC + 'agent/limo_robot_agent/limo_robot_agent/distributed_adapter.py'
RUNNER = FC + 'rmf_adapter/limo_rmf_adapter/runner.py'
SERVICE = S + 'service.py'
ORDER = (('S1', 'S1_map_boundary'), ('S1b', 'S1b_agent_live_type'), ('S3', 'S3_resume_conditions'), ('S5', 'S5_op_attribution'), ('S4', 'S4_distributed_save'),
         ('S6', 'S6_ui_status'), ('S7', 'S7_goal_retry_rmf_bid'))


def between(text, start, end):
    """text에서 start로 시작해 end 직전까지(각 표식은 정확히 한 번)."""
    assert text.count(start) == 1 and text.count(end) >= 1, (start, end)
    i = text.index(start)
    return text[i:text.index(end, i)]


def replace_one(text, old, new):
    assert text.count(old) == 1, old[:80]
    return text.replace(old, new)


def block_text(base, new, rel, index):
    a, b, ops = blocks(base, new, rel)
    _, _, _, j1, j2 = ops[index]
    return ''.join(b[j1:j2])


def plan(base, new):
    """{단계: {파일: {블록 번호: None(전체) 또는 부분 문자열}, 또는 '__text__': 파일 전체}} (단계마다의 증가분)."""
    def part(rel, i, keep_lines=None, drop=None):
        text = block_text(base, new, rel, i)
        if keep_lines is not None:
            lines = text.splitlines(True)
            return ''.join(l for l in lines if keep_lines(l))
        return replace_one(text, drop, '')

    gate4 = block_text(base, new, GATE, 4)
    p = {}
    p['S1'] = {
        MAPAPPLY: {i: None for i in range(len(blocks(base, new, MAPAPPLY)[2]))},
        SAFETY: {0: None}, SERVICE: {0: None},
        GATE: {2: part(GATE, 2, keep_lines=lambda l: not l.startswith('SAVE_')), 3: None,
               4: gate4[:gate4.index('    def mapping_state_block')], 6: None, 7: None, 8: None},
        PANEL: {0: None, 1: None, 2: None, 5: None},
    }
    adapter_new = (new / ADAPTER).read_text()
    live_new = block_text(base, new, ADAPTER, 3)
    a_base, _, a_ops = blocks(base, new, ADAPTER)
    live_old = ''.join(a_base[a_ops[3][1]:a_ops[3][2]])
    live_only = replace_one((base / ADAPTER).read_text(), live_old, live_new)
    p['S1b'] = {ADAPTER: {'__text__': live_only}}
    p['S3'] = {GATE: {4: None, 5: None, 11: part(GATE, 11, keep_lines=lambda l: '_save_target' not in l)}, PANEL: {3: None, 6: None}}

    text = live_only
    text = replace_one(text, 'import time\n\nimport rclpy\n', 'import time\nfrom pathlib import Path\n\nimport rclpy\n')
    helper = between(adapter_new, 'def op_rejection(item, ev):', 'def read_saved_map(')
    done = "MAPPING_DONE = {'mapping_start': 'RUNNING', 'mapping_resume': 'RUNNING', 'mapping_pause': 'PAUSED', 'mapping_stop': 'STOPPED'}\n"
    text = replace_one(text, done, done + 'OP_TIMEOUT_S = 25.0\n\n\n' + helper)
    text = replace_one(text, """            self.ops.append({'op': op, 'ack': ack, 'since': time.monotonic(), 'events': len(self.events)})
""", """            self.ops.append({'op': op, 'ack': ack, 'since': time.monotonic(), 'events': len(self.events), 'name': p.get('name')})
""")
    text = replace_one(text, """                    if ev.get('type') in ('arm_rejected', 'mapping_rejected', 'localization_rejected', 'save_rejected'):
                        failed = ev.get('code')
                    if op == 'save' and ev.get('type') == 'save_result':
""", """                    failed = op_rejection(item, ev) or failed
                    if (op == 'save' and ev.get('type') == 'save_result'
                            and Path(str(ev.get('path'))).name == item.get('name')):
""")
    text = replace_one(text, "                elif failed or now - item['since'] > 25:\n",
                       "                elif failed or now - item['since'] > OP_TIMEOUT_S:\n")
    p['S5'] = {ADAPTER: {'__text__': text}}

    p['S4'] = {
        GATE: {0: None, 1: None, 2: None, 9: None, 10: None, 11: None, 12: None, 13: None},
        HTTP: {0: None},
        ADAPTER: {'__text__': adapter_new},
        APP: {5: None},
        PANEL: {7: None, 8: None, 11: None, 12: None,
                9: replace_one(replace_one(block_text(base, new, PANEL, 9),
                               """    const rows = el('ul', null, 'small'); rows.id = 'distStatusRows';
    const stages = el('ul', null, 'small'); stages.id = 'distMapStages';
""", ''), "host.append(title, motion, rows, why, stopNotice, evidenceNote, evidenceList, mapping, row, name, saveNote, place, savedState, stages, savedRow, savedHelp, log);",
                    "host.append(title, motion, why, stopNotice, evidenceNote, evidenceList, mapping, row, name, saveNote, place, savedState, savedRow, savedHelp, log);"),
                13: replace_one(block_text(base, new, PANEL, 13), 'saveTarget, statusRows, mapStages,', 'saveTarget,')},
    }
    p['S6'] = {PANEL: {4: None, 9: None, 10: None, 13: None}, APP: {2: None, 3: None, 4: None, 11: None, 12: None},
               HELPERS: {0: None, 1: None}, CSS: {0: None}}
    p['S7'] = {APP: {i: None for i in (0, 1, 6, 7, 8, 9, 10)}, HELPERS: {2: None, 3: None}, RUNNER: {0: None, 1: None}}
    return p


def render(base, new, rel, state):
    if '__text__' in state:
        return state['__text__']
    a, b, ops = blocks(base, new, rel)
    out, at = [], 0
    for i, (_, i1, i2, j1, j2) in enumerate(ops):
        if i in state:
            out += a[at:i1] + (b[j1:j2] if state[i] is None else state[i].splitlines(True))
            at = i2
    return ''.join(out + a[at:])


def diff(a, b, rel):
    return ''.join(difflib.unified_diff(a.splitlines(True), b.splitlines(True), 'a/' + rel, 'b/' + rel))


def main():
    base, new, out = (Path(x).resolve() for x in sys.argv[1:4])
    out.mkdir(parents=True, exist_ok=False)
    steps, cumulative, previous = plan(base, new), {}, {}
    sha = lambda t: hashlib.sha256(t.encode()).hexdigest()
    for key, folder in ORDER:
        for rel, state in steps[key].items():
            merged = dict(cumulative.get(rel, {}))
            if '__text__' in state:
                merged = dict(state)
            else:
                merged.update(state)
            cumulative[rel] = merged
        texts = {rel: render(base, new, rel, state) for rel, state in cumulative.items()}
        d = out / folder
        d.mkdir()
        full = ''.join(diff((base / rel).read_text(), texts[rel], rel) for rel in sorted(texts))
        step = ''.join(diff(previous.get(rel, (base / rel).read_text()), texts[rel], rel) for rel in sorted(texts))
        (d / (key + '.patch')).write_text(full)
        (d / 'stacked.patch').write_text(step)
        (d / 'files.json').write_text(json.dumps({rel: {'base': sha((base / rel).read_text()), 'new': sha(t)}
                                                  for rel, t in sorted(texts.items()) if t != (base / rel).read_text()}, indent=1))
        tree = d / 'tree'
        for sub, source in (('candidate', base), ('tests', base), ('webtests', new)):
            shutil.copytree(source / sub, tree / sub, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'), copy_function=shutil.copyfile)
        (tree / 'webtests/run.sh').chmod(0o755)
        for rel, t in texts.items():
            (tree / rel).write_text(t)
        previous = texts
        print(folder, len(texts), 'files', full.count('\n'), 'patch lines', step.count('\n'), 'stacked lines')
    mismatch = [rel for rel in changed(base, new) if previous.get(rel) != (new / rel).read_text()]
    assert not mismatch, ('last step differs from candidate', mismatch)
    print('LAST_STEP_EQUALS_CANDIDATE')


if __name__ == '__main__':
    main()
