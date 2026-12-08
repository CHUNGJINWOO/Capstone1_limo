"""[D8 제출 r3] S1(지도 승인 경계), S37(S1 위의 S3~S7 누적), V(방문자 취소), G(게이트 S2all)와 시험 트리를 새 폴더에 만든다.

S1 = V3e + 아래 지정 블록, S37 = S1 → 최종 후보(guide.py 제외) 차이, V = V3e → guide.py. S1+S37+V가 후보와 같아야 한다.
G는 submit/r2/S2all2_merged의 패치를 옮긴다. 동결본은 읽기만 한다. 사용: build_final.py <V3e> <D8> <새 출력 폴더>
"""
import difflib
import shutil
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from split_patches import blocks, changed  # noqa: E402

S = 'candidate/fleet_control/server/fleet_server/'
GATE, PANEL, SERVICE, GUIDE = S + 'distributed_gate.py', S + 'static/distributed_ops_panel.js', S + 'service.py', S + 'guide.py'
S1_FILES = {S + 'safety.py': 'all', S + 'mapping.py': 'all', S + 'navigation.py': 'all', S + 'map_apply.py': 'all',
            SERVICE: [0], PANEL: [0, 1, 2, 5], GATE: [2, 3, 4, 7, 9, 10, 11, 14]}


def render(base, new, rel, which):
    a, b, ops = blocks(base, new, rel)
    wanted = set(range(len(ops))) if which == 'all' else set(which)
    assert wanted <= set(range(len(ops))), (rel, which)
    out, at = [], 0
    for i, (_, i1, i2, j1, j2) in enumerate(ops):
        if i in wanted:
            body = b[j1:j2]
            if rel == GATE and i == 2:                       # SAVE 상수는 S37(분산 저장)
                body = [l for l in body if not l.startswith('SAVE_')]
            out += a[at:i1] + body
            at = i2
    return ''.join(out + a[at:])


def diff(a, b, rel):
    return ''.join(difflib.unified_diff(a.splitlines(True), b.splitlines(True), 'a/' + rel, 'b/' + rel))


def main():
    base, new, out = (Path(x).resolve() for x in sys.argv[1:4])
    out.mkdir(parents=True, exist_ok=False)
    s1 = {rel: render(base, new, rel, which) for rel, which in S1_FILES.items()}
    final = {rel: (new / rel).read_text() for rel in changed(base, new)}
    start = lambda rel: (base / rel).read_text()
    patches = {
        'S1': ''.join(diff(start(r), t, r) for r, t in sorted(s1.items())),
        'S37': ''.join(diff(s1.get(r, start(r)), t, r) for r, t in sorted(final.items()) if r != GUIDE and t != s1.get(r, start(r))),
        'V': diff(start(GUIDE), final[GUIDE], GUIDE),
    }

    def tree(name, files):
        d = out / name / 'tree'
        for sub, source in (('candidate', base), ('tests', base), ('webtests', new)):
            shutil.copytree(source / sub, d / sub, ignore=shutil.ignore_patterns('__pycache__', '*.pyc'), copy_function=shutil.copyfile)
        (d / 'webtests/run.sh').chmod(0o755)
        for rel, text in files.items():
            (d / rel).write_text(text)

    tree('before', {})
    tree('S1', s1)
    tree('S37', {r: t for r, t in final.items() if r != GUIDE})
    tree('V', {GUIDE: final[GUIDE]})
    for name, text in patches.items():
        (out / name).mkdir(exist_ok=True)
        (out / name / (name + '.patch')).write_text(text)
    gate = new / 'submit/r2/S2all2_merged'
    shutil.copytree(gate / 'tree', out / 'G/tree', copy_function=shutil.copyfile)
    shutil.copyfile(gate / 'S2all.patch', out / 'G/S2all.patch'); shutil.copyfile(gate / 'test_s2all.py', out / 'G/test_s2all.py')
    # 합성 확인: 최종 트리 파일 = S37 트리 + V의 guide.py
    combined = {r: (out / 'S37/tree' / r).read_text() for r in final if r != GUIDE}
    combined[GUIDE] = (out / 'V/tree' / GUIDE).read_text()
    assert combined == final, 'S1+S37+V differs from candidate'
    for name, text in patches.items():
        print(name, text.count('\n'), 'lines')
    print('S1_S37_V_EQUALS_CANDIDATE')


if __name__ == '__main__':
    main()
