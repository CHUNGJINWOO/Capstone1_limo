"""[D8 제출 준비] V3e 대비 후보의 변경 블록을 나열하고, 지정한 블록만 적용한 패치를 만든다. 동결본은 읽기만 한다.

사용: split_patches.py list <V3e> <후보 폴더>                    # 블록 번호·위치·앞 줄 미리보기
      split_patches.py build <V3e> <후보 폴더> <계획 json> <제출 폴더 루트>
계획: {"S1": {"files": {"candidate/...": [블록 번호, ...] 또는 "all"}}, ...}. 블록은 어느 한 묶음에만 속해야 하며 남으면 실패한다.
"""
import difflib
import hashlib
import json
import sys
from pathlib import Path


def changed(base, new):
    out = []
    for p in sorted((new / 'candidate').rglob('*')):
        if p.is_file() and '__pycache__' not in p.parts:
            rel = p.relative_to(new).as_posix()
            if not (base / rel).exists() or (base / rel).read_bytes() != p.read_bytes():
                out.append(rel)
    return out


def blocks(base, new, rel):
    a = (base / rel).read_text().splitlines(True)
    b = (new / rel).read_text().splitlines(True)
    ops = [o for o in difflib.SequenceMatcher(None, a, b, autojunk=False).get_opcodes() if o[0] != 'equal']
    return a, b, ops


def build_text(a, b, ops, wanted):
    out, at = [], 0
    for i, (_, i1, i2, j1, j2) in enumerate(ops):
        if i in wanted:
            out += a[at:i1] + b[j1:j2]
            at = i2
    return out + a[at:]


def main():
    mode, base, new = sys.argv[1], Path(sys.argv[2]), Path(sys.argv[3])
    if mode == 'list':
        for rel in changed(base, new):
            a, b, ops = blocks(base, new, rel)
            print('==', rel)
            for i, (tag, i1, i2, j1, j2) in enumerate(ops):
                first = next((x.strip() for x in b[j1:j2] if x.strip()), '(삭제) ' + (a[i1].strip() if i1 < len(a) else ''))
                print('  [%d] %s base %d-%d new %d-%d | %s' % (i, tag[:3], i1 + 1, i2, j1 + 1, j2, first[:110]))
        return 0
    plan, root = json.loads(Path(sys.argv[4]).read_text()), Path(sys.argv[5])
    used = {}
    for name, spec in plan.items():
        patch, files = [], {}
        for rel, which in spec['files'].items():
            a, b, ops = blocks(base, new, rel)
            wanted = set(range(len(ops))) if which == 'all' else set(which)
            assert wanted <= set(range(len(ops))), (name, rel, which)
            overlap = wanted & used.setdefault(rel, set())
            assert not overlap, (name, rel, overlap)
            used[rel] |= wanted
            text = build_text(a, b, ops, wanted)
            patch += difflib.unified_diff(a, text, 'a/' + rel, 'b/' + rel)
            files[rel] = {'base': hashlib.sha256(''.join(a).encode()).hexdigest(),
                          'new': hashlib.sha256(''.join(text).encode()).hexdigest()}
        d = root / name
        d.mkdir(parents=True, exist_ok=True)
        with open(d / (name.split('_')[0] + '.patch'), 'x') as f:
            f.write(''.join(patch))
        with open(d / 'files.json', 'x') as f:
            json.dump(files, f, indent=1)
        print(name, len(files), 'files')
    missing = {rel: sorted(set(range(len(blocks(base, new, rel)[2]))) - used.get(rel, set())) for rel in changed(base, new)}
    missing = {k: v for k, v in missing.items() if v}
    assert not missing, ('unassigned', missing)
    print('all blocks assigned')
    return 0


if __name__ == '__main__':
    sys.exit(main())
