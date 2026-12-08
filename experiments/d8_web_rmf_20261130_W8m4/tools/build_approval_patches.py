"""[지도 승인] approval/base(= 시작 시점의 V4)와 approval/work의 차이를 V4 루트용 -p1 패치로 나눠 새 폴더에 쓰고, 사본에 적용해 확인한다.

사용: build_approval_patches.py <V4> <D8> <새 출력 폴더 이름> <임시 폴더(비어 있는 새 폴더)>. 파일을 지우지 않는다.
"""
import difflib
import hashlib
import shutil
import subprocess
import sys
from pathlib import Path

v4, d8, name, tmp = Path(sys.argv[1]).resolve(), Path(sys.argv[2]).resolve(), sys.argv[3], Path(sys.argv[4]).resolve()
base, work, out = d8 / 'approval/base', d8 / 'approval/work', d8 / 'submit' / name
S = 'candidate/fleet_control/server/fleet_server/'
GROUPS = [('1_server.patch', [S + n for n in ('map_approval.py', 'safety.py', 'map_apply.py', 'distributed_gate.py', 'guide.py')]),
          ('2_api_ui.patch', [S + n for n in ('http_api.py', 'static/registry_upload.js')]),
          ('3_panel.patch', [S + 'static/distributed_ops_panel.js']),
          ('4_tests.patch', None)]
sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
listing = lambda root: {str(p.relative_to(root)): p for sub in ('candidate', 'tests', 'webtests') for p in (root / sub).rglob('*')
                        if p.is_file() and '__pycache__' not in p.parts}
old, new = listing(base), listing(work)
changed = sorted(r for r in set(old) | set(new) if r not in old or r not in new or sha(old[r]) != sha(new[r]))
assert all(r in new for r in changed), 'a file was removed'
product = [r for _, files in GROUPS[:3] for r in files]
tests = [r for r in changed if r not in product]
assert all('/tests/' in r or r.startswith(('tests/', 'webtests/')) for r in tests), tests
moved = [r for r in changed if r in old and sha(v4 / r) != sha(old[r])] + [r for r in changed if r not in old and (v4 / r).exists()]
assert not moved, ('V4 changed since the base snapshot', moved)
out.mkdir(parents=True, exist_ok=False)
text = lambda p: p.read_text().splitlines(True) if p is not None else []
for patch, files in GROUPS:
    files = tests if files is None else [r for r in files if r in changed]
    body = ''.join(''.join(difflib.unified_diff(text(old.get(r)), text(new[r]), ('a/' + r) if r in old else '/dev/null', 'b/' + r)) for r in files)
    (out / patch).write_text(body)
(out / 'base_v4.sha256').write_text(''.join(f'{sha(v4 / r)}  {r}\n' for r in changed if r in old))
assert not any(tmp.iterdir()), 'temporary folder must be empty'
for r in changed:
    if r in old:
        (tmp / r).parent.mkdir(parents=True, exist_ok=True); shutil.copyfile(v4 / r, tmp / r)
for patch, _ in GROUPS:
    p = subprocess.run(['patch', '-p1', '--fuzz=0', '--no-backup-if-mismatch', '-i', str(out / patch)], cwd=tmp, capture_output=True, text=True)
    assert p.returncode == 0 and 'offset' not in p.stdout, p.stdout + p.stderr
    print(patch, sha(out / patch)[:12], (out / patch).read_text().count('\n'), 'lines')
assert all(sha(tmp / r) == sha(new[r]) for r in changed), 'applied result differs from the work copy'
print('applied copy equals work copy;', len(changed), 'files')
