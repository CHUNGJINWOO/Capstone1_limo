"""[D6 2026-11-30 Claude-03] 명령서 정합성 검사(읽기 전용): 코드 블록 bash 문법(bash -n), 묶음·도구·실행 사본 경로의 실제 존재, 옛 묶음 이름 잔존.
명령을 실행하지 않는다(ssh·sudo·scp 포함). 사용: python3 -I tests/check_runbook.py <명령서.md> <묶음 이름>"""
import re, subprocess, sys
from pathlib import Path
md, bundle = Path(sys.argv[1]), sys.argv[2]
N4 = Path(__file__).resolve().parents[1]; REPO = N4.parents[1]; B = N4 / 'deploy' / bundle
s = md.read_text(); bad = []; n = 0
for i, blk in enumerate(re.findall(r'```bash\n(.*?)```', s, re.S)):
    n += 1
    code = re.sub(r'<[^<>\n]*[가-힣][^<>\n]*>', 'PLACEHOLDER', blk)       # 한글 자리표시(<위 XML> 등)는 치환 뒤 문법만 본다
    r = subprocess.run(['bash', '-n'], input=code, text=True, capture_output=True)
    if r.returncode:
        bad.append('bash 문법 블록 %d: %s | %s' % (i + 1, r.stderr.strip()[:160], blk.strip().splitlines()[0][:100]))
for m in sorted(set(re.findall(r'edge_bundle_\d{8}[a-z]', s))):
    if m != bundle:
        bad.append('다른 묶음 이름: ' + m)
rels = set(re.findall(r'edge_bundle_\d{8}[a-z]/((?:nodrive|py|install_close|install_codec|src)/[\w./-]+)', s)) | set(re.findall(r'\$B/((?:nodrive|py|install_close|install_codec)/[\w./-]+)', s))
rels |= {'nodrive/tools/' + x for x in re.findall(r'\$B/([\w-]+\.(?:sh|py))', s)}
for rel in sorted(rels):
    if not (B / rel.rstrip('.')).exists():
        bad.append('묶음에 없음: ' + rel)
for p in sorted(set(re.findall(r'~/school/2026-2/Capstone1_limo/(experiments/[\w./-]+)', s))):
    if not (REPO / p.rstrip('.')).exists():
        bad.append('노트북에 없음: ' + p)
for f in sorted(p.name for p in (N4 / 'tools').iterdir() if p.is_file()):
    q = B / 'nodrive/tools' / f
    if q.exists() and q.read_bytes() != (N4 / 'tools' / f).read_bytes():
        bad.append('묶음과 도구 내용이 다름: ' + f)
for f, rel in (('launch/d5_edge_nodrive.launch.py', 'nodrive/launch/d5_edge_nodrive.launch.py'), ('config/edge_gate_nodrive.yaml', 'nodrive/config/edge_gate_nodrive.yaml'),
               ('clock/chrony_limo_d6.conf', 'nodrive/clock/chrony_limo_d6.conf')):
    if (N4 / f).read_bytes() != (B / rel).read_bytes():
        bad.append('묶음과 다름: ' + f)
print('blocks=%d bundle_paths=%d problems=%d' % (n, len(rels), len(bad)))
for b in bad:
    print('PROBLEM', b)
print('RESULT', 'RUNBOOK_CONSISTENT' if not bad else 'RUNBOOK_INCONSISTENT')
sys.exit(1 if bad else 0)
