#!/usr/bin/env python3
"""[Claude-04] 접촉·지도 정합 판정 문장 검색(읽기 전용). md·txt만, 내용이 같은 사본은 한 건으로 묶는다."""
import hashlib, json, os, re, sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
SKIP = {'build', 'install', 'log', 'node_modules', '.git', '__pycache__', 'records_audit_20261201'}
CONTACT = re.compile(r'접촉\s*\*{0,2}(0|없|[0-9]+\s*/\s*[0-9]+|[0-9]+\s*(회|건))|비접촉|무접촉|충돌\s*\*{0,2}(0|없)|boxes_footprint_clear|obstacle_not_touched|driven_path_clear|no[ _-]contact|contact.{0,20}PASS', re.I)
MAPT = re.compile(r'정합|SAVE_OK|BASELINE_(OK|WEAK)|map_resume_verify|hit[_ ]?fraction|CLI SAVE|(지도|맵|map).{0,40}(PASS|일치|통과|VERIFIED)|(PASS|통과).{0,40}(지도|맵)', re.I)
VERDICT = re.compile(r'PASS|통과|일치|SAVE_OK|VERIFIED|성공|확인|[0-9]+\s*/\s*[0-9]+|0\.[0-9]{2}|접촉|충돌', re.I)

def walk():
    for base in ('experiments', 'docs', '.'):
        top = ROOT / base
        for d, dirs, files in os.walk(top):
            dirs[:] = [] if base == '.' else [x for x in dirs if x not in SKIP]
            for f in files:
                if f.endswith(('.md', '.txt')):
                    p = Path(d) / f
                    try:
                        if not p.is_symlink() and p.stat().st_size < 2_000_000:
                            yield p
                    except OSError:
                        pass

seen, out = {}, []
for p in walk():
    try:
        b = p.read_bytes()
        text = b.decode('utf-8')
    except (OSError, UnicodeDecodeError):
        continue
    h = hashlib.sha256(b).hexdigest()
    rel = str(p.relative_to(ROOT))
    if h in seen:
        seen[h]['copies'].append(rel)
        continue
    c, m = [], []
    for n, line in enumerate(text.splitlines(), 1):
        if CONTACT.search(line):
            c.append((n, line.strip()))
        if MAPT.search(line) and VERDICT.search(line):
            m.append((n, line.strip()))
    rec = {'sha': h[:12], 'mtime': p.stat().st_mtime, 'copies': [rel], 'contact': c, 'map': m}
    seen[h] = rec

recs = [r for r in seen.values() if r['contact'] or r['map']]
for r in recs:
    r['copies'].sort(key=lambda s: (s.count('/'), 'candidate' in s or '/cand' in s or 'vrun' in s or 'counter' in s, len(s), s))
recs.sort(key=lambda r: r['copies'][0])
Path(__file__).with_name('claims_raw.json').write_text(json.dumps(recs, ensure_ascii=False, indent=1))
print('files scanned(unique)', len(seen), '| with contact lines', sum(bool(r['contact']) for r in recs), '| with map lines', sum(bool(r['map']) for r in recs))
for r in recs:
    print('%4d %4d %s %s%s' % (len(r['contact']), len(r['map']), r['sha'], r['copies'][0], ' (+%d)' % (len(r['copies']) - 1) if len(r['copies']) > 1 else ''))
