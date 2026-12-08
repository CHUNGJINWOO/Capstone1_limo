#!/usr/bin/env python3
"""[Claude-05 12-01] 시험 사본의 접촉 판정 도구 확인(실행 전). 사용: python3 -I verify_harness.py <사본 폴더>
이 파일 옆의 HARNESS_SHA256(sha256sum 형식)에 적힌 파일이 사본에서 같은 해시여야 하고, 드라이버에 옛 판정 식이 없어야 한다."""
import hashlib
import sys
from pathlib import Path

OLD = ('def footprint_separation', 'footprint_separation(', 'or 9) > 0.01', 'separation is None or', "'driven_path_clear_of_mapped_obstacles'", 'contact_judge.clear_ok')
NEED = ("d.check('obstacle_footprint_clear', contact_judge.check_ok(contact), contact)",
        "d.check('boxes_footprint_clear_whole_run', contact_judge.boxes_ok(results), final_boxes)",
        'and contact_judge.check_ok(contact),')


def problems(root, manifest):
    out = []
    try:
        entries = [l.split(None, 1) for l in Path(manifest).read_text().splitlines() if l.strip()]
    except OSError:
        return ['HARNESS_SHA256 없음: %s' % manifest]
    if not entries:
        return ['HARNESS_SHA256이 비어 있음']
    for want, name in entries:
        f = Path(root) / name.strip()
        if not f.is_file():
            out.append('파일 없음: %s' % name)
        elif hashlib.sha256(f.read_bytes()).hexdigest() != want:
            out.append('해시 다름: %s' % name)
    driver = Path(root) / 'tests/gazebo/automap_driver.py'
    text = driver.read_text(errors='replace') if driver.is_file() else ''
    out += ['옛 식이 남음: %s' % p for p in OLD if p in text]
    out += ['새 판정 호출 없음: %s' % p for p in NEED if p not in text]
    return out


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit('사용: verify_harness.py <사본 폴더>')
    found = problems(sys.argv[1], Path(__file__).resolve().parent / 'HARNESS_SHA256')
    for p in found:
        print('HARNESS_FAIL', p)
    print('HARNESS_OK' if not found else 'HARNESS_BLOCKED %d' % len(found))
    sys.exit(1 if found else 0)
