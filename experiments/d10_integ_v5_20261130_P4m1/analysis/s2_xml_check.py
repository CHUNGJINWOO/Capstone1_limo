"""오프라인 확인(ROS 없음): 실험 조건 사이의 DDS 프로파일 차이가 공지 주기 요소 하나뿐인지 본다.
사용: s2_xml_check.py <새 임시 폴더>. 대조(3000)는 변수를 지정하지 않은 f4와 같은 생성 결과다."""
import os
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
F4 = ROOT.parent / 'd5_p0fix_v1_20261129_M3t7'
work = Path(sys.argv[1])
ELEMENT = re.compile(r'<discovery_config><leaseAnnouncement><sec>(\d+)</sec><nanosec>(\d+)</nanosec></leaseAnnouncement></discovery_config>')


def make(script, name, ms=None):
    env = {'PATH': '/usr/bin:/bin', 'LINK_UNLIMITED': '/mock_cam/depth/image_raw,/camera/depth/points'}
    if ms:
        env['LINK_ANNOUNCE_MS'] = str(ms)
    out = work / name
    p = subprocess.run([sys.executable, '-I', str(script), str(out), '1200', '0', '10.77.0.1', '10.77.0.2'], env=env, capture_output=True, text=True)
    return p.returncode, out.read_text() if out.exists() else ''


ok = True
rc, f4 = make(F4 / 'security/static_peer_xml.py', 'f4.xml')
rc2, control = make(ROOT / 'security/static_peer_xml.py', 'control.xml')
same = rc == rc2 == 0 and f4 == control
print('control_identical_to_f4', same)
ok &= same
for ms in (1000, 500, 250):
    rc, text = make(ROOT / 'security/static_peer_xml.py', 'p%d.xml' % ms, ms)
    m = ELEMENT.search(text)
    good = rc == 0 and bool(m) and int(m.group(1)) * 1000 + int(m.group(2)) // 1000000 == ms and ELEMENT.sub('', text) == control
    print('announce_%d only_difference_is_lease_announcement %s' % (ms, good))
    ok &= good
for ms in (99, 10001):
    rc, _ = make(ROOT / 'security/static_peer_xml.py', 'bad%d.xml' % ms, ms)
    print('out_of_range_%d refused %s' % (ms, rc != 0))
    ok &= rc != 0
sys.exit(0 if ok else 1)
