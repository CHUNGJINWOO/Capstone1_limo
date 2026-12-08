#!/usr/bin/env python3
"""개선 맵핑 설정 생성. cand/make_config.py(12-03 A·B 후보 생성기)를 그대로 쓰고 치환 하나를 더한다.
사용: make_config.py <원본 묶음> <출력 config 폴더> <BT 폴더(yaml 에 적을 절대경로)>

학습 메모
  * Humble collision_monitor 는 정지 출력(0)을 stop_pub_timeout 동안만 내고 그 뒤에는 아무것도 내지 않는다.
    회전 탈출 노드는 그 출력에 맞춰 동작하므로 2 s 뒤 탈출이 끊겼다. 값을 크게 해 '입력이 오는 동안 0 을 계속' 내게 한다.
    입력이 없거나 collision_monitor 가 죽으면 여전히 아무것도 나가지 않는다(닫는 방향). 탈출 지속 시간은 노드의 한도가 제한한다.
"""
import subprocess
import sys
from pathlib import Path

H = Path(__file__).resolve().parent
src, out, bt = sys.argv[1], Path(sys.argv[2]), sys.argv[3]
for name in ('nav2_light_explore_A.yaml', 'explore_A.yaml', 'explore_B.yaml', 'nav2_light_improved.yaml'):
    if (out / name).exists():
        raise SystemExit('이미 있음: %s' % (out / name))
subprocess.run([sys.executable, '-I', str(H / 'cand' / 'make_config.py'), src, str(out), bt], check=True)
text = (out / 'nav2_light_explore_A.yaml').read_text()
assert text.count('stop_pub_timeout: 2.0') == 1
(out / 'nav2_light_improved.yaml').write_text(text.replace('stop_pub_timeout: 2.0', 'stop_pub_timeout: 3600.0'))
