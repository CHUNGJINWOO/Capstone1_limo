"""[d45/12-05] guard.py 의 고정 마감(12-05 06:30)이 지나서, 파일을 고치지 않고 이번 실행의 마감만 바꿔 d45 스크립트를 돌린다.

메모리·GPU 온도·디스크·swap 감시는 guard.py 그대로 적용된다.
사용: D45_MINUTES=30 python run_with_deadline.py <스크립트.py> [인자...]
"""
import os
import runpy
import sys
import time

import guard

guard.DEADLINE = time.time() + 60 * float(os.environ.get('D45_MINUTES', '30'))
script = sys.argv[1]
sys.argv = sys.argv[1:]
runpy.run_path(script, run_name='__main__')
