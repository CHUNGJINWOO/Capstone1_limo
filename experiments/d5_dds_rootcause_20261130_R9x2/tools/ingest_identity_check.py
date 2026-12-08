#!/usr/bin/env python3
"""시계 수신부의 런타임 신원 검사가 변형 환경에서 어떻게 판정하는지 본다(ROS 런타임 사용 → 공용 잠금·iso_run 안에서).
사용: variant_env.sh <sys|r1> python3 -s -B ingest_identity_check.py <clock_ingest_node 경로>
출력(JSON 한 줄): {"variant","binary","verdict": VERIFIED:<set>|REFUSED:<사유>|UNKNOWN, "rc", "stderr_tail"}
수신부는 socketpair의 한쪽 끝(--fd)만 받는다. 3 s 뒤 SIGINT로 내린다. 보안은 끈다(신원 검사는 보안과 무관하게 노드 생성 직후 실행된다).
"""
import json
import os
import re
import signal
import socket
import subprocess
import sys
import time

binary = sys.argv[1]
a, b = socket.socketpair(socket.AF_UNIX, socket.SOCK_STREAM)
env = dict(os.environ, ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID=os.environ.get('D5_REPRO_DOMAIN', '197'), ROS_SECURITY_ENABLE='false')
p = subprocess.Popen([binary, '--fd=%d' % a.fileno(), '--clock-qos=reliable'], env=env, pass_fds=(a.fileno(),),
                     stderr=subprocess.PIPE, start_new_session=True)
a.close()
time.sleep(3.0)
if p.poll() is None:
    p.send_signal(signal.SIGINT)
try:
    rc = p.wait(timeout=10)
except subprocess.TimeoutExpired:
    p.kill()
    rc = 'TIMEOUT'
err = p.stderr.read().decode(errors='replace')
m = re.search(r'runtime identity verified.*?(?:set=(\S+))?\s*$', err, re.M)
f = re.search(r'RUNTIME_IDENTITY:(\S+)', err)
verdict = ('VERIFIED:%s' % (m.group(1) or 'legacy-message')) if m else ('REFUSED:%s' % f.group(1) if f else 'UNKNOWN')
print(json.dumps({'variant': os.environ.get('D5_VARIANT'), 'binary': binary.split('/build_iso/')[-1].split('/experiments/')[-1][:60],
                  'verdict': verdict, 'rc': rc, 'stderr_tail': err[-160:]}))
