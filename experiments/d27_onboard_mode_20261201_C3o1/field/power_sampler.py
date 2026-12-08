#!/usr/bin/env python3
"""갑작스러운 전원 차단의 직전 상태를 남기는 계측기(읽기 전용). 사용: power_sampler.py <새 파일> <초>

학습 메모: 전원이 끊기면 디스크에 아직 안 쓴 내용은 사라진다. 한 줄마다 fsync 해서 마지막 순간까지 남긴다.
온도·부하·메모리·USB 장치 목록·새 커널 메시지만 읽는다. 장치를 열거나 설정을 바꾸지 않는다.
"""
import glob
import json
import os
import select
import subprocess
import sys
import time

out, secs = sys.argv[1], float(sys.argv[2])


def read(p):
    try:
        with open(p) as f:
            return f.read().strip()
    except OSError:
        return None


f = open(out, 'x')
k = subprocess.Popen(['journalctl', '-k', '-f', '-n', '0', '-o', 'short-monotonic', '--no-pager'], stdout=subprocess.PIPE)
os.set_blocking(k.stdout.fileno(), False)
end, prev_usb, buf = time.monotonic() + secs, None, b''


def emit(o):
    f.write(json.dumps(o) + '\n')
    f.flush()
    os.fsync(f.fileno())


try:
    emit({'event': 'start', 'boot_id': read('/proc/sys/kernel/random/boot_id'), 'wall': time.time()})
    while time.monotonic() < end:
        usb = sorted(os.path.basename(d) + '=' + read(d + '/idVendor') + ':' + read(d + '/idProduct')
                     for d in glob.glob('/sys/bus/usb/devices/*') if os.path.exists(d + '/idVendor'))
        s = {'t': round(time.time(), 3), 'load': os.getloadavg()[0],
             'temp': {read(z + '/type'): read(z + '/temp') for z in glob.glob('/sys/class/thermal/thermal_zone*')},
             'tty': sorted(glob.glob('/dev/ttyUSB*')), 'n_usb': len(usb),
             'mem_avail_kb': next(int(l.split()[1]) for l in open('/proc/meminfo') if l.startswith('MemAvailable'))}
        if usb != prev_usb:
            s['usb'], prev_usb = usb, usb
        if select.select([k.stdout], [], [], 0)[0]:
            buf = k.stdout.read() or b''
            if buf:
                s['kernel'] = buf.decode(errors='replace').splitlines()[-20:]
        emit(s)
        time.sleep(0.2)
    emit({'event': 'end', 'wall': time.time()})
finally:
    k.terminate()
