#!/usr/bin/env python3
"""[통합 후보 2026-11-30 Claude-03] Edge 시작 때와 지금의 Tailscale 주소를 비교해 '장치 밖 통신을 위해 재시작이 필요한지' 판정한다(관측만).

왜: 허용 목록(Tailscale 주소 + 127.0.0.1)으로 시작한 Fast DDS 프로세스는, 시작 때 Tailscale 주소가 없었으면 주소가 나중에 생겨도
    장치 밖과 통신하지 못했다(격리 q4 cold_start: 장치 안 474건 수신, 밖 0건). 주소가 잠깐 사라졌다 돌아온 경우는 저절로 이어졌다(q4 addr_loss).
    실제 tailscaled 재시작(인터페이스가 새로 만들어지는 경우)은 시험하지 않았다 → 인터페이스 번호(ifindex)가 바뀌면 재시작 검토로 본다.
절대 하지 않는 것: 프로세스 시작·종료, 인터페이스 제한 해제, 네트워크·방화벽 변경. 결과는 사람이 명령서의 재시작 절차를 따를지 정하는 자료다.
사용
  snapshot: link_start_guard.py snapshot --iface tailscale0 --expect 100.x.y.z --out <새 json>     (Edge launch 직전에 한 번)
  check   : link_start_guard.py check --start <snapshot json>                                       (launch 뒤, 또는 링크가 안 될 때)
결과(종료값): LINK_READY 0 · LOCAL_ONLY 10(주소 없음, 장치 안 기록만 가능) · RESTART_REQUIRED 11(시작 때 없던 주소가 생김)
             RESTART_REVIEW 12(인터페이스가 새로 만들어짐) · ADDRESS_LOST 13 · ADDRESS_MISMATCH 14 · UNKNOWN 20(조회 실패·재부팅 등)
LINK_READY는 주소 조건만 뜻한다. 상대와 실제로 통신되는지는 link_probe·수신 건수로 따로 확인한다.
"""
import argparse
import ipaddress
import json
import os
import subprocess
import sys
import time

CODES = {'LINK_READY': 0, 'LOCAL_ONLY': 10, 'RESTART_REQUIRED': 11, 'RESTART_REVIEW': 12, 'ADDRESS_LOST': 13, 'ADDRESS_MISMATCH': 14,
         'UNKNOWN': 20}


def parse_ip_json(text, iface):
    """[학습 주석] `ip -j -4 addr show` 출력 → {'ifindex', 'addrs', 'up'}. 해당 인터페이스가 없으면 addrs가 빈 목록이다."""
    for link in json.loads(text):
        if link.get('ifname') == iface:
            return {'ifindex': link.get('ifindex'), 'up': 'UP' in (link.get('flags') or []),
                    'addrs': sorted(a['local'] for a in link.get('addr_info') or [] if a.get('family') == 'inet')}
    return {'ifindex': None, 'up': False, 'addrs': []}


def observe(iface, expect):
    """인터페이스 하나를 지정해 묻지 않고 전체를 물어본다: 지정 조회는 '없음'과 '조회 실패'를 구분하기 어렵다."""
    obs = {'iface': iface, 'expect': expect, 't': time.time(), 'ok': False, 'ifindex': None, 'up': False, 'addrs': [], 'boot': None, 'error': None}
    try:
        r = subprocess.run(['ip', '-j', '-4', 'addr', 'show'], capture_output=True, text=True, timeout=5)
        if r.returncode != 0:
            raise ValueError('ip rc=%d' % r.returncode)
        obs.update(parse_ip_json(r.stdout, iface))
        with open('/proc/sys/kernel/random/boot_id') as f:
            obs['boot'] = f.read().strip()
        obs['ok'] = True
    except (OSError, ValueError, KeyError, TypeError, AttributeError, subprocess.TimeoutExpired) as exc:
        obs['error'] = '%s: %s' % (type(exc).__name__, str(exc)[:120])
    return obs


def usable(o):
    return o['up'] and o['expect'] in o['addrs']


def decide(start, now):
    """순수 판정 함수. start: launch 직전 기록(없으면 None), now: 현재 관측. 애매하면 LINK_READY를 주지 않는다."""
    if not now.get('ok'):
        return 'UNKNOWN', 'OBSERVE_FAILED'
    if start is not None:
        if not start.get('ok'):
            return 'UNKNOWN', 'START_SNAPSHOT_INVALID'
        if (start['iface'], start['expect']) != (now['iface'], now['expect']):
            return 'UNKNOWN', 'CONFIG_CHANGED'
        if start['boot'] != now['boot']:
            return 'UNKNOWN', 'HOST_REBOOTED'             # 재부팅 전 기록으로 지금 프로세스를 판단하지 않는다
    if now['up'] and now['addrs'] and now['expect'] not in now['addrs']:
        return 'ADDRESS_MISMATCH', ','.join(now['addrs'])  # 주소가 바뀌면 XML·승인 주소부터 다시 확인해야 한다
    if not usable(now):
        return ('ADDRESS_LOST', 'WAS_PRESENT_AT_START') if start is not None and usable(start) else ('LOCAL_ONLY', 'ADDRESS_ABSENT')
    if start is None:
        return 'LINK_READY', 'PRESENT_BEFORE_START'
    if not usable(start):
        return 'RESTART_REQUIRED', 'ABSENT_AT_START'
    if start['ifindex'] != now['ifindex']:
        return 'RESTART_REVIEW', 'INTERFACE_RECREATED'
    return 'LINK_READY', 'PRESENT_SINCE_START'


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest='cmd', required=True)
    s = sub.add_parser('snapshot')
    s.add_argument('--iface', default='tailscale0'); s.add_argument('--expect', required=True); s.add_argument('--out', required=True)
    c = sub.add_parser('check')
    c.add_argument('--start', required=True)
    a = ap.parse_args(argv)
    if a.cmd == 'snapshot':
        ipaddress.IPv4Address(a.expect)
        obs, start = observe(a.iface, a.expect), None
        with os.fdopen(os.open(a.out, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), 'w') as f:
            json.dump(obs, f, indent=1)
    else:
        try:
            with open(a.start) as f:
                start = json.load(f)
            obs = observe(start['iface'], start['expect'])
            usable(start); start['boot'], start['ifindex'], start['ok']          # 필요한 값이 모두 있는지 확인
        except (OSError, ValueError, KeyError, TypeError) as exc:
            print('RESULT UNKNOWN START_SNAPSHOT_UNREADABLE', type(exc).__name__)
            return CODES['UNKNOWN']
    state, why = decide(start, obs)
    print('RESULT', state, why)
    return CODES[state]


if __name__ == '__main__':
    sys.exit(main())
