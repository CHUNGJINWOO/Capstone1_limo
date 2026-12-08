#!/usr/bin/env python3
"""[노트북] 촬영용 맵핑 조작기: 웹 관제의 맵핑 버튼과 같은 API(제어권 + /mapping)를 터미널에서 호출한다.

학습 메모
  * 새 제어 경로가 아니다. 웹 화면(mapping_panel.js)이 보내는 요청과 같고, 서버·Agent의 안전 검사를 그대로 거친다.
  * operator 토큰은 파일에서 읽어 요청 헤더에만 쓴다. 출력·로그에 남기지 않는다.
  * run: 제어권을 얻어 START 를 보내고, 세션이 살아 있는 동안 제어권을 갱신한다. 이 프로세스가 죽으면 갱신이 끊겨
    제어권이 만료되고 서버가 세션을 UNKNOWN 으로 바꾼다(브라우저 탭을 닫은 것과 같은 닫힘 방향 동작).
  * LiDAR·Depth 가 6초 넘게 정상이 아니거나 베이스 control_mode 가 1이 아니면(드라이버가 구동을 잠그는 조건) PAUSE 만 보낸다.
    자동 RESUME·드라이버 재시작은 하지 않는다.
사용:
  web_mapping_ctl.py run <기록 폴더>                      # START 부터 STOP 까지 (D3DATA, PORT 환경변수)
  web_mapping_ctl.py cmd <기록 폴더> pause|resume|stop
  web_mapping_ctl.py cmd <기록 폴더> save <floor_id>      # PAUSED 상태에서만
  web_mapping_ctl.py status
"""
import json
import os
import signal
import sys
import time
import urllib.error
import urllib.request
import uuid
from pathlib import Path

DATA = Path(os.environ.get('D3DATA', os.path.expanduser('~/.local/share/limo_fleet_dec3')))
BASE = 'http://127.0.0.1:%s/api/v1' % os.environ.get('PORT', '18530')
ROBOT = 'limo'
LIMITS = {'max_duration_s': 3600.0, 'max_goals': 40}   # 12-04 오전 맵핑에서 쓴 값
LIVE = ('STARTING', 'MAPPING', 'PAUSING', 'PAUSED', 'SAVING', 'STOPPING', 'RESETTING')
STOP_SIGNAL = False


def api(path, body=None):
    token = (DATA / 'secrets' / 'operator.token').read_text().strip()
    req = urllib.request.Request(BASE + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={'Authorization': 'Bearer ' + token, 'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=4) as r:
            return r.status, json.loads(r.read() or b'{}')
    except urllib.error.HTTPError as exc:
        try:
            return exc.code, json.loads(exc.read())
        except ValueError:
            return exc.code, {}
    except Exception as exc:                       # 접속 실패는 상태 0 으로 돌려 호출부가 계속 판단한다
        return 0, {'error': type(exc).__name__}


def robot():
    code, j = api('/robots')
    return next((r for r in j.get('robots', []) if r.get('robot_id') == ROBOT), None) if code == 200 else None


def session():
    code, j = api('/robots/%s/mapping' % ROBOT)
    return j if code == 200 else None


def summary(s, r):
    st = (r or {}).get('state') or {}
    w = st.get('mapping_worker') or {}
    return {'session': (s or {}).get('state'), 'worker': w.get('status'), 'goals': w.get('attempted_goals'),
            'known_cells': (st.get('map') or {}).get('known_cells'), 'lidar': (st.get('lidar') or {}).get('status'),
            'depth': (st.get('depth_camera') or {}).get('status'), 'volt': (st.get('battery') or {}).get('voltage_v'),
            'control_mode': (st.get('battery') or {}).get('control_mode'),
            'pose': [round((st.get('pose') or {}).get(k) or 0.0, 1) for k in ('x', 'y')],
            'stop_reason': w.get('stop_reason'), 'safety': w.get('safety_problem'),
            'detail': str((s or {}).get('detail') or '')[:120]}


def run(out):
    global STOP_SIGNAL
    out.mkdir(parents=True, exist_ok=True)
    cmd_file = out / 'ctl_cmd'
    if cmd_file.exists():
        cmd_file.rename(out / ('ctl_cmd.stale_%d' % time.time()))
    log = open(out / 'mapping_ctl.jsonl', 'a', encoding='utf-8')

    def say(event, **kw):
        row = dict(t=round(time.time(), 3), clock=time.strftime('%H:%M:%S'), event=event, **kw)
        line = json.dumps(row, ensure_ascii=False)
        log.write(line + '\n')
        log.flush()
        print(line, flush=True)

    def flag(*_):
        global STOP_SIGNAL
        STOP_SIGNAL = True

    signal.signal(signal.SIGINT, flag)
    signal.signal(signal.SIGTERM, flag)
    s = session()
    if s is None or s.get('state') not in ('IDLE', 'STOPPED'):
        say('refused', reason='session not startable', state=(s or {}).get('state'))
        return 1
    code, lease = api('/robots/%s/lock' % ROBOT, {'action': 'acquire', 'ttl_s': 60, 'note': 'video mapping'})
    if code != 200:
        say('lease_failed', code=code, reply=lease)
        return 1
    lease = lease.get('lease', lease)
    epoch = lease['epoch']

    def send(action, **extra):
        cur = session() or {}
        body = dict(action=action, epoch=epoch, idempotency_key='ctl-%s-%s' % (action, uuid.uuid4().hex[:12]), **extra)
        if action != 'START':
            body['session_id'] = cur.get('session_id')
        code, reply = api('/robots/%s/mapping' % ROBOT, body)
        say('sent', action=action, code=code, reply=reply)
        return code in (200, 202)

    if not send('START', mode='NEW_MAP', limits=LIMITS):
        api('/robots/%s/lock' % ROBOT, {'action': 'release'})
        return 1
    last, last_print, bad_since, renewed, idle_since, paused_by_signal = None, 0.0, None, time.time(), None, False
    while True:
        time.sleep(1.0)
        s, r = session(), robot()
        info = summary(s, r)
        now = time.time()
        if now - renewed > 15:
            code, reply = api('/robots/%s/lock' % ROBOT, {'action': 'renew', 'ttl_s': 60})
            if code == 200:
                renewed = now
            else:
                say('renew_failed', code=code, reply=reply)
        key = (info['session'], info['worker'], info['goals'], info['lidar'], info['depth'], info['safety'], info['control_mode'])
        if key != last or now - last_print > 20:
            say('state', **info)
            last, last_print = key, now
        # [12-04] control_mode 1→3 이 한 번이라도 보이면 limo_base 가 재시작 전까지 구동을 잠근다 → 헛탐색을 멈추도록 PAUSE
        if info['session'] == 'MAPPING' and info['control_mode'] not in (None, 1):
            say('auto_pause', reason='base control_mode left 1', **info)
            send('PAUSE')
        # 센서 이상이 이어지면 일시정지만 한다(정지 방향)
        if info['session'] == 'MAPPING' and (info['lidar'] != 'OK' or info['depth'] != 'OK'):
            bad_since = bad_since or now
            if now - bad_since > 6:
                say('auto_pause', reason='sensor not OK for 6 s', **info)
                send('PAUSE')
                bad_since = None
        else:
            bad_since = None
        if STOP_SIGNAL and not paused_by_signal:
            paused_by_signal = True
            if info['session'] == 'MAPPING':
                send('PAUSE')
            cmd_file.write_text('stop')
        if cmd_file.exists():
            words = cmd_file.read_text().split()
            if words and words[0] == 'pause':
                cmd_file.unlink()
                send('PAUSE')
            elif words and words[0] == 'resume':
                cmd_file.unlink()
                send('RESUME')
            elif words[:1] == ['save'] and len(words) == 2:
                cmd_file.unlink()
                send('SAVE', floor_id=words[1])
            elif words and words[0] == 'stop':
                # MAPPING/PAUSED 에서만 STOP 이 받아들여진다. 전환 중이면 파일을 남겨 다음 주기에 다시 본다.
                if info['session'] in ('MAPPING', 'PAUSED'):
                    cmd_file.unlink()
                    send('STOP')
        if info['session'] in ('STOPPED', 'IDLE', 'UNKNOWN'):
            idle_since = idle_since or now
            if now - idle_since > 3:
                break
        elif info['session'] in LIVE:
            idle_since = None
    code, _ = api('/robots/%s/lock' % ROBOT, {'action': 'release'})
    say('end', release_code=code, **summary(session(), robot()))
    return 0


def main():
    a = sys.argv[1:]
    if a[:1] == ['status']:
        print(json.dumps(summary(session(), robot()), ensure_ascii=False))
        return 0
    if len(a) == 2 and a[0] == 'run':
        return run(Path(a[1]))
    if len(a) >= 3 and a[0] == 'cmd' and (a[2] in ('pause', 'resume', 'stop') or (a[2] == 'save' and len(a) == 4)):
        (Path(a[1]) / 'ctl_cmd').write_text(' '.join(a[2:]))
        print('명령 전달:', ' '.join(a[2:]))
        return 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main())
