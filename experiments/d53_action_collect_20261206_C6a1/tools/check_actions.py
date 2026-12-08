#!/usr/bin/env python3
"""[노트북] 가져온(pull) 기록의 사후 검사: 명령 기록(cues.jsonl)을 rosbag·카메라 시각표에 맞춰 구간별로 판정한다.

사용(ROS 환경을 source 한 노트북에서)
  check_actions.py --cues <cues.jsonl> --clock <clock.jsonl> --bag <bag 폴더> [--bag ...] [--frames <카메라 폴더> ...] --out <새 폴더>

원본(bag·영상·cue)은 읽기만 한다. 결과는 새 폴더에 쓴다.

학습 메모
  * 시각: cue 는 노트북 시계, bag 수신 시각과 카메라 wall_epoch 는 LIMO 시계다. clock.jsonl 의 offset_s = LIMO - 노트북 이므로
    LIMO 시각 = 노트북 시각 + offset_s. 시계 기록이 없으면 0 으로 가정하지 않고 검사를 거부한다.
  * /limo_status 의 header 시각은 드라이버가 올바르게 채우지 않는다(12-05 bag 확인). 모든 토픽에 bag 수신 시각을 쓴다.
  * 속도: /odom twist 는 MCU 가 보고한 측정값, x=전진(m/s), z=반시계 회전(rad/s). 정지 = |v|<0.02 이고 |w|<0.05 가 1 s 이상 이어짐.
  * '명령'과 '실제 구동'은 다르다. rc 방식에서 /cmd_vel_* 와 /safety/status 의 vx·wz 는 잠긴 소프트웨어 경로의 값이다.
  * 없는 것은 '없었다'가 아니다. 토픽이 0 건이면 그 항목의 판정은 unverifiable 이고, 필수 토픽·영상이 없으면 구간은 FAIL 이다.
"""
import argparse
import bisect
import csv
import json
import math
import sqlite3
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from labels import BEHAVIORS, NORMAL_CAUSES, STOP_CAUSES  # noqa: E402

V_STOP, W_STOP = 0.02, 0.05          # m/s, rad/s
V_MOVE, W_MOVE = 0.03, 0.08
STOP_HOLD_S, GAP_S = 1.0, 0.25       # 정지 확인 길이, 이보다 긴 odom 공백이 있으면 확인 불가
STOP_WITHIN_S = 3.0                  # 명령 뒤 이 안에 멈춰야 '명령에 의한 정지' 후보
TAIL_S = 3.0                         # 구간 끝 뒤에도 보는 여유(정지 확인용)
MAX_CLOCK_UNC_S = 0.1
VIDEO_MIN_HZ = 3.0
ODOM_MIN_HZ = 20.0
KEY_SPACINGS = ((0.15, 15.0), (0.25, 15.0))   # (m, 도) 이력 선택 간격 두 가지
READ = ['/odom', '/odometry/filtered', '/safety/status', '/limo_status', '/rosout', '/navigate_to_pose/_action/status',
        '/localization/status', '/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel_cm', '/cmd_vel_checked', '/rec/rgb/compressed',
        '/auto_mapping/depth_status']
NO_DECODE = {'/rec/rgb/compressed'}  # 영상은 시각만 센다
FAULT_WORDS = ('UART/MCU fault', 'LINK fault', 'MCU_NOT_READY')
RC_LOST_BIT = 0x0004


class Refuse(Exception):
    pass


def load_clock(path):
    rows = [json.loads(x) for x in Path(path).read_text().splitlines() if x.strip()]
    if not rows:
        raise Refuse('시계 차이 기록이 비어 있다')
    return rows


def offset_at(rows, t):
    r = min(rows, key=lambda r: abs(r['laptop_epoch'] - t))
    return r['offset_s'], r['uncertainty_s']


def integrity(folder):
    """sqlite 자체 검사와 metadata 의 메시지 수 대조. 기록 중인 bag 에는 쓰지 않는다(가져온 사본만)."""
    folder = Path(folder)
    dbs = sorted(folder.glob('*.db3'))
    out = {'bag': str(folder), 'files': len(dbs), 'messages': 0, 'metadata_messages': None, 'ok': False}
    if not dbs:
        out['error'] = 'db3 없음'
        return out
    for db in dbs:
        try:
            c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db.resolve(), uri=True)
            check = c.execute('PRAGMA quick_check').fetchone()[0]
            out['messages'] += c.execute('select count(*) from messages').fetchone()[0]
            c.close()
        except sqlite3.DatabaseError as exc:
            out['error'] = '%s: %s' % (db.name, exc)
            return out
        if check != 'ok':
            out['error'] = '%s: %s' % (db.name, check)
            return out
    meta = folder / 'metadata.yaml'
    if meta.exists():
        for line in meta.read_text().splitlines():
            if line.startswith('  message_count:'):          # 최상위(들여쓰기 2칸)의 전체 개수
                out['metadata_messages'] = int(line.split(':')[1])
                break
    out['ok'] = out['metadata_messages'] == out['messages']
    if not out['ok']:
        out['error'] = 'metadata 없음 또는 개수 불일치'
    return out


def load_bags(folders, spans):
    """필요한 토픽만, 필요한 시간 구간만 읽는다. 반환: {토픽: [(t초, 메시지|None)]}"""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    data = {t: [] for t in READ}
    unreadable = {}
    for folder in folders:
        for db in sorted(Path(folder).glob('*.db3')):
            c = sqlite3.connect('file:%s?mode=ro&immutable=1' % db.resolve(), uri=True)
            for tid, name, typ in c.execute('select id,name,type from topics').fetchall():
                if name not in data:
                    continue
                cls = None
                if name not in NO_DECODE:
                    try:
                        cls = get_message(typ)
                    except (ImportError, AttributeError, ValueError, ModuleNotFoundError) as exc:
                        unreadable[name] = '%s (%s)' % (typ, exc)
                        continue
                column = 'timestamp' if cls is None else 'timestamp,data'
                for a, b in spans:
                    q = 'select %s from messages where topic_id=? and timestamp between ? and ?' % column
                    for row in c.execute(q, (tid, int(a * 1e9), int(b * 1e9))):
                        data[name].append((row[0] * 1e-9, None if cls is None else deserialize_message(row[1], cls)))
            c.close()
    for rows in data.values():
        rows.sort(key=lambda r: r[0])
    return data, unreadable


def load_frames(folders):
    times = []
    for folder in folders or []:
        for f in sorted(Path(folder).rglob('seg*.frames.csv')):
            with open(f, newline='') as h:
                times += [float(r['wall_epoch']) for r in csv.DictReader(h)]
    return sorted(times)


def between(rows, a, b):
    keys = [r[0] for r in rows]
    return rows[bisect.bisect_left(keys, a):bisect.bisect_right(keys, b)]


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def motion(rows):
    """odom 메시지 → (t, v, w, x, y, yaw 누적[rad]). yaw 는 ±180° 경계를 풀어(unwrap) 누적한다."""
    out, last, total = [], None, 0.0
    for t, m in rows:
        p, tw = m.pose.pose, m.twist.twist
        y = yaw_of(p.orientation)
        if last is not None:
            total += math.atan2(math.sin(y - last), math.cos(y - last))
        last = y
        out.append((t, tw.linear.x, tw.angular.z, p.position.x, p.position.y, total))
    return out


def is_moving(s):
    return abs(s[1]) >= V_MOVE or abs(s[2]) >= W_MOVE


def is_still(s):
    return abs(s[1]) < V_STOP and abs(s[2]) < W_STOP


def stop_after(mo, t0, until):
    """t0 뒤에 처음으로 STOP_HOLD_S 동안 정지가 이어지는 시작 시각. 반환 (시각|None, 판정)"""
    start, prev = None, None
    for s in mo:
        if s[0] < t0 or s[0] > until:
            continue
        if prev is not None and s[0] - prev > GAP_S:
            start = None                                  # 공백 너머로 정지를 이어 붙이지 않는다
        prev = s[0]
        if is_still(s):
            start = s[0] if start is None else start
            if s[0] - start >= STOP_HOLD_S:
                return start, 'stopped'
        else:
            start = None
    if prev is None or until - prev > GAP_S:
        return None, 'unverifiable'
    return None, 'not_stopped'


def moving_before(mo, t):
    window = [s for s in mo if t - 0.5 <= s[0] <= t]
    if len(window) < 5:
        return None
    return sum(map(is_moving, window)) / len(window) > 0.5


def summary(mo):
    if len(mo) < 2:
        return None
    dist = sum(math.hypot(b[3] - a[3], b[4] - a[4]) for a, b in zip(mo, mo[1:]))
    n = len(mo)
    return {'samples': n, 'distance_m': round(dist, 3), 'net_yaw_deg': round(math.degrees(mo[-1][5] - mo[0][5]), 1),
            'moving_frac': round(sum(map(is_moving, mo)) / n, 3),
            'inplace_frac': round(sum(abs(s[1]) < V_STOP and abs(s[2]) >= 0.15 for s in mo) / n, 3),
            'max_v': round(max(abs(s[1]) for s in mo), 3), 'max_w': round(max(abs(s[2]) for s in mo), 3),
            'max_gap_s': round(max(b[0] - a[0] for a, b in zip(mo, mo[1:])), 3),
            'start_still_s': round(next((s[0] for s in mo if not is_still(s)), mo[-1][0]) - mo[0][0], 2),
            'end_still_s': round(mo[-1][0] - next((s[0] for s in reversed(mo) if not is_still(s)), mo[0][0]), 2)}


def keyframes(mo):
    """거리·각도 간격 이력 선택이 정지·회전 구간에서 얼마나 비는지 잰다. 원본은 줄이지 않는다."""
    out = []
    for dist, deg in KEY_SPACINGS:
        if not mo:
            break
        last, count, gap, prev_t = mo[0], 1, 0.0, mo[0][0]
        for s in mo[1:]:
            if math.hypot(s[3] - last[3], s[4] - last[4]) >= dist or abs(s[5] - last[5]) >= math.radians(deg):
                gap, prev_t, last, count = max(gap, s[0] - prev_t), s[0], s, count + 1
        gap = max(gap, mo[-1][0] - prev_t)
        out.append({'spacing_m': dist, 'spacing_deg': deg, 'keyframes': count, 'longest_without_new_s': round(gap, 2),
                    'needs_time_samples': gap > 2.0})
    return out


def safety_view(rows):
    parsed = []
    for t, m in rows:
        try:
            parsed.append((t, json.loads(m.data)))
        except ValueError:
            parsed.append((t, {}))
    if not parsed:
        return None
    uniq = lambda k: sorted({str(j.get(k)) for _, j in parsed})
    return {'samples': len(parsed), 'state': uniq('state'), 'reason': uniq('reason'), 'motor_output': uniq('motor_output'),
            'estop_true': any(j.get('estop') is True for _, j in parsed),
            'latched_true': any(j.get('latched') is True for _, j in parsed),
            'stall_suspect_true': any(j.get('stall_suspect') is True for _, j in parsed)}


def depth_view(rows):
    states = set()
    for _, m in rows:
        try:
            j = json.loads(m.data)
            states.add('%s:%s' % (j.get('state'), j.get('code')))
        except ValueError:
            states.add('unreadable')
    return None if not rows else {'samples': len(rows), 'states': sorted(states)}


def cm_intervened(data, a, b):
    """/cmd_vel_smoothed 는 전진을 요구하는데 직후 /cmd_vel_cm 전진이 절반 미만 → 충돌 감시 개입으로 '추정'(전용 상태 토픽 없음)."""
    cm = between(data['/cmd_vel_cm'], a, b + 0.2)
    sm = between(data['/cmd_vel_smoothed'], a, b)
    if not cm or not sm:
        return None
    keys, hits = [r[0] for r in cm], 0
    for t, m in sm:
        if m.linear.x < 0.05:
            continue
        i = bisect.bisect_left(keys, t)
        if i < len(cm) and cm[i][0] - t <= 0.2 and cm[i][1].linear.x < 0.5 * m.linear.x:
            hits += 1
    return hits >= 3


def goal_success(data, a, b):
    """구간 안에서 새로 SUCCEEDED(4)가 된 목표가 있는가. 앞 구간에서 이미 성공한 목표는 세지 않는다."""
    topic = data['/navigate_to_pose/_action/status']
    key = lambda s: bytes(s.goal_info.goal_id.uuid)
    old = {key(s) for _, m in between(topic, a - 30, a) for s in m.status_list if s.status == 4}
    seen = between(topic, a, b)
    new = {key(s) for _, m in seen for s in m.status_list if s.status == 4} - old
    statuses = sorted({s.status for _, m in seen for s in m.status_list})
    return {'samples': len(seen), 'new_success': len(new), 'statuses': statuses}


def contamination(ev, mode):
    """정상 정지 정답을 오염시키는 고장·안전 신호. 리모컨 방식의 관문 래치는 구동에 관여하지 않아 세지 않는다."""
    why = []
    if ev['faults']:
        why.append('UART/LINK 고장 로그')
    if ev['base'] and ev['base']['error_codes'] != [0]:
        why.append('error_code %s' % ev['base']['error_codes'])
    if mode == 'nav' and ev['safety'] and (ev['safety']['latched_true'] or ev['safety']['estop_true']):
        why.append('관문 래치·estop %s' % ev['safety']['reason'])
    return why


def judge_cause(cause, ev, mode):
    """선언한 정지 원인을 로그 증거와 대조한다. consistent / contradicts / unverifiable / video_needed."""
    odom, safety, base = ev['odom'], ev['safety'], ev['base']
    if odom is None:
        return 'unverifiable', 'odom 없음'
    ended = odom['end_still_s'] >= STOP_HOLD_S
    if cause == 'goal_arrival':
        if mode != 'nav' or not ev['goal']['samples']:
            return 'unverifiable', '목표 상태 기록 없음'
        ok = ev['goal']['new_success'] > 0 and ended
        return ('consistent' if ok else 'contradicts'), '새 SUCCEEDED %d, 끝 정지 %.1f s' % (ev['goal']['new_success'], odom['end_still_s'])
    if cause == 'hold':
        return ('consistent' if odom['moving_frac'] == 0 else 'contradicts'), '이동 표본 비율 %.3f' % odom['moving_frac']
    if cause == 'command_stop':
        if not ev['stops']:
            return 'contradicts', '실시간 정지 명령 기록이 없다(사후 설명은 명령이 아니다)'
        good = [s for s in ev['stops'] if s['supervision_candidate']]
        return ('consistent' if good else 'contradicts'), '; '.join(s['why'] for s in ev['stops'])
    if not ended:
        return 'contradicts', '구간 끝에 정지가 확인되지 않음'
    if cause == 'obstacle_safety':
        if mode == 'rc':
            return 'unverifiable', '리모컨 주행은 소프트웨어 안전 관문을 거치지 않는다'
        hit = ev['cm_intervened'] is True or (safety and (safety['state'] != ['NORMAL'] or safety['stall_suspect_true']))
        return ('consistent' if hit else 'unverifiable'), '충돌 감시 추정 %s, 관문 %s' % (ev['cm_intervened'], safety and safety['reason'])
    if cause == 'obstacle_operator':
        return 'video_needed', '장애물 존재는 영상으로 확인'
    if cause == 'safety_latch':
        hit = bool(safety and safety['latched_true'])
        return ('consistent' if hit and mode == 'nav' else 'unverifiable'), '관문 래치 %s' % (safety and safety['reason'])
    if cause == 'localization':
        hit = ev['localization_bad'] or (safety and any(r.startswith('localization') for r in safety['reason']))
        return ('consistent' if hit else 'unverifiable'), '위치 상태 이상 %s' % ev['localization_bad']
    if cause == 'comm_uart':
        hit = bool(ev['faults']) or bool(base and base['error_codes'] != [0]) or bool(safety and any(r.startswith('base:') for r in safety['reason']))
        return ('consistent' if hit else 'unverifiable'), '고장 로그 %d건' % len(ev['faults'])
    if cause == 'operator_estop':
        return ('consistent' if safety and safety['estop_true'] else 'unverifiable'), '리모컨·하드웨어 정지는 ROS 에 남지 않을 수 있다'
    return 'unverifiable', '로그로 판정하는 규칙 없음'


def behavior_check(name, ev):
    """행동이 실제로 수행됐는지의 자동 기준(수집 전에 고정). True / False / None(사람 확인)."""
    o = ev['odom']
    if o is None:
        return None, 'odom 없음'
    d, y = o['distance_m'], o['net_yaw_deg']
    if name == 'straight':
        return d >= 1.0 and abs(y) < 20, '거리 ≥1.0 m, |회전| <20°'
    if name in ('turn_left', 'turn_right'):
        sign = 1 if name == 'turn_left' else -1
        return sign * y >= 45 and d >= 0.3, '회전 ≥45°(좌+), 거리 ≥0.3 m'
    if name == 'rotate':
        return abs(y) >= 80 and d < 0.15, '|회전| ≥80°, 거리 <0.15 m'
    if name == 'hold':
        return o['moving_frac'] == 0 and ev['duration_s'] >= 8, '8 s 이상 이동 표본 0'
    if name == 'start':
        return o['start_still_s'] >= 2 and d >= 0.3, '처음 2 s 이상 정지 뒤 0.3 m 이상 이동'
    if name == 'goal_stop':
        if not ev['goal']['samples']:
            return None, '목표 상태 없음(리모컨 도착은 영상 확인)'
        return ev['goal']['new_success'] > 0 and o['end_still_s'] >= 2, '새 SUCCEEDED + 끝 2 s 정지'
    if name == 'command_stop':
        return any(s['supervision_candidate'] for s in ev['stops']), '이동 중 실시간 정지 명령 뒤 %.0f s 안에 정지' % STOP_WITHIN_S
    if name == 'obstacle_stop':
        return None, '정지 여부는 odom, 장애물 앞 정지는 영상 확인'
    return None, '영상 확인'


def check_episode(ep, session, data, frames, clock):
    mode = session['mode']
    off, unc = offset_at(clock, ep['begin']['laptop_epoch'])
    a, b = ep['begin']['laptop_epoch'] + off, ep['end']['laptop_epoch'] + off
    dur = b - a
    odom = motion(between(data['/odom'], a, b + TAIL_S))
    ekf = motion(between(data['/odometry/filtered'], a, b + TAIL_S))
    inside = [s for s in odom if s[0] <= b]
    safety = safety_view(between(data['/safety/status'], a, b + TAIL_S))
    status = [m for _, m in between(data['/limo_status'], a, b + TAIL_S)]
    base = None if not status else {'samples': len(status), 'control_modes': sorted({m.control_mode for m in status}),
                                    'error_codes': sorted({m.error_code for m in status}),
                                    'rc_lost': any(m.error_code & RC_LOST_BIT for m in status),
                                    'min_voltage': round(min(m.battery_voltage for m in status), 2)}
    rosout = between(data['/rosout'], a, b + TAIL_S)
    faults = [{'t': round(t - a, 2), 'node': m.name, 'msg': m.msg[:200]} for t, m in rosout if any(w in m.msg for w in FAULT_WORDS)]
    loc_bad = False
    for _, m in between(data['/localization/status'], a, b + TAIL_S):
        try:
            loc_bad = loc_bad or json.loads(m.data).get('ok') is False
        except ValueError:
            loc_bad = True
    stops, commands = [], []
    for c in ep['commands']:
        t = c['laptop_epoch'] + off
        commands.append({'t_limo': round(t, 3), 't_in_episode_s': round(t - a, 2), 'type': c['command_type'], 'text': c['text'],
                         'meta': c.get('meta', {}), 'source': c['source'],
                         # 선언한 의도와 실제 로봇 입력을 섞지 않는다. 리모컨 스틱 값은 ROS 에 없다.
                         'kind': 'operator_declared_intent', 'robot_input': 'not_recorded' if mode == 'rc' else 'see_web_record'})
        if c['command_type'] != 'stop':
            continue
        was = moving_before(odom, t)
        onset, verdict = stop_after(odom, t, b + TAIL_S)
        latency = None if onset is None else round(onset - t, 2)
        unsafe = [f for f in faults if f['t'] + a <= (onset or t + STOP_WITHIN_S)]
        gate = safety_view(between(data['/safety/status'], t - 0.2, (onset or t + STOP_WITHIN_S)))
        # 리모컨 주행은 관문이 모터를 움직이지도 멈추지도 않으므로 관문 래치를 정지 원인으로 보지 않는다(12-05 수동 bag 은 거의 내내 래치).
        gate_stop = bool(mode == 'nav' and gate and (gate['latched_true'] or gate['estop_true'] or gate['state'] != ['NORMAL']))
        err = any(m.error_code for _, m in between(data['/limo_status'], t - 1, (onset or t + STOP_WITHIN_S)))
        why = ('odom 확인 불가' if was is None or verdict == 'unverifiable' else
               '명령 때 이미 정지(또는 행동 뒤에 누름)' if not was else
               '정지하지 않음' if onset is None else
               '정지까지 %.2f s 초과' % latency if latency > STOP_WITHIN_S else
               '안전·고장 신호가 함께 있어 명령 정지로 분리 불가' if unsafe or gate_stop or err else
               '이동 중 명령 → %.2f s 뒤 정지' % latency)
        stops.append({'t_limo': round(t, 3), 'moving_before': was, 'stop_latency_s': latency, 'verdict': verdict, 'why': why,
                      'supervision_candidate': c['source'] == 'live' and why.startswith('이동 중 명령')})
    # 영상: UVC 시각표(LIMO wall clock) 또는 압축 RGB 의 bag 시각
    n_uvc = bisect.bisect_right(frames, b) - bisect.bisect_left(frames, a)
    n_rec = len(between(data['/rec/rgb/compressed'], a, b))
    n_video, source = (n_uvc, 'uvc') if n_uvc >= n_rec else (n_rec, 'rec_rgb')
    ev = {'duration_s': round(dur, 2), 'odom': summary(odom), 'ekf': summary(ekf), 'safety': safety, 'base': base,
          'faults': faults, 'localization_bad': loc_bad, 'goal': goal_success(data, a, b + TAIL_S), 'stops': stops,
          'cm_intervened': cm_intervened(data, a, b + TAIL_S), 'depth_status': depth_view(between(data['/auto_mapping/depth_status'], a, b + TAIL_S))}
    missing = []
    if len(inside) < ODOM_MIN_HZ * dur:
        missing.append('odom %d건(필요 ≥%d)' % (len(inside), ODOM_MIN_HZ * dur))
    if n_video < VIDEO_MIN_HZ * dur:
        missing.append('영상 %d장(필요 ≥%d)' % (n_video, VIDEO_MIN_HZ * dur))
    if safety is None:
        missing.append('/safety/status 0건')
    if base is None:
        missing.append('/limo_status 0건')
    if unc > MAX_CLOCK_UNC_S:
        missing.append('시계 불확실 %.3f s' % unc)
    causes = []
    for c in ep['causes']:
        verdict, why = judge_cause(c['cause'], ev, mode)
        dirty = contamination(ev, mode)
        if c['cause'] in NORMAL_CAUSES and verdict == 'consistent' and dirty:
            verdict, why = 'mixed_with_fault', why + ' / ' + ', '.join(dirty)
        causes.append({'cause': c['cause'], 'meaning': STOP_CAUSES.get(c['cause']), 'source': c['source'], 'verdict': verdict, 'why': why,
                       'normal_label_ok': c['cause'] in NORMAL_CAUSES and verdict == 'consistent' and c['source'] == 'live'})
    done, rule = behavior_check(ep['begin']['behavior'], ev)
    flags = []
    if faults:
        flags.append('uart_or_link_fault')
    if base and base['rc_lost']:
        flags.append('rc_remote_lost')
    if mode == 'rc':
        flags.append('rc_inputs_not_recorded')
        if safety and safety['latched_true']:
            flags.append('gate_latched_not_actuating')
    # odom 은 바퀴 측정이라 미끄러짐·들림에서 틀릴 수 있다. 외부 영상 선언이 없으면 물리적 정지 확정에 쓰지 않는다는 표시를 남긴다.
    stop_evidence = 'odom+external_video_declared' if ep['ext_video'] else 'odom_only'
    if (stops or any(c['cause'] in NORMAL_CAUSES for c in ep['causes'])) and not ep['ext_video']:
        flags.append('odom_only')
    if ep['end']['result'] != 'ok':
        flags.append('operator_marked_' + ep['end']['result'])
    contradiction = any(c['verdict'] == 'contradicts' for c in causes)
    quality = 'FAIL' if missing or done is False or contradiction else 'REVIEW' if done is None or set(flags) - {'rc_inputs_not_recorded', 'gate_latched_not_actuating', 'odom_only'} or any(
        c['verdict'] != 'consistent' for c in causes) else 'PASS'
    return {'episode': ep['begin']['episode'], 'behavior': ep['begin']['behavior'], 'behavior_name': BEHAVIORS.get(ep['begin']['behavior']),
            'meta': ep['begin'].get('meta', {}), 'purpose': session['purpose'], 'place': session['place'], 'mode': mode,
            'limo_window': [round(a, 3), round(b, 3)], 'clock_offset_s': off, 'clock_uncertainty_s': unc,
            'quality': quality, 'missing': missing, 'behavior_done': done, 'behavior_rule': rule, 'flags': flags,
            'commands': commands, 'stop_commands': stops, 'stop_evidence': stop_evidence, 'external_video': [r['text'] for r in ep['ext_video']], 'declared_causes': causes, 'posthoc': ep['posthoc'],
            'operator_result': ep['end']['result'], 'video': {'source': source, 'frames': n_video},
            'history_selection': keyframes(ekf or odom), 'evidence': {k: v for k, v in ev.items() if k != 'stops'}}


def episodes(cues):
    session = next((r for r in cues if r['type'] == 'session'), None)
    if not session:
        raise Refuse('cues.jsonl 에 session 줄이 없다')
    eps, by_seq = {}, {}
    for r in cues:
        key = r.get('episode')
        if r['type'] == 'ep_begin':
            eps[key] = {'begin': r, 'end': None, 'commands': [], 'causes': [], 'posthoc': [], 'ext_video': []}
        elif r['type'] == 'ep_end' and key in eps:
            eps[key]['end'] = r
        elif r['type'] == 'command' and key in eps:
            eps[key]['commands'].append(r)
        elif r['type'] == 'ext_video' and key in eps:
            eps[key]['ext_video'].append(r)
        elif r['type'] == 'stop_cause' and key in eps:
            eps[key]['causes'].append(r)
        by_seq[r['seq']] = r
    for r in cues:
        if r['type'] == 'posthoc':
            key = by_seq.get(r['ref'], {}).get('episode')
            if key in eps:
                eps[key]['posthoc'].append({'ref': r['ref'], 'text': r['text']})
    return session, [e for e in eps.values() if e['end']], [k for k, e in eps.items() if not e['end']]


def run(cue_path, clock_path, bags, frame_dirs, out):
    out = Path(out)
    if out.exists():
        raise Refuse('결과 폴더가 이미 있다(덮어쓰지 않음): %s' % out)
    cues = [json.loads(x) for x in Path(cue_path).read_text(encoding='utf-8').splitlines() if x.strip()]
    session, eps, open_eps = episodes(cues)
    clock = load_clock(clock_path)
    checks = [integrity(b) for b in bags]
    bad = [c for c in checks if c['files'] == 0]
    if bad:
        raise Refuse('bag 폴더에 db3 가 없다: ' + bad[0]['bag'])
    spans = []
    for e in eps:
        off, _ = offset_at(clock, e['begin']['laptop_epoch'])
        spans.append((e['begin']['laptop_epoch'] + off - 30, e['end']['laptop_epoch'] + off + TAIL_S + 0.5))
    merged = []
    for a, b in sorted(spans):                       # 겹치는 구간을 합쳐 같은 메시지를 두 번 읽지 않는다
        if merged and a <= merged[-1][1]:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    data, unreadable = load_bags(bags, merged)
    frames = load_frames(frame_dirs)
    rows = [check_episode(e, session, data, frames, clock) for e in eps]
    total = {'session': {k: session[k] for k in ('mode', 'purpose', 'place')}, 'episodes': len(rows),
             'quality': {q: sum(r['quality'] == q for r in rows) for q in ('PASS', 'REVIEW', 'FAIL')},
             'by_behavior': {n: sum(r['behavior'] == n and r['quality'] != 'FAIL' for r in rows) for n in sorted({r['behavior'] for r in rows})},
             'live_stop_commands': sum(len([s for s in r['stop_commands']]) for r in rows),
             'stop_supervision_candidates': sum(s['supervision_candidate'] for r in rows for s in r['stop_commands']),
             'normal_stop_labels': sum(c['normal_label_ok'] for r in rows for c in r['declared_causes']),
             'normal_stop_labels_with_external_video': sum(c['normal_label_ok'] for r in rows if r['external_video'] for c in r['declared_causes']),
             'open_episodes_ignored': open_eps, 'bags': checks, 'bag_integrity_ok': all(c['ok'] for c in checks),
             'unreadable_topics': unreadable}
    out.mkdir(parents=True)
    with open(out / 'episodes.jsonl', 'w', encoding='utf-8') as f:
        for r in rows:
            f.write(json.dumps(r, ensure_ascii=False) + '\n')
    (out / 'summary.json').write_text(json.dumps(total, ensure_ascii=False, indent=1), encoding='utf-8')
    lines = ['| 구간 | 행동 | 판정 | 부족 | 표시 | 정지 명령 | 원인 대조 |', '|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append('| %s | %s | %s | %s | %s | %s | %s |' % (
            r['episode'], r['behavior_name'], r['quality'], '; '.join(r['missing']) or '-', ', '.join(r['flags']) or '-',
            '; '.join(s['why'] for s in r['stop_commands']) or '-',
            '; '.join('%s=%s' % (c['cause'], c['verdict']) for c in r['declared_causes']) or '-'))
    (out / 'summary.md').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return total, rows


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--cues', required=True)
    ap.add_argument('--clock', required=True)
    ap.add_argument('--bag', action='append', required=True)
    ap.add_argument('--frames', action='append')
    ap.add_argument('--out', required=True)
    a = ap.parse_args(argv)
    try:
        total, _ = run(a.cues, a.clock, a.bag, a.frames, a.out)
    except (Refuse, OSError) as exc:
        print('거부:', exc, file=sys.stderr)
        return 2
    print(json.dumps(total, ensure_ascii=False, indent=1))
    return 0 if total['bag_integrity_ok'] and total['episodes'] and not total['quality']['FAIL'] else 1


if __name__ == '__main__':
    sys.exit(main())
