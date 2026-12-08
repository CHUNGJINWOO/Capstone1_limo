"""[Claude-06 12-04] integ2 시험 치환: S6 거부 조건 정정, S7 항목 수 고정, UART·지도·권한·서버 재시작 시나리오 U, 기동 스캔 간격 기록."""
import sys
from pathlib import Path
T = Path(sys.argv[1]).resolve() / 'tests'
out = {}
def sub(p, old, new):
    t = out.get(p) or p.read_text()
    if t.count(old) != 1: raise SystemExit(f'{p.name}: {t.count(old)} {old[:60]!r}')
    out[p] = t.replace(old, new)

W = T / 'mock_world.py'
sub(W, "        self.create_timer(0.1, self.scan)\n",
       "        self.base_pub = self.create_publisher(String, '/limo_base/state', 10)      # 보호 모드 드라이버의 상태 알림(모형)\n"
       "        self.create_timer(0.2, self.base_state)\n"
       "        self.create_timer(0.1, self.scan)\n")
sub(W, "    def dropped(self, name):\n",
       "    def base_state(self):\n"
       "        if self.dropped('base_state'):\n"
       "            return\n"
       "        f = self.out / 'base_state'\n"
       "        try:\n"
       "            text = f.read_text().strip() or 'OK'\n"
       "        except OSError:\n"
       "            text = 'OK'\n"
       "        self.base_pub.publish(String(data=text))\n"
       "\n"
       "    def dropped(self, name):\n")
src = W.read_text()
if 'from std_msgs.msg import String' not in src:
    sub(W, "class ", "from std_msgs.msg import String\n\n\nclass ") if src.count("class ") == 1 else None
    if W not in out or 'from std_msgs.msg import String' not in out[W]:
        out[W] = (out.get(W) or src).replace('\nimport ', '\nfrom std_msgs.msg import String\nimport ', 1)

E = T / 'e2e_select.py'
sub(E, "os.environ['WORLD'] = {'A': 'A', 'SYM': 'SYM', 'COR': 'COR', 'F': 'SYM', 'G': 'A'}[SCEN]",
       "os.environ['WORLD'] = {'A': 'A', 'SYM': 'SYM', 'COR': 'COR', 'F': 'SYM', 'G': 'A', 'U': 'A'}[SCEN]")
# S6: '확인 대기가 아님'이 실제 사유가 되도록 지도 버전 등 나머지는 모두 맞게 보낸다
sub(E, "    s, d = nav_call(eye_check_body())\n    check('S6_eye_check_refused_when_not_waiting', s == 409, (s, code(d)))\n",
       "    l = loc(); i = l.get('inputs') or {}\n"
       "    body = {'action': 'POSE_CHECK', 'session_id': '0' * 20, 'map_version_id': l.get('map_version_id'), 'seq': l.get('initial_pose_seq'),\n"
       "            'boot': i.get('boot'), 'loc_epoch': i.get('loc_epoch'), 'stamp': i.get('pose_stamp')}\n"
       "    pre = (st_(), l.get('recovery_need'), body['map_version_id'] == ids['A'], nav().get('recovery', {}).get('session_id'))\n"
       "    s, d = nav_call(body)\n"
       "    check('S6_eye_check_refused_when_not_waiting', pre[0] == 'CONFIRMED' and pre[2] and pre[3] is None and s == 409 and code(d)[0] == 'nothing_to_check', (pre, s, code(d)))\n")
sub(E, "    for c in list(search().get('candidates') or []) if search().get('status') == 'SELECT' else []:\n        cc, s, d = pick((c['x'], c['y'], c['yaw']))\n        check('S7_wrong_map_candidate_%d_not_confirmed' % c['id'], never(lambda: st_() == 'CONFIRMED', 25), (s, d, brief()))\n        until(lambda: st_() == 'WAIT_INITIAL_POSE' and search().get('status'), 80)\n",
       "    tried = []                                                  # 다른 지도에서 후보가 나오는지는 실행마다 다르다 → 항목은 하나로 고정\n"
       "    for c in list(search().get('candidates') or []) if search().get('status') == 'SELECT' else []:\n"
       "        cc, s, d = pick((c['x'], c['y'], c['yaw']))\n"
       "        tried.append((c['id'], never(lambda: st_() == 'CONFIRMED', 25), s, brief()))\n"
       "        until(lambda: st_() == 'WAIT_INITIAL_POSE' and search().get('status'), 80)\n"
       "    info['S7_wrong_map_candidates_tried'] = len(tried)\n"
       "    print('INFO S7 wrong-map candidates exercised:', len(tried), '' if tried else '(NOT_EXERCISED this run)', flush=True)\n"
       "    check('S7_wrong_map_no_candidate_confirmed', all(t[1] for t in tried), ('exercised=%d' % len(tried), tried))\n")

U = '''def server_restart():
    stop('server'); time.sleep(3)
    start('server', SERVER_CMD, SENV)


def base(text):
    (OUT / 'base_state').write_text(text)


def recovery(): return nav().get('recovery') or {}
def link(): return next((s for s in recovery().get('stages') or [] if s['key'] == 'link'), {})
def uart_ok(): return (onboard().get('uart') or {}).get('ok')
def why_latched(word): return safety().get('latched') is True and word in str(safety().get('reason'))


def scen_U():
    """[12-04] UART 상태 전달 · 지도 변경 · 제어권 변경 · 서버 재시작 · 직접 발행."""
    forge = node.create_publisher(String, '/localization/operator_check', 10)
    def forged(**kw):
        d = dict(gate_boot=gate.get('localization_boot'), epoch=gate.get('localization_epoch'), pose_stamp_ns=gate.get('localization_pose_stamp'),
                 map_digest=gate.get('localization_map_digest'))
        d.update(kw); wait(lambda: forge.get_subscription_count() >= 1, 5); forge.publish(String(data=json.dumps(d)))
    load(ids['A']); check('U0_confirmed', until(lambda: st_() == 'CONFIRMED', 120), brief())
    if safety().get('latched'): reset()
    check('U0_safety_normal_driver_ok', until(lambda: safe_fresh() and uart_ok() is True and link().get('state') == 'ok', 20), (safety(), onboard().get('uart'), link()))
    check('U0_gate_checks_map', gate.get('localization_map_required') is True and gate.get('localization_map_digest') and (loc().get('inputs') or {}).get('map_ok') is True,
          (gate.get('localization_map_digest'), loc().get('inputs')))
    base('MCU_NOT_READY')
    check('U1_driver_fault_latches', until(lambda: why_latched('base:MCU_NOT_READY'), 10), safety())
    check('U1_server_shows_driver_fault', until(lambda: uart_ok() is False and link().get('state') == 'wait' and 'MCU_NOT_READY' in link().get('text', ''), 10), link())
    r = refused_mission('u1', (3.0, 1.0)); check('U1_mission_refused', r[0], r)
    r = reset(); check('U1_reset_refused', r is not None and r[0] is False, r)
    base('OK')
    check('U2_driver_ok_alone_keeps_latch', until(lambda: uart_ok() is True, 10) and never(lambda: safety().get('latched') is not True, 4), safety())
    r = reset(); check('U2_operator_reset_accepted', r is not None and r[0] is True, r)
    until(safe_fresh, 20)
    # 3 입력 단절 + 드라이버 이상 → 눈 확인 대기
    t0 = outage('U3'); base('INHIBITED TEST'); time.sleep(2); recover('U3')
    check('U3_waits_for_eye', until(waiting_eye, 180) and good(pose_err(None)), brief())
    check('U3_no_session_while_driver_bad', recovery().get('session_id') is None, recovery())
    s, d = nav_call(dict(eye_check_body(), session_id='0' * 20)); check('U3_check_refused_driver_not_ready', s == 409 and code(d)[0] == 'driver_not_ready', (s, code(d)))
    base('OK')
    check('U3_session_offered_after_driver_ok', until(lambda: waiting_eye() and recovery().get('session_id'), 30), recovery())
    old = eye_check_body()
    base('MCU_NOT_READY'); until(lambda: uart_ok() is False, 10); time.sleep(1); base('OK')
    until(lambda: waiting_eye() and recovery().get('session_id'), 30)
    s, d = nav_call(old); check('U3_check_from_before_driver_fault_refused', s == 409 and code(d)[0] == 'recovery_session_changed', (s, code(d)))
    (OUT / 'drop_base_state').write_text('')
    check('U4_driver_silence_is_not_ok', until(lambda: uart_ok() is False, 10), onboard().get('uart'))
    s, d = nav_call(eye_check_body()); check('U4_check_refused_while_driver_silent', s == 409 and code(d)[0] == 'driver_not_ready', (s, code(d)))
    (OUT / 'drop_base_state').unlink()
    until(lambda: waiting_eye() and recovery().get('session_id'), 30)
    # 5 제어권 변경: 이전 회차의 요청
    body = eye_check_body(); e1 = lease()
    api('POST', '/robots/limo/lock', body={'action': 'release', 'epoch': e1}); e2 = lease()
    s, d = api('POST', '/robots/limo/navigation', 'operator', dict(body, epoch=e1)); check('U5_request_with_previous_lease_refused', e2 != e1 and s == 409 and code(d)[0] == 'lease_required', (e1, e2, s, code(d)))
    # 6 서버 재시작(확인 대기 중)
    boot_before = api('GET', '/robots/limo', 'viewer')[1]
    server_restart()
    check('U6_server_back', wait(lambda: robot().get('online') and robot().get('reconciled'), 60, 0.5), robot().get('online'))
    check('U6_safety_still_latched_gate_invalid', never(lambda: safety().get('latched') is False or gate.get('localization') == 'VALID', 8), (safety(), gate.get('localization')))
    r = refused_mission('u6', (3.0, 1.0)); check('U6_mission_refused_after_server_restart', r[0], r)
    # 7 지도 변경(확인 대기 중)
    check('U7_waiting_again', until(lambda: waiting_eye() and recovery().get('session_id'), 180), brief())
    body = eye_check_body(); seen = dict(gate_boot=gate.get('localization_boot'), epoch=gate.get('localization_epoch'), pose_stamp_ns=gate.get('localization_pose_stamp'), map_digest=gate.get('localization_map_digest'))
    forged(map_digest='0' * 20); check('U7_forged_check_with_wrong_map_ignored_by_gate', never(lambda: gate.get('localization') == 'VALID', 4), gate)
    forged(map_digest=None); check('U7_forged_check_without_map_ignored_by_gate', never(lambda: gate.get('localization') == 'VALID', 4), gate)
    load(ids['B'])
    check('U7_gate_drops_evidence_on_map_change', until(lambda: gate.get('localization_map_digest') not in (None, seen['map_digest']) and gate.get('localization_pose_stamp') != seen['pose_stamp_ns'], 40), gate)
    s, d = nav_call(body); check('U7_check_for_previous_map_refused', s == 409 and code(d)[0] == 'map_version_mismatch', (s, code(d)))
    forged(**seen); check('U7_replayed_gate_check_after_map_change_ignored', never(lambda: gate.get('localization') == 'VALID', 4), gate)
    # 8 직접 발행의 한계 측정(SROS2 없음): 같은 도메인의 참여자가 지금 값을 읽어 그대로 보내면?
    load(ids['A'])
    check('U8_waiting_again', until(lambda: waiting_eye() and recovery().get('session_id'), 180), brief())
    forged(); opened = bool(until(lambda: gate.get('localization') == 'VALID', 8))
    info['U8_unauthenticated_direct_operator_check_unlocks_gate'] = opened
    print('INFO U8 (limitation) forged operator_check with live values -> gate VALID =', opened, flush=True)
    check('U8_safety_latch_not_released_by_forgery_alone', safety().get('latched') is True, safety())
    # 9 서버 재시작(임무 주행 중)
    until(lambda: st_() == 'CONFIRMED', 20)
    r = reset(); check('U9_operator_reset', r is not None and r[0] is True, r)
    until(safe_fresh, 20)
    s, d = mission(5.2, 4.2, 'u9'); mid = d.get('mission_id'); check('U9_mission_running', mid and until(lambda: len(moving_since(time.monotonic() - 2)) > 5, 40), (s, code(d)))
    t0 = time.monotonic(); stop('server')
    ev = stop_evidence(t0, 20); info['U9_server_loss_stop'] = ev
    check('U9_output_stops_after_server_loss', ev['quiet_tail'], ev)
    start('server', SERVER_CMD, SENV)
    wait(lambda: robot().get('online') and robot().get('reconciled'), 60, 0.5)
    t1 = time.monotonic()
    check('U9_no_resume_after_server_restart', never(lambda: moving_since(t1), 12), (len(moving_since(t1)), mid and mstatus(mid), safety()))
    info['U9_after'] = dict(mission=mid and mstatus(mid), safety=safety())


'''
sub(E, "def scen_F():\n", U + "def scen_F():\n")
sub(E, "{'A': scen_A, 'SYM': scen_SYM, 'COR': scen_COR, 'F': scen_F, 'G': scen_G}[SCEN]()",
       "{'A': scen_A, 'SYM': scen_SYM, 'COR': scen_COR, 'F': scen_F, 'G': scen_G, 'U': scen_U}[SCEN]()")
sub(E, "    start('server', ['python3', '-s', '-u', '-m', 'fleet_server', 'serve', '--data-dir', str(TOK / 'data'), '--port', '18521', '--bind', '127.0.0.1',\n                     '--onboard-navigation', '--onboard-navigation-unverified-maps'], SENV)\n",
       "    SERVER_CMD[:] = ['python3', '-s', '-u', '-m', 'fleet_server', 'serve', '--data-dir', str(TOK / 'data'), '--port', '18521', '--bind', '127.0.0.1',\n                     '--onboard-navigation', '--onboard-navigation-unverified-maps']\n    start('server', SERVER_CMD, SENV)\n")
# 기동 scan:STALE 진단: 관찰만 한다(판정·안전 설정 불변)
sub(E, "ip_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)\n",
       "ip_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)\n"
       "SERVER_CMD = []\n"
       "from sensor_msgs.msg import LaserScan\n"
       "from rclpy.qos import qos_profile_sensor_data\n"
       "scan_rx = []\n"
       "node.create_subscription(LaserScan, '/scan', lambda m: scan_rx.append((time.time(), time.time() - m.header.stamp.sec - m.header.stamp.nanosec * 1e-9)) if len(scan_rx) < 1200 else None, qos_profile_sensor_data)\n")
sub(E, "    check('ready', up and until(safe_fresh, 15), (safety(), gate.get('localization'), info.get('startup_latch')))\n",
       "    if len(scan_rx) > 2:\n"
       "        info['startup_scan'] = dict(n=len(scan_rx), max_gap_s=round(max(b[0] - a[0] for a, b in zip(scan_rx, scan_rx[1:])), 3), max_header_age_s=round(max(a for _, a in scan_rx), 3))\n"
       "        print('INFO startup scan (observer node)', info['startup_scan'], 'loadavg', os.getloadavg(), flush=True)\n"
       "    check('ready', up and until(safe_fresh, 15), (safety(), gate.get('localization'), info.get('startup_latch')))\n")
for p, t in out.items(): p.write_text(t)
print('ok', [p.name for p in out])
