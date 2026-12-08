"""[격리 PoC] 실제 입력 관문(사본)·light_safety를 SROS2 Enforce(또는 PLAIN)로 띄우고, 권한 없는 참가자의 직접 발행·호출을 확인한다.
poc.py <결과 폴더> <키 저장소 임시 폴더> <묶음 폴더> <secure|plain>"""
import json, os, signal, subprocess, sys, time
from pathlib import Path

OUT, SEC, BUNDLE, MODE = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3]), sys.argv[4]
HERE = Path(__file__).resolve().parent
D = SEC / ('ctl_' + MODE); D.mkdir()
res, procs = [], []


def env(enclave, ks='ks'):
    e = dict(os.environ)
    if enclave:
        e.update(ROS_SECURITY_ENABLE='true', ROS_SECURITY_STRATEGY='Enforce', ROS_SECURITY_KEYSTORE=str(SEC / ks), ROS_SECURITY_ENCLAVE_OVERRIDE='/' + enclave)
    return e


def start(name, cmd, enclave):
    log = open(OUT / f'{MODE}_{name}.log', 'w')
    p = subprocess.Popen(cmd, env=env(enclave if MODE == 'secure' else None), stdout=log, stderr=log, start_new_session=True)
    procs.append(p); return p


def load(n):
    try: return json.loads((D / n).read_text())
    except (OSError, ValueError): return None


def until(fn, s=15):
    end = time.monotonic() + s
    while time.monotonic() < end:
        v = fn()
        if v: return v
        time.sleep(0.2)
    return None


def gate(): return load('gate.json') or {}


def check(name, ok, detail=''):
    res.append(dict(check=name, ok=bool(ok), detail=str(detail)[:300])); print('PASS' if ok else 'FAIL', f'[{MODE}]', name, str(detail)[:220], flush=True)


ATTACKERS = (('no_security', None, 'ks'), ('valid_identity_without_permission', 'sensors', 'ks'), ('other_certificate_authority', 'agent', 'other_ca'))


def attack(label, enclave, ks, kind):
    name = f'{label}_{kind}.json'
    log = open(OUT / f'{MODE}_attack_{label}_{kind}.log', 'w')
    try:
        subprocess.run([sys.executable, '-s', '-B', str(HERE / 'role.py'), 'attack', str(D), kind, name], env=env(enclave, ks), stdout=log, stderr=log, timeout=30)
    except subprocess.TimeoutExpired:
        return {'error': 'timeout'}
    return load(name) or {'error': 'no result (process failed before reporting)'}


try:
    start('operator', [sys.executable, '-s', '-B', str(HERE / 'role.py'), 'operator', str(D)], 'operator')
    start('gate', [sys.executable, '-s', '-B', str(BUNDLE / 'localization/ekf_gate/ekf_input_gate_node.py'), '--ros-args', '-p', 'require_map_identity:=true'], 'gate')
    start('safety', [sys.executable, '-s', '-B', str(BUNDLE / 'safety/light_safety_node.py'), '--ros-args', '-p', "required:=['scan','odom']"], 'safety')
    start('map', [sys.executable, '-s', '-B', str(HERE / 'role.py'), 'map', str(D)], 'map')
    sensors = start('sensors', [sys.executable, '-s', '-B', str(HERE / 'role.py'), 'sensors', str(D)], 'sensors')
    start('agent', [sys.executable, '-s', '-B', str(HERE / 'role.py'), 'agent', str(D)], 'agent')
    check('P0_gate_valid_with_authorized_sensors_and_map', until(lambda: gate().get('localization') == 'VALID' and gate().get('localization_map_digest'), 30), gate())
    (D / 'pause').write_text(''); check('P1_input_loss_invalid', until(lambda: gate().get('localization') == 'INVALID', 10), gate()); time.sleep(1)
    (D / 'pause').unlink(); until(lambda: gate().get('ok') is True, 10); time.sleep(3)
    if MODE == 'secure':
        for label, enc, ks in ATTACKERS:
            r = attack(label, enc, ks, 'initialpose')
            time.sleep(0.8)
            check(f'S_{label}_initialpose_not_accepted', gate().get('localization_pose_stamp') is None, (r, gate().get('localization_need')))
    (D / 'do_pose').write_text('')
    check('P2_authorized_initialpose_accepted', until(lambda: gate().get('localization_pose_stamp'), 10), gate())
    (D / 'confirming').write_text('')
    check('P3_authorized_confirm_waits_for_person', until(lambda: gate().get('localization_need') == 'OPERATOR_CHECK', 10), gate())
    if MODE == 'secure':
        for label, enc, ks in ATTACKERS:
            r = attack(label, enc, ks, 'check')
            check(f'S_{label}_operator_check_ignored', gate().get('localization') == 'INVALID' and not r.get('matched'), (r, gate().get('localization_need')))
        for label, enc, ks in ATTACKERS:
            r = attack(label, enc, ks, 'status')
            check(f'S_{label}_cannot_spoof_gate_status', not r.get('matched'), r)
        for label, enc, ks in ATTACKERS:
            r = attack(label, enc, ks, 'reset')
            check(f'S_{label}_cannot_call_safety_reset', r.get('response') is None, r)
        (D / 'do_check').write_text('')
        check('P4_positive_control_authorized_check_unlocks', until(lambda: gate().get('localization') == 'VALID', 10), gate())
        (D / 'do_reset').write_text('')
        check('P5_positive_control_authorized_reset_gets_response', until(lambda: load('reset.json'), 15), load('reset.json'))
    else:
        r = attack('no_security', None, 'ks', 'check')
        check('B_baseline_without_sros2_forged_check_unlocks_gate', until(lambda: gate().get('localization') == 'VALID', 3), (r, gate()))
        r = attack('no_security', None, 'ks', 'reset')
        check('B_baseline_without_sros2_anyone_reaches_safety_reset', r.get('response') is not None, r)
finally:
    for p in procs:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
    time.sleep(2)
    for p in procs:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGKILL)
    (OUT / f'{MODE}.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
    print('SUMMARY', MODE, sum(r['ok'] for r in res), '/', len(res), flush=True)
