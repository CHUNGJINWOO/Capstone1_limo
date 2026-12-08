#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 시뮬 전용: 지도 보존·비상 저장·복구 보호의 한 번 확인 드라이버(한 Central 그래프).

순서: 맵핑(P1)→일시정지→평소 저장 → 맵핑 재개(armed) 중 복구 거부 → 감시 시작 → central_net 정지(SIGSTOP, 통신 차단 모사)
      → 감시의 자동 비상 저장 → 등급 확인 → 차단 중 평소 저장 실패·수동 비상 저장 → 비상 폴더 복구 거부 → 재개(SIGCONT) → 정지·disarm
[모사 범위] 실제 시계 래치·네트워크 단절이 아니다. 현장 도구는 stage/candidate/central의 것을 같은 namespace의 하위 프로세스로 실행한다
  (namespace 진입 래퍼 central_map.sh는 이 시험에 들어가지 않는다). 시간 [s], 좌표 map [m, rad].
안전: 승인·정지는 기존 게이트의 operator 요청만 쓴다. 판정 알고리즘·게이트는 바꾸지 않는다.
"""
import json
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'restore_run'))
import restore_driver as r                                           # noqa: E402  (argv의 OUT·SCEN은 그 모듈이 읽는다)

CENTRAL = HERE / 'stage' / 'candidate' / 'central'
TOOL = CENTRAL / 'map_field_restore.py'
EXPLORE = HERE.parent / 'cli_tools' / 'b' / 'integ' / 'field' / 'explore_status.py'
sys.path.insert(0, str(CENTRAL))
import map_preserve_core as pc                                       # noqa: E402
OUT = r.OUT
PREFIXES = ('SAVE_', 'RESTORE_', 'EMERGENCY_', 'WATCH_', 'MAP_CLASS')


def tool(d, args, log_name, timeout=240):
    t = time.time()
    with open(OUT / log_name, 'w') as log:
        p = subprocess.Popen([sys.executable, '-s', '-B', str(TOOL), '--sim-time', *args], stdout=log, stderr=subprocess.STDOUT)
        d.until(lambda: p.poll() is not None, timeout)
    if p.poll() is None:
        p.kill()
    lines = [l for l in (OUT / log_name).read_text().splitlines() if l.startswith(PREFIXES)]
    return p.poll(), lines[-1] if lines else 'NO_RESULT_LINE', round(time.time() - t, 1)


def explore_line(d, tag):
    """실행 중인 Central 기록으로 탐색 상태 도구를 돌린다(읽기만)."""
    run = sorted((CENTRAL / 'runs').glob(OUT.name + '-*'))[-1]
    p = subprocess.run([sys.executable, '-s', '-B', str(EXPLORE), '--run', str(run), '--log', str(OUT / 'central.log')],
                       capture_output=True, text=True, timeout=30)
    (OUT / ('explore_%s.txt' % tag)).write_text(p.stdout + p.stderr)
    return p.returncode, (p.stdout.strip().splitlines() or ['NO_OUTPUT'])[-1]


def watch_lines():
    try:
        return (OUT / 'watch.log').read_text().splitlines()
    except OSError:
        return []


def gt_moved(since, until):
    """gt.csv(시각, x, y, yaw, …)에서 구간 [since, until]의 최대 이동 [m]."""
    pts = []
    for line in (OUT / 'gt.csv').read_text().split():
        v = line.split(',')
        try:
            t, x, y = float(v[0]), float(v[1]), float(v[2])
        except (ValueError, IndexError):
            continue
        if since <= t <= until:
            pts.append((x, y))
    if len(pts) < 2:
        return None, len(pts)
    return max(((x - pts[0][0]) ** 2 + (y - pts[0][1]) ** 2) ** 0.5 for x, y in pts), len(pts)


def link(d, op):
    (OUT / 'ctl' / ('link.%s' % op)).touch()
    done = OUT / 'ctl' / ('link.%s.done' % op)
    return d.until(lambda: done.is_file() and done.stat().st_size > 0, 10)


def scen_preserve(d):
    d.spin(3.0)
    if not r.explore(d, 'map'):
        return
    d.spin(6.0)
    rc, line, sec = tool(d, ['save', '--out', str(OUT / 'save1')], 'field_save1.log')
    d.check('save_candidate_ok', rc == 0 and line.startswith('SAVE_OK') and pc.classify(OUT / 'save1')[0] == pc.CLASS_CANDIDATE,
            {'line': line, 's': sec})
    d.check('explore_status_paused', explore_line(d, 'paused')[1].startswith('EXPLORE_STATUS NOT_RUNNING:PAUSED'),
            explore_line(d, 'paused'))
    # ---- 맵핑 재개(승인 상태)에서 복구 거부
    if not d.gate['armed']:
        d.arm()
    d.check('resume_running_armed', d.mapping('start', 'RUNNING', 8) and d.gate['armed'], (d.gate['mapping'], d.gate['armed']))
    d.spin(3.0)
    rc, line, sec = tool(d, ['restore', '--save', str(OUT / 'save1'), '--work', str(OUT / 'work_armed')], 'field_restore_armed.log')
    d.check('restore_refused_while_armed', rc != 0 and 'GATE_NOT_IDLE_BEFORE' in line and not (OUT / 'work_armed').exists(),
            {'line': line, 'work_created': (OUT / 'work_armed').exists(), 's': sec})
    d.check('explore_status_live', True, explore_line(d, 'running'))
    # ---- 감시
    log = open(OUT / 'watch.log', 'w')
    watch = subprocess.Popen([sys.executable, '-s', '-B', str(TOOL), '--sim-time', 'watch', '--parent', str(OUT / 'preserve'),
                              '--net-status', str(OUT / 'net_status.jsonl'), '--checkpoints', str(OUT / 'ckpt')],
                             stdout=log, stderr=subprocess.STDOUT)
    started = d.until(lambda: any(l.startswith('WATCH_START') for l in watch_lines()), 30)
    d.spin(15.0)
    d.check('watch_quiet_when_healthy', started and watch.poll() is None and not any('WATCH_INCIDENT' in l for l in watch_lines()),
            watch_lines()[-3:])
    cells_before = d.known_cells()
    # ---- 링크 정지
    if not link(d, 'stop'):
        d.check('link_stopped', False, 'no done file')
        watch.kill()
        return
    t_cut = time.time()
    got = d.until(lambda: any(l.startswith(('EMERGENCY_SAVED', 'EMERGENCY_PARTIAL', 'EMERGENCY_FAIL')) for l in watch_lines()), 220)
    t_saved = time.time()
    lines = [l for l in watch_lines() if l.startswith(('WATCH_INCIDENT', 'EMERGENCY_'))]
    d.check('watch_emergency_saved', got and any(l.startswith('EMERGENCY_SAVED') for l in lines),
            {'lines': lines, 's_after_cut': round(t_saved - t_cut, 1), 'cells_before_cut': cells_before})
    folders = sorted((OUT / 'preserve').glob(pc.EMERGENCY_PREFIX + '*'))
    em = folders[0] if folders else None
    meta = json.loads((em / pc.EMERGENCY_MARKER).read_text()) if em and (em / pc.EMERGENCY_MARKER).is_file() else {}
    d.check('emergency_marked_unverified', bool(meta) and pc.classify(em)[0] == pc.CLASS_EMERGENCY and meta.get('complete') is True
            and meta.get('restore_allowed') is False and meta.get('driving_allowed') is False and not (em / 'state.json').exists(),
            {k: meta.get(k) for k in ('complete', 'reason', 'steps', 'clock', 'sensor_continuity', 'gate_unverified')})
    if em and (em / 'map.pgm').is_file():
        cells, res, origin = r.core.read_raster(em)
        d.check('emergency_map_has_content', int((cells >= 0).sum()) > 500,
                {'known': int((cells >= 0).sum()), 'resolution': res,
                 'checkpoint': (meta.get('last_checkpoint') or {}).get('path')})
    # ---- 차단 중: 평소 저장은 실패, 수동 비상 저장은 성공
    rc, line, sec = tool(d, ['save', '--out', str(OUT / 'save_blocked')], 'field_save_blocked.log', 120)
    d.check('normal_save_fails_while_blocked', rc != 0 and line.startswith('SAVE_FAIL'), {'line': line, 's': sec,
            'folder_created': (OUT / 'save_blocked').exists()})
    rc, line, sec = tool(d, ['emergency', '--parent', str(OUT / 'preserve'), '--net-status', str(OUT / 'net_status.jsonl'),
                             '--checkpoints', str(OUT / 'ckpt'), '--reason', 'manual_during_block'], 'field_emergency_manual.log')
    d.check('manual_emergency_saved_while_blocked', rc == 0 and line.startswith('EMERGENCY_SAVED'), {'line': line, 's': sec})
    if em:
        rc, line, sec = tool(d, ['restore', '--save', str(em), '--work', str(OUT / 'work_em')], 'field_restore_em.log', 60)
        d.check('restore_refuses_emergency', rc != 0 and 'NOT_A_RESTORE_CANDIDATE' in line and not (OUT / 'work_em').exists(), line)
    d.check('watch_saves_once_per_incident', sum('WATCH_INCIDENT' in l for l in watch_lines()) == 1,
            [l for l in watch_lines() if 'WATCH_INCIDENT' in l])
    moved, n = gt_moved(time.time() - 5.0, time.time())
    d.check('robot_still_while_blocked', moved is not None and moved < 0.02, {'max_move_m_last5s': moved, 'samples': n})
    # ---- 재개·정리
    d.check('link_resumed', link(d, 'cont'), None)
    d.spin(10.0)
    watch.send_signal(signal.SIGINT)
    d.until(lambda: watch.poll() is not None, 20)
    if watch.poll() is None:
        watch.kill()
    log.close()
    d.check('watch_ended_cleanly', watch.poll() == 0 and any(l.startswith('WATCH_END') for l in watch_lines()),
            {'rc': watch.poll(), 'last': watch_lines()[-1:]})
    d.check('state_after_resume_recorded', True, {'armed': d.gate['armed'], 'mapping': d.gate['mapping'],
            'blocks': d.gate.get('block_reasons'), 'cells': d.known_cells()})
    r.stop_and_disarm(d, 'end')


def main():
    import rclpy
    rclpy.init()
    d = r.dg.G()
    try:
        if d.ready(120):
            scen_preserve(d)
        else:
            d.check('driver_ready', False, 'not ready')
    except Exception as exc:
        import traceback
        traceback.print_exc()
        d.check('driver_completed', False, repr(exc))
    summary = {s: sum(c['status'] == s for c in d.checks) for s in ('PASS', 'FAIL')}
    json.dump({'scenario': r.dg.SCEN, 'summary': summary, 'checks': d.checks, 'results': d.results},
              open(OUT / ('result_%s.json' % r.dg.SCEN), 'w'), ensure_ascii=False, indent=1, default=str)
    print('D5_PRESERVE', summary, flush=True)
    d.destroy_node()
    rclpy.try_shutdown()
    sys.exit(0 if d.checks and not summary['FAIL'] else 1)


if __name__ == '__main__':
    main()
