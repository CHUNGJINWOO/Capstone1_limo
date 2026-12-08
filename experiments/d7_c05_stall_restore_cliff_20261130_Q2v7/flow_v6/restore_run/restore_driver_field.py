#!/usr/bin/env python3
"""[Claude-05 2026-11-30] 시뮬 전용: 현장 명령(map_field_restore.py save/restore)을 그대로 써서 같은 정상 경로를 확인하는 드라이버.

restore_driver.py의 탐색·정지 확인은 그대로 쓰고, 저장과 복구만 현장 도구를 같은 Central namespace의 하위 프로세스로 실행한다.
(namespace 진입 래퍼 central_map.sh는 실차 기동 스크립트의 pids.txt가 필요해 이 시험에는 들어가지 않는다.)
"""
import json
import math
import subprocess
import sys

import restore_driver as r                                           # argv의 OUT·SCEN은 그 모듈이 읽는다

d_checks = r.dg
TOOL = r.HERE / 'tool_stage' / 'map_field_restore.py'      # V6 실행 사본과 같이 모든 모듈이 한 폴더에 있는 사본


def field_tool(d, args, log_name):
    with open(r.OUT / log_name, 'w') as log:
        p = subprocess.Popen([sys.executable, '-s', '-B', str(TOOL), '--sim-time', *args], stdout=log, stderr=subprocess.STDOUT)
        d.until(lambda: p.poll() is not None, 240)
    if p.poll() is None:
        p.kill()
    lines = [l for l in (r.OUT / log_name).read_text().splitlines() if l.startswith(('SAVE_', 'RESTORE_'))]
    return p.poll(), lines[-1] if lines else 'NO_RESULT_LINE'


def scen_save(d):
    d.spin(3.0)
    if not r.explore(d, 'save'):
        return
    d.spin(6.0)
    rc, line = field_tool(d, ['save', '--out', str(r.OUT / 'save1')], 'field_save1.log')
    d.check('field_save_ok', rc == 0 and line.startswith('SAVE_OK'), line)
    ck = r.checkpoint_status(r.OUT / 'ckpt1')
    d.check('save_checkpoint_confirmed', bool(ck['confirmed_dirs']), ck)
    if rc != 0:
        return
    pose, gt = r.pose_now(d), d.gt()
    (r.OUT / 'save1_state.json').write_text(json.dumps({'pose': pose, 'gt': gt}, indent=1))
    r.stop_and_disarm(d, 'save')


def scen_resume(d):
    state = json.loads((r.OUT / 'save1_state.json').read_text())
    d.spin(5.0)
    gt = d.gt()
    d.check('resume_robot_not_moved_since_save', math.hypot(gt[0] - state['gt'][0], gt[1] - state['gt'][1]) < 0.02, (gt, state['gt']))
    t0 = r.time.time()
    rc, line = field_tool(d, ['restore', '--save', str(r.OUT / 'save1'), '--work', str(r.OUT / 'work')], 'field_restore.log')
    pose, gt = r.pose_now(d), d.gt()
    d.check('field_restore_pass', rc == 0 and line.startswith('RESTORE_PASS'), {'line': line, 'pose_error_to_gt': r.err_to_gt(pose, gt)})
    d.check('resume_no_motion_before_arm', not d.nonzero(since=t0) and d.travelled(t0) < 0.02,
            (len(d.nonzero(since=t0)), round(d.travelled(t0), 3)))
    if rc != 0 or not r.explore(d, 'resume'):
        return
    d.spin(6.0)
    rc, line = field_tool(d, ['save', '--out', str(r.OUT / 'save2')], 'field_save2.log')
    d.check('field_save_expanded_ok', rc == 0 and line.startswith('SAVE_OK'), line)
    if (r.OUT / 'save2' / 'graph.data').is_file():
        c1, res1, o1 = r.core.read_raster(r.OUT / 'save1')
        c2, res2, o2 = r.core.read_raster(r.OUT / 'save2')
        keep = r.restore.agreement(c1, res1, o1, r.verify_tool._Raster(c2, res2, o2))
        d.check('resume_expanded_map_keeps_saved_cells', int((c2 >= 0).sum()) > int((c1 >= 0).sum()),
                {'known_saved': int((c1 >= 0).sum()), 'known_expanded': int((c2 >= 0).sum()), 'agreement': keep})
    pose, gt = r.pose_now(d), d.gt()
    d.check('resume_final_pose_recorded', bool(pose), {'pose_error_to_gt': r.err_to_gt(pose, gt)})
    ck = r.checkpoint_status(r.OUT / 'ckpt2')
    d.check('resume_checkpoint_confirmed', bool(ck['confirmed_dirs']), ck)
    r.stop_and_disarm(d, 'resume')


r.scen_save, r.scen_resume = scen_save, scen_resume

if __name__ == '__main__':
    r.main()
