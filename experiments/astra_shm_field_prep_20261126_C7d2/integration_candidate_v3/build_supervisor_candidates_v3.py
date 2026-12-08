#!/usr/bin/env python3
"""저부하 통합 후보 v3 supervisor 설정 2종 생성(미배포·미적용). 입력은 *보존된 원본* mc3f_supervisor_locked.json — v2 후보(모든 Python 노드에 OPENBLAS 적용)는 건드리지 않고 별도로 보존한다.
변경점(원본 대비, stack 서비스 cmd 한 곳만):
  1) overlay 3개를 mc_trial_ws 뒤에 source: Astra NULL 수정 후보(전체 패키지) → Base r3 → [Depth-only 프로파일 overlay] → [필터 전용 OpenBLAS overlay] (마지막이 가장 우선)
  2) stack 에만 FASTRTPS_DEFAULT_PROFILES_FILE(16 MiB SHM XML) — agent 서비스는 변경 없음
  3) OPENBLAS/OMP 환경변수는 *stack 전체에 export 하지 않는다*(필터 래퍼가 필터 프로세스에만 설정)
  4) (보정판만) launch 인자 camera_z:=0.19 — 현재 TF 기본값 0.03 과 분리된 별도 파일. 피치는 현장 계측 전이라 *미포함*.
경로는 인자로 받는다(예시는 문서 참고). allow_motor_drive:=false·1.25 s timeout·C103·Fixed2(use_obstacle_memory)·start_slam/start_explore false(Agent 소유)·estimator 기본 f4 는 원본 그대로."""
import argparse, json
from pathlib import Path
ap = argparse.ArgumentParser()
ap.add_argument('--orig', required=True, help='보존된 mc3f_supervisor_locked.json')
ap.add_argument('--astra-overlay', required=True); ap.add_argument('--base-overlay', required=True)
ap.add_argument('--profile-overlay', required=True); ap.add_argument('--filter-overlay', required=True); ap.add_argument('--xml', required=True)
ap.add_argument('--out-dir', required=True); ap.add_argument('--suffix', default='', help='출력 파일명 접미사(예: _r2) — 기존 파일을 덮어쓰지 않기 위함')
a = ap.parse_args()
d = json.loads(Path(a.orig).read_text())
st = next(s for s in d['services'] if s['name'] == 'stack')
old = st['cmd']
mark = 'source /home/ROBOT_USER/Capstone1_limo/mc_trial_ws/install/setup.bash; set -u;'
assert old.count(mark) == 1 and 'OPENBLAS' not in old
src = ' '.join(f'source {p}/local_setup.bash;' for p in (a.astra_overlay, a.base_overlay, a.profile_overlay, a.filter_overlay))
new = old.replace(mark, 'source /home/ROBOT_USER/Capstone1_limo/mc_trial_ws/install/setup.bash; ' + src.replace('local_setup.bash;', 'local_setup.bash;') + ' set -u; export FASTRTPS_DEFAULT_PROFILES_FILE=' + a.xml + ';')
assert new != old
def emit(name, cmd, notice):
    dd = json.loads(json.dumps(d)); next(s for s in dd['services'] if s['name'] == 'stack')['cmd'] = cmd; dd['_candidate_notice'] = notice
    p = Path(a.out_dir) / name; p.write_text(json.dumps(dd, ensure_ascii=False, indent=1)); print('작성', p)
base_notice = ('저부하 통합 후보 v3(미배포·미검증). 원본 대비 stack cmd 의 overlay source 4줄과 FASTRTPS XML export 1줄만 다름. Depth-only 프로파일은 limo_capstone 프로파일 overlay, '
               'OPENBLAS/OMP 제한은 limo_depth_obstacles 필터 래퍼 overlay(필터 프로세스에만). 기존 TF 설정(camera_z 0.03/pitch 0) 유지. 사용 전 overlay 3개 생성(make_*_overlay.sh)·배포 승인 필요.')
emit(f'supervisor_candidate_v3{a.suffix}_NOT_DEPLOYED.json', new, base_notice)
cal = new.replace('depth_camera_profile:=light_15', 'depth_camera_profile:=light_15 camera_z:=0.19', 1); assert cal != new
emit(f'supervisor_candidate_v3{a.suffix}_calibrated_z0p19_NOT_DEPLOYED.json', cal, base_notice + ' [보정판] camera_z:=0.19(바퀴 접지면 기준, 사용자 실측 18~20 cm 의 후보값) 추가. 피치·롤은 현장 계측·평면 추정 전이라 미포함(현재 0). 기존 TF 판과 분리 보존.')
