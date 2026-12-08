#!/usr/bin/env python3
"""복구 직후(모터 구동 전) 위치 정합 확인 — 파일로 받은 스캔·자세를 저장 지도와 대조한다. ROS·네트워크를 쓰지 않는다.

[기능] slam_toolbox deserialize_map 뒤에, 로봇이 정지한 상태에서
  (1) 지금 LiDAR 스캔이 '저장 당시의 지도'에서 지금 TF가 말하는 자세와 맞는지 판정하고
  (2) 선택: 복구 뒤 저장한 지도가 저장 당시 지도와 같은 칸을 가지는지 비교한다.
  판정만 한다. 위치를 설정하거나 지도를 바꾸거나 주행·맵핑을 시작하지 않는다. 통과해도 주행 승인이 아니다.

[원리] map_resume_check.Matcher를 그대로 쓴다. 각 광선의 끝점을 후보 자세로 지도에 옮겨 점유 칸 근처면 '맞음', 광선이 벽을
  지나가면 '관통'. 주어진 자세 주변(±0.3 m, ±15°)을 격자 탐색해 가장 좋은 자세를 찾고, 다른 자세가 비슷하면 '모호'.
  통과 = ALIGNMENT_CONSISTENT 이고, 찾은 자세와 TF 자세의 차이가 위치 0.12 m(목표 허용 거리) 이하·방향 5° 이하.
  방향 5°와 지도 일치 0.99/0.95는 근거가 약한 후보 값이다(실내 실측 미검증).

[실측 지도에서의 한계와 기준값 방식] 2026-11-19 실차 지도·스캔에 대 보면 올바른 자세에서도 벽 관통 비율이 0.1~0.5여서
  절대 기준(0.05 이하)을 통과하지 못한다(얇고 잡음 있는 벽, 가구·사람 흔적으로 추정). 그래서 복구 절차에서는 SLAM을 끄기 **전**
  같은 자리에서 한 번 측정해 두고(--baseline-out), 복구 뒤 로봇을 움직이지 않은 채 그 값과 비교한다(--baseline):
    TF 자세가 저장 전 자세와 0.12 m·5° 이내, 맞음 비율이 저장 전보다 0.05 넘게 낮지 않음, 관통 비율이 0.05 넘게 높지 않음.
  로봇이 움직였거나 자세가 틀리면 이 값이 달라진다. 대칭인 장소에서는 구별하지 못할 수 있어 사람의 화면 확인이 필요하다.

[데이터 흐름] 지도 폴더(map.yaml·map.pgm, free_thresh 0.196) + 스캔 YAML(`ros2 topic echo --once --full-length /scan_slam` 출력)
  + 자세 x y yaw(`tf2_echo map base_footprint`의 평행이동 [m]과 yaw [deg]) → JSON 한 개를 표준 출력.
[좌표·단위] map 좌표 [m], 각 입력은 도(deg). 스캔 각도는 로봇 x축 기준[rad], LiDAR는 base_footprint에서 x로 0.103 m 앞.
[종료값] 0 통과, 1 불통과(어긋남·모호·근거 부족·지도 불일치), 2 입력 오류.

사용:
  저장 전:   python3 -s -B map_resume_verify_scan.py --map-dir <저장 지도> --scan <scan_before.yaml> --pose X Y YAW_DEG --baseline-out <before.json>
  복구 뒤:   python3 -s -B map_resume_verify_scan.py --map-dir <저장 지도> --scan <scan_after.yaml> --pose X Y YAW_DEG --baseline <before.json>
             [--restored-map-dir <복구 뒤 저장한 지도>]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
import map_checkpoint_core as core                                    # noqa: E402
import map_restore_core as restore                                    # noqa: E402
import map_resume_check as resume                                     # noqa: E402

POSE_TOL_M = 0.12                   # [m] 찾은 자세와 TF 자세의 허용 차(Nav2 xy_goal_tolerance와 같은 값)
YAW_TOL_DEG = 5.0                   # [deg] 후보 값
FRACTION_TOL = 0.05                 # 저장 전 대비 맞음·관통 비율의 허용 악화량(후보 값)
MIN_BASE_HIT = 0.6                  # 저장 전 맞음 비율이 이보다 낮으면 기준값으로 쓰지 않는다(후보 값; 11-19 기록에서 정상 0.73~0.90, 이상 0.25)


class _Raster:
    """restore.agreement가 요구하는 모양(classes(), 원점, 해상도, 크기)으로 읽은 raster를 감싼다."""

    def __init__(self, classes, resolution, origin):
        self._c, self.resolution, self.origin = classes, resolution, origin
        self.height, self.width = classes.shape

    def classes(self):
        return self._c


def load_scan(path: Path):
    """echo 출력(문서 구분선 --- 포함)에서 첫 LaserScan을 읽는다. 잘린 출력('...')은 거부한다."""
    docs = [d for d in yaml.safe_load_all(path.read_text()) if isinstance(d, dict) and 'ranges' in d]
    if not docs:
        raise ValueError('ranges가 있는 스캔이 없다')
    m = docs[0]
    if any(isinstance(v, str) and v.strip() == '...' for v in m['ranges']):
        raise ValueError('스캔이 잘려 있다: echo에 --full-length를 붙인다')
    ranges = np.array([float(str(v).replace('.inf', 'inf').replace('.nan', 'nan')) for v in m['ranges']], dtype=float)
    return ranges, float(m['angle_min']), float(m['angle_increment']), str(m.get('header', {}).get('frame_id', ''))


def compare_baseline(out, base):
    """복구 뒤 측정(out)을 저장 전 측정(base)과 비교 → (통과 여부, 항목별 수치). 두 측정은 같은 지도·같은 자리여야 한다."""
    b, s = base['tf_pose'], out['tf_pose']
    dxy = math.hypot(s[0] - b[0], s[1] - b[1])
    dyaw = abs(math.degrees(math.atan2(math.sin(math.radians(s[2] - b[2])), math.cos(math.radians(s[2] - b[2])))))
    now, was = out['scores'] or {}, base.get('scores') or {}
    if base.get('map_sha256') != out.get('map_sha256') or 'hit_fraction' not in now or 'hit_fraction' not in was:
        return False, {'reason': 'BASELINE_NOT_COMPARABLE'}
    if was['hit_fraction'] < MIN_BASE_HIT:           # 저장 전부터 스캔과 지도가 맞지 않았다: 같아도 정합의 근거가 아니다
        return False, {'reason': 'BASELINE_WEAK', 'baseline_hit': was['hit_fraction']}
    d = {'pose_diff_m': round(dxy, 3), 'pose_diff_deg': round(dyaw, 2),
         'hit_drop': round(was['hit_fraction'] - now['hit_fraction'], 4),
         'through_rise': round(now['through_fraction'] - was['through_fraction'], 4)}
    ok = dxy <= POSE_TOL_M + 1e-9 and dyaw <= YAW_TOL_DEG + 1e-9 and d['hit_drop'] <= FRACTION_TOL + 1e-9 \
        and d['through_rise'] <= FRACTION_TOL + 1e-9 and now.get('beams', 0) >= 60
    return bool(ok), d


def verify(map_dir: Path, scan_path: Path, pose, restored_dir=None, baseline=None):
    classes, res, origin = core.read_raster(map_dir)
    if abs(origin[2]) > 1e-6:
        raise ValueError('회전된 원점의 지도는 지원하지 않는다')
    ranges, amin, ainc, frame = load_scan(scan_path)
    guess = (pose[0], pose[1], math.radians(pose[2]))
    result = resume.check_alignment(resume.Matcher(classes, res, origin[:2], ranges, amin, ainc), guess)
    out = {'alignment': result['verdict'], 'reason': result.get('reason'), 'scores': result.get('scores'),
           'beams_in_scan': int(len(ranges)), 'scan_frame': frame, 'tf_pose': [pose[0], pose[1], pose[2]]}
    ok = result['verdict'] == resume.CONSISTENT
    best = result.get('best_pose')
    out['map_sha256'] = hashlib.sha256((map_dir / 'map.pgm').read_bytes() + (map_dir / 'map.yaml').read_bytes()).hexdigest()
    # 저장 전·후 비교에는 '찾은 자세'가 아니라 TF 자세에서의 점수를 쓴다(탐색 결과가 흔들려도 같은 조건이 되도록).
    matcher = resume.Matcher(classes, res, origin[:2], ranges, amin, ainc)
    out['scores'] = {k: (round(x, 4) if isinstance(x, float) else x) for k, x in matcher.score(guess).items()}
    out['search_scores'] = result.get('scores')
    if best is not None:
        dxy = math.hypot(best[0] - guess[0], best[1] - guess[1])
        dyaw = abs(math.degrees(math.atan2(math.sin(best[2] - guess[2]), math.cos(best[2] - guess[2]))))
        out.update(best_pose=[best[0], best[1], round(math.degrees(best[2]), 2)], diff_m=round(dxy, 3), diff_deg=round(dyaw, 2))
        ok = ok and dxy <= POSE_TOL_M + 1e-9 and dyaw <= YAW_TOL_DEG + 1e-9
    if restored_dir is not None:
        c2, r2, o2 = core.read_raster(restored_dir)
        a = restore.agreement(classes, res, origin, _Raster(c2, r2, o2))
        same = (abs(r2 - res) <= 1e-6 and a['same_fraction'] is not None and a['same_fraction'] >= restore.SKEW_MIN_SAME
                and (a['occupied_same_fraction'] or 0.0) >= restore.SKEW_MIN_OCCUPIED_SAME)
        out['restored_map'] = dict(a, resolution=r2, ok=bool(same))
        ok = ok and same
    if baseline is not None:                         # 기준값 방식: 절대 판정(alignment)은 참고로만 남긴다
        ok, out['baseline_compare'] = compare_baseline(out, baseline)
        if restored_dir is not None:
            ok = ok and out['restored_map']['ok']
        out['criterion'] = 'baseline'
    else:
        out['criterion'] = 'absolute'
    out['pass'] = bool(ok)
    out['note'] = '통과해도 주행 승인이 아니다. 모터를 쓰기 전에 사람이 화면에서 지도와 로봇 위치를 확인한다.'
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map-dir', required=True)
    ap.add_argument('--scan', required=True)
    ap.add_argument('--pose', nargs=3, type=float, required=True, metavar=('X', 'Y', 'YAW_DEG'))
    ap.add_argument('--restored-map-dir')
    g = ap.add_mutually_exclusive_group()
    g.add_argument('--baseline-out', help='저장 전 측정을 이 새 파일에 기록한다(판정하지 않음, 종료값 0)')
    g.add_argument('--baseline', help='저장 전 측정 파일과 비교해 판정한다')
    a = ap.parse_args(argv)
    try:
        base = json.loads(Path(a.baseline).read_text()) if a.baseline else None
        out = verify(Path(a.map_dir), Path(a.scan), a.pose, Path(a.restored_map_dir) if a.restored_map_dir else None, base)
        if a.baseline_out:
            with open(a.baseline_out, 'x') as f:     # 덮어쓰지 않는다
                json.dump(out, f, ensure_ascii=False, indent=1)
            weak = out['scores'].get('hit_fraction', 0.0) < MIN_BASE_HIT
            print(json.dumps({'baseline_saved': a.baseline_out, 'baseline_weak': weak, 'tf_pose': out['tf_pose'], 'scores': out['scores'],
                              'absolute_alignment': out['alignment']}, ensure_ascii=False, indent=1))
            return 1 if weak else 0
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError, core.CheckpointError) as exc:
        print(json.dumps({'pass': False, 'error': '%s: %s' % (type(exc).__name__, exc)}, ensure_ascii=False))
        return 2
    print(json.dumps(out, ensure_ascii=False, indent=1))
    return 0 if out['pass'] else 1


if __name__ == '__main__':
    sys.exit(main())
