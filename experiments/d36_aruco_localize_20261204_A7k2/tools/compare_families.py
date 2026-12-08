#!/usr/bin/env python3
"""ArUco 4x4 와 AprilTag 36h11 비교(로봇 접속 없음).

사용
  compare_families.py synth <새 결과 폴더>
      합성 영상 격자(거리·시선각·흐림/잡음): 검출률, 위치·방향 오차, 처리 시간.
  compare_families.py video <새 결과 폴더> <영상·폴더 …> [--expect aruco_4x4_50:30,31 --expect apriltag_36h11:130,131]
      [--camera cam.json --registry <폴더|파일>] [--step 1] [--limit 0]
      같은 녹화본을 세 설정에 똑같이 먹인다. --expect 에 없는 번호의 검출은 '예상 밖'(오검출 후보)으로 따로 센다.
      --expect 를 주지 않으면 모든 검출이 예상 밖이다(표지 없는 녹화의 오검출 시험).

학습 메모
  * 처리 시간은 OpenCV 스레드 1개로 장면마다 잰 벽시계(ms)와 프로세스 CPU 시간이다. 노트북 값이며 LIMO(저전력 CPU) 값이 아니다.
  * 두 표지가 같은 장면에 나란히 있어야 '같은 조건' 비교가 된다. 따로 찍은 녹화끼리의 검출률은 조건 차이가 섞인다.
  * 합성 영상은 렌즈 왜곡·롤링셔터·노출·반사가 없다. 실제 성능 순위의 근거가 아니다.
  * 장면이 0장이면 실패로 끝낸다.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'aruco'))
sys.path.insert(0, str(ROOT / 'tests'))
import markers as M                      # noqa: E402
from frames import read_frames           # noqa: E402

# (이름, 종류, 꼭짓점 다듬기)
SETUPS = (('aruco/subpix', 'aruco_4x4_50', 'subpix'),
          ('april/subpix', 'apriltag_36h11', 'subpix'),
          ('april/apriltag', 'apriltag_36h11', 'apriltag'))


def timed_detect(gray, family, refine):
    w, c = time.perf_counter(), time.process_time()
    found = M.detect(gray, family, refine)
    return found, (time.perf_counter() - w) * 1000, (time.process_time() - c) * 1000


def stats(ms):
    a = np.asarray(ms)
    return {'mean_ms': round(float(a.mean()), 2), 'p50_ms': round(float(np.percentile(a, 50)), 2),
            'p95_ms': round(float(np.percentile(a, 95)), 2), 'max_ms': round(float(a.max()), 2)}


def synth(out):
    import test_aruco as T                                     # 합성 영상 생성기를 그대로 쓴다
    marker = T.M30
    conditions = {'clean': {'noise': 3.0, 'blur': 0.8}, 'harsh': {'noise': 9.0, 'blur': 1.8}}
    rows = []
    for cond, kw in conditions.items():
        for d in (0.7, 1.0, 1.5, 2.0, 2.5, 3.0):
            for view in (0, 20, 40, 55, 65, 72):
                for seed in (1, 2, 3):
                    robot = T.looking_at(marker, d, view if seed % 2 else -view, 6 * (seed - 2))
                    for name, family, refine in SETUPS:
                        ident = 30 if family == 'aruco_4x4_50' else 130
                        rng = np.random.default_rng(seed * 1000 + int(d * 10) + view)   # 두 종류에 같은 잡음
                        img = T.render(robot, {ident: marker}, rng, family=family, **kw)
                        found, ms, cpu = timed_detect(img, family, refine)
                        row = {'cond': cond, 'd': d, 'view': view, 'seed': seed, 'setup': name, 'ms': ms, 'cpu_ms': cpu,
                               'hit': ident in found, 'extra': sorted(i for i in found if i != ident)}
                        if row['hit']:
                            sols = M.marker_in_base(found[ident], T.CAM, T.SIZE)
                            row['usable'] = bool(sols)
                            if sols:
                                x, y, yaw = M.robot_from_marker(sols[0], marker)
                                row['pos_err_m'] = math.hypot(x - robot[0], y - robot[1])
                                row['yaw_err_deg'] = math.degrees(abs(M.wrap(yaw - robot[2])))
                                row['ambiguous'] = len(sols) > 1 and sols[1]['err'] < max(sols[0]['err'], 0.05) * M.AMBIG_ERR_RATIO
                        rows.append(row)
    summary = {}
    for name, _, _ in SETUPS:
        for cond in conditions:
            r = [x for x in rows if x['setup'] == name and x['cond'] == cond]
            sure = [x for x in r if x.get('usable') and not x['ambiguous']]
            s = {'images': len(r), 'detected': sum(x['hit'] for x in r), 'usable': sum(bool(x.get('usable')) for x in r),
                 'unambiguous': len(sure), 'unexpected_ids': sum(len(x['extra']) for x in r)}
            if sure:
                for key in ('pos_err_m', 'yaw_err_deg'):
                    v = [x[key] for x in sure]
                    s[key] = {'median': round(float(np.median(v)), 3), 'p95': round(float(np.percentile(v, 95)), 3), 'max': round(max(v), 3)}
            s['detect_by_distance'] = {str(d): sum(x['hit'] for x in r if x['d'] == d) for d in (0.7, 1.0, 1.5, 2.0, 2.5, 3.0)}
            s['detect_by_view_deg'] = {str(v): sum(x['hit'] for x in r if x['view'] == v) for v in (0, 20, 40, 55, 65, 72)}
            s['time'] = stats([x['ms'] for x in r])
            s['cpu_mean_ms'] = round(float(np.mean([x['cpu_ms'] for x in r])), 2)
            summary[f'{name} {cond}'] = s
    (out / 'rows.json').write_text(json.dumps(rows))
    return summary


def video(out, a):
    expect = {}
    for item in a.expect or []:
        family, ids = item.split(':')
        if family not in M.FAMILIES:
            raise SystemExit('모르는 표지 종류: ' + family)
        expect[family] = {int(i) for i in ids.split(',')}
    camera = M.Camera.load(a.camera) if a.camera else None
    regs = M.load_registries(a.registry) if a.registry else []
    acc = {n: {'ms': [], 'cpu': [], 'hits': {}, 'unexpected': {}, 'unexpected_big': 0, 'side': [], 'det': []} for n, _, _ in SETUPS}
    frames = 0
    for gray in read_frames(a.inputs, a.step, limit=a.limit or None):
        frames += 1
        order = SETUPS[frames % len(SETUPS):] + SETUPS[:frames % len(SETUPS)]   # 먼저 돈 설정이 캐시에서 불리하지 않게 돌려 가며
        for name, family, refine in order:
            found, ms, cpu = timed_detect(gray, family, refine)
            s = acc[name]
            s['ms'].append(ms)
            s['cpu'].append(cpu)
            s['det'].append(found)
            for i, c in found.items():
                side = float(np.mean([np.linalg.norm(c[k] - c[(k + 1) % 4]) for k in range(4)]))
                if i in expect.get(family, ()):
                    s['hits'][i] = s['hits'].get(i, 0) + 1
                    s['side'].append(side)
                else:
                    s['unexpected'][i] = s['unexpected'].get(i, 0) + 1
                    s['unexpected_big'] += side >= M.MIN_SIDE_PX
    if not frames:
        raise SystemExit('FAIL 읽은 장면이 0장')
    summary = {'frames': frames, 'inputs': a.inputs, 'step': a.step, 'expect': {k: sorted(v) for k, v in expect.items()}}
    for name, family, _ in SETUPS:
        s = acc[name]
        r = {'time': stats(s['ms']), 'cpu_mean_ms': round(float(np.mean(s['cpu'])), 2),
             'expected_hits': {str(k): v for k, v in sorted(s['hits'].items())},
             'unexpected_ids': {str(k): v for k, v in sorted(s['unexpected'].items())}, 'unexpected_usable_size': s['unexpected_big']}
        if s['side']:
            r['side_px'] = {'min': round(min(s['side']), 1), 'median': round(float(np.median(s['side'])), 1)}
        if camera is not None and any(M.family_of(x) == family for x in regs):
            size = (camera.width, camera.height)
            if gray.shape[::-1] != size:
                raise SystemExit(f'장면 크기 {gray.shape[::-1]} 가 보정값 {size} 와 다르다')
            r['estimate'] = M.estimate(s['det'][:90], regs, camera, family=family)      # 정지 녹화일 때만 뜻이 있다
        summary[name] = r
    return summary


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='mode', required=True)
    p = sub.add_parser('synth'); p.add_argument('out')
    p = sub.add_parser('video'); p.add_argument('out'); p.add_argument('inputs', nargs='+'); p.add_argument('--expect', action='append')
    p.add_argument('--camera'); p.add_argument('--registry'); p.add_argument('--step', type=int, default=1); p.add_argument('--limit', type=int, default=0)
    a = ap.parse_args()
    cv2.setNumThreads(1)
    out = Path(a.out)
    out.mkdir(parents=True)
    summary = synth(out) if a.mode == 'synth' else video(out, a)
    summary_doc = {'opencv': cv2.__version__, 'threads': 1, 'mode': a.mode, 'summary': summary}
    (out / 'summary.json').write_text(json.dumps(summary_doc, indent=1, ensure_ascii=False))
    print(json.dumps(summary_doc, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
