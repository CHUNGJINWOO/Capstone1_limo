#!/usr/bin/env python3
"""[d50] 얇은 돌출(선 5·10 mm) 오판 분석: 검출기 후보를 같은 오경보율에서 비교한다. 연구 코드, 주행에 연결하지 않는다.

왜 기존 판정기(d49)가 5 mm 선을 통과로 내는가
  판정기의 평탄 허용 12 mm 는 실차 평지의 칸 높이 산포에 맞춘 값이다. 5 mm 는 그 아래이므로 '한 칸의 높이'만으로는
  잡음과 구별되지 않는다. 가로로 놓인 선은 여러 칸(폭 방향)에 같은 부호의 잔차를 남기므로, 폭 방향 중앙값으로
  모으면 독립 잡음은 약 1/√N 로 줄고 선의 높이는 남는다(선 적분). 선이 진행 방향과 나란하거나 짧으면 이 이득은 없다.

검출기(점수가 문턱을 넘으면 '의심'. 높이 단위 m)
  D1 국소 대비  : 칸의 최고값 − 주변(±5, ±10 cm 두 해상도) 중앙 높이의 중앙값
  D2 평면 잔차  : 구역에 맞춘 평면 위로 튀어나온 최고값의 99 백분위(다중 평면은 구현하지 않음)
  D3 선 적분    : 행(x)마다 [최고값 − 앞·뒤 행 지면 평균] 을 폭 방향 중앙값으로 모은 최댓값
  D4 칸 내 폭   : 행마다 (최고 − 최저)의 폭 방향 중앙값의 최댓값(분산 보존 지표)
  D0 기존 판정기(d49 classify ≠ TRAVERSABLE). 문턱은 d49 값 그대로.

절차(평가 분리)
  dev   : d49 에서 설정을 만지며 본 기록(west2, manual9)의 '실제 통과 평지'로 D1~D4 문턱을 오경보 5%에 맞추고 파일로 고정한다.
  indep : 고정 문턱을 그대로, 조정에 쓰지 않은 기록(manual4 정지 2곳, 11-27 평지 정지 2회)에 한 번 적용한다.
          11-27 은 TF 의 카메라 높이가 비어 있어 그 장면 바닥에 평면을 맞춰 장착값을 정한다(평지에 유리한 보정).
  합성 선은 광선-상자 교차이며 실제 전선의 센서 응답이 아니다. 실제 바닥 전선 기록은 없다.

사용: thin_eval.py dev <frozen.json(새)> <결과.json(새)>   |   thin_eval.py indep <frozen.json> <결과.json(새)>
      마지막 인자 anchored: 합성을 측정 바닥에 놓는다(inject_anchored.py). dev anchored 는 기존 frozen 을 확인만 한다.
      (indep 는 ROS 2 환경 필요: 11-27 원본 bag 읽기)
"""
import glob
import hashlib
import json
import sqlite3
import sys
import warnings
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import ground_state as G  # noqa: E402
import data as D  # noqa: E402
import eval_traversability as E  # noqa: E402
import traversability as T  # noqa: E402
from eval_methods import traversed  # noqa: E402
import inject_anchored as A  # noqa: E402

KINDS = ('cable5', 'cable10', 'box2', 'sill24')
AT, REGION_X, REGION_Y, WINDOW = 0.8, (0.65, 1.05), 0.25, (0.70, 1.00)
DETECTORS = ('D1_contrast', 'D2_plane', 'D3_line', 'D4_spread')
FLAT_STATIC = ('raw_results/limo_runs/20261127T093303_session_v3b_static_record_flat_floor_static_01/*/bag',
               'raw_results/limo_runs/20261127T100235_session_v3b_static_record_flat_floor_static_02/*/bag')


def scores(m):
    fresh = m.layer('age') <= 8.0
    med, lo, hi = (np.where(fresh, m.layer(k), np.nan) for k in ('med', 'lo', 'hi'))
    xs = m.x0 + (np.arange(m.nx) + 0.5) * m.cell
    ys = -m.y1 + (np.arange(m.ny) + 0.5) * m.cell
    rows = np.flatnonzero((xs >= REGION_X[0]) & (xs <= REGION_X[1]))
    cols = np.flatnonzero(np.abs(ys) <= REGION_Y)
    out = dict.fromkeys(DETECTORS, 0.0)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)       # 전부 미관측인 창은 nan 으로 두고 아래에서 건너뛴다
        contrast = []
        for k in (2, 4):
            for r in rows:
                for c in cols:
                    if np.isfinite(hi[r, c]):
                        base = np.nanmedian(med[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1])
                        contrast.append(hi[r, c] - base)
        contrast = np.array(contrast, float)
        contrast = contrast[np.isfinite(contrast)]
        if len(contrast):
            out['D1_contrast'] = float(np.sort(contrast)[-3:].min())      # 가장 큰 3칸이 모두 넘어야(한 칸 잡음 억제)
        sub = np.ix_(rows, cols)
        gx, gy = np.meshgrid(xs[rows], ys[cols], indexing='ij')
        z, h = med[sub], hi[sub]
        keep = np.isfinite(z)
        if keep.sum() > 30:
            for _ in range(3):                                          # 위로 튄 칸을 빼며 다시 맞춘다
                A = np.c_[gx[keep], gy[keep], np.ones(keep.sum())]
                coef = np.linalg.lstsq(A, z[keep], rcond=None)[0]
                res = z - (coef[0] * gx + coef[1] * gy + coef[2])
                keep = np.isfinite(z) & (np.abs(res) < 0.012)
                if keep.sum() <= 30:
                    break
            above = (h - (coef[0] * gx + coef[1] * gy + coef[2]))
            above = above[np.isfinite(above)]
            if len(above):
                out['D2_plane'] = float(np.percentile(above, 99))
        for r in rows:
            before = np.nanmedian(med[r - 4:r - 1, :][:, cols], axis=0)
            after = np.nanmedian(med[r + 2:r + 5, :][:, cols], axis=0)
            both = np.where(np.isfinite(before) & np.isfinite(after), (before + after) / 2, np.where(np.isfinite(before), before, after))
            res = hi[r, cols] - both
            if np.isfinite(res).sum() >= 0.5 * len(cols):
                out['D3_line'] = max(out['D3_line'], float(np.nanmedian(res)))
            spread = hi[r, cols] - lo[r, cols]
            if np.isfinite(spread).sum() >= 0.5 * len(cols):
                out['D4_spread'] = max(out['D4_spread'], float(np.nanmedian(spread)))
    return out


def sample(rec, i):
    """한 장면의 원본·합성별 점수와 d49 판정."""
    t = rec.frames_t[i]
    row = {}
    for name, injected in [('clean', None)] + [(f'{k}/{mode}', (k, AT, mode)) for k in KINDS for mode in ('optimistic', 'pessimistic')]:
        m = E.build(rec, t, injected)
        row[name] = {**scores(m), 'D0': T.classify(m, *WINDOW)['class']}
    return row


class StaticRecording:
    """11-27 원본(raw 16UC1) 정지 bag. IMU·odom 없음: 자세는 고정, 카메라 높이·기울기는 그 장면 바닥 평면에 맞춘다."""

    def __init__(self, bag, count=10):
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import CameraInfo, Image
        k, frames, times = None, [], []
        for db in sorted(glob.glob(str(bag) + '/*.db3')):
            c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
            ids = {i: n for i, n in c.execute('select id,name from topics')}
            for tid, recv, data in c.execute('select topic_id,timestamp,data from messages order by id'):
                if ids[tid] == '/camera/depth/camera_info' and k is None:
                    k = list(deserialize_message(data, CameraInfo).k)
                elif ids[tid] == '/camera/depth/image_raw':
                    msg = deserialize_message(data, Image)
                    frames.append(np.frombuffer(bytes(msg.data), np.uint16).reshape(msg.height, msg.width)[::2, ::2].copy())
                    times.append(recv * 1e-9)
        self.depth, self.frames_t = np.stack(frames), np.array(times)
        self.pick = np.linspace(len(times) // 3, len(times) - 1, count).astype(int)
        v, u = np.mgrid[0:200, 0:320] * 2
        body = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
        self.rays = np.stack([(u - k[2]) / k[0], (v - k[5]) / k[4], np.ones(u.shape)], -1) @ body.T
        self.cam_t = np.array([0.083, 0.030, 0.19])
        self.level = np.array([0.0, 0.0, 1.0])
        self.fit = []
        for _ in range(3):
            z = np.median(self.depth[self.pick], axis=0) * 0.001
            ok = (z > 0.2) & (z < 2.0)
            got = D.near_plane((self.rays[ok] * z[ok, None] + self.cam_t)[::2], band=0.12)
            if got is None:
                raise ValueError('바닥 평면을 맞출 수 없음')
            a, b, c = got[0]
            R = D.rotation_between(np.array([-a, -b, 1.0]), self.level)
            self.rays, self.cam_t = self.rays @ R.T, R @ (self.cam_t - np.array([0, 0, c]))
            self.fit.append({'slope_x': round(float(a), 4), 'slope_y': round(float(b), 4), 'offset_m': round(float(c), 4), 'inlier': round(float(got[1]), 2)})

    def pose(self, t):
        z = np.zeros_like(np.asarray(t, float))
        return z, z, z

    def up(self, t):
        return self.level


def summarise(rows, thr):
    out = {}
    for name in rows[0]:
        n = len(rows)
        flags = {d: np.array([r[name][d] > thr[d] for r in rows]) for d in DETECTORS}
        classes = [r[name]['D0'] for r in rows]
        v = {'n': n, 'D0_not_traversable_pct': round(100 * np.mean([c != 'TRAVERSABLE' for c in classes]), 1),
             'D0_classes': {c: classes.count(c) for c in sorted(set(classes))}}
        for d in DETECTORS:
            v[d + '_flag_pct'] = round(float(100 * flags[d].mean()), 1)
        v['D0_or_D3_flag_pct'] = round(float(100 * np.mean([f or c != 'TRAVERSABLE' for f, c in zip(flags['D3_line'], classes)])), 1)
        out[name] = v
    return out


def show(title, s):
    print('==', title)
    for name, v in s.items():
        print(f"  {name:22s} n={v['n']:3d} D0 {v['D0_not_traversable_pct']:5.1f} " + ' '.join(f"{d} {v[d + '_flag_pct']:5.1f}" for d in DETECTORS)
              + f" | D0|D3 {v['D0_or_D3_flag_pct']:5.1f}  {v['D0_classes']}")


def main(mode, frozen, out, anchor='nominal'):
    if anchor == 'anchored':
        E.J.inject = A.inject                       # 합성 기준만 바꾼다. 검출기·문턱은 그대로
    if Path(out).exists() or (mode == 'dev' and anchor == 'nominal' and Path(frozen).exists()):
        sys.exit('출력이 이미 있음')
    result = {'mode': mode, 'injection_anchor': anchor, 'inject_at_m': AT, 'region_x': REGION_X, 'region_y': REGION_Y, 'sets': {}}
    if mode == 'dev':
        rows = []
        for name in ('west2', 'manual9'):
            rec = G.load(name)
            pool = [i for i in range(0, len(rec.frames_t), 4) if traversed(rec, i)]
            rows += [sample(rec, i) for i in pool[::max(1, len(pool) // 25)][:25]]
        thr = {d: float(np.quantile([r['clean'][d] for r in rows], 0.95)) for d in DETECTORS}
        if anchor == 'nominal':
            Path(frozen).write_text(json.dumps({'thresholds_m': thr, 'calibrated_on': 'west2+manual9 traversed floor', 'target_false_alarm': 0.05}, indent=1))
        else:                                     # 고정 파일을 다시 쓰지 않는다(clean 장면은 합성과 무관해 문턱이 같아야 함)
            assert thr == json.loads(Path(frozen).read_text())['thresholds_m']
        result['sets']['dev(west2+manual9)'] = summarise(rows, thr)
    else:
        thr = json.loads(Path(frozen).read_text())['thresholds_m']
        result['frozen_sha256'] = hashlib.sha256(Path(frozen).read_bytes()).hexdigest()
        rec = G.load('manual4')
        # 눈으로 앞 바닥이 비어 있음을 확인한 정지 2곳(장면 30~430, 630~1530). 같은 곳의 반복 장면은 독립 표본이 아니다.
        for label, ids in (('manual4_spotA', range(60, 431, 40)), ('manual4_spotB', range(660, 1531, 96))):
            result['sets'][label] = summarise([sample(rec, i) for i in ids], thr)
        for n, pattern in enumerate(FLAT_STATIC, 1):
            bag = glob.glob(str(D.ROOT / 'local_data' / pattern))[0]
            rec = StaticRecording(bag)
            result.setdefault('plane_fit', {})[f'flat{n}'] = {'steps': rec.fit, 'camera_height_m': round(float(rec.cam_t[2]), 4)}
            result['sets'][f'1127_flat{n}'] = summarise([sample(rec, int(i)) for i in rec.pick], thr)
    result['thresholds_m'] = thr
    if anchor == 'anchored':
        result['anchor_fits'] = dict(A.stats)
        print('anchor', A.stats)
    print({k: round(v * 1000, 1) for k, v in thr.items()}, 'mm')
    for k, v in result['sets'].items():
        show(k, v)
    if 'plane_fit' in result:
        print({k: (v['camera_height_m'], v['steps'][-1]) for k, v in result['plane_fit'].items()})
    Path(out).write_text(json.dumps(result, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    main(*sys.argv[1:])
