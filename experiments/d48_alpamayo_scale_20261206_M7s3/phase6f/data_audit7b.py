"""[d48] Phase 7B: 학습·검증 자료의 중복·편중·감독 신호 감사 (원본 읽기 전용, GPU 미사용).

알고리즘 원리와 데이터 흐름
  1) 학습이 실제로 읽는 '공식 prepared 폴더'에서 행마다 현재 영상 JPEG 의 SHA-256, 32x18 흑백 축소상, 이력 영상 SHA, 정답을 읽는다.
  2) LIMO 12-05 행은 원본(UVC 조각, rosbag 압축 RGB)을 다시 훑어 SHA 로 촬영 시각·녹화를 되찾는다.
  3) 정답 검산(작성 코드와 독립): 현재 시각 자세 p0 를 기준으로 몸체 좌표 변환 rel = R(-yaw0)(p - p0), 상대 yaw 를
     뒤 영상 시각들에서 계산해, 8개 정답 각각과 일치하는 시각 t_k 를 순서대로 찾는다. 잔차가 크면 시간 정렬·좌표·yaw 규약
     중 하나가 틀린 것이다. 찾은 t_k 로 이동 단계 정답의 실제 소요 시간·속도를 얻는다(모델 출력에는 시간이 없다).
  4) 영상-자세 시각 어긋남: 연속 영상의 가로 이동량(열 평균 프로파일 상관)과 EKF yaw 변화의 상관이 최대가 되는 지연을 찾는다.
     로봇이 왼쪽(+yaw)으로 돌면 화면 내용은 오른쪽(+픽셀)으로 흐른다.
좌표계: 정답 [전방 m, 왼쪽 m, yaw rad], 왼쪽 회전 +. EKF(odometry/filtered)는 참값이 아니다.

사용: (d45 env) python data_audit7b.py <새 출력 폴더>
"""
import bisect
import glob
import hashlib
import io
import json
import math
import sqlite3
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / 'experiments/d45_alpamayo_train_20261205_T3k1/scripts'))
import build_gazebo_subset as G                 # noqa: E402
import build_limo1205_manual_subset as M        # noqa: E402
import build_limo1205_subset as B               # noqa: E402
from alpamayo2edge_robotics_sft.dataset import PreparedEpisodes, open_frames   # noqa: E402

D45 = ROOT / 'local_data/d45_alpamayo_T3k1'
D48 = ROOT / 'local_data/d48_alpamayo_scale_M7s3'
SETS = {n: D45 / 'prepared' / n for n in ('train', 'val', 'test', 'gz_train', 'gz_val')}
SETS.update({f'limo_{n}': D45 / 'limo1205_v2/prepared' / n for n in ('train_uvc', 'train_rgbd', 'train_manual', 'val_uvc', 'val_manual')})
SETS.update({f'd48_{p.name}': p for p in sorted((D48 / 'prepared').iterdir())})
LIMO_TRAIN = ['limo_train_uvc', 'limo_train_rgbd', 'limo_train_manual']
LIMO_VAL = ['limo_val_uvc', 'limo_val_manual']


def sha(b):
    return hashlib.sha256(b).hexdigest()


def thumb(b):
    im = Image.open(io.BytesIO(b))
    im.draft('L', (160, 100))
    v = np.asarray(im.convert('L').resize((32, 18), Image.BILINEAR), np.float32).ravel()
    v -= v.mean()
    return v / max(np.linalg.norm(v), 1e-6)


def read_sets():
    rows = []
    for name, folder in SETS.items():
        ds = PreparedEpisodes(folder, last_row_extra_copies=0)
        cache = {}
        for i in range(len(ds)):
            ep, row = (int(v) for v in ds.samples[i])
            entry = ds.episodes[ep]
            first = int(ds._first_row[ep])
            eid = entry['episode_id']
            if eid not in cache:
                cache = {eid: []}
                with open_frames(ds.folder, eid) as f:
                    for r in range(entry['rows']):
                        a, b = (int(v) for v in ds.frame_spans[first + r])
                        f.seek(a)
                        blob = f.read(b - a)
                        cache[eid].append((sha(blob), thumb(blob)))
            from alpamayo2edge_robotics_sft.dataset import history_frame_indices
            rows.append({'set': name, 'episode': eid, 'row': row, 'rows_in_episode': entry['rows'], 'goal': entry['goal'],
                         'sha': cache[eid][row][0], 'thumb': cache[eid][row][1],
                         'history': [cache[eid][k][0] for k in history_frame_indices(row)],
                         'way': np.array(ds.waypoints[first + row], np.float64)})
    return rows


def limo_sources(wanted):
    """SHA -> (시각, 녹화, 원본 파일). 원본을 훑되 필요한 SHA 만 남긴다."""
    found, series = {}, defaultdict(list)

    def add(t, rec, file, blob):
        h = sha(blob)
        series[rec].append((t, h, file))
        if h in wanted:
            found.setdefault(h, (t, rec, file))

    uvc = B.uvc_frames()
    handles = {}
    for t, rec, path, off, size in uvc:
        f = handles.get(path) or handles.setdefault(path, open(path, 'rb'))
        f.seek(off)
        add(t, 'uvc:' + rec, str(path), f.read(size))
    dbs = [(None, p) for p in sorted(glob.glob(str(B.FIELD / 'field1205_b10/rtab/field1205_rtab_west2/bag/*.db3')))]
    dbs += [(n, p) for n, ps in sorted(M.manual_recordings().items()) for p in ps]
    seen = set()
    for name, db in dbs:
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        tid = c.execute("select id from topics where name='/rec/rgb/compressed'").fetchone()
        if not tid:
            continue
        rec = 'rgbd:rtab_west2' if name is None else 'bag:' + name
        for (d,) in c.execute('select data from messages where topic_id=? order by timestamp', (tid[0],)):
            t, blob = G.compressed(d)
            if (rec, round(t, 4)) in seen:                 # 같은 bag 의 사본
                continue
            seen.add((rec, round(t, 4)))
            add(t, rec, db, blob)
    for v in series.values():
        v.sort()
    return found, series


def ekf_audit(topic):
    """모든 bag 의 자세 표본. 같은 시각에 다른 값(충돌)과 0.2 s 안의 자세 점프를 센다."""
    seen, conflicts, per_bag = {}, 0, {}
    for db in sorted(glob.glob(str(B.FIELD / 'field1205_*' / '**' / '*.db3'), recursive=True)):
        if 'bag' not in db:
            continue
        data = B.bag_messages(db, topic)
        per_bag[db] = len(data)
        for d in data:
            t, pose = G.odometry(d)
            k = round(t, 4)
            if k in seen and math.dist(seen[k][1][:2], pose[:2]) > 1e-6:
                conflicts += 1
            seen[k] = (t, pose)
    out = sorted(seen.values())
    jumps = []
    for (ta, a), (tb, b) in zip(out, out[1:]):
        if 0 < tb - ta <= 0.2 and math.dist(a[:2], b[:2]) > 0.15:
            jumps.append({'t': tb, 'dt': round(tb - ta, 4), 'm': round(math.dist(a[:2], b[:2]), 3)})
    return [t for t, _ in out], out, {'samples': len(out), 'bags': sum(v > 0 for v in per_bag.values()),
                                      'same_stamp_conflicts': conflicts, 'jumps_over_0.15m_within_0.2s': len(jumps), 'jump_examples': jumps[:10]}


def relative(p0, p):
    dx, dy = p[0] - p0[0], p[1] - p0[1]
    c, s = math.cos(p0[2]), math.sin(p0[2])
    return c * dx + s * dy, -s * dx + c * dy, math.remainder(p[2] - p0[2], 2 * math.pi)


def locate(row, t0, stamps, times, odo):
    """정답 8점의 시각을 같은 녹화의 뒤 영상 시각에서 순서대로 찾는다. 반환: (t_k 8개, 최대 위치 잔차 m, 최대 yaw 잔차 rad)."""
    p0 = B.pose_at(times, odo, t0)
    if p0 is None:
        return None
    way = row['way'].reshape(8, 3)
    cand = []
    for t in stamps[bisect.bisect_left(stamps, t0):bisect.bisect_right(stamps, t0 + 120)]:
        p = B.pose_at(times, odo, t)
        if p:
            cand.append((t, relative(p0, p)))
    found, j, worst_p, worst_y = [], 0, 0.0, 0.0
    for k in range(8):
        best = None
        for i in range(j, len(cand)):
            t, r = cand[i]
            ep = math.hypot(r[0] - way[k, 0], r[1] - way[k, 1])
            ey = abs(math.remainder(r[2] - way[k, 2], 2 * math.pi))
            score = ep + 0.2 * ey
            if best is None or score < best[0] - 1e-12:
                best = (score, i, t, ep, ey)
            if score < 2e-4:
                break
        if best is None:
            return None
        _, j, t, ep, ey = best
        found.append(t)
        worst_p, worst_y = max(worst_p, ep), max(worst_y, ey)
    return found, worst_p, worst_y


def supervision(way, goal):
    w = way.reshape(8, 3)
    pts = np.vstack([[0, 0], w[:, :2]])
    step = np.hypot(*np.diff(pts, axis=0).T)
    yaw = np.concatenate([[0], w[:, 2]])
    dyaw = np.array([math.remainder(v, 2 * math.pi) for v in np.diff(yaw)])
    net = float(np.degrees(dyaw.sum()))
    length = float(step.sum())
    if np.abs(way).max() < 1e-6:
        shape = 'stop_all_zero'
    elif length < 0.15 and abs(net) >= 20:
        shape = 'in_place'
    elif length < 0.3 and abs(net) < 20:
        shape = 'short'
    elif (np.degrees(dyaw) > 5).any() and (np.degrees(dyaw) < -5).any():
        shape = 's_curve'
    else:
        shape = 'left' if net > 20 else 'right' if net < -20 else 'straight'
    g = goal.lower()
    contradiction = None
    if g.startswith('turn left') or 'bear left' in g or 'to the left' in g:
        contradiction = net < -15 or (abs(net) < 10 and 'and stop' not in g)
    elif g.startswith('turn right') or 'bear right' in g or 'to the right' in g:
        contradiction = net > 15 or (abs(net) < 10 and 'and stop' not in g)
    elif g.startswith('go straight') or g.startswith('walk forward'):
        contradiction = abs(net) > 30
    halted = bool(step[-1] < 1e-6 and np.abs(w[-1] - w[-2]).max() < 1e-6)
    return {'end': [float(v) for v in w[-1]], 'length_m': length, 'net_yaw_deg': net, 'shape': shape, 'ends_halted': halted,
            'command_contradiction': contradiction}


def overlap_seconds(intervals):
    total, union, end = 0.0, 0.0, None
    for a, b in sorted(intervals):
        total += b - a
        if end is None or a > end:
            union += b - a
            end = b
        elif b > end:
            union += b - end
            end = b
    return total, union


def sync_lag(series, times, odo, limit=2500):
    """영상 가로 이동량과 yaw 변화의 상관이 최대인 지연(s). +면 영상 시각에 lag 를 더한 자세가 더 잘 맞는다."""
    rows = [x for x in series]
    pairs = []
    for (ta, _, fa), (tb, _, fb) in zip(rows, rows[1:]):
        if 0.05 <= tb - ta <= 0.25:
            pa, pb = B.pose_at(times, odo, ta), B.pose_at(times, odo, tb)
            if pa and pb and abs(math.remainder(pb[2] - pa[2], 2 * math.pi)) > math.radians(1.0):
                pairs.append((ta, tb))
    if len(pairs) < 100:
        return None
    pairs = pairs[:: max(1, len(pairs) // limit)]
    return pairs


def profile(blob):
    im = Image.open(io.BytesIO(blob))
    im.draft('L', (320, 200))
    a = np.asarray(im.convert('L').resize((160, 100)), np.float32)[20:80]
    v = np.diff(a, axis=1).mean(axis=0)
    return v - v.mean()


def shift(a, b, span=40):
    scores = []
    for s in range(-span, span + 1):
        x, y = (a[:len(a) - s], b[s:]) if s >= 0 else (a[-s:], b[:s])
        scores.append(float(x @ y) / max(np.linalg.norm(x) * np.linalg.norm(y), 1e-9))
    i = int(np.argmax(scores))
    if 0 < i < len(scores) - 1:                          # 3점 포물선 보정(부화소)
        l, c, r = scores[i - 1:i + 2]
        d = 0.5 * (l - r) / (l - 2 * c + r) if abs(l - 2 * c + r) > 1e-9 else 0.0
    else:
        d = 0.0
    return i - span + d, scores[i]


def time_alignment(sources, series, times, odo):
    out = {}
    for rec, items in series.items():
        if len(items) < 500:
            continue
        pairs = sync_lag(items, times, odo)
        if not pairs:
            continue
        wanted = {t for p in pairs for t in p}
        prof, handles = {}, {}
        if rec.startswith('uvc:'):
            for t, r, path, off, size in sources:
                if 'uvc:' + r == rec and t in wanted:
                    f = handles.get(path) or handles.setdefault(path, open(path, 'rb'))
                    f.seek(off)
                    prof[t] = profile(f.read(size))
        else:
            for db in sorted({x[2] for x in items}):
                c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
                tid = c.execute("select id from topics where name='/rec/rgb/compressed'").fetchone()[0]
                for (d,) in c.execute('select data from messages where topic_id=?', (tid,)):
                    t, blob = G.compressed(d)
                    if t in wanted:
                        prof[t] = profile(blob)
        img, keep = [], []
        for a, b in pairs:
            if a in prof and b in prof:
                s, q = shift(prof[a], prof[b])
                if q > 0.5:
                    img.append(s / (b - a))
                    keep.append((a, b))
        if len(keep) < 100:
            continue
        img = np.array(img)
        lags = np.arange(-1.5, 1.501, 0.05)
        corr = []
        for lag in lags:
            r = []
            for a, b in keep:
                pa, pb = B.pose_at(times, odo, a + lag), B.pose_at(times, odo, b + lag)
                r.append(math.remainder(pb[2] - pa[2], 2 * math.pi) / (b - a) if pa and pb else np.nan)
            r = np.array(r)
            ok = ~np.isnan(r)
            corr.append(float(np.corrcoef(img[ok], r[ok])[0, 1]) if ok.sum() > 50 else float('nan'))
        i = int(np.nanargmax(np.abs(corr)))
        out[rec] = {'pairs': len(keep), 'best_lag_s': round(float(lags[i]), 3), 'corr_at_best': round(corr[i], 3),
                    'corr_at_zero': round(corr[int(np.argmin(np.abs(lags)))], 3)}
        print('sync', rec, out[rec], flush=True)
    return out


def main(out):
    out = Path(out)
    out.mkdir(parents=True)
    rows = read_sets()
    print('rows', len(rows), flush=True)
    res = {}

    # ---- 1. 정확 중복·근사 중복 ----
    by = defaultdict(list)
    for r in rows:
        by[r['set']].append(r)
    pairs = [('gz_train', 'gz_val'), ('train', 'val'), ('train', 'test'),
             ('limo_train', 'limo_val_uvc'), ('limo_train', 'limo_val_manual')]
    groups = dict(by)
    groups['limo_train'] = [r for n in LIMO_TRAIN for r in by[n]]
    dup = {}
    for tr, va in pairs:
        a, b = groups[tr], groups[va]
        cur = {r['sha'] for r in a}
        hist = {h for r in a for h in r['history']}
        T = np.stack([r['thumb'] for r in a])
        V = np.stack([r['thumb'] for r in b])
        near = (V @ T.T).max(axis=1)
        dup[f'{tr}->{va}'] = {'val_rows': len(b), 'val_current_equals_train_current': sum(r['sha'] in cur for r in b),
                              'val_current_in_train_history': sum(r['sha'] in hist for r in b),
                              'val_rows_with_any_history_frame_in_train': sum(any(h in hist for h in r['history']) for r in b),
                              'thumb_corr_max_quantiles_0_25_50_75_100': np.quantile(near, [0, .25, .5, .75, 1]).round(4).tolist(),
                              'near_dup_corr_ge_0.99': int((near >= .99).sum()), 'ge_0.97': int((near >= .97).sum()), 'ge_0.95': int((near >= .95).sum())}
    res['train_val_duplication'] = dup

    inside = {}
    for name, g in groups.items():
        T = np.stack([r['thumb'] for r in g])
        C = T @ T.T
        eps = np.array([r['episode'] for r in g])
        C[eps[:, None] == eps[None, :]] = -2
        m = C.max(axis=1)
        refs = [h for r in g for h in r['history']]
        inside[name] = {'rows': len(g), 'episodes': len(set(eps)), 'unique_current_sha': len({r['sha'] for r in g}),
                        'history_refs': len(refs), 'history_unique': len(set(refs)),
                        'rows_near_dup_other_episode_ge_0.97': int((m >= .97).sum()) if len(set(eps)) > 1 else None}
    res['within_set'] = inside
    seen = defaultdict(set)
    for r in rows:
        seen[r['sha']].add(r['set'])
    res['sha_shared_between_sets'] = dict(Counter(' + '.join(sorted(v)) for v in seen.values() if len(v) > 1).most_common(30))

    # ---- 2. 감독 신호 분포 ----
    for r in rows:
        r['sup'] = supervision(r['way'], r['goal'])
    dist = {}
    for name, g in by.items():
        s = [r['sup'] for r in g]
        end_yaw = np.array([x['net_yaw_deg'] for x in s])
        length = np.array([x['length_m'] for x in s])
        dist[name] = {'rows': len(g), 'goals': dict(Counter(r['goal'] for r in g)), 'shape': dict(Counter(x['shape'] for x in s)),
                      'ends_halted': sum(x['ends_halted'] for x in s),
                      'length_m_q': np.quantile(length, [0, .25, .5, .75, 1]).round(3).tolist(),
                      'net_yaw_deg_q': np.quantile(end_yaw, [0, .25, .5, .75, 1]).round(1).tolist(),
                      'command_contradiction': sum(bool(x['command_contradiction']) for x in s),
                      'command_checked': sum(x['command_contradiction'] is not None for x in s)}
    res['supervision'] = dist

    # ---- 3. LIMO 원본 추적·정답 검산·속도 ----
    limo = [r for r in rows if r['set'].startswith('limo_') or r['set'].startswith('d48_')]
    found, series = limo_sources({r['sha'] for r in limo})
    print('source matched', sum(r['sha'] in found for r in limo), '/', len(limo), flush=True)
    times, odo, ekf = ekf_audit('/odometry/filtered')
    wtimes, wodo, wheel = ekf_audit('/odom')
    res['ekf_merge'] = ekf
    res['wheel_odom_merge'] = wheel
    check = defaultdict(list)
    for r in limo:
        src = found.get(r['sha'])
        r['src'] = src
        if not src:
            continue
        t0, rec, _ = src
        if r['sup']['shape'] == 'stop_all_zero':
            r['t_end'] = t0
            continue
        stamps = [x[0] for x in series[rec]]
        loc = locate(r, t0, stamps, times, odo)
        if loc is None:
            check[r['set']].append(None)
            continue
        tk, ep, ey = loc
        r['t_end'] = tk[-1]
        r['residual'] = (ep, ey)
        w = r['way'].reshape(8, 3)
        prev_t = [t0] + tk[:-1]
        steps = np.hypot(*np.diff(np.vstack([[0, 0], w[:, :2]]), axis=0).T)
        dt = np.maximum(np.array(tk) - np.array(prev_t), 1e-3)
        v = steps / dt
        dur = tk[-1] - t0
        r['kin'] = {'duration_s': dur, 'mean_v': float(steps.sum() / max(dur, 1e-3)),
                    'mean_abs_w_deg': abs(r['sup']['net_yaw_deg']) / max(dur, 1e-3),
                    'max_step_gap_s': float(dt.max()),
                    'v_first_half': float(steps[:4].sum() / max(tk[3] - t0, 1e-3)), 'v_second_half': float(steps[4:].sum() / max(tk[-1] - tk[3], 1e-3))}
        pw0, pwk = B.pose_at(wtimes, wodo, t0), B.pose_at(wtimes, wodo, tk[-1])
        if pw0 and pwk:
            rw = relative(pw0, pwk)
            r['wheel'] = (math.hypot(rw[0] - w[-1, 0], rw[1] - w[-1, 1]), abs(math.degrees(math.remainder(rw[2] - w[-1, 2], 2 * math.pi))))
        check[r['set']].append((ep, ey))
    label = {}
    for name, v in check.items():
        good = [x for x in v if x]
        g = [r for r in limo if r['set'] == name]
        kin = [r['kin'] for r in g if 'kin' in r]
        wh = np.array([r['wheel'] for r in g if 'wheel' in r])
        tot, uni = 0.0, 0.0
        per_rec = defaultdict(list)
        for r in g:
            if 'kin' in r:
                per_rec[r['src'][1]].append((r['src'][0], r['t_end']))
        for iv in per_rec.values():
            a, b = overlap_seconds(iv)
            tot += a
            uni += b
        q = lambda key: np.quantile([k[key] for k in kin], [0, .25, .5, .75, 1]).round(3).tolist() if kin else None
        label[name] = {'checked': len(v), 'located': len(good), 'residual_m_max': max((x[0] for x in good), default=None),
                       'residual_yaw_rad_max': max((x[1] for x in good), default=None),
                       'rows_residual_over_1cm': sum(x[0] > .01 for x in good),
                       'duration_s_q': q('duration_s'), 'mean_v_q': q('mean_v'), 'mean_abs_w_deg_q': q('mean_abs_w_deg'), 'max_step_gap_s_q': q('max_step_gap_s'),
                       'rows_decelerating_v2_lt_half_v1': sum(k['v_second_half'] < .5 * k['v_first_half'] for k in kin),
                       'rows_with_step_gap_over_5s': sum(k['max_step_gap_s'] > 5 for k in kin),
                       'label_seconds_summed': round(tot, 1), 'label_seconds_union': round(uni, 1),
                       'wheel_vs_ekf_end_m_q50_q90_max': np.quantile(wh[:, 0], [.5, .9, 1]).round(3).tolist() if len(wh) else None,
                       'wheel_vs_ekf_end_yaw_deg_q50_q90_max': np.quantile(wh[:, 1], [.5, .9, 1]).round(2).tolist() if len(wh) else None}
        print('label', name, label[name]['located'], '/', label[name]['checked'], label[name]['residual_m_max'], flush=True)
    res['label_check'] = label

    comp = {}
    for name in LIMO_TRAIN + LIMO_VAL:
        comp[name] = dict(Counter((r['src'] or (0, 'unmatched'))[1] for r in by[name]))
    res['recording_composition'] = comp

    # ---- 4. 시간·공간 근접 (LIMO train <-> val) ----
    train = [r for n in LIMO_TRAIN for r in by[n] if r.get('src')]
    prox = {}
    for name in LIMO_VAL:
        g = [r for r in by[name] if r.get('src')]
        gap, near, near_xy, same_session = [], 0, 0, 0
        for r in g:
            t = r['src'][0]
            gap.append(min(max(0.0, max(x['src'][0] - r.get('t_end', t), t - x.get('t_end', x['src'][0]))) for x in train))
            p = B.pose_at(times, odo, t)
            if r['src'][1] == 'bag:field1205_manual9':        # 같은 EKF 세션 안에서만 좌표 비교가 의미 있다
                same_session += 1
                for x in train:
                    if x['src'][1] != r['src'][1]:
                        continue
                    q = B.pose_at(times, odo, x['src'][0])
                    if q and math.dist(p[:2], q[:2]) < 0.5:
                        near_xy += 1
                        near += abs(math.remainder(p[2] - q[2], 2 * math.pi)) < math.radians(30)
                        break
        prox[name] = {'rows': len(g), 'min_time_gap_to_train_s_q0_50_100': np.quantile(gap, [0, .5, 1]).round(1).tolist(),
                      'rows_time_overlap_with_train': sum(v == 0 for v in gap),
                      'same_ekf_session_rows': same_session, 'rows_within_0.5m_of_a_train_pose': near_xy}
    # 방향까지 같은 행은 위 반복이 첫 근접 자세에서 멈추므로 따로 센다
    m9 = [B.pose_at(times, odo, r['src'][0]) for r in train if r['src'][1] == 'bag:field1205_manual9']
    cnt = 0
    for r in by['limo_val_manual']:
        if r.get('src'):
            p = B.pose_at(times, odo, r['src'][0])
            cnt += any(q and math.dist(p[:2], q[:2]) < 0.5 and abs(math.remainder(p[2] - q[2], 2 * math.pi)) < math.radians(30) for q in m9)
    prox['limo_val_manual']['rows_within_0.5m_and_30deg_of_manual9_train'] = cnt
    res['train_val_proximity'] = prox

    # ---- 5. 영상-자세 시각 정렬 ----
    res['time_alignment'] = time_alignment(B.uvc_frames(), series, times, odo)

    with open(out / 'audit.json', 'x') as f:
        json.dump(res, f, ensure_ascii=False, indent=1, default=float)
    with open(out / 'rows.jsonl', 'x') as f:
        for r in rows:
            src = r.get('src') or found.get(r['sha'])
            f.write(json.dumps({'set': r['set'], 'episode_id': r['episode'], 'row': r['row'], 'goal': r['goal'], 'image_sha256': r['sha'],
                                'waypoints': r['way'].round(6).tolist(), 'supervision': r['sup'],
                                'source_recording': src[1] if src else None, 'source_file': str(Path(src[2]).relative_to(ROOT)) if src else None,
                                't_start': src[0] if src else None, 't_end': r.get('t_end'), 'kinematics': r.get('kin'),
                                'label_residual': r.get('residual'), 'wheel_vs_ekf': r.get('wheel')}, ensure_ascii=False, default=float) + '\n')
    print('done')


if __name__ == "__main__":
    main(sys.argv[1])
