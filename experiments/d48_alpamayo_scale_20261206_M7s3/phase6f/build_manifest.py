"""[d48] Phase 7B: 개선 분할 후보를 '판 번호가 있는 manifest'로 만든다. 기존 자료는 바꾸지 않는다(참조만).

원리
  * 분할 단위는 행이 아니라 녹화 세션이다. 같은 녹화의 시간 분할(manual9 끝 4분)은 '제한 검증'으로 따로 둔다.
  * 같은 현재 영상(SHA-256)이 여러 묶음에 있으면 한 번만 쓴다: 실제 정지가 확인된 도착 > 기존 L 행 > 완화 창 순.
    (같은 영상이라도 키프레임 창이 다르면 정답이 다를 수 있으므로 충돌 수를 따로 센다.)
  * 검증 녹화의 현재 영상과 거의 같은(32x18 축소상 상관 >= 0.97) 학습 행은 제외한다.
  * 정지 정답은 '실제 도착(Nav2 SUCCEEDED + 정지 확인)'과 '실제 정지 영상'에만 있다. 취소·안전 정지·통신/위치 이상은 쓰지 않는다.
  * 이미 평가에 여러 번 쓴 녹화는 최종 평가용이 아니다. 독립 최종 평가 자료는 '없음'으로 기록한다.
각 행: 식별자, 원본 녹화·파일·파일 SHA-256, 시간 구간, 명령, 감독 신호, 신뢰 표지, 분할, 제외 이유.

사용: (d45 env) python build_manifest.py <새 출력 폴더>
"""
import hashlib
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import data_audit7b as A      # noqa: E402

ROOT = A.ROOT
VERSION = 'limo1205_split_v1_20261206'
VAL_RECORDING = 'uvc:field1205_b9_172733'
EMBARGO_S = 60.0               # 시간 분할 검증 구간 바로 앞의 학습 행은 뺀다
NEAR = 0.97


def stop_ledger():
    """tour.jsonl 의 모든 목표를 정지 원인으로 분류한다. 도착 감독에 쓸 수 있는 것은 normal_arrival 뿐."""
    rows = [json.loads(x) for x in open(A.B.FIELD / 'field1205_b7/tour.jsonl', encoding='utf-8')]
    out, sent, abort = [], None, None
    def close(cause, r, detail):
        out.append({'sent_clock': sent['clock'], 'goal': sent.get('name'), 'end_clock': r['clock'], 'cause': cause, 'detail': detail,
                    'usable_as_arrival': cause == 'normal_arrival'})
    for r in rows:
        if r['event'] == 'goal_sent':
            if sent:
                close(*abort) if abort else close('unknown_no_result', sent, '결과 기록 없음')
            sent, abort = r, None
        elif r['event'] == 'abort' and sent:
            why = str(r.get('why') or r.get('problem') or r.get('reason') or r.get('detail'))
            cause = ('localization_degraded' if '정합률' in why else 'low_battery' if '배터리' in why else
                     'no_progress_watchdog' if '움직임 없음' in why else 'server_mission_expiry' if '임무 만료' in why else
                     'runner_time_limit' if 's 초과' in why else 'other_abort')
            abort = (cause, r, why)
        elif r['event'] == 'goal_done' and sent:
            detail = str(r.get('detail') or '')
            if r['status'] == 'SUCCEEDED':
                close('normal_arrival', r, detail)
            elif abort:
                close(*abort)
            else:
                close('safety_localization' if 'LOCALIZATION' in detail else 'safety_server_comm' if 'SERVER' in detail else 'canceled_other', r, detail)
            sent, abort = None, None
    if sent:
        close(*abort) if abort else close('unknown_no_result', sent, '결과 기록 없음')
    return out


def file_sha(path, cache={}):
    if path not in cache:
        h = hashlib.sha256()
        with open(ROOT / path, 'rb') as f:
            for block in iter(lambda: f.read(1 << 22), b''):
                h.update(block)
        cache[path] = h.hexdigest()
    return cache[path]


def main(out):
    out = Path(out)
    out.mkdir(parents=True)
    audit_rows = {(r['set'], r['episode_id'], r['row']): r for r in map(json.loads, open(HERE / 'runs/audit7b/rows.jsonl', encoding='utf-8'))}
    thumbs = {(r['set'], r['episode'], r['row']): r['thumb'] for r in A.read_sets()}
    keys = [k for k in audit_rows if k[0].startswith(('limo_', 'd48_'))]
    rank = lambda s: 0 if s.startswith(('d48_arrivals', 'd48_still')) else 1 if s.startswith('limo_') else 2
    val_sets = ('limo_val_uvc', 'd48_arrivals_val', 'd48_still_val')
    val_thumbs = np.stack([thumbs[k] for k in keys if k[0] in val_sets])
    limited_sets = ('limo_val_manual', 'd48_still_manual_val')
    limited_start = min(audit_rows[k]['t_start'] for k in keys if k[0] == 'limo_val_manual' and audit_rows[k]['t_start'])
    limited_thumbs = np.stack([thumbs[k] for k in keys if k[0] in limited_sets])

    # 정지 영상 행은 audit 의 원본 추적에는 있으나 t_end 가 시작과 같다.
    first_of_sha, conflicts, records = {}, 0, []
    for k in sorted(keys, key=lambda k: (rank(k[0]), k)):
        r = audit_rows[k]
        is_val = k[0] in val_sets or (r['source_recording'] == VAL_RECORDING)
        is_limited = k[0] in limited_sets
        split = 'val_session' if is_val else 'val_limited_time' if is_limited else 'train'
        reasons, flags = [], []
        sup = r['supervision']
        if split == 'train':
            if r['image_sha256'] in first_of_sha:
                prev = first_of_sha[r['image_sha256']]
                if np.abs(np.array(prev['waypoints']) - np.array(r['waypoints'])).max() > 0.05:
                    conflicts += 1
                    reasons.append(f"duplicate_image_label_conflict_with:{prev['set']}")
                else:
                    reasons.append(f"duplicate_image_of:{prev['set']}")
            if float((val_thumbs @ thumbs[k]).max()) >= NEAR and sup['shape'] != 'stop_all_zero':
                reasons.append('near_duplicate_of_val_session_image')
            if float((val_thumbs @ thumbs[k]).max()) >= NEAR and sup['shape'] == 'stop_all_zero':
                flags.append('still_image_similar_to_val_session')
            if r['source_recording'] == 'bag:field1205_manual9' and r['t_end'] and r['t_end'] > limited_start - EMBARGO_S:
                reasons.append('embargo_before_time_split')
            if float((limited_thumbs @ thumbs[k]).max()) >= NEAR:
                flags.append('similar_to_limited_val_image')
        if sup['command_contradiction']:
            reasons.append('command_contradicts_waypoints')
        kin = r['kinematics']
        if kin and kin['max_step_gap_s'] > 5:
            reasons.append('pause_over_5s_inside_label')
        if r['wheel_vs_ekf'] and (r['wheel_vs_ekf'][1] > 20 or r['wheel_vs_ekf'][0] > 0.2):
            flags.append('odometry_disagreement_yaw>20deg_or_pos>0.2m')
        kind = ('arrival_approach' if k[0].startswith('d48_arrivals') else 'still_image_stop' if k[0].startswith('d48_still') else
                'manual_motion' if 'manual' in k[0] else 'autonomous_motion')
        if kind == 'still_image_stop' and 'manual' in k[0]:
            flags.append('manual_stop_cause_unknown')
        if kind in ('manual_motion', 'autonomous_motion', 'arrival_approach'):
            flags.append('manual_demonstration_not_optimal' if r['source_recording'] and r['source_recording'].startswith('bag:') else 'nav2_driven_not_optimality_checked')
        speed = None
        if kin:
            speed = 'decelerating' if kin['v_second_half'] < 0.5 * kin['v_first_half'] else 'steady_or_accelerating'
        rec = {'manifest_version': VERSION, 'sample': {'set': k[0], 'episode_id': k[1], 'row': k[2]}, 'set': k[0], 'image_sha256': r['image_sha256'],
               'source_recording': r['source_recording'], 'source_file': r['source_file'],
               'source_file_sha256': file_sha(r['source_file']) if r['source_file'] else None,
               't_start': r['t_start'], 't_end': r['t_end'], 'command': r['goal'], 'command_source': 'motion_derived_weak_label',
               'kind': kind, 'supervision': {'shape': sup['shape'], 'end_forward_left_yaw': sup['end'], 'length_m': sup['length_m'],
                                             'net_yaw_deg': sup['net_yaw_deg'], 'ends_halted': sup['ends_halted'], 'speed_profile': speed,
                                             'mean_v_mps': kin['mean_v'] if kin else None, 'mean_abs_w_degps': kin['mean_abs_w_deg'] if kin else None},
               'label_source': 'EKF /odometry/filtered (not ground truth)', 'wheel_vs_ekf_end_m_deg': r['wheel_vs_ekf'],
               'waypoints': r['waypoints'], 'split': split if not reasons or split != 'train' else 'excluded',
               'exclusion_reasons': reasons, 'flags': flags}
        if rec['split'] == 'train':
            first_of_sha.setdefault(r['image_sha256'], rec)
        records.append(rec)

    for rec in records:
        del rec['set']
    with open(out / 'manifest.jsonl', 'x') as f:
        for rec in records:
            f.write(json.dumps(rec, ensure_ascii=False) + '\n')
    ledger = stop_ledger()
    summary = {'version': VERSION, 'rows_total': len(records), 'by_split': dict(Counter(r['split'] for r in records)),
               'duplicate_label_conflicts': conflicts,
               'exclusion_reasons': dict(Counter(x.split(':')[0] for r in records for x in r['exclusion_reasons'])),
               'final_test': '없음: 학습·선택에 쓰지 않은 다른 날짜·장소의 정답 있는 LIMO 녹화가 없다',
               'splits': {}, 'stop_ledger_counts': dict(Counter(x['cause'] for x in ledger)), 'stop_ledger': ledger}
    for split in ('train', 'val_session', 'val_limited_time'):
        g = [r for r in records if r['split'] == split]
        union, per = 0.0, defaultdict(list)
        for r in g:
            if r['t_end'] and r['t_end'] > r['t_start']:
                per[r['source_recording']].append((r['t_start'], r['t_end']))
        for iv in per.values():
            union += A.overlap_seconds(iv)[1]
        summary['splits'][split] = {'rows': len(g), 'unique_path_seconds': round(union, 1),
                                    'recordings': dict(Counter(r['source_recording'] for r in g)), 'kind': dict(Counter(r['kind'] for r in g)),
                                    'shape': dict(Counter(r['supervision']['shape'] for r in g)),
                                    'speed_profile': dict(Counter(str(r['supervision']['speed_profile']) for r in g)),
                                    'ends_halted_rows': sum(r['supervision']['ends_halted'] for r in g),
                                    'commands': dict(Counter(r['command'] for r in g)),
                                    'flags': dict(Counter(x for r in g for x in r['flags']))}
    gz = [r for r in A.read_sets() if r['set'].startswith('gz_')]
    tr = [r for r in gz if r['set'] == 'gz_train']
    T, cur = np.stack([r['thumb'] for r in tr]), {r['sha'] for r in tr}
    with open(out / 'gazebo_val_exclusions.jsonl', 'x') as f:
        left = Counter()
        for r in (r for r in gz if r['set'] == 'gz_val'):
            m = float((T @ r['thumb']).max())
            why = 'exact_duplicate_of_train' if r['sha'] in cur else 'near_duplicate_ge_0.99' if m >= 0.99 else None
            left[why or 'kept'] += 1
            f.write(json.dumps({'episode_id': r['episode'], 'row': r['row'], 'image_sha256': r['sha'], 'max_thumb_corr': round(m, 4), 'exclude': why}) + '\n')
    summary['gazebo_val'] = dict(left)
    with open(out / 'summary.json', 'x') as f:
        json.dump(summary, f, ensure_ascii=False, indent=1)
    print(json.dumps({k: v for k, v in summary.items() if k != 'stop_ledger'}, ensure_ascii=False, indent=1))
    h = hashlib.sha256((out / 'manifest.jsonl').read_bytes()).hexdigest()
    (out / 'manifest.sha256').write_text(h + '  manifest.jsonl\n')
    print('manifest sha256', h)


main(sys.argv[1])
