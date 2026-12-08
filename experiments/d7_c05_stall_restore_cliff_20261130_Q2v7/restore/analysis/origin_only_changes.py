"""기존 rosbag의 /map을 읽기만 해서 '크기·칸은 같고 원점만 달라진' 사례를 센다(2026-11-30, Claude-05).

[왜 필요한가]
  map_saver YAML은 원점을 유효숫자 3자리로 쓴다. 저장 구간에 칸이 같고 원점만 조금 다른 /map이 둘 있으면
  YAML만으로는 어느 것을 저장했는지 알 수 없어 체크포인트 후보(o2)가 RASTER_ORIGIN_AMBIGUOUS로 거부한다.
  그 거부가 실제 기록에서 얼마나 자주 생길 수 있는지 추정한다.

[원리·데이터 흐름]
  rosbag2 sqlite3 → /map 직렬화 바이트(CDR) → 직접 해석(ROS 없음) → 후보 코어의 Grid.classes()·origin_matches()로
  연속 쌍 분류 + '가상 저장 구간' 모사. sqlite는 mode=ro&immutable=1 로 열어 원본 옆에 어떤 파일도 만들지 않는다.

[한계]
  - 이 bag들에는 체크포인트 저장이 돌지 않았다. 실제 저장 구간과 겹친 비율은 UNKNOWN이고, 아래 값은 가상 구간 모사다.
  - 저장 시간 T는 격리 ROS 시험(P2c7)의 manifest 측정값(0.32~1.62 s)이며 실차 값이 아니다.
  - 구간 시각은 bag 기록 시각이다(Gazebo에서는 벽시계와 모의 시간이 다를 수 있다).
  - map_saver의 반올림은 '%.3g'로 가정한다(후보 코어와 같은 가정, 실제 map_saver→map_server 격리 시험은 NOT_RUN).

좌표: /map의 origin은 map 좌표계에서 격자 (0,0) 칸 모서리 위치 [m].
사용: python3 -I origin_only_changes.py <저장소 루트> <후보 central 디렉터리> <출력 디렉터리>
"""
from __future__ import annotations

import bisect
import hashlib
import importlib.util
import json
import math
import os
import sqlite3
import struct
import sys
from pathlib import Path
from urllib.parse import quote

import yaml

SAVE_DURATIONS_S = (0.32, 0.67, 1.62)   # P2c7 격리 시험 manifest의 최소·중간대·최대 저장 시간
WINDOW_STEP_S = 1.0                     # 가상 저장 구간 시작 시각 간격
SIM_STAMP_LIMIT_S = 1e8                 # 헤더 시각이 이보다 작으면 모의 시간(벽시계면 약 1.8e9)


def load_core(central: Path):
    spec = importlib.util.spec_from_file_location('map_checkpoint_core', central / 'map_checkpoint_core.py')
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def parse_grid(blob: bytes):
    """OccupancyGrid CDR(리틀 엔디언) 해석. 길이가 맞지 않으면 예외 → 그 bag은 UNKNOWN."""
    if blob[:2] != b'\x00\x01':
        raise ValueError('not CDR little endian')
    body, off = memoryview(blob)[4:], 0

    def take(fmt, align):
        nonlocal off
        off = (off + align - 1) // align * align
        v = struct.unpack_from('<' + fmt, body, off)
        off += struct.calcsize('<' + fmt)
        return v

    sec, _nsec = take('iI', 4)
    (n,) = take('I', 4)
    frame = bytes(body[off:off + n - 1]).decode()
    off += n
    take('iI', 4)
    (res,) = take('f', 4)
    w, h = take('II', 4)
    ox, oy, _oz = take('ddd', 8)
    q = take('dddd', 8)
    (count,) = take('I', 4)
    data = bytes(body[off:off + count])
    if count != w * h or len(data) != count or len(body) - off - count > 3 or abs(sum(v * v for v in q) - 1.0) > 1e-3:
        raise ValueError('layout check failed w=%d h=%d count=%d' % (w, h, count))
    return sec, frame, res, w, h, ox, oy, data


def read_bag(core, bag: Path):
    """bag 디렉터리의 /map 메시지 → 가벼운 기록 목록(칸 내용은 해시만 보관)."""
    info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    if info.get('compression_format'):
        return None, 'COMPRESSED(%s)' % info['compression_format']
    names = [Path(p).name for p in info.get('relative_file_paths', [])]
    files = [bag / n for n in names if (bag / n).is_file()] or sorted(bag.glob('*.db3'))
    if not files:
        return None, 'NO_DB3'
    rows, seq = [], hashlib.sha256()
    for f in files:
        if Path(str(f) + '-wal').exists():
            return None, 'WAL_PRESENT'           # immutable 읽기는 WAL을 무시하므로 판단하지 않는다
        db = sqlite3.connect('file:%s?mode=ro&immutable=1' % quote(str(f.resolve())), uri=True)
        try:
            q = ('SELECT m.timestamp, m.data FROM messages m JOIN topics t ON m.topic_id = t.id '
                 "WHERE t.name LIKE '%/map' AND t.type = 'nav_msgs/msg/OccupancyGrid' ORDER BY m.timestamp")
            for stamp, blob in db.execute(q):
                seq.update(blob)
                sec, frame, res, w, h, ox, oy, data = parse_grid(blob)
                g = core.Grid(w, h, res, (ox, oy, 0.0), frame, 0, data)
                rows.append({'t': stamp * 1e-9, 'sec': sec, 'w': w, 'h': h, 'res': res, 'o': (ox, oy),
                             'cls': hashlib.sha256(g.classes().tobytes()).hexdigest(), 'raw': hashlib.sha256(data).hexdigest()})
        finally:
            db.close()
    expect = sum(t['message_count'] for t in info['topics_with_message_count']
                 if t['topic_metadata']['name'].endswith('/map'))
    if len(rows) != expect:
        return None, 'COUNT_MISMATCH(%d/%d)' % (len(rows), expect)
    return (rows, seq.hexdigest()), 'OK'


def same_content(a, b):
    return (a['w'], a['h'], a['cls']) == (b['w'], b['h'], b['cls']) and abs(a['res'] - b['res']) < 1e-6


def same_origin(core, a, b):
    return all(abs(a['o'][i] - b['o'][i]) <= core.ORIGIN_SAME_TOL_M for i in (0, 1))


def would_reject(core, saved, cands):
    """saved가 저장됐을 때 o2의 verify_raster 원점 규칙이 모호 거부를 내는가(칸 내용 비교는 해시로 대신)."""
    yml = [float('%.3g' % v) for v in saved['o']]
    m = [g for g in cands if same_content(g, saved) and all(core.origin_matches(yml[i], g['o'][i]) for i in (0, 1))]
    if not m:
        return None                              # 일치 없음(|원점| ≥ 100 m 등)
    rounded = any(abs(yml[i] - g['o'][i]) >= 0.01 for g in m for i in (0, 1))
    spread = max(max(g['o'][i] for g in m) - min(g['o'][i] for g in m) for i in (0, 1))
    return bool(rounded and spread > core.ORIGIN_SAME_TOL_M)


def analyse(core, rows):
    pairs = {'same_all': 0, 'origin_only': 0, 'content_changed': 0}
    only = []                                    # 원점만 변한 쌍
    for a, b in zip(rows, rows[1:]):
        if not same_content(a, b):
            pairs['content_changed'] += 1
        elif same_origin(core, a, b):
            pairs['same_all'] += 1
        else:
            pairs['origin_only'] += 1
            d = [b['o'][i] - a['o'][i] for i in (0, 1)]
            only.append({'t': b['t'], 'dt_s': round(b['t'] - a['t'], 3), 'dx': d[0], 'dy': d[1],
                         'raw_identical': a['raw'] == b['raw'],
                         'ambiguous_if_saved_new': would_reject(core, b, [a, b]),
                         'ambiguous_if_saved_old': would_reject(core, a, [a, b])})
    # V3e의 기존 조건(|YAML-관측| < 0.01)만 쓰면 확정되지 못하는 /map 비율
    v3e_fail = sum(any(abs(float('%.3g' % r['o'][i]) - r['o'][i]) >= 0.01 for i in (0, 1)) for r in rows)
    windows = {}
    times = [r['t'] for r in rows]
    for T in SAVE_DURATIONS_S:
        n = changed = any_rej = all_rej = 0
        t = times[0]
        while t + T <= times[-1]:
            first = bisect.bisect_right(times, t) - 1           # 구간 시작 시점의 최신 지도
            last = bisect.bisect_right(times, t + T)
            cands = []
            for r in rows[first:last]:                          # GridHistory처럼 연속 중복(같은 digest)은 하나로
                if not cands or not (same_content(cands[-1], r) and cands[-1]['o'] == r['o'] and cands[-1]['raw'] == r['raw']):
                    cands.append(r)
            verdicts = [would_reject(core, s, cands) for s in cands]
            n += 1
            changed += len(cands) > 1
            any_rej += any(v is True for v in verdicts)
            all_rej += all(v is True for v in verdicts)
            t += WINDOW_STEP_S
        windows[str(T)] = {'windows': n, 'map_changed': changed, 'ambiguous_if_any_version': any_rej,
                           'ambiguous_for_every_version': all_rej}
    return {'messages': len(rows), 'pairs': pairs, 'origin_only_pairs': only, 'v3e_rule_unconfirmable_messages': v3e_fail,
            'max_abs_origin_m': round(max(max(abs(v) for v in r['o']) for r in rows), 3),
            'span_s': round(times[-1] - times[0], 1), 'virtual_windows': windows,
            'clock': 'SIM_TIME' if all(r['sec'] < SIM_STAMP_LIMIT_S for r in rows)
                     else ('WALL_TIME' if all(r['sec'] >= SIM_STAMP_LIMIT_S for r in rows) else 'MIXED')}


def main(argv):
    root, central, out = Path(argv[1]).resolve(), Path(argv[2]).resolve(), Path(argv[3])
    core = load_core(central)
    out.mkdir(parents=True, exist_ok=False)                     # 이전 결과를 덮어쓰지 않는다
    bags = []
    for base in ('experiments', 'local_data'):
        for d, dirs, files in os.walk(root / base):
            dirs.sort()
            if 'metadata.yaml' in files:
                bags.append(Path(d))
    results, skipped, seen = [], [], {}
    for bag in sorted(bags):
        rel = str(bag.relative_to(root))
        try:
            info = yaml.safe_load((bag / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
            if not any(t['topic_metadata']['name'].endswith('/map') and t['message_count'] > 0
                       for t in info['topics_with_message_count']):
                continue
        except Exception as exc:                                # rosbag 형식이 아닌 metadata.yaml 포함 → 목록에 남김
            skipped.append({'bag': rel, 'why': 'METADATA_UNPARSED %s' % type(exc).__name__})
            continue
        try:
            got, status = read_bag(core, bag)
        except Exception as exc:
            got, status = None, 'READ_ERROR %s: %s' % (type(exc).__name__, exc)
        if got is None:
            skipped.append({'bag': rel, 'why': status})
            continue
        rows, digest = got
        if digest in seen:
            seen[digest]['duplicates'].append(rel)              # 같은 /map 열의 사본은 한 번만 센다
            continue
        entry = dict(bag=rel, duplicates=[], **analyse(core, rows))
        seen[digest] = entry
        results.append(entry)
        print(rel, entry['messages'], entry['pairs'], flush=True)
    (out / 'origin_only.json').write_text(json.dumps(
        {'core_sha256': hashlib.sha256((central / 'map_checkpoint_core.py').read_bytes()).hexdigest(),
         'script_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
         'save_durations_s': SAVE_DURATIONS_S, 'window_step_s': WINDOW_STEP_S,
         'actual_save_window_overlap': 'UNKNOWN (이 기록들에는 체크포인트 저장 구간이 없음)',
         'bags': results, 'skipped': skipped}, indent=1, ensure_ascii=False))
    for clock in ('WALL_TIME', 'SIM_TIME', 'MIXED'):
        sel = [r for r in results if r['clock'] == clock]
        if not sel:
            continue
        pairs = {k: sum(r['pairs'][k] for r in sel) for k in sel[0]['pairs']}
        only = [p for r in sel for p in r['origin_only_pairs']]
        dm = sorted(max(abs(p['dx']), abs(p['dy'])) for p in only)
        line = {'clock': clock, 'unique_bags': len(sel), 'messages': sum(r['messages'] for r in sel), 'pairs': pairs,
                'bags_with_origin_only': sum(bool(r['origin_only_pairs']) for r in sel),
                'origin_only_delta_m': None if not dm else {'min': dm[0], 'median': dm[len(dm) // 2], 'max': dm[-1],
                                                           'lt_0.01': sum(v < 0.01 for v in dm),
                                                           '0.01_to_0.05': sum(0.01 <= v < 0.05 for v in dm),
                                                           'ge_0.05': sum(v >= 0.05 for v in dm)},
                'raw_identical': sum(p['raw_identical'] for p in only),
                'pair_ambiguous_if_saved_new': sum(p['ambiguous_if_saved_new'] is True for p in only),
                'v3e_unconfirmable_messages': sum(r['v3e_rule_unconfirmable_messages'] for r in sel),
                'max_abs_origin_m': max(r['max_abs_origin_m'] for r in sel),
                'virtual_windows': {str(T): {k: sum(r['virtual_windows'][str(T)][k] for r in sel)
                                             for k in ('windows', 'map_changed', 'ambiguous_if_any_version',
                                                       'ambiguous_for_every_version')} for T in SAVE_DURATIONS_S}}
        print('SUMMARY', json.dumps(line, ensure_ascii=False))
        with open(out / 'summary.jsonl', 'a') as f:
            f.write(json.dumps(line, ensure_ascii=False) + '\n')
    print('unique', len(results), 'skipped', len(skipped), 'duplicate copies', sum(len(r['duplicates']) for r in results))
    for s in skipped:
        if not s['why'].startswith('METADATA_UNPARSED'):
            print('SKIP', s['why'], s['bag'])
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
