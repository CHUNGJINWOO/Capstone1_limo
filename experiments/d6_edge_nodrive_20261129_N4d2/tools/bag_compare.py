#!/usr/bin/env python3
"""[후보 2026-11-30 Claude-03] Edge·Central 동시 rosbag에서 (1) depth 압축 전후 비교 (2) 토픽별 통신 지연·지터·손실·전송량을 계산한다.

사용: bag_compare.py --edge <Edge bag 폴더> [--central <Central bag 폴더>] --out <결과 json>
                    [--clock-offset-ns N --clock-uncertainty-ns U] [--map /edge_topic=/central_topic ...]
  - 압축 비교: Edge bag의 /camera/depth/image_raw(원본)와 /camera/depth/ldc(LDC1 압축)를 header.stamp로 짝지어 복원 뒤 픽셀이 같은지 본다
    (무손실 코덱이므로 같아야 한다). 원본을 기록하지 않았으면 압축 비율과 복원 성공률만 낸다.
  - 지연: Central 기록 시각(bag 수신 시각, Central 시계) − header.stamp(Edge 시계). 두 시계의 차이가 그대로 들어 있으므로
    --clock-offset-ns(Central − Edge, chrony 기록)를 빼고, 불확실성(--clock-uncertainty-ns)을 결과에 같이 적는다. 보정이 없으면 'uncorrected'.
  - 손실: 같은 header.stamp 구간에서 Edge 쪽 개수 대비 Central 쪽 개수(stamp 대조). 지터: Central 도착 간격의 표준편차.
  - 전송량: 직렬화 바이트 합 / 기록 구간.
한계: 가상망·같은 호스트 기록으로 얻은 값은 실차·Wi-Fi 성능이 아니다(결과에 host·환경을 그대로 적는다). 값을 지어내지 않는다:
읽지 못한 토픽·짝이 없는 프레임은 개수로만 남긴다.
ROS 환경 필요(rosbag2_py, rclpy.serialization). DDS 통신은 하지 않는다.
"""
import argparse
import json
import math
import statistics
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
CODEC_DIR = HERE.parents[1] / 'd5_integ_v3_20261129_S7c1/candidate/edge/limo_depth_codec/scripts'


def read_bag(path):
    """{topic: [(recv_ns, stamp_ns|None, nbytes, msg)]}. 메시지 형식은 bag 메타데이터에서 읽는다."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=''), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    out, bad = {}, {}
    while reader.has_next():
        topic, data, t = reader.read_next()
        try:
            msg = deserialize_message(data, get_message(types[topic]))
        except Exception:                                         # 형식을 모르는 메시지는 개수만 센다
            bad[topic] = bad.get(topic, 0) + 1
            msg = None
        header = getattr(msg, 'header', None)
        stamp = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec if header is not None else None
        out.setdefault(topic, []).append((t, stamp, len(data), msg))
    return out, types, bad


def pct(values, q):
    if not values:
        return None
    s = sorted(values)
    return s[min(len(s) - 1, int(math.ceil(q / 100.0 * len(s))) - 1)]


def compression(edge):
    sys.path.insert(0, str(CODEC_DIR))
    import depthcodec
    raw = {s: m for _, s, _, m in edge.get('/camera/depth/image_raw', []) if m is not None}
    rows = edge.get('/camera/depth/ldc', [])
    res = {'ldc_frames': len(rows), 'raw_frames': len(raw), 'decoded': 0, 'decode_errors': 0, 'paired': 0, 'pixel_equal': 0,
           'pixel_mismatch': 0, 'compressed_bytes': [], 'raw_bytes': []}
    for _, stamp, _, m in rows:
        if m is None:
            res['decode_errors'] += 1
            continue
        try:
            img = depthcodec.decode(bytes(m.data))
        except Exception:
            res['decode_errors'] += 1
            continue
        res['decoded'] += 1
        res['compressed_bytes'].append(len(m.data))
        res['raw_bytes'].append(len(img.data))
        src = raw.get(stamp)
        if src is not None:
            res['paired'] += 1
            ref = depthcodec.DepthImage(src.encoding, src.width, src.height, src.step, src.is_bigendian, bytes(src.data))
            res['pixel_equal' if depthcodec.pixels_equal(ref, img) else 'pixel_mismatch'] += 1
    c, r = res.pop('compressed_bytes'), res.pop('raw_bytes')
    res['ratio_mean'] = round(sum(r) / sum(c), 3) if c else None
    res['compressed_bytes_mean'] = round(statistics.mean(c), 1) if c else None
    res['raw_bytes_mean'] = round(statistics.mean(r), 1) if r else None
    return res


def link_stats(edge, central, mapping, offset, uncertainty):
    out = {}
    for et, ct in mapping:
        e, c = edge.get(et, []), central.get(ct, [])
        if not e and not c:
            continue
        es = {s for _, s, _, _ in e if s is not None}
        cs = [(t, s, n) for t, s, n, _ in c if s is not None]
        lo, hi = (min(es), max(es)) if es else (None, None)
        inwin = [x for x in cs if lo is not None and lo <= x[1] <= hi]
        lat = [(t - s - (offset or 0)) / 1e6 for t, s, _ in inwin]
        arr = sorted(row[0] for row in c)                # c의 행은 (수신 시각, stamp, 바이트, 메시지)
        gaps = [(b - a) / 1e6 for a, b in zip(arr, arr[1:])]
        span = lambda rows: (max(r[0] for r in rows) - min(r[0] for r in rows)) / 1e9 if len(rows) > 1 else None
        se, sc = span(e), span(c)
        out[et] = {'central_topic': ct, 'edge_count': len(e), 'central_count': len(c),
                   'central_matched_stamps': len({s for _, s, _ in inwin} & es),
                   'loss_ratio': round(1 - len({s for _, s, _ in inwin} & es) / len(es), 4) if es else None,
                   'latency_ms': {'p50': pct(lat, 50), 'p95': pct(lat, 95), 'p99': pct(lat, 99), 'max': max(lat) if lat else None,
                                  'clock': 'corrected' if offset is not None else 'uncorrected',
                                  'uncertainty_ms': None if uncertainty is None else uncertainty / 1e6},
                   'central_interarrival_ms': {'mean': round(statistics.mean(gaps), 3) if gaps else None,
                                               'jitter_std': round(statistics.pstdev(gaps), 3) if len(gaps) > 1 else None,
                                               'max': max(gaps) if gaps else None},
                   'edge_bytes_per_s': round(sum(r[2] for r in e) / se, 1) if se else None,
                   'central_bytes_per_s': round(sum(r[2] for r in c) / sc, 1) if sc else None}
    return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--edge', required=True)
    ap.add_argument('--central')
    ap.add_argument('--out', required=True)
    ap.add_argument('--clock-offset-ns', type=int)
    ap.add_argument('--clock-uncertainty-ns', type=int)
    ap.add_argument('--map', action='append', default=[])
    a = ap.parse_args(argv)
    if Path(a.out).exists():
        raise SystemExit('결과 파일이 이미 있다(덮어쓰지 않음): %s' % a.out)
    edge, etypes, ebad = read_bag(a.edge)
    report = {'edge_bag': a.edge, 'central_bag': a.central, 'edge_topics': {t: len(v) for t, v in edge.items()},
              'undecodable': {'edge': ebad}, 'compression': compression(edge),
              'caveat': '가상망·같은 호스트 기록이면 실차 통신 성능이 아니다'}
    if a.central:
        central, _, cbad = read_bag(a.central)
        mapping = [tuple(m.split('=', 1)) for m in a.map] or [(t, t) for t in edge]
        report['undecodable']['central'] = cbad
        report['central_topics'] = {t: len(v) for t, v in central.items()}
        report['link'] = link_stats(edge, central, mapping, a.clock_offset_ns, a.clock_uncertainty_ns)
    Path(a.out).write_text(json.dumps(report, ensure_ascii=False, indent=1))
    print(json.dumps({'compression': report['compression'], 'link_topics': len(report.get('link', {}))}, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    sys.exit(main())
