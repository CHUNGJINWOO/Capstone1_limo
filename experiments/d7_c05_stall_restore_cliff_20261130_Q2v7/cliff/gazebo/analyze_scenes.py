#!/usr/bin/env python3
"""정지 장면 기록 분석(읽기만): 장면별 관측 상태·분류 비율을 실행 전 고정한 기대(scenes.json)와 대조한다.

규칙: 워밍업(첫 관측 뒤 3 sim-s) 이후, 영상이 일으킨 관측(image_stamp, 실패 포함)이 30개 이상이고 95% 이상이 기대 상태 + 허용 분류면 PASS.
평지가 아닌 장면의 GROUND_OBSERVED는 안전 위반 후보로 따로 센다. 자료가 모자라면 UNCERTAIN(통과 아님).
사용: analyze_scenes.py <묶음 폴더> <scenes.json> <새 출력 json>   (ROS Humble source 뒤 — 메시지 해석 import만)
"""
import json
import sys
from pathlib import Path

WARMUP_S, MIN_FRAMES, NEED = 3.0, 30, 0.95


def verdict(frames, expected_state, accepted, flat):
    """frames: [(source_stamp, state, classification)] (영상 기반만) → 판정 dict."""
    if frames:
        t0 = min(f[0] for f in frames)
        frames = [f for f in frames if f[0] >= t0 + WARMUP_S]
    n = len(frames)
    states, classes = {}, {}
    for _, s, c in frames:
        states[s] = states.get(s, 0) + 1
        classes[c] = classes.get(c, 0) + 1
    ok = sum(s == expected_state and c in accepted for _, s, c in frames)
    unsafe = 0 if flat else states.get('GROUND_OBSERVED', 0)
    result = 'UNCERTAIN' if n < MIN_FRAMES else ('PASS' if ok >= NEED * n else 'FAIL')
    if unsafe and result == 'PASS':
        result = 'FAIL'
    return {'result': result, 'frames': n, 'match_fraction': round(ok / n, 4) if n else None, 'states': states, 'classes': classes,
            'ground_observed_on_hazard_scene': unsafe}


def read_frames(bag: Path):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from std_msgs.msg import String
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    frames = []
    while r.has_next():
        topic, raw, _ = r.read_next()
        if topic == '/cliff_observer_sim_only/observation':
            d = json.loads(deserialize_message(raw, String).data)
            if d.get('image_stamp') is not None:            # 영상이 일으킨 관측은 실패(UNKNOWN)도 모두 센다
                frames.append((d['image_stamp'], d['state'], d['classification']))
    return frames


def main():
    batch, table = Path(sys.argv[1]), json.loads(Path(sys.argv[2]).read_text())['scenes']
    out = {}
    for name, exp in table.items():
        run = batch / name
        try:
            res = verdict(read_frames(run / 'bag'), exp['expected_state'], exp['accepted_classes'], name == 'flat')
            res['died'] = (run / 'died_before_sigint.txt').read_text().splitlines()
            res['finished'] = (run / 'finished').exists()
            if res['died'] or not res['finished']:
                res['result'] = 'FAIL'
        except Exception as exc:  # noqa: BLE001 — 읽지 못하면 통과가 아니다
            res = {'result': 'UNCERTAIN', 'error': '%s: %s' % (type(exc).__name__, exc)}
        out[name] = res
    overall = 'PASS' if out and all(v['result'] == 'PASS' for v in out.values()) else 'NOT_PASS'
    with open(sys.argv[3], 'x') as f:
        json.dump({'overall': overall, 'scenes': out, 'note': '시뮬 정지 장면 1회. 실제 센서·주행·제동 성능 아님.'}, f, ensure_ascii=False, indent=1)
    print(overall, {k: v['result'] for k, v in out.items()})
    return 0 if overall == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
