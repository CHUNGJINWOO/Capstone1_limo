#!/usr/bin/env python3
"""[d52] 12-05 수동 주행 bag(field1205_manual9)에서 안전 래치가 언제·무엇 직후에 걸렸는지 센다(읽기 전용).

학습 메모
  * 래치는 한 번 걸리면 사람의 reset 전까지 남는다. 'LATCHED 표본 수'는 이상이 지속됐다는 뜻이 아니다.
  * depth ages_s 는 안전 노드가 잰 '마지막 점군 뒤 경과'(10 Hz 표본)다. depth_status 토픽은 이 bag 에 없어 오류 코드는 확인할 수 없다.
  * 사용: source /opt/ros/humble/setup.bash && /usr/bin/python3 -B latch_analysis.py <새 결과.json>
"""
import glob
import json
import sqlite3
import sys
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BAG = ROOT / 'local_data/field_video/field1205_eod/manual3/capstone_rec/out/field1205_manual9/bag'


def main(out):
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import CameraInfo
    from std_msgs.msg import String
    if Path(out).exists():
        sys.exit('출력이 이미 있음')
    safety, info = [], []
    for db in sorted(glob.glob(str(BAG) + '/*.db3'), key=lambda p: int(p.rsplit('_', 1)[1].split('.')[0])):
        c = sqlite3.connect(f'file:{db}?mode=ro&immutable=1', uri=True)
        ids = {n: i for i, n in c.execute('select id,name from topics')}
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/safety/status'],)):
            safety.append((t * 1e-9, json.loads(deserialize_message(d, String).data)))
        for t, d in c.execute('select timestamp,data from messages where topic_id=? order by timestamp', (ids['/camera/depth/camera_info'],)):
            s = deserialize_message(d, CameraInfo).header.stamp
            info.append((t * 1e-9, s.sec + s.nanosec * 1e-9))
    first = next(i for i, (_, r) in enumerate(safety) if r['state'] == 'LATCHED')
    t0, latch = safety[0][0], safety[first][0]
    ages = [(t, r['ages_s']['depth']) for t, r in safety if isinstance(r.get('ages_s', {}).get('depth'), (int, float))]
    late = [{'recv_after_bag_start_s': round(t - t0, 2), 'stamp_age_s': round(t - s, 3)} for t, s in info if t - s > 0.25]
    after = [(t, a) for t, a in ages if t > latch + 1]
    result = {'bag': str(BAG.relative_to(ROOT)), 'safety_samples': len(safety),
              'states': {f'{k[0]} {",".join(k[1])}': v for k, v in Counter((r['state'], tuple(r.get('reasons') or [])) for _, r in safety).items()},
              'first_latch_after_bag_start_s': round(latch - t0, 2),
              'depth_age_before_latch_s': [r.get('ages_s', {}).get('depth') for _, r in safety[max(0, first - 4):first]],
              'camera_info_messages': len(info), 'camera_info_late_over_0.25s': late[:20], 'camera_info_late_count': len(late),
              'after_latch': {'samples': len(after), 'depth_age_max_s': max(a for _, a in after), 'over_0.30s': sum(a > 0.30 for _, a in after)}}
    with open(out, 'x') as f:
        json.dump(result, f, indent=1, ensure_ascii=False)
    print(json.dumps(result, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main(sys.argv[1])
