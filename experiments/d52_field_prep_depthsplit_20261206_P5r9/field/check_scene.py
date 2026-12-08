#!/usr/bin/env python3
"""[d52] 장면 bag 의 토픽별 메시지 수를 세어 PASS/FAIL 을 정하고 scenes.jsonl 에 한 줄 남긴다.

학습 메모
  * PASS 는 '필수 자료가 실제로 들어 있고, 기록 뒤에도 모터 잠금이 확인됐다'는 뜻이다. 장면 내용의 옳음은 보증하지 않는다.
  * 시각은 LIMO 시계(epoch)다. UVC 녹화의 frames.csv wall_epoch 와 같은 시계다.
  * 새 장면은 모두 평가·진단 전용(split=eval_only)으로 표시한다.
"""
import argparse
import hashlib
import json
import sqlite3
import sys
from pathlib import Path

# 필수 토픽과 초당 최소 수(보수적: 깊이는 30 fps 설정, 처리 점군은 8 Hz, scan 은 약 10 Hz 를 기대)
REQUIRED = {'/camera/depth/image_raw': 5.0, '/camera/depth/camera_info': 5.0, '/depth_obstacles/points': 2.0, '/scan': 3.0}
ONCE = ('/tf_static',)
COLOUR = {'/camera/color/image_raw': 5.0, '/camera/color/camera_info': 5.0}


def counts(bag):
    out = {}
    for db in sorted(Path(bag).glob('*.db3')):
        c = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
        for name, n in c.execute('select t.name, count(m.id) from topics t left join messages m on m.topic_id = t.id group by t.id'):
            out[name] = out.get(name, 0) + n
        c.close()
    return out


def judge(got, seconds, rgb, locked_after):
    need = dict(REQUIRED, **(COLOUR if rgb else {}))
    why = [f'{n} {got.get(n, 0)}건 < {int(r * seconds)}' for n, r in need.items() if got.get(n, 0) < r * seconds]
    why += [f'{n} 없음' for n in ONCE if got.get(n, 0) < 1]
    if locked_after != 'ok':
        why.append('기록 뒤 잠금 확인 실패: ' + locked_after)
    return why


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('session'); ap.add_argument('scene')
    ap.add_argument('--start', type=float, required=True); ap.add_argument('--end', type=float, required=True)
    ap.add_argument('--seconds', type=int, required=True); ap.add_argument('--align', choices=['True', 'False'], required=True)
    ap.add_argument('--locked-after', required=True); ap.add_argument('--temp-milli', default=''); ap.add_argument('--rgb', default='0')
    ap.add_argument('--meta', nargs='*', default=[])          # 마지막에 둔다(키=값 목록)
    a = ap.parse_args(argv)
    folder = Path(a.session) / a.scene
    got = counts(folder / 'bag')
    why = judge(got, a.seconds, a.rgb == '1', a.locked_after)
    files = {}
    for p in sorted(folder.rglob('*')):
        if p.is_file():
            h = hashlib.sha256()
            with open(p, 'rb') as f:
                for block in iter(lambda: f.read(1 << 20), b''):
                    h.update(block)
            files[str(p.relative_to(folder))] = h.hexdigest()
    row = {'scene_id': a.scene, 'result': 'FAIL' if why else 'PASS', 'why': why, 'split': 'eval_only', 'clock': 'LIMO wall epoch (같은 LIMO 의 UVC frames.csv wall_epoch 와 같은 시계)',
           'motor_blocked_checked': a.locked_after == 'ok',
           'depth_align': a.align == 'True', 'driver_rgb': a.rgb == '1', 'start_epoch': a.start, 'end_epoch': a.end, 'seconds': a.seconds,
           'pkg_temp_c': round(int(a.temp_milli) / 1000, 1) if a.temp_milli.isdigit() else None,
           'odom': 'present' if got.get('/odom', 0) or got.get('/odometry/filtered', 0) else 'none',
           'meta': dict(kv.split('=', 1) for kv in a.meta), 'counts': got, 'sha256': files}
    with open(Path(a.session) / 'scenes.jsonl', 'a') as f:
        f.write(json.dumps(row, ensure_ascii=False) + '\n')
    print(row['result'], a.scene, 'depth', got.get('/camera/depth/image_raw', 0), 'points', got.get('/depth_obstacles/points', 0),
          'scan', got.get('/scan', 0), '; '.join(why))
    return 1 if why else 0


if __name__ == '__main__':
    sys.exit(main())
