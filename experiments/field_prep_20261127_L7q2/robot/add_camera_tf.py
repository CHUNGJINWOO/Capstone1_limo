#!/usr/bin/env python3
"""잠금 감독 설정에 camera_tf_from_fit.py 가 낸 카메라 TF 인자를 붙인 *새 사본*을 만든다. 원본은 바꾸지 않는다.
모터 허용 설정이나 base_footprint_z 를 쓰는 설정은 거부한다(높이 이중 적용 방지).
사용: add_camera_tf.py <잠금 JSON> <새 JSON> camera_z:=0.188 camera_pitch:=0.07 camera_roll:=-0.009"""
import json, math, re, sys
from pathlib import Path
src, dst, args = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3:]
LIM = {'camera_z': (0.14, 0.25), 'camera_pitch': (-math.radians(15), math.radians(15)), 'camera_roll': (-math.radians(5), math.radians(5))}
vals = {}
for a in args:
    m = re.fullmatch(r'(camera_z|camera_pitch|camera_roll):=(-?\d+(\.\d+)?)', a)
    if not m or m.group(1) in vals:
        sys.exit(f'허용하지 않는 인자: {a}')
    lo, hi = LIM[m.group(1)]
    if not lo <= float(m.group(2)) <= hi:
        sys.exit(f'범위 밖: {a} ({lo:.4f}~{hi:.4f})')
    vals[m.group(1)] = m.group(2)
if set(vals) != set(LIM):
    sys.exit('camera_z, camera_pitch, camera_roll 세 개가 모두 필요')
if dst.exists():
    sys.exit(f'이미 있음: {dst}')
cfg = json.loads(src.read_text()); stack = next(s for s in cfg['services'] if s['name'] == 'stack'); agent = next(s for s in cfg['services'] if s['name'] == 'agent')
if 'allow_motor_drive:=false' not in stack['cmd'] or 'real_web_mapping_allow_motor:=false' not in agent['cmd']:
    sys.exit('모터 잠금 설정이 아님 — 거부')
if re.search(r'camera_(z|pitch|roll):=|base_footprint_z:=', stack['cmd']):
    sys.exit('설정에 이미 camera_*/base_footprint_z 인자가 있음 — 거부')
stack['cmd'] += ''.join(f' {k}:={vals[k]}' for k in ('camera_z', 'camera_pitch', 'camera_roll'))
cfg['_camera_tf_notice'] = f'camera TF candidate {vals} added (NOT verified on floor yet)'
dst.write_text(json.dumps(cfg, indent=1, ensure_ascii=False) + '\n'); print('만듦:', dst); print(stack['cmd'][-120:])
