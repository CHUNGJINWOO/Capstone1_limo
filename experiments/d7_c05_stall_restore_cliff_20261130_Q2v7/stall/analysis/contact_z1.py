"""STALL 시점의 참값 자세에서 로봇 충돌 형상과 월드 충돌 형상의 2D 최소 거리(높이가 겹치는 부품끼리)를 잰다. 읽기만.

원리: 월드·모델 SDF의 상자·원기둥 충돌 형상을 바닥 기준 높이 범위 + 평면 도형(볼록 다각형)으로 바꾼다. 로봇 부품과 장애물의
  높이 범위가 겹칠 때만 평면 거리를 비교한다. LiDAR 높이(바닥 0.161 m)에 걸치지 않는 장애물은 2D LiDAR가 볼 수 없다.
좌표: 월드 [m]. 로봇 월드 자세 = 스폰(-1.10, -0.60, yaw 1.5708, sim launch 기본값) ∘ /ground_truth/odom(스폰 상대).
가정: 모델 원점 높이 0.045 m(model.sdf 주석 '하부 25 mm, LiDAR 중심 바닥 0.161 m'에서 역산). 물리 접촉 여유(수 mm)는 반영하지 않는다.
사용: python3 -I contact_z1.py <저장소 루트> <gt.csv> <stall.csv>
"""
import csv
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from world_geom import compose, distance, model_shapes, seg_dist, world_shapes  # noqa: E402

REPO = Path(sys.argv[1])
PKG = REPO / 'capstone_ws/src/limo_capstone'
SPAWN = (-1.10, -0.60, 1.5708)
FLOOR_OFFSET = 0.045
LIDAR_Z = 0.161


model = ET.parse(PKG / 'models/limo_eval/model.sdf').getroot().find('model')
gt = list(csv.DictReader(open(sys.argv[2])))
st = list(csv.DictReader(open(sys.argv[3])))
latch = float(next(s['sim_time'] for s in st if s['state'] == 'STALL_LATCHED'))
world = world_shapes(PKG)
for label, t in (('접근(래치 -4 s)', latch - 4.0), ('첫 감속(래치 -3.1 s)', latch - 3.1), ('래치', latch), ('끝', float(gt[-1]['sim']))):
    g = min(gt, key=lambda r: abs(float(r['sim']) - t))
    rel = [float(g['x']), float(g['y']), 0, 0, 0, float(g['yaw'])]
    pose = compose([SPAWN[0], SPAWN[1], FLOOR_OFFSET, 0, 0, SPAWN[2]], rel)
    robot = model_shapes(pose, model, 'robot')
    print('== %s sim=%.2f 로봇 월드 x=%.3f y=%.3f yaw=%.1f deg' % (label, float(g['sim']), pose[0], pose[1], math.degrees(pose[5])))
    pairs = []
    for on, op, oz0, oz1 in world:
        if on.startswith('ground'):
            continue
        for rn, rp, rz0, rz1 in robot:
            if min(rz1, oz1) - max(rz0, oz0) > 0:
                pairs.append((distance(rp, op), rn.split('/')[-1], on, round(oz0, 3), round(oz1, 3)))
    pairs.sort()
    seen = set()
    for d, rn, on, z0, z1 in pairs:
        if on in seen:
            continue
        seen.add(on)
        vis = 'LiDAR 높이에 있음' if z0 <= LIDAR_Z <= z1 else 'LiDAR에 안 보임'
        print('   %.3f m  %-22s ↔ %-52s z=%.3f..%.3f  %s' % (d, rn, on, z0, z1, vis))
        if len(seen) >= 6:
            break
    lx, ly = pose[0] + 0.103 * math.cos(pose[5]), pose[1] + 0.103 * math.sin(pose[5])
    visible = sorted((min(seg_dist((lx, ly), op[i], op[(i + 1) % len(op)]) for i in range(len(op))), on)
                     for on, op, z0, z1 in world if z0 <= LIDAR_Z <= z1 and not on.startswith('ground'))[:3]
    print('   LiDAR에서 가장 가까운 보이는 형상:', [(round(d, 3), n) for d, n in visible])
