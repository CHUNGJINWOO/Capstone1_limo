#!/usr/bin/env python3
"""[Claude-06 12-04] LIMO에서 통합 후보의 추가 의존성을 확인하는 읽기 전용 도구. 설치·노드 실행·토픽 발행·로봇 동작이 없다.

사용: python3 -s check_limo_deps.py [--map <map.yaml>]   (ROS를 source한 셸)
--map 을 주면 그 저장 지도로 전역 탐색 1회의 시간을 잰다(합성 스캔: 지도 안의 자유 칸 한 곳에서 광선 투사)."""
import argparse
import importlib
import math
import platform
import sys
import time
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('--map')
args = ap.parse_args()
bad = 0


def show(ok, name, info=''):
    global bad
    bad += not ok
    print('OK     ' if ok else 'MISSING', name, info)


print('INFO    machine', platform.machine(), 'python', platform.python_version())
for m in ('numpy', 'scipy', 'scipy.ndimage', 'PIL', 'yaml', 'rclpy', 'nav2_msgs.action', 'limo_msgs.msg', 'std_srvs.srv'):
    try:
        mod = importlib.import_module(m)
        show(True, 'python ' + m, getattr(mod, '__version__', ''))
    except Exception as exc:
        show(False, 'python ' + m, f'{type(exc).__name__}: {exc}'[:120])
try:
    from ament_index_python.packages import get_package_prefix
    for pkg, exe in (('nav2_map_server', 'map_server'), ('nav2_amcl', 'amcl'), ('nav2_util', 'lifecycle_bringup')):
        try:
            p = Path(get_package_prefix(pkg)) / 'lib' / pkg / exe
            show(p.is_file(), f'executable {pkg}/{exe}')
        except Exception as exc:
            show(False, f'package {pkg}', str(exc)[:100])
except Exception as exc:
    show(False, 'ament_index_python', str(exc)[:100])

if args.map:
    here = Path(__file__).resolve().parent.parent / 'app/fleet_control/agent/limo_robot_agent'
    sys.path.insert(0, str(here))
    import numpy as np
    import yaml
    from PIL import Image
    from limo_robot_agent.autoloc import Localizer
    from limo_robot_agent.verify import STRICT
    meta = yaml.safe_load(Path(args.map).read_text())
    px = np.asarray(Image.open(Path(args.map).parent / meta['image']).convert('L'), dtype=np.float32)
    p = px / 255.0 if meta.get('negate') else (255 - px) / 255.0
    occ = np.flipud(p > meta.get('occupied_thresh', .65)).copy()
    free = np.flipud(p < meta.get('free_thresh', .196)).copy()
    res, origin = float(meta['resolution']), list(meta['origin'])
    t = time.monotonic(); loc = Localizer(occ, free, res, origin, params=STRICT); t_build = time.monotonic() - t
    rows, cols = np.nonzero(free)
    if not rows.size:
        sys.exit('INFO    this map has no free cells under its free_thresh; timing skipped (use a saved SLAM map)')
    i = len(rows) // 2
    x, y = origin[0] + (cols[i] + .5) * res, origin[1] + (rows[i] + .5) * res
    ang = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    d = np.arange(0.05, 12.0, res * .5)
    c = np.clip(((x + d[None, :] * np.cos(ang)[:, None] - origin[0]) / res).astype(int), 0, occ.shape[1] - 1)
    w = np.clip(((y + d[None, :] * np.sin(ang)[:, None] - origin[1]) / res).astype(int), 0, occ.shape[0] - 1)
    hit = occ[w, c]
    ranges = np.where(hit.any(1), d[hit.argmax(1)], np.inf)
    t = time.monotonic(); found = loc.locate(ranges, float(ang[0]), float(ang[1] - ang[0]), 0.05, 12.0); t_loc = time.monotonic() - t
    print(f'INFO    map {occ.shape[1]}x{occ.shape[0]} @ {res} m, build {t_build:.2f} s, one global search {t_loc:.2f} s, status {found.get("status")}')

print('INFO    runtime items not checked here: /limo_base/state publisher (patched guarded driver), SROS2 enclaves, search time while Nav2 runs')
print('DEPS_OK' if not bad else 'DEPS_INCOMPLETE')
sys.exit(bad > 0)
