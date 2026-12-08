#!/usr/bin/env python3
"""**시험 전용**: 가상의 전방위 LiDAR 매개변수로 노드를 띄운다(통과 경로가 실제로 동작함을 보이는 양성 대조).
배포 노드에는 시야를 넓히는 매개변수가 없다. 이 파일은 실차·배포 묶음에 넣지 않는다."""
import dataclasses
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import rotation_guard_core as core  # noqa: E402

_Params = core.Params
core.Params = lambda **kw: dataclasses.replace(_Params(**kw), fov_half=math.pi + 0.1, min_valid_range=0.01)
import rotation_guard_node  # noqa: E402

rotation_guard_node.main()
