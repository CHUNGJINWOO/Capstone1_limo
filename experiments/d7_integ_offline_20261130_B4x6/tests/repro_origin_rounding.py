"""[D7 2026-11-30 Claude-03] V3e verify_raster가 반올림된 YAML 원점을 거부하는지 재현한다(ROS 없음, 임시 폴더만 사용).

map_saver 역할은 '%.3g'(유효숫자 3자리)로 흉내 낸다. 실제 map_saver의 반올림은 s3·s4에서 따로 관찰했다. 사용: repro_origin_rounding.py <V3e candidate/central>
"""
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
sys.path.insert(0, sys.argv[1])
import map_checkpoint_core as c                                  # noqa: E402


def run(ox, oy, rounded=True):
    """[학습 주석] 지도 셀은 그대로 두고 원점 표기만 바꾼다. 결과가 달라지면 원인은 원점 비교다."""
    cells = np.array([[0, 100, -1], [0, 0, 100]], dtype=np.int8)  # 자유·점유·미지를 모두 포함
    fields = dict(width=3, height=2, resolution=0.05, origin=(ox, oy, 0.0))
    names = list(c.Grid.__dataclass_fields__)
    for n in names:
        if n in fields:
            continue
        fields[n] = cells.tobytes() if n in ('data', 'cells') else ('map' if 'frame' in n else 0)
    g = c.Grid(**fields)
    cls = g.classes()
    img = np.full(cls.shape, 205, dtype=np.uint8)
    img[cls == 0], img[cls == 1] = 254, 0
    f = (lambda v: '%.3g' % v) if rounded else repr
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / c.FILES['pgm']).write_bytes(b'P5\n3 2\n255\n' + np.flipud(img).tobytes())
        (d / c.FILES['yaml']).write_text('image: %s\nresolution: 0.05\norigin: [%s, %s, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: %r\n'
                                         % (c.FILES['pgm'], f(ox), f(oy), c.FREE_THRESH))
        try:
            c.verify_raster(d, [g])
            return 'ACCEPTED'
        except c.CheckpointError as e:
            return 'REFUSED %s' % (e.args,)


print('control small origin, rounded :', run(-1.231, -2.341))
print('control large origin, exact   :', run(-10.2349, -16.5315, rounded=False))
print('case    large origin, rounded :', run(-10.2349, -16.5315))
