"""idle 새 임무 목표 선택의 시험 코드 수정 diff를 만든다(원본은 읽기만). 인자: <원본 시나리오> <스크래치 출력 .py> <패치 출력>"""
import difflib
import sys
from pathlib import Path

src, out_py, out_patch = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
old = src.read_text()
new = old


def sub(a, b):
    global new
    assert new.count(a) == 1, a
    new = new.replace(a, b)


sub('import json\nimport os\n', 'import json\nimport math\nimport os\n')
sub('from action_msgs.msg import GoalStatusArray\n', 'import numpy as np\nfrom action_msgs.msg import GoalStatusArray\n')
sub('# ---------------------------------------------------------------- 대조: 임무가 끝난 뒤\n',
    '''def observed_goal_ahead(d, radius=0.30):
    """재시작하면 지도를 새로 만들므로 로봇 뒤(모형 LiDAR 시야 ±110° 밖)는 미지일 수 있고, 게이트는 미지 칸 목표를 거부한다.
    로봇 앞쪽에서 반경 안이 모두 '관측된 빈 칸'인 지점을 고른다(게이트의 발자국 반경 0.18 m보다 넓게). 없으면 None.
    판정 기준(이동·성공)은 바꾸지 않는다."""
    if d.map is None or d.pose() is None:
        return None
    wx, wy, yaw = d.pose()
    px, py = wx - 1.0, wy - 1.0                  # Mock 시작 자세 = map 원점(driver.other_end와 같은 가정)
    info = d.map.info
    res = info.resolution
    grid = np.asarray(d.map.data, dtype=np.int16).reshape(info.height, info.width)
    n = int(math.ceil(radius / res))
    yy, xx = np.ogrid[-n:n + 1, -n:n + 1]
    mask = yy ** 2 + xx ** 2 <= n ** 2
    for dist in (0.6, 0.5, 0.45, 0.4):
        gx, gy = px + dist * math.cos(yaw), py + dist * math.sin(yaw)
        c, r = int((gx - info.origin.position.x) // res), int((gy - info.origin.position.y) // res)
        if r - n < 0 or c - n < 0 or r + n >= info.height or c + n >= info.width:
            continue
        cells = grid[r - n:r + n + 1, c - n:c + n + 1][mask]
        if ((cells >= 0) & (cells < 50)).all():
            return (round(gx, 3), round(gy, 3))
    return None


# ---------------------------------------------------------------- 대조: 임무가 끝난 뒤
''')
sub("""    mid2, _ = i1.move_goal(d, f, lease, 'diag-idle-new')
    if mid2:
""", """    target = observed_goal_ahead(d)
    note('idle.new_goal', {'target_map': target, 'pose_world': d.pose()})
    if not d.check('diag_new_goal_in_observed_area', target is not None, target):
        return
    t0 = time.time()
    st, m = f.mission(target[0], target[1], lease, 'diag-idle-new')
    moving = f.wait(lambda: len(d.nonzero(since=t0)) > 8, 25)      # i1.move_goal과 같은 이동 기준
    d.check('diag-idle-new_moving', bool(moving), (st, str(m)[:200]))
    mid2 = m.get('mission_id') if moving else None
    if mid2:
""")
out_py.write_text(new)
diff = difflib.unified_diff(old.splitlines(True), new.splitlines(True), 'a/tests/vnet/i1d_scenario.py', 'b/tests/vnet/i1d_scenario.py')
with open(out_patch, 'x') as f:
    f.write(''.join(diff))
print('ok')
