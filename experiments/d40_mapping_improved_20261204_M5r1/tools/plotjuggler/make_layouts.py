#!/usr/bin/env python3
"""PlotJuggler 3.17 레이아웃 두 벌을 만든다(사람이 XML 을 손으로 고치지 않도록). 사용: make_layouts.py <출력 폴더>

  timeline.xml  tools/timeline.py 의 timeline.csv 용(같은 폴더의 timeline.csv 를 연다)
  bag.xml       rosbag2 를 PlotJuggler 로 직접 열었을 때의 곡선 이름용(파일은 사람이 고른다)

학습 메모
  * 레이아웃은 '어떤 곡선을 어느 칸에 그릴지'의 목록이다. 데이터에 없는 곡선은 빈 칸이 된다(빈 칸 = 정상 값 0 이 아니다).
  * 모든 칸의 시간축은 함께 움직인다 → 같은 순간의 명령·바퀴·IMU·위치추정을 세로로 비교한다.
"""
import sys
from pathlib import Path
from xml.sax.saxutils import quoteattr

COLORS = ('#1f77b4', '#d62728', '#2ca02c', '#ff7f0e', '#9467bd', '#8c564b')


def area(title, curves):
    c = ''.join('<curve name=%s color="%s"/>' % (quoteattr(n), COLORS[i % len(COLORS)]) for i, n in enumerate(curves))
    return ('<DockArea name=%s><plot mode="TimeSeries" style="Lines" flip_x="false" flip_y="false">'
            '<range left="0" right="100" top="1" bottom="-1"/><limitY/>%s</plot></DockArea>' % (quoteattr(title), c))


def tab(name, areas):
    n = len(areas)
    return ('<Tab containers="1" tab_name=%s><Container><DockSplitter orientation="-" count="%d" sizes="%s">%s</DockSplitter></Container></Tab>'
            % (quoteattr(name), n, ';'.join(['%.4f' % (1 / n)] * n), ''.join(area(*a) for a in areas)))


def layout(tabs, datafile=None):
    files = ''
    if datafile:
        files = ('<previouslyLoaded_Datafiles><fileInfo filename="%s" prefix=""><selected_datasources value=""/>'
                 '<plugin ID="DataLoad CSV"><default time_axis="t" delimiter="0"/></plugin></fileInfo></previouslyLoaded_Datafiles>' % datafile)
    return ("<?xml version='1.0' encoding='UTF-8'?>\n<root version=\"3.17.2\"><tabbed_widget name=\"Main Window\" parent=\"main_window\">%s"
            '<currentTabIndex index="0"/></tabbed_widget><use_relative_time_offset enabled="1"/>%s<Plugins/></root>\n'
            % (''.join(tab(*t) for t in tabs), files))


CSV = (
    ('회전 명령 사슬', [('각속도 명령', ['nav_wz', 'smoothed_wz', 'cm_wz', 'checked_wz', 'safety_wz']),
                   ('실제 회전', ['wheel_wz', 'imu_wz', 'ekf_wz']), ('제어 모드·오류 코드', ['limo_control_mode', 'limo_error_code'])]),
    ('직진 명령 사슬', [('선속도 명령', ['nav_vx', 'smoothed_vx', 'cm_vx', 'checked_vx', 'safety_vx']), ('실제 속도', ['wheel_vx', 'ekf_vx'])]),
    ('위치 추정', [('x', ['ekf_x', 'amcl_x', 'map_odom_x']), ('y', ['ekf_y', 'amcl_y', 'map_odom_y']),
               ('yaw', ['ekf_yaw', 'amcl_yaw', 'map_odom_yaw']), ('AMCL 공분산', ['amcl_cxx', 'amcl_cyy', 'amcl_caa'])]),
    ('센서 최신성', [('지난 시간 s', ['age_scan', 'age_odom', 'age_imu', 'age_odometry_filtered']),
                ('상태·지도 s', ['age_safety_status', 'age_limo_status', 'age_map']), ('배터리 V', ['limo_battery'])]),
)
BAG = (
    ('회전 명령 사슬', [('각속도 명령', ['/cmd_vel_nav/angular/z', '/cmd_vel_smoothed/angular/z', '/cmd_vel_cm/angular/z', '/cmd_vel_checked/angular/z']),
                   ('실제 회전', ['/odom/twist/twist/angular/z', '/imu/angular_velocity/z', '/odometry/filtered/twist/twist/angular/z'])]),
    ('직진', [('선속도 명령', ['/cmd_vel_nav/linear/x', '/cmd_vel_smoothed/linear/x', '/cmd_vel_cm/linear/x']),
            ('실제', ['/odom/twist/twist/linear/x', '/odometry/filtered/twist/twist/linear/x'])]),
    ('위치', [('x', ['/odom/pose/pose/position/x', '/odometry/filtered/pose/pose/position/x', '/amcl_pose/pose/pose/position/x']),
            ('y', ['/odom/pose/pose/position/y', '/odometry/filtered/pose/pose/position/y', '/amcl_pose/pose/pose/position/y'])]),
)

if __name__ == '__main__':
    out = Path(sys.argv[1])
    out.mkdir(parents=True, exist_ok=True)
    (out / 'timeline.xml').write_text(layout(CSV, 'timeline.csv'))
    (out / 'bag.xml').write_text(layout(BAG))
    print(out / 'timeline.xml', out / 'bag.xml')
