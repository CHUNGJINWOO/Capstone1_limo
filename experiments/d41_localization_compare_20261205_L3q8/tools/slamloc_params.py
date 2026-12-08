"""배포 맵핑 SLAM 설정(slam_light.yaml)을 바탕으로 localization 모드 params 를 만든다. 사용: slamloc_params.py <저장소> <posegraph 접두> x y yaw <출력>
학습 메모: 바꾸는 것은 mode, map_file_name, map_start_pose, scan_buffer_size(위치 추정용 짧은 창, 설치본 localization 예시 값 3)뿐이다.
스캔 정합 문턱·해상도는 지도를 만든 설정과 같게 둔다."""
import sys, yaml
root, graph, x, y, w, out = sys.argv[1:7]
p = yaml.safe_load(open(root + '/experiments/d28_light_onboard_20261202_L1a0/config/slam_light.yaml'))
q = p['slam_toolbox']['ros__parameters']
q.update(use_sim_time=True, mode='localization', map_file_name=graph, map_start_pose=[float(x), float(y), float(w)],
         scan_buffer_size=3, enable_interactive_mode=False, scan_topic='/scan_slam')
q.pop('map_start_at_dock', None)
yaml.safe_dump(p, open(out, 'x'))
