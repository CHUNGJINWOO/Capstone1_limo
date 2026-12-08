#!/usr/bin/env bash
# [온보드 맵핑] 의존성 확인(읽기 전용: 설치·빌드·노드 실행 없음). ROS와 workspace를 source한 셸에서 실행한다.
fail=0
chk() { if eval "$2" >/dev/null 2>&1; then echo "OK      $1"; else echo "MISSING $1"; fail=1; fi; }
chk "ROS_DISTRO=humble" '[ "${ROS_DISTRO:-}" = humble ]'
for m in numpy PIL yaml rclpy tf2_ros sensor_msgs_py action_msgs.srv nav2_msgs.action slam_toolbox.srv limo_msgs.msg std_srvs.srv; do
  chk "python $m" "python3 -s -c 'import $m'"
done
for p in explore_lite explore_lite_msgs slam_toolbox robot_localization nav2_map_server nav2_controller nav2_planner nav2_behaviors \
         nav2_bt_navigator nav2_velocity_smoother nav2_collision_monitor nav2_lifecycle_manager nav2_common nav2_costmap_2d \
         nav2_navfn_planner nav2_regulated_pure_pursuit_controller ydlidar_ros2_driver limo_description limo_msgs astra_camera rclcpp_components tf2_ros; do
  chk "package $p" "ros2 pkg prefix $p"
done
E="$(ros2 pkg prefix explore_lite 2>/dev/null)/lib/explore_lite/explore"
chk "executable explore_lite/explore" "[ -x '$E' ]"
chk "explore: shared libraries resolve" "[ -x '$E' ] && ! ldd \"\$(readlink -f '$E')\" | grep -q 'not found'"
chk "explore: has /explore/resume (pause support)" "grep -a -q 'explore/resume' \"\$(readlink -f '$E')\""
chk "executable nav2_map_server/map_saver_cli" '[ -x "$(ros2 pkg prefix nav2_map_server)/lib/nav2_map_server/map_saver_cli" ]'
chk "sensor path /sys x86_pkg_temp (표시용, 없어도 동작)" "grep -qx x86_pkg_temp /sys/class/thermal/thermal_zone*/type"
echo "INFO    ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-unset} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-unset} RMW=${RMW_IMPLEMENTATION:-default}"
[ $fail = 0 ] && echo DEPS_OK || echo DEPS_INCOMPLETE
exit $fail
