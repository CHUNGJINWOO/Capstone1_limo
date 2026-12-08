# Manual mapping integration progress — 2026-11-18

Phase A incomplete. No Gazebo motion or real hardware test performed. No full mapping E2E PASS.

Actual additions:
- `fleet_control/agent/limo_robot_agent/limo_robot_agent/manual_mapping_input.py`: real rclpy Joy subscription, 20 Hz Twist publisher at `/cmd_vel_pre_cm` before collision monitor; configurable axes/deadman/limits/watchdog through Agent parameters. Only processes commands while existing SlamControl reports RUNNING. Reports connected age and reason. Rejects other velocity publishers rather than publishing into a contended topic. It does not create a joystick device driver.
- Existing Agent `agent_node.py` opt-in `manual_mapping_enabled` requires existing isolated `slam_sim_enabled`. Existing web SLAM start/save/stop API can control that SLAM session; new adapter does not duplicate SLAM or Registry storage. Reports `joystick` and `mapping_mode` state. Existing web UI has not been updated to render these fields or expose explicit MANUAL/AUTO choices.
- Real hardware mode remains unavailable for this integration. Actual RC may bypass ROS and cannot be assumed to use this input. Physical joystick not connected, joy driver not launched.

Tests:
- Existing SLAM control + joystick filter: 9 passed, 4 subtests passed.
- `test_manual_mapping_ros.py`: actual rclpy Joy→Twist transport in user/network/mount namespace, ROS_DOMAIN_ID=219, local loopback and private /dev/shm. Simulated SLAM state only. 1/1 PASS for inactive zero, active forward/turn, timeout zero, deadman zero and STOP_REQUESTED zero (`ros_transport.log`). This test has no Gate, Gazebo, real joystick or real SLAM.

Concrete remaining integration work:
- Current SlamControl explicitly rejects existing controller_server/planner_server/bt_navigator/map_server/amcl; starts only SLAM Toolbox. Existing Office r8 launch starts AMCL and navigation plus uses motion action lifecycle/idle evidence for rearm. Therefore the existing two launch configurations cannot be combined unchanged. The correct manual SLAM lifecycle and navigation configuration still needs implementing/testing; no evidence or Gate checks were fabricated.
- STOP currently ends SLAM; saving must occur through the existing save API while RUNNING. The requested stop-motion→save→stop-SLAM operation is not yet integrated.
- Mode/lease authority, Gate execution authorization, ROS joy device setup, web controls/status, map growth and Registry upload/reload under real Gazebo remain unverified/unimplemented for this path.
- AUTO and Fleet frontier submission adapter not implemented. Existing explore sends direct Nav2 goals and cancel-all; not enabled here.

Reproduction (transport test only):
`source /opt/ros/humble/setup.bash; PYTHONPATH=fleet_control/agent/limo_robot_agent python3 fleet_control/tests/test_manual_mapping_ros.py` inside an isolated domain/network. Do not run in a real robot ROS graph. No motor unlock or live deployment performed.

Common document proposal: CODE_INDEX/HANDOFF may link this progress and identify Phase A/B as incomplete. Gate, Cliff, UI and original failure evidence untouched; no common document overwrite. Existing Gate startup, external NavigateToPose, Gateway and Cliff FAIL remain.
