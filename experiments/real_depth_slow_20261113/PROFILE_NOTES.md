# depth_slow profile bundle (independent copy, generated, UNVERIFIED on the real robot)

Source: real_auto_mapping_ready_20261113 (unchanged). Changes: new integrated_nav2_depth_slow_params.yaml, launch selection + guard, session.py guard, one policy test, SOURCE_MANIFEST.json re-pinned.
Not changed: Safety Gate, stall_detector, motor interlock, sensor_timeout_sec 0.38, depth_mode required, depth filter parameters.

Depth fixes (patch_depth_fixes.py, UNVERIFIED on the real robot): session.py --camera-z/--camera-pitch (forwarded to launch camera_z/camera_pitch); depth filter parameter tf_use_latest (launch sets True, default False) with tf_max_age_sec 2.0 stale-TF error. Gate/watchdog/thresholds unchanged. Tests: tests/test_session_policy.py, tests/test_depth_tf_policy.py.
