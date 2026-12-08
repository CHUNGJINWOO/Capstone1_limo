# 12-04 16:23 실차 기록의 기둥 앞 정체 (rosbag mapvideo_1204s_bag_162420, 읽기 전용 분석)

시간축 도구 `tools/timeline.py`, 그림 `local_data/d40_timeline_1204/final_1623/timeline.png`(비공개).

* 192.1 s collision_monitor PolygonStop. 같은 시각 LiDAR 최소 0.481 m, Depth 장애물 최소 0.426 m(회전 반경 0.22 m 밖).
* 약 2 s 뒤부터 `rotation_escape` 는 로그가 없다: collision_monitor 가 stop_pub_timeout(2.0 s) 뒤 출력을 끊어 입력이 없었다.
* 194~228 s Nav2 는 회전 명령 약 0.167 rad/s(= max_angular_accel 2.5 / 15 Hz)를 반복, 안전 출력·바퀴 0.
* 232.7~242.7 s spin 복구: smoother 출력 약 0.45 rad/s, 안전 출력·바퀴 0 → "Exceeded time allowance". 12-04 에 '원인 미확인'이던 spin 시간 초과는 위 끊김으로 설명된다.
* 268 s 후진 복구: 후진 금지 구성이라 실패.

판단: 이 정체에는 회전 교착(A: max_angular_accel)과 탈출 끊김(stop_pub_timeout) 두 원인이 겹쳤다.
**고친 구성이 이 자리에서 실제로 빠져나갔을지는 확인할 수 없다**(뒤쪽 미관측, 회전 중 접촉 여부, PolygonStop 이 회전만으로 비는지).
