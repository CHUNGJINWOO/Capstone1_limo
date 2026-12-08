#!/usr/bin/env python3
"""Central SLAM 재생 결과 재확인(하네스 실행 증거용, 수 초). 재생을 다시 하지 않고 저장된 결과만 검사한다.

검사(1배속·2배속 실행 r1_x1, r2_x1, r3_x2):
  1. 저장된 Central 지도 PGM의 SHA-256 == 온보드 지도 원본(map/map.pgm) SHA-256  (원본은 읽기만)
  2. F4: 출력 5036 = 입력 5036, 온보드 대비 위치 차 최대 0
  3. TF: /tf 간선이 정확히 {map->odom, odom->base_footprint}, 발행 노드 {odom_tf_relay_node, slam_toolbox}, /tf_static 발행 rosbag2_player
  4. /clock 역행 0
결과 줄: CHECK <이름> PASS|FAIL, 마지막 줄 ALL_PASS 또는 SOME_FAIL(종료 코드 0/1).
사용: check_results.py  (온보드 지도 해시는 재생 전에 원본에서 기록한 logs/source_bag_before.sha256을 쓴다 — 환경별 절대 경로 불필요)
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent.parent / "results"


def main():
    rec = Path(__file__).resolve().parent.parent / "logs" / "source_bag_before.sha256"
    onboard = next(line.split()[0] for line in rec.read_text().splitlines() if line.rstrip().endswith("map/map.pgm"))
    ok_all = True

    def check(name, cond):
        nonlocal ok_all
        ok_all &= bool(cond)
        print(f"CHECK {name} {'PASS' if cond else 'FAIL'}", flush=True)

    hashes = json.loads((HERE / "map_hashes.json").read_text())
    for run in ("r1_x1", "r2_x1", "r3_x2"):
        a = json.loads((HERE / f"{run}_analysis.json").read_text())
        check(f"{run}.map_pgm_identical_to_onboard", hashes.get(run) == onboard)
        f4 = a["f4_central"]
        check(f"{run}.f4_count", f4["outputs"] == f4["inputs"] == 5036)
        check(f"{run}.f4_equal_onboard", a["odom_frame_f4_vs_onboard"]["pos_diff_m"]["max"] == 0.0)
        tf = a["tf"]
        check(f"{run}.tf_edges", set(tf["central_tf_edges"]) == {"map->odom", "odom->base_footprint"})
        check(f"{run}.tf_publishers", set(tf["publishers"].get("tf", [])) == {"odom_tf_relay_node", "slam_toolbox"})
        check(f"{run}.tf_static_publisher", tf["publishers"].get("tf_static") == ["rosbag2_player"])
        check(f"{run}.clock_monotonic", a["clock"]["backward_steps"] == 0)
    print("ALL_PASS" if ok_all else "SOME_FAIL", flush=True)
    sys.exit(0 if ok_all else 1)


if __name__ == "__main__":
    main()
