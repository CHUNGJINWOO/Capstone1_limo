#!/usr/bin/env python3
"""[Claude-05 12-01] Depth 필터의 처리 간격 제한만 모사(ROS 없음). 입력: 29 Hz 영상 중 무작위로 일부만 도착해 평균 14 Hz(실차 기록의 값).
현재 방식(마지막 처리 시각에서 1/hz 뒤 첫 도착)과 예정 시각 방식(next += 1/hz)을 같은 도착 열에서 비교한다. TF 대기 만료(관측 5 %)는 빼지 않는다."""
import random

def current(arr, hz):
    last, n = float('-inf'), 0
    for t in arr:
        if t - last >= 1.0 / hz:
            last, n = t, n + 1
    return n

def scheduled(arr, hz):
    due, n, p = float('-inf'), 0, 1.0 / hz
    for t in arr:
        if t >= due:
            n += 1
            due = t + p if due == float('-inf') or t - due > p else due + p
    return n

for seed in range(3):
    rng = random.Random(seed)
    arr = [i * 0.0345 + rng.uniform(0, 0.004) for i in range(int(600 / 0.0345)) if rng.random() < 14.0 / 29.0]
    dur = arr[-1] - arr[0]
    print('seed %d input %.1f Hz | current(4.0) %.2f Hz  scheduled(4.0) %.2f Hz  current(5.0) %.2f Hz' % (
        seed, len(arr) / dur, current(arr, 4.0) / dur, scheduled(arr, 4.0) / dur, current(arr, 5.0) / dur))
