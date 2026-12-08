"""[Claude-05 12-01] 상자 접촉 점검의 판정(ROS 없이 단위 시험 가능).

이전 식은 `separation is None or separation > 0.01`과 `(간격 or 9) > 0.01`이라 **간격 0.0(접촉)** 과 **자료 없음**이 PASS가 됐다.
자료가 없거나 숫자가 아니면 통과가 아니다. 문턱(0.01 m 초과)은 이전과 같다."""
CLEAR_MIN_M = 0.01


def clear_ok(separation):
    """로봇 외곽–상자 최소 간격 하나. None·NaN·0.0·0.01 이하는 False."""
    return separation is not None and separation > CLEAR_MIN_M


def boxes_clear(rows):
    """상자별 전체 주행 최소 간격 목록. 상자가 하나도 없거나 하나라도 clear_ok가 아니면 False."""
    return bool(rows) and all(clear_ok(r.get('whole_run_min_separation_m')) for r in rows)
