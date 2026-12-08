"""[Claude-05 07시] 좁은 통로 시험용 추가 벽(환경변수 D5_DOOR_W=문 폭 m). 비우면 없음. 문 벽은 y=4.2, 문 왼쪽 가장자리 x=1.0."""
import os


def extra_segments():
    w = os.environ.get('D5_DOOR_W')
    if not w:
        return []
    w = float(w)
    return [((0.0, 4.2), (1.0, 4.2)), ((1.0 + w, 4.2), (3.7, 4.2))]
