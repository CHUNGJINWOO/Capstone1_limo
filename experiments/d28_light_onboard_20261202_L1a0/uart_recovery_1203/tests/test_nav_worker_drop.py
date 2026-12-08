"""지도 기반 주행 후보 Agent: 입력 관문 무효 횟수(epoch)가 늘면 '확정'을 내리고 새 초기 위치를 기다리는지. ROS 노드 없이 메서드만 부른다."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

AGENT = Path(__file__).resolve().parents[1] / 'dist/uart_nav_c3/web/bundle5/agent/limo_robot_agent'
sys.path.insert(0, str(AGENT))
pytest.importorskip('rclpy')
from limo_robot_agent import localization_worker as L  # noqa: E402


def worker(status):
    w = L.LocalizationWorker.__new__(L.LocalizationWorker)
    w.loc_epoch = w.loc_epoch_seen = None
    w.status, w.detail, w.matches, w.pose_sent_t, w.lost_since, w.applied_seq = status, '', [True], 1.0, None, 4
    return w


def say(w, **d):
    w.on_loc_status(SimpleNamespace(data=json.dumps(d)))
    w.drop_if_input_lost()


@pytest.mark.parametrize('status', ['CONFIRMED', 'CONVERGING', 'DEGRADED'])
def test_new_loss_requires_new_pose(status):
    w = worker(status)
    say(w, localization_epoch=0)
    assert w.status == status
    say(w, localization_epoch=1)
    assert w.status == 'WAIT_INITIAL_POSE' and w.matches == [] and w.pose_sent_t is None and w.applied_seq == 4


def test_first_report_and_old_gate_do_nothing():
    w = worker('CONFIRMED')
    say(w, localization_epoch=3)             # 처음 본 값은 기준일 뿐
    say(w, localization_epoch=3)
    say(w, ok=True)                          # 항목이 없는 옛 관문
    w.on_loc_status(SimpleNamespace(data='not json'))
    w.drop_if_input_lost()
    assert w.status == 'CONFIRMED'
