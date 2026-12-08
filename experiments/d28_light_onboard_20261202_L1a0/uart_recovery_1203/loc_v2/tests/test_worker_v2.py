"""loc_v2 작업자: 다른 초기 위치·관문 재시작·무효 중 표시. ROS 노드 없이 메서드만 부른다."""
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'agent_pkg'))
pytest.importorskip('rclpy')
from limo_robot_agent import localization_worker as L  # noqa: E402


def worker(status='CONFIRMED'):
    w = L.LocalizationWorker.__new__(L.LocalizationWorker)
    w.loc, w.loc_boot_seen, w.pose_stamp_ns, w.pose_stamp_seq = {}, None, 5_000_000_007, 3
    w.loc_epoch = w.loc_epoch_seen = None
    w.status, w.detail, w.matches, w.pose_sent_t, w.lost_since, w.applied_seq = status, '', [True], 1.0, None, 3
    w.request = {'map_version_id': 'm1', 'request_id': 2, 'map_verified': True}
    w.sent = []
    w.confirm_pub = SimpleNamespace(publish=lambda m: w.sent.append(json.loads(m.data)))
    return w


def say(w, **d):
    w.on_loc_status(SimpleNamespace(data=json.dumps(d)))
    w.drop_if_input_lost()


def pose(sec, nsec):
    return SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nsec)))


def test_foreign_initial_pose_drops_confirmation():
    w = worker()
    w.on_initialpose(pose(5, 7))
    assert w.status == 'CONFIRMED'
    w.on_initialpose(pose(6, 0))
    assert w.status == 'WAIT_INITIAL_POSE' and w.pose_stamp_ns is None


def test_gate_restart_drops_confirmation():
    w = worker()
    say(w, localization='VALID', localization_epoch=0, localization_boot='a')
    assert w.status == 'CONFIRMED'
    say(w, localization='INVALID', localization_epoch=0, localization_boot='b')
    assert w.status == 'WAIT_INITIAL_POSE'


def test_invalid_gate_never_shows_confirmed():
    w = worker()
    w.loc = {'localization': 'INVALID', 'localization_need': 'OPERATOR_CHECK'}
    assert w.shown_status() == 'UNCONFIRMED_AFTER_INPUT_LOSS'
    _, loc = w.contexts()
    assert loc['localization_status'] != 'CONFIRMED' and loc['localization_map_version_id'] is None


def test_confirm_report_names_gate_epoch_and_pose():
    w = worker()
    w.report_confirm()
    w.loc = {'localization': 'VALID', 'localization_boot': 'a'}
    w.report_confirm()
    assert w.sent == []
    w.loc = {'localization': 'INVALID', 'localization_boot': 'a', 'localization_epoch': 2}
    w.report_confirm()
    assert w.sent == [{'gate_boot': 'a', 'epoch': 2, 'pose_stamp_ns': 5_000_000_007, 'pose_seq': 3, 'map_version_id': 'm1', 'status': 'CONFIRMED'}]
