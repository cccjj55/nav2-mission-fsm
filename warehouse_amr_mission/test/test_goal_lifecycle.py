"""Exercise the actual action callbacks with controllable futures, without ROS."""
import importlib.util
import sys
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock

import pytest

from warehouse_amr_mission.mission_fsm import Mission, MissionMachine, State


@pytest.fixture
def server(monkeypatch):
    stubs = {
        'rclpy': NS(), 'rclpy.action': NS(ActionClient=Mock),
        'rclpy.node': NS(Node=object),
        'action_msgs.msg': NS(GoalStatus=NS(STATUS_SUCCEEDED=4, STATUS_ABORTED=6)),
        'geometry_msgs.msg': NS(PoseStamped=Mock),
        'nav2_msgs.action': NS(NavigateToPose=NS(Goal=Mock)),
        'std_msgs.msg': NS(String=Mock),
    }
    for key, value in stubs.items():
        monkeypatch.setitem(sys.modules, key, value)
    path = Path(__file__).resolve().parents[1] / 'warehouse_amr_mission' / 'mission_server.py'
    spec = importlib.util.spec_from_file_location('adapter', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    node = mod.MissionServer.__new__(mod.MissionServer)
    node.get_logger = node.get_clock = Mock()
    node._active_goal = node._goal_handle = node._recorder = None
    node.frame_id, node.loop, node.autostart = 'map', False, True
    node._index, node._results, node.pick_duration_s = 0, [], 1.
    node._state_pub, node._report_pub = Mock(), Mock()
    node.now_s = Mock(return_value=0.)
    node._machine = MissionMachine(max_nav_retries=1, mission_timeout_s=10.)
    node._missions = [Mission(i, (1., 2., 0.), (3., 4., 0.)) for i in ('A', 'B')]
    node._client = Mock()
    node.requests = [Future() for _ in range(5)]
    node._client.send_goal_async.side_effect = iter(node.requests)
    node._on_tick()
    return node


def accept(request):
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    request.set_result(handle)
    return handle


def test_no_duplicate_during_ack(server):
    server._on_tick()
    server._on_tick()
    assert server._client.send_goal_async.call_count == 1


def test_late_success_does_not_complete_next_pick(server):
    server._machine.max_nav_retries = 0
    old = accept(server.requests[0])
    server.now_s.return_value = 11.
    server._on_tick()
    old.cancel_goal_async.assert_called_once()
    current = accept(server.requests[1])
    old.get_result_async.return_value.set_result(NS(status=4))
    assert server._machine.mission.mission_id == 'B'
    assert server._machine.state is State.GO_TO_PICK
    assert server._goal_handle is current
    current.get_result_async.return_value.set_result(NS(status=4))
    assert server._machine.state is State.PICKING


def test_late_acceptance_cancels_only_obsolete_goal(server):
    server._machine.max_nav_retries = 0
    server.now_s.return_value = 11.
    server._on_tick()
    current = accept(server.requests[1])
    old = accept(server.requests[0])
    old.cancel_goal_async.assert_called_once()
    old.get_result_async.assert_not_called()
    assert server._goal_handle is current
    assert server._machine.retries_used == 0


def test_timeout_starts_fresh_attempt_even_for_same_mission(server):
    old = accept(server.requests[0])
    server.now_s.return_value = 11.
    server._on_tick()
    assert server._machine.retries_used == 1
    assert server._machine.mission.mission_id == 'A'
    old.cancel_goal_async.assert_called_once()
    old.get_result_async.return_value.set_result(NS(status=4))
    assert server._machine.state is State.GO_TO_PICK
    accept(server.requests[1]).get_result_async.return_value.set_result(NS(status=4))
    assert server._machine.state is State.PICKING


def test_failed_future_releases_slot_for_retry(server):
    server.requests[0].set_exception(RuntimeError('transport'))
    assert server._machine.retries_used == 1
    accept(server.requests[1]).get_result_async.return_value.set_result(NS(status=4))
    assert server._machine.state is State.PICKING
