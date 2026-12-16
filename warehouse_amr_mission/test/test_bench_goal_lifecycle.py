"""Controlled action callbacks for the Nav2 benchmark, without a ROS install."""
import importlib.util
import sys
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS
from unittest import TestCase
from unittest.mock import Mock, patch


def make_bench():
    stubs = {
        'rclpy': NS(), 'rclpy.action': NS(ActionClient=Mock),
        'rclpy.node': NS(Node=object),
        'action_msgs.msg': NS(GoalStatus=NS(
            STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)),
        'nav2_msgs.action': NS(NavigateToPose=NS(Goal=Mock)),
        'warehouse_amr_mission.mission_server': NS(pose_stamped=Mock()),
    }
    path = Path(__file__).resolve().parents[1] / 'warehouse_amr_mission' / 'bench_goals.py'
    spec = importlib.util.spec_from_file_location('bench_adapter', path)
    mod = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(mod)
    node = mod.BenchGoals.__new__(mod.BenchGoals)
    node.get_logger = node.get_clock = Mock()
    node.goals, node.results = [(1., 2., 0.), (3., 4., 0.)], []
    node.frame_id, node._index = 'map', -1
    node._active = node.finished = False
    node.goal_timeout_s = 1.
    node.now_s = Mock(return_value=0.)
    node._finalize = Mock()
    node._client = Mock()
    node.requests = [Future(), Future()]
    node._client.send_goal_async.side_effect = iter(node.requests)
    node._send_next()
    return node


def accept(request):
    handle = Mock(accepted=True)
    handle.get_result_async.return_value = Future()
    request.set_result(handle)
    return handle


def outcomes(bench):
    return [(r.mission_id, r.outcome, r.note) for r in bench.results]


class BenchmarkLifecycleTests(TestCase):
    def test_late_result_does_not_score_the_next_goal(self):
        bench = make_bench()
        old = accept(bench.requests[0])
        bench.now_s.return_value = 2.
        bench._on_tick()
        old.cancel_goal_async.assert_called_once()
        current = accept(bench.requests[1])
        old.get_result_async.return_value.set_result(NS(status=4))
        assert outcomes(bench) == [('goal_000', 'timeout', 'goal_timeout')]
        assert bench._goal_handle is current
        current.get_result_async.return_value.set_result(NS(status=4))
        assert outcomes(bench)[-1] == ('goal_001', 'succeeded', '')


    def test_late_acceptance_cancels_only_old_goal(self):
        bench = make_bench()
        bench.now_s.return_value = 2.
        bench._on_tick()
        current = accept(bench.requests[1])
        old = accept(bench.requests[0])
        old.cancel_goal_async.assert_called_once()
        old.get_result_async.assert_not_called()
        current.cancel_goal_async.assert_not_called()
        assert bench._goal_handle is current


    def test_transport_errors_are_scored_for_current_goal_only(self):
        bench = make_bench()
        old = accept(bench.requests[0])
        bench.now_s.return_value = 2.
        bench._on_tick()
        old.get_result_async.return_value.set_exception(RuntimeError('stale result'))
        assert len(bench.results) == 1
        current = accept(bench.requests[1])
        current.get_result_async.return_value.set_exception(RuntimeError('current result'))
        assert outcomes(bench)[-1] == ('goal_001', 'aborted', 'goal_result_error')


    def test_current_goal_response_error_advances_benchmark(self):
        bench = make_bench()
        bench.requests[0].set_exception(RuntimeError('response'))
        assert outcomes(bench) == [('goal_000', 'aborted', 'goal_response_error')]
        assert bench._index == 1
