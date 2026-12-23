"""Offline node contract tests. Replace only ROS imports and action transport."""
import importlib.util
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from mission_dispatcher.models import Step, StepOutcome, StepType


@pytest.fixture(scope="module")
def node():
    names = ("rclpy", "rclpy.node", "rclpy.action", "rclpy.executors", "rclpy.qos",
             "action_msgs.msg", "geometry_msgs.msg", "nav2_msgs.action", "std_msgs.msg", "std_srvs.srv")
    replacements = {name: Mock() for name in names}
    replacements["rclpy.node"].Node = object
    replacements["action_msgs.msg"].GoalStatus = SimpleNamespace(
        STATUS_SUCCEEDED=4, STATUS_CANCELED=5, STATUS_ABORTED=6)
    file = Path(__file__).resolve().parents[1] / "mission_dispatcher" / "node.py"
    spec = importlib.util.spec_from_file_location("offline_node", file)
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, replacements):
        spec.loader.exec_module(module)
    return module


@pytest.fixture
def dispatcher(node):
    obj = object.__new__(node.MissionDispatcher)
    obj.get_logger = Mock()
    obj._goal_timeout_sec = 10
    obj._action_client = Mock()
    obj._build_pose = Mock()
    obj._cancel_requested = threading.Event()
    obj._shutdown_requested = threading.Event()
    obj._wait_for_action_server = Mock(return_value=True)
    obj._wait_for_future = Mock(return_value=True)
    obj._cancel_goal = Mock()
    return obj


@pytest.mark.parametrize("content", [
    None, "steps: [", "[]", "steps: []", "steps: [0]", "steps: [{type: FLY}]",
    "steps: [{type: WAIT, seconds: -1}]", "steps: [{type: NAVIGATE, x: .nan}]",
])
def test_invalid_plan_stops_before_goal(tmp_path, dispatcher, content):
    path = tmp_path / "demo.yaml"
    if content is not None:
        path.write_text(content, encoding="utf8")
    dispatcher._mission_file = str(path)
    assert dispatcher._load_steps_or_log() is None
    dispatcher.get_logger.return_value.error.assert_called_once()
    assert str(path) in dispatcher.get_logger.return_value.error.call_args.args[0]
    dispatcher._action_client.send_goal_async.assert_not_called()


def test_valid_plan(tmp_path, dispatcher):
    path = tmp_path / "demo.yaml"
    path.write_text("steps: [{type: wait, seconds: 1}]", encoding="utf8")
    dispatcher._mission_file = str(path)
    steps = dispatcher._load_steps_or_log()
    assert dispatcher._mission_label == "demo"
    assert dispatcher._frame_id == "map"
    assert dispatcher._total_steps == 1
    assert steps == [Step(0, StepType.WAIT, seconds=1)]


@pytest.mark.parametrize("status, code, expected", [
    (4, 0, StepOutcome.SUCCEEDED), (5, 0, StepOutcome.CANCELED),
    (6, 204, StepOutcome.REJECTED), (6, 207, StepOutcome.ABORTED),
    (999, 0, StepOutcome.ABORTED),
])
def test_translation(dispatcher, status, code, expected):
    handle = dispatcher._action_client.send_goal_async.return_value.result.return_value
    handle.accepted = True
    future = handle.get_result_async.return_value
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(status=status, result=SimpleNamespace(error_code=code))
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is expected
    dispatcher._cancel_goal.assert_not_called()


def test_unacknowledged_goal_is_not_retried(dispatcher):
    dispatcher._wait_for_future.return_value = False
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is StepOutcome.REJECTED
    dispatcher._action_client.send_goal_async.assert_called_once()
    dispatcher._cancel_goal.assert_not_called()


def test_known_goal_times_out_and_requests_cancellation(dispatcher):
    handle = dispatcher._action_client.send_goal_async.return_value.result.return_value
    handle.accepted = True
    handle.get_result_async.return_value.done.return_value = False
    dispatcher._goal_timeout_sec = 0
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is StepOutcome.TIMED_OUT
    dispatcher._cancel_goal.assert_called_once_with(handle, "导航超时")


def test_server_unavailable_no_goal(dispatcher):
    dispatcher._wait_for_action_server.return_value = False
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is StepOutcome.REJECTED
    dispatcher._action_client.send_goal_async.assert_not_called()
