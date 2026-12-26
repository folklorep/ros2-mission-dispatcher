"""Offline node contract tests. Replace only ROS imports and action transport."""
from contextlib import closing
import importlib.util
import json
import sqlite3
from pathlib import Path
import sys
import threading
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

from mission_dispatcher.models import Step, StepOutcome, StepType
from mission_dispatcher.recovery import RecoveryBlocked


@pytest.fixture(scope="module")
def node():
    names = ("rclpy", "rclpy.node", "rclpy.action", "rclpy.executors", "rclpy.qos",
             "action_msgs.msg", "geometry_msgs.msg", "nav2_msgs.action", "std_msgs.msg", "std_srvs.srv")
    replacements = {name: Mock() for name in names}
    replacements["rclpy.node"].Node = OfflineNode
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
    (999, 0, StepOutcome.UNCONFIRMED),
])
def test_translation(dispatcher, status, code, expected):
    handle = dispatcher._action_client.send_goal_async.return_value.result.return_value
    handle.accepted = True
    future = handle.get_result_async.return_value
    future.done.return_value = True
    future.result.return_value = SimpleNamespace(status=status, result=SimpleNamespace(error_code=code))
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is expected
    if status == 999:
        dispatcher._cancel_goal.assert_called_once()
    else:
        dispatcher._cancel_goal.assert_not_called()


def test_unacknowledged_goal_is_not_retried(dispatcher):
    dispatcher._wait_for_future.return_value = False
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is StepOutcome.REJECTED
    dispatcher._action_client.send_goal_async.assert_called_once()
    dispatcher._cancel_goal.assert_not_called()


def test_known_goal_times_out_and_requests_cancellation(dispatcher):
    handle = dispatcher._action_client.send_goal_async.return_value.result.return_value
    handle.accepted = True
    future = handle.get_result_async.return_value
    future.done.side_effect = [False, True]
    future.result.return_value = SimpleNamespace(status=5)
    dispatcher._cancel_goal.return_value = True
    dispatcher._goal_timeout_sec = 0
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is StepOutcome.TIMED_OUT
    dispatcher._cancel_goal.assert_called_once_with(handle, "导航超时")


def test_server_unavailable_no_goal(dispatcher):
    dispatcher._wait_for_action_server.return_value = False
    assert dispatcher._execute_navigate(Step(0, StepType.NAVIGATE)) is StepOutcome.REJECTED
    dispatcher._action_client.send_goal_async.assert_not_called()


class OfflineNode:
    """Only emulate ROS parameters, pub/sub endpoints and clock."""

    parameters = {}

    def __init__(self, name):
        self.params = self.parameters.copy()
        self.logger = Mock(spec=["info", "warning", "error", "debug"])
        self.get_clock = Mock()

    def declare_parameter(self, name, default):
        self.params.setdefault(name, default)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def get_logger(self):
        return self.logger

    def create_publisher(self, *args):
        return Mock()

    def create_service(self, kind, topic, callback):
        return callback


@pytest.fixture
def build(node, tmp_path, monkeypatch):
    plan = tmp_path / "mission.yaml"
    db = tmp_path / "missions.db"
    monkeypatch.setattr(node, "String", SimpleNamespace)
    monkeypatch.setattr(node, "NavigateToPose", SimpleNamespace(Goal=SimpleNamespace))
    monkeypatch.setattr(node, "PoseStamped", Mock(side_effect=lambda: Mock()))
    monkeypatch.setattr(node, "ActionClient", Mock(side_effect=lambda *args: Mock()))
    monkeypatch.setattr(node, "rclpy", SimpleNamespace(ok=lambda: True))
    instances = []

    def create(steps, **options):
        plan.write_text(json.dumps({"steps": steps}), encoding="utf8")
        monkeypatch.setattr(OfflineNode, "parameters", {
            "db_path": str(db), "mission_file": str(plan), "retry_backoff_sec": 0, **options,
        })
        obj = node.MissionDispatcher()
        obj._action_client.server_is_ready.return_value = True
        instances.append(obj)
        return obj

    yield create
    for obj in instances:
        obj.request_shutdown()
        assert obj.join_worker()
        obj._store.close()


NAV = {"type": "NAVIGATE", "x": 1.5, "y": -2, "yaw": 1.5707963267948966}
WAIT = {"type": "WAIT", "seconds": 0}


def goal(status=4, code=0):
    sent = Mock()
    sent.done.return_value = True
    handle = sent.result.return_value
    handle.accepted = True
    result = handle.get_result_async.return_value
    result.done.return_value = True
    result.result.return_value = SimpleNamespace(
        status=status, result=SimpleNamespace(error_code=code))
    return sent


def persisted(obj):
    with closing(sqlite3.connect(obj._db_path)) as db:
        missions = db.execute("SELECT id, state FROM missions ORDER BY id").fetchall()
        steps = db.execute(
            "SELECT state, attempts, error_code FROM steps ORDER BY mission_id, step_index"
        ).fetchall()
    return missions, steps


def last_status(obj):
    return json.loads(obj._status_publisher.publish.call_args.args[0].data)


@pytest.mark.parametrize("results,state,step_state,error", [
    ([(6, 207), (4, 0)], "DONE", "SUCCEEDED", None),
    ([(6, 204)], "FAILED", "FAILED", "REJECTED"),
    ([(6, 207)] * 3, "FAILED", "FAILED", "ABORTED"),
    ([(5, 0)], "CANCELED", "CANCELED", "CANCELED"),
])
def test_worker_status_matches_committed_steps(build, results, state, step_state, error):
    obj = build([WAIT, NAV])
    send = obj._action_client.send_goal_async
    send.side_effect = [goal(*pair) for pair in results]
    obj.start_mission_thread()
    assert obj.join_worker(5)
    assert send.call_count == len(results)
    pose = send.call_args.args[0].pose
    assert pose.header.frame_id == "map"
    assert (pose.pose.position.x, pose.pose.position.y) == (1.5, -2)
    assert pose.pose.orientation.z == pytest.approx(2 ** -0.5)
    assert pose.pose.orientation.w == pytest.approx(2 ** -0.5)
    assert persisted(obj) == ([(1, state)], [
        ("SUCCEEDED", 1, None), (step_state, len(results), error)])
    status = last_status(obj)
    assert (status["mission_id"], status["step_index"], status["total_steps"]) == (1, 1, 2)
    assert (status["state"], status["attempts"], status["error_code"]) == (
        state, len(results), error)
    assert not obj._cancel_service(None, SimpleNamespace()).success


def test_cancel_before_first_goal(build):
    obj = build([NAV])
    assert obj._cancel_service(None, SimpleNamespace()).success
    obj._run_mission_loop()
    obj._action_client.send_goal_async.assert_not_called()
    assert persisted(obj) == ([(1, "CANCELED")], [("PENDING", 0, None)])
    assert last_status(obj)["attempts"] == 0


def test_cancel_during_backoff(build, node, monkeypatch):
    obj = build([NAV], retry_backoff_sec=10)
    send = obj._action_client.send_goal_async
    send.return_value = goal(6, 207)
    clock = Mock()
    clock.monotonic.return_value = 10
    clock.sleep.side_effect = lambda delay: obj._cancel_service(None, SimpleNamespace())
    monkeypatch.setattr(node, "time", clock)
    obj._run_mission_loop()
    send.assert_called_once()
    assert persisted(obj) == ([(1, "CANCELED")], [("CANCELED", 1, "CANCELED")])
    assert last_status(obj)["error_code"] == "CANCELED"


@pytest.mark.parametrize("shutdown", [True, False])
def test_inflight_interrupt_respects_recovery_gate(build, shutdown):
    obj = build([WAIT, NAV])
    sent = goal()
    obj._action_client.send_goal_async.return_value = sent
    handle = sent.result.return_value

    def interrupt():
        if shutdown:
            obj.request_shutdown()
        else:
            assert obj._cancel_service(None, SimpleNamespace()).success
        return False

    handle.get_result_async.return_value.done.side_effect = interrupt
    handle.cancel_goal_async.return_value.done.return_value = True
    handle.cancel_goal_async.return_value.result.return_value.return_code = 0
    obj._run_mission_loop()
    handle.cancel_goal_async.assert_called_once()
    obj._action_client.send_goal_async.assert_called_once()
    expected = "RUNNING" if shutdown else "CANCELED"
    assert persisted(obj) == ([(1, expected)], [
        ("SUCCEEDED", 1, None), ("CANCELED", 1, "CANCELED")])
    assert last_status(obj)["state"] == expected
    if not shutdown:
        assert obj._store.find_resumable() is None
        return

    obj._store.close()
    blocked = build([WAIT, NAV])
    with pytest.raises(RecoveryBlocked, match="verify_previous_goal_stopped") as exc:
        blocked._run_mission_loop()
    blocked._action_client.send_goal_async.assert_not_called()
    blocked._store.close()

    resumed = build([WAIT, NAV], confirm_stopped=exc.value.token)
    resumed._action_client.send_goal_async.return_value = goal()
    with patch.object(resumed, "_execute_wait", wraps=resumed._execute_wait) as wait:
        resumed._run_mission_loop()
        wait.assert_not_called()
    resumed._action_client.send_goal_async.assert_called_once()
    assert persisted(resumed) == ([(1, "DONE")], [("SUCCEEDED", 1, None)] * 2)


def test_worker_logs_blocked_restart_without_creating_second_mission(build):
    obj = build([NAV])
    obj.request_shutdown()
    obj._run_mission_loop()
    obj._store.close()
    changed = build([WAIT])
    changed._mission_worker()
    changed._action_client.send_goal_async.assert_not_called()
    assert "missing_or_different_plan" in changed.logger.error.call_args.args[0]
    assert persisted(changed) == ([(1, "RUNNING")], [("PENDING", 0, None)])


def test_status_transport_failure_does_not_lose_progress(build):
    obj = build([WAIT])
    obj._status_publisher.publish.side_effect = RuntimeError("offline")
    obj._mission_worker()
    assert persisted(obj) == ([(1, "DONE")], [("SUCCEEDED", 1, None)])
    assert "发布 /mission/status 失败" in obj.logger.warning.call_args.args[0]


@pytest.mark.parametrize("failure", [
    "send", "ack", "get", "read", "empty", "unknown",
])
def test_transport_uncertainty_never_duplicates_a_goal(build, failure):
    obj = build([NAV])
    send = obj._action_client.send_goal_async
    sent = send.return_value = goal()
    handle = sent.result.return_value
    future = handle.get_result_async.return_value
    if failure == "empty":
        future.result.return_value = None
    elif failure == "unknown":
        future.result.return_value.status = 999
    else:
        operation = {"send": send, "ack": sent.result, "get": handle.get_result_async,
                     "read": future.result}[failure]
        operation.side_effect = RuntimeError("transport down")
    obj._mission_worker()
    send.assert_called_once()
    assert persisted(obj) == ([(1, "FAILED")], [("FAILED", 1, "UNCONFIRMED")])
    assert last_status(obj)["error_code"] == "UNCONFIRMED"
    if failure in {"send", "ack", "get", "read"}:
        assert any("transport down" in call.args[0] for call in obj.logger.error.call_args_list)
    if failure in {"get", "read", "empty", "unknown"}:
        handle.cancel_goal_async.assert_called_once()


@pytest.mark.parametrize("reply,terminal,expected,sends", [
    ("ok", None, "UNCONFIRMED", 1),
    ("missing", None, "UNCONFIRMED", 1),
    ("send_error", None, "UNCONFIRMED", 1),
    ("read_error", None, "UNCONFIRMED", 1),
    ("refused", 5, "CANCELED", 1),
    ("refused", 999, "UNCONFIRMED", 1),
    ("user_cancel", None, "CANCELED", 1),
    ("ok", 4, "SUCCEEDED", 1),
    ("ok", 5, "SUCCEEDED", 2),
])
def test_timeout_needs_terminal_evidence_before_retry(
    node, build, monkeypatch, reply, terminal, expected, sends
):
    obj = build([NAV])
    # Use an advancing clock so a lost response never makes a test sleep.
    tick = iter(range(100))
    monkeypatch.setattr(node, "time", SimpleNamespace(
        monotonic=lambda: next(tick), sleep=lambda delay: None))
    obj._goal_timeout_sec = 1
    first = goal(terminal)
    handle = first.result.return_value
    outcome = handle.get_result_async.return_value
    outcome.done.side_effect = lambda: handle.cancel_goal_async.called and terminal is not None
    receipt = handle.cancel_goal_async.return_value
    receipt.done.return_value = reply != "missing"
    receipt.result.return_value.return_code = 0 if reply == "ok" else 1
    if reply == "user_cancel":
        def cancel_while_waiting():
            obj._cancel_service(None, SimpleNamespace())
            return SimpleNamespace(return_code=0)
        receipt.result.side_effect = cancel_while_waiting
    if reply == "send_error":
        handle.cancel_goal_async.side_effect = RuntimeError("send failed")
    if reply == "read_error":
        receipt.result.side_effect = RuntimeError("read failed")
    send = obj._action_client.send_goal_async
    send.side_effect = [first, goal()]
    obj._run_mission_loop()
    handle.cancel_goal_async.assert_called_once()
    assert send.call_count == sends
    if expected == "SUCCEEDED":
        assert persisted(obj) == ([(1, "DONE")], [("SUCCEEDED", sends, None)])
    elif expected == "CANCELED":
        assert persisted(obj) == ([(1, "CANCELED")], [("CANCELED", 1, "CANCELED")])
    else:
        assert persisted(obj) == ([(1, "FAILED")], [("FAILED", 1, expected)])


def test_worker_handles_failed_cleanup_without_hiding_exception(build):
    obj = build([WAIT])
    obj._execute_step_once = Mock(side_effect=RuntimeError("step broke"))
    original = obj._store.set_mission_state

    def fail_finish(mid, state):
        if state.value == "FAILED":
            raise RuntimeError("write failed")
        original(mid, state)

    obj._store.set_mission_state = fail_finish
    obj._mission_worker()
    messages = [c.args[0] for c in obj.logger.error.call_args_list]
    assert "step broke" in messages[0]
    assert "write failed" in messages[1]
    assert persisted(obj) == ([(1, "RUNNING")], [("RUNNING", 1, None)])


@pytest.mark.parametrize("event,mission,step", [
    ("elapsed", "DONE", "SUCCEEDED"),
    ("cancel", "CANCELED", "CANCELED"),
    ("shutdown", "RUNNING", "CANCELED"),
    ("context_down", "RUNNING", "CANCELED"),
])
def test_wait_interruption_preserves_restart_intent(node, build, monkeypatch, event, mission, step):
    obj = build([{"type": "WAIT", "seconds": 1}])
    now = 0
    live = True

    def sleep(delay):
        nonlocal now, live
        assert 0 < delay <= 0.05
        now += delay
        assert now < 2
        if event == "cancel":
            obj._cancel_service(None, SimpleNamespace())
        elif event == "shutdown":
            obj.request_shutdown()
        elif event == "context_down":
            live = False

    monkeypatch.setattr(node, "time", SimpleNamespace(monotonic=lambda: now, sleep=sleep))
    monkeypatch.setattr(node.rclpy, "ok", lambda: live)
    obj._run_mission_loop()
    obj._action_client.send_goal_async.assert_not_called()
    error = None if step == "SUCCEEDED" else "CANCELED"
    assert persisted(obj) == ([(1, mission)], [(step, 1, error)])
    if event == "elapsed":
        assert now == pytest.approx(1)
    if event == "context_down":
        assert last_status(obj)["state"] == "RUNNING"
        assert last_status(obj)["error_code"] is None


@pytest.mark.parametrize("external,joined", [(True, True), (False, True), (False, False)])
def test_main_shutdown_order_and_context_ownership(node, monkeypatch, external, joined):
    class ContextClosed(Exception):
        pass

    runtime = Mock()
    runtime.ok.return_value = not external
    executor = Mock()
    executor.spin.side_effect = ContextClosed if external else KeyboardInterrupt
    obj = Mock()
    obj.join_worker.return_value = joined
    calls = []
    for target, method in [(obj, "request_shutdown"), (obj, "join_worker"),
                           (executor, "shutdown"), (obj, "destroy_node")]:
        getattr(target, method).side_effect = lambda name=method: calls.append(name) or joined
    monkeypatch.setattr(node, "rclpy", runtime)
    monkeypatch.setattr(node, "ExternalShutdownException", ContextClosed)
    monkeypatch.setattr(node, "MissionDispatcher", lambda: obj)
    monkeypatch.setattr(node, "MultiThreadedExecutor", lambda: executor)
    node.main(["--ros-args"])
    runtime.init.assert_called_once_with(args=["--ros-args"])
    executor.add_node.assert_called_once_with(obj)
    obj.start_mission_thread.assert_called_once()
    assert calls == ["request_shutdown", "join_worker", "shutdown", "destroy_node"]
    assert obj.get_logger.return_value.warning.call_count == int(not joined)
    assert runtime.shutdown.call_count == int(not external)


@pytest.mark.parametrize("event,expected", [
    ("unavailable", "FAILED"), ("cancel", "CANCELED"), ("shutdown", "RUNNING"),
])
def test_waiting_for_server_never_sends_late_goal(node, build, monkeypatch, event, expected):
    obj = build([NAV], goal_timeout_sec=1)
    obj._action_client.server_is_ready.return_value = False
    now = 0

    def sleep(delay):
        nonlocal now
        now += delay
        assert now < 2
        if event == "cancel":
            obj._cancel_service(None, SimpleNamespace())
        elif event == "shutdown":
            obj.request_shutdown()

    monkeypatch.setattr(node, "time", SimpleNamespace(monotonic=lambda: now, sleep=sleep))
    obj._run_mission_loop()
    obj._action_client.send_goal_async.assert_not_called()
    assert persisted(obj)[0] == [(1, expected)]
    assert last_status(obj)["error_code"] == ("REJECTED" if event == "unavailable" else "CANCELED")
