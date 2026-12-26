"""Jazzy integration lab with a controlled NavigateToPose peer, no robot or Gazebo."""
from contextlib import closing
import json
from pathlib import Path
import sqlite3
import tempfile
import threading
import time
import uuid

import rclpy
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String

from mission_dispatcher.node import MissionDispatcher


def run_case(folder, case, expected):
    """Compare the ROS status, committed SQLite step and goals seen by a separate node."""
    plan = folder / "mission.yaml"
    db_path = folder / "mission.db"
    plan.write_text(json.dumps({"steps": [{"type": "NAVIGATE", "x": 1.0, "y": 0.0}]}))
    prefix = "/lab_" + uuid.uuid4().hex
    action = prefix + "/navigate"
    topic = prefix + "/status"
    rclpy.init(args=[
        "--ros-args", "-r", "navigate_to_pose:=" + action,
        "-r", "/mission/status:=" + topic, "-r", "/mission/cancel:=" + prefix + "/cancel",
        "-p", "mission_file:=" + str(plan), "-p", "db_path:=" + str(db_path),
        "-p", "goal_timeout_sec:=2.0", "-p", "retry_backoff_sec:=0.05",
    ])
    goals, cancels, statuses = [], [], []
    release = threading.Event()
    terminal = threading.Event()

    def status(message):
        payload = json.loads(message.data)
        statuses.append(payload)
        if payload["state"] in ("DONE", "FAILED", "CANCELED"):
            terminal.set()

    def cancel(handle):
        cancels.append(bytes(handle.goal_id.uuid))
        return CancelResponse.ACCEPT

    def execute(handle):
        goals.append(bytes(handle.goal_id.uuid))
        if len(goals) == 1 and case == "abort_once":
            handle.abort()
        elif len(goals) == 1 and case in ("cancel_confirmed", "result_delayed"):
            deadline = time.monotonic() + 7
            while not handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
            if not handle.is_cancel_requested:
                handle.abort()
            else:
                if case == "result_delayed":
                    # Deliver the terminal result only after the dispatcher has made its decision.
                    release.wait(6)
                handle.canceled()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    peer = Node("fault_peer", use_global_arguments=False)
    server = ActionServer(peer, NavigateToPose, action, execute, cancel_callback=cancel,
                          callback_group=ReentrantCallbackGroup())
    peer.create_subscription(String, topic, status, 10)
    obj = MissionDispatcher()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(peer)
    executor.add_node(obj)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        limit = time.monotonic() + 12
        while not (obj._action_client.server_is_ready() and obj._status_publisher.get_subscription_count()):
            if time.monotonic() >= limit:
                raise TimeoutError("ROS discovery timed out")
            time.sleep(0.05)
        obj.start_mission_thread()
        if not obj.join_worker(15) or not terminal.wait(3):
            raise TimeoutError(f"{case} did not produce a terminal status")
        with closing(sqlite3.connect(db_path)) as db:
            row = db.execute(
                "SELECT m.state, s.attempts, s.error_code FROM missions m "
                "JOIN steps s ON m.id = s.mission_id"
            ).fetchall()
        last = statuses[-1]
        summary = (last["state"], last["attempts"], last["error_code"])
        assert row == [expected] and summary == expected, (case, row, summary)
        assert len(goals) == len(set(goals)) == expected[1], (case, goals)
        assert cancels == (goals[:1] if case in ("cancel_confirmed", "result_delayed") else [])
        return dict(case=case, goals=len(goals), cancellations=len(cancels),
                    state=summary[0], error=summary[2], status_matches_db=True)
    finally:
        release.set()
        obj.request_shutdown()
        obj.join_worker(5)
        executor.shutdown(timeout_sec=5)
        spin.join(5)
        server.destroy()
        peer.destroy_node()
        obj.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    cases = {
        "normal": ("DONE", 1, None),
        "abort_once": ("DONE", 2, None),
        "cancel_confirmed": ("DONE", 2, None),
        "result_delayed": ("FAILED", 1, "UNCONFIRMED"),
    }
    for name, expected in cases.items():
        with tempfile.TemporaryDirectory() as tmp:
            result = run_case(Path(tmp), name, expected)
            print(json.dumps(result), flush=True)
