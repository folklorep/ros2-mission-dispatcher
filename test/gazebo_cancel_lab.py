"""Headless TB3 sandbox check. Run only in the isolated simulation CI job."""
from contextlib import closing
import json
import os
from pathlib import Path
import sqlite3
import tempfile
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from mission_dispatcher.node import MissionDispatcher


def run(folder):
    if os.getenv("GITHUB_ACTIONS") != "true" or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        raise RuntimeError("Requires the isolated simulator workflow")
    db = folder / "progress.db"
    plan = Path(__file__).resolve().parents[1] / "missions/demo_3_steps.yaml"
    rclpy.init(args=["--ros-args", "-p", f"mission_file:={plan}", "-p", f"db_path:={db}",
                     "-p", "use_sim_time:=true", "-p", "goal_timeout_sec:=100.0",
                     "-p", "max_attempts:=1"])
    obj = MissionDispatcher()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(obj)
    poses, scans, statuses, goals = [], [], [], {}

    def track(msg):
        for item in msg.status_list:
            goals[bytes(item.goal_info.goal_id.uuid)] = item.status

    obj.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", track, 10)
    obj.create_subscription(String, "/mission/status",
                            lambda m: statuses.append(json.loads(m.data)), 10)
    obj.create_subscription(PoseWithCovarianceStamped, "/amcl_pose",
                            lambda m: poses.append(m.pose.pose.position.x), qos_profile_sensor_data)
    obj.create_subscription(LaserScan, "/scan", lambda m: scans.append(m.header.stamp.sec),
                            qos_profile_sensor_data)
    initial = obj.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    cancel = obj.create_client(Trigger, "/mission/cancel")

    def wait_for(condition, seconds, phase):
        end = time.monotonic() + seconds
        while not condition():
            if time.monotonic() > end:
                raise TimeoutError(phase)
            executor.spin_once(timeout_sec=0.1)

    try:
        start = time.monotonic()
        while not (poses and scans and obj._action_client.server_is_ready() and cancel.service_is_ready()):
            if time.monotonic() - start > 115:
                raise TimeoutError("waiting for localization and action server")
            if not poses and scans and initial.get_subscription_count():
                pose = PoseWithCovarianceStamped()
                pose.header.frame_id = "map"
                pose.header.stamp = obj.get_clock().now().to_msg()
                pose.pose.pose.position.x = -2.0
                pose.pose.pose.position.y = -0.5
                pose.pose.pose.orientation.w = 1.0
                pose.pose.covariance[0] = pose.pose.covariance[7] = 0.25
                pose.pose.covariance[35] = 0.0685
                initial.publish(pose)
            until = time.monotonic() + 1
            wait_for(lambda until=until: time.monotonic() >= until, 4, "initializing")
        assert obj.get_clock().now().nanoseconds > 0
        # Action discovery can precede activation. A goal sent in that window is rejected.
        for name in ("amcl", "planner_server", "controller_server", "bt_navigator"):
            state = obj.create_client(GetState, f"/{name}/get_state")
            wait_for(state.service_is_ready, 12, name + " lifecycle unavailable")
            while True:
                query = state.call_async(GetState.Request())
                wait_for(query.done, 5, name + " state query")
                if query.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
                if time.monotonic() - start > 140:
                    raise TimeoutError(name + " not active")
                executor.spin_once(timeout_sec=0.25)
                time.sleep(0.2)
        wait_for(lambda: len(scans) >= 15, 15, "sensor warmup")
        obj.start_mission_thread()
        wait_for(lambda: (len(goals) == 2 and GoalStatus.STATUS_EXECUTING in goals.values())
                 or (statuses and statuses[-1]["state"] == "FAILED"), 115, "return leg")
        assert len(goals) == 2 and GoalStatus.STATUS_SUCCEEDED in goals.values()
        response = cancel.call_async(Trigger.Request())
        wait_for(response.done, 8, "cancel service")
        assert response.result().success
        wait_for(lambda: GoalStatus.STATUS_CANCELED in goals.values() and statuses
                 and statuses[-1]["state"] == "CANCELED", 20, "terminal states")
        assert obj.join_worker(4)
        assert len(goals) == 2 and max(poses) - min(poses) > 1.0
        assert (statuses[-1]["step_index"], statuses[-1]["attempts"],
                statuses[-1]["error_code"]) == (2, 1, "CANCELED")
        with closing(sqlite3.connect(db)) as con:
            assert con.execute("SELECT state FROM missions").fetchall() == [("CANCELED",)]
            assert con.execute(
                "SELECT state, attempts FROM steps ORDER BY step_index"
            ).fetchall() == [("SUCCEEDED", 1), ("SUCCEEDED", 1), ("CANCELED", 1)]
        print("PASS: outbound and WAIT succeeded, return canceled, no duplicate goals")
    except Exception as exc:
        print(f"::error::Sandbox {type(exc).__name__}: {str(exc)[:90]} "
              f"scans={len(scans)} poses={len(poses)} goals={list(goals.values())} "
              f"status={statuses[-1:]}", flush=True)
        raise
    finally:
        obj.request_shutdown()
        obj.join_worker()
        executor.shutdown()
        obj.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    with tempfile.TemporaryDirectory() as tmp:
        run(Path(tmp))
