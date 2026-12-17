"""Simulation-independent crash and recovery checks. Never send a navigation goal."""
from dataclasses import replace
from pathlib import Path
import sqlite3
import subprocess
import sys
import pytest

from mission_dispatcher.models import Step, StepType
from mission_dispatcher.recovery import checked_resume, RecoveryBlocked
from mission_dispatcher.store import MissionStore, STEP_RUNNING, STEP_SUCCEEDED

STEPS = [
    Step(0, StepType.NAVIGATE, x=0., y=-0.5, label="A"),
    Step(1, StepType.WAIT, seconds=2.),
    Step(2, StepType.NAVIGATE, x=-2., y=-0.5, yaw=3.14, label="home"),
]


@pytest.fixture
def db(tmp_path):
    s = MissionStore(tmp_path / "progress.db")
    s.init_schema()
    try:
        yield s
    finally:
        s.close()


@pytest.mark.parametrize("change", ["x", "y", "yaw", "seconds", "frame", "order", "length", "label"])
def test_drift_does_not_destroy_progress(db, change):
    mid = db.create_mission(STEPS)
    db.update_step(mid, 0, STEP_SUCCEEDED, 1)
    plan = STEPS[:]
    frame = "map"
    if change == "seconds":
        plan[1] = replace(plan[1], seconds=7.)
    elif change == "frame":
        frame = "odom"
    elif change == "order":
        plan[0], plan[2] = replace(plan[2], index=0), replace(plan[0], index=2)
    elif change == "length":
        plan.pop()
    else:
        plan[0] = replace(plan[0], **{change: "B" if change == "label" else 1.5})
    with pytest.raises(RecoveryBlocked, match="different_plan"):
        checked_resume(db, plan, frame)
    assert checked_resume(db, STEPS) == (mid, 1)


def test_interrupted_wait_can_restart(db):
    mid = db.create_mission(STEPS)
    db.update_step(mid, 0, STEP_SUCCEEDED, 1)
    db.update_step(mid, 1, STEP_RUNNING, 1)
    assert checked_resume(db, STEPS) == (mid, 1)


def test_non_contiguous_progress_is_blocked(db):
    mid = db.create_mission(STEPS)
    db.update_step(mid, 2, STEP_SUCCEEDED, 1)
    with pytest.raises(RecoveryBlocked, match="non_contiguous"):
        checked_resume(db, STEPS)


def test_missing_fingerprint_is_blocked(db):
    mid = db.create_mission(STEPS)
    with db._conn:
        db._conn.execute("DELETE FROM plan_digests WHERE mission_id=?", (mid,))
    with pytest.raises(RecoveryBlocked, match="missing_or_different_plan"):
        checked_resume(db, STEPS)
    assert db.find_resumable() == (mid, 0)


def test_no_implicit_restart_for_old_confirmation(db):
    assert checked_resume(db, STEPS) is None
    with pytest.raises(RecoveryBlocked, match="no_pending"):
        checked_resume(db, STEPS, confirmation="stale")


def test_kill_and_reopen_only_replays_return_leg(tmp_path):
    path = tmp_path / "crash.db"
    # Exit abruptly without calling store.close() or any cleanup handlers.
    child = subprocess.run([sys.executable, "-c", """
import sys, os
from mission_dispatcher.models import Step, StepType
from mission_dispatcher.store import MissionStore
s = MissionStore(sys.argv[1])
s.init_schema()
mid = s.create_mission([Step(0,StepType.NAVIGATE,x=0.,y=-0.5,label="A"),
                        Step(1,StepType.WAIT,seconds=2.),
                        Step(2,StepType.NAVIGATE,x=-2.,y=-0.5,yaw=3.14,label="home")])
for i in (0,1):
    s.update_step(mid,i,"RUNNING",1)
    s.update_step(mid,i,"SUCCEEDED",1)
s.update_step(mid,2,"RUNNING",1)
os._exit(37)
""", str(path)], cwd=Path(__file__).resolve().parents[1], timeout=15)
    assert child.returncode == 37
    db = MissionStore(path)
    try:
        db.init_schema()
        with pytest.raises(RecoveryBlocked) as blocked:
            checked_resume(db, STEPS)
        token = blocked.value.token
        assert token and blocked.value.reason == "verify_previous_goal_stopped"
        mid, start = checked_resume(db, STEPS, confirmation=token)
        assert [s.label for s in STEPS[start:]] == ["home"]
        db.update_step(mid, start, STEP_RUNNING, 2)
        with pytest.raises(RecoveryBlocked) as again:
            checked_resume(db, STEPS, confirmation=token)
        assert again.value.token != token
        db.update_step(mid, start, STEP_SUCCEEDED, 2)
        assert checked_resume(db, STEPS) == (mid, 3)
        with sqlite3.connect(path) as conn:
            starts = conn.execute("SELECT step_index FROM step_events WHERE state='RUNNING' ORDER BY id")
            assert [r[0] for r in starts] == [0, 1, 2, 2]
    finally:
        db.close()
