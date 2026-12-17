"""Compare a simulated restart with the previous step-count policy. No ROS or motion."""
from dataclasses import replace
from mission_dispatcher.models import Step, StepType
from mission_dispatcher.recovery import RecoveryBlocked, checked_resume
from mission_dispatcher.store import MissionStore, STEP_RUNNING, STEP_SUCCEEDED


def replay():
    steps = [Step(0, StepType.NAVIGATE, x=1., label="A"),
             Step(1, StepType.WAIT, seconds=2.),
             Step(2, StepType.NAVIGATE, x=-2., label="home")]
    db = MissionStore()
    db.init_schema()
    try:
        mid = db.create_mission(steps)
        db.update_step(mid, 0, STEP_SUCCEEDED, 1)
        db.update_step(mid, 1, STEP_SUCCEEDED, 1)
        db.update_step(mid, 2, STEP_RUNNING, 1)
        print("Offline simulation / finished 2 of 3 steps / return trip interrupted")
        edited = [*steps[:2], replace(steps[2], x=10.)]
        for name, plan, frame in [("changed x", edited, "map"),
                                  ("changed frame", steps, "odom"),
                                  ("same plan", steps, "map")]:
            try:
                checked_resume(db, plan, frame)
            except RecoveryBlocked as exc:
                print(f"{name:16} | old length check: pass | new check: {exc.reason}")
                token = exc.token
            else:
                raise AssertionError("Expected a block")
        _, start = checked_resume(db, steps, confirmation=token)
        print("Simulated acknowledgement, remaining:", [s.label for s in steps[start:]])
        assert start == 2
    finally:
        db.close()


if __name__ == "__main__":
    replay()
