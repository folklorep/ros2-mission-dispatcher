"""Offline preflight used by the simulation dispatcher (one writer per database)."""
from .models import StepType
from .store import (STEP_CANCELED, STEP_FAILED, STEP_PENDING, STEP_RUNNING,
                    STEP_SUCCEEDED, plan_digest)


class RecoveryBlocked(ValueError):
    def __init__(self, reason, token=""):
        self.reason = reason
        self.token = token
        hint = ""
        if token:
            hint = ("。先在仿真中核实旧 Nav2 目标已终止，再重新运行并附加 "
                    f"-p confirm_stopped:={token}。未确认时请勿继续")
        super().__init__(f"拒绝续跑 / {reason}{hint}")


def checked_resume(store, steps, frame_id="map", confirmation=""):
    """Reject drift and impossible progress before any new step is issued.

    This is a single-dispatcher preflight, not an ownership lock or a query to Nav2.
    """
    record = store.find_resumable()
    if record is None:
        if confirmation:
            raise RecoveryBlocked("no_pending_mission")
        return None
    mid, start = record
    if not store.matches_plan(mid, steps, frame_id):
        raise RecoveryBlocked("missing_or_different_plan")
    rows = store.load_steps(mid)
    if [r["step_index"] for r in rows] != list(range(len(steps))):
        raise RecoveryBlocked("missing_step")
    for i, row in enumerate(rows):
        state = row["state"]
        if state not in (STEP_SUCCEEDED, STEP_FAILED, STEP_RUNNING, STEP_CANCELED, STEP_PENDING):
            raise RecoveryBlocked("invalid_progress")
        if (i < start and state != STEP_SUCCEEDED) or (i > start and state != STEP_PENDING):
            raise RecoveryBlocked("non_contiguous_progress")
        if (state == STEP_PENDING and row["attempts"] != 0) or (
                state != STEP_PENDING and row["attempts"] < 1):
            raise RecoveryBlocked("invalid_attempts")
    if start < len(steps) and steps[start].type == StepType.NAVIGATE and (
            rows[start]["state"] != STEP_PENDING):
        token = f"M{mid}_S{start}_E{store.last_event_id(mid)}_{plan_digest(steps, frame_id)[:12]}"
        if confirmation != token:
            raise RecoveryBlocked("verify_previous_goal_stopped", token)
    elif confirmation:
        raise RecoveryBlocked("unexpected_confirmation")
    return record
