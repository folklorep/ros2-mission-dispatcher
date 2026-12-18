import json
import math
import pytest

pytest.importorskip("cv2")
from mission_dispatcher.vision import plan, Hold
from mission_dispatcher.plan_io import load_mission_plan
from mission_dispatcher.store import plan_digest
from vision_lab import CASES, COMMAND, scene


@pytest.mark.parametrize("case, expected", list(CASES.items()))
def test_scene(case, expected, tmp_path):
    frames = scene(case, 3)
    if expected not in ("A","home"):
        with pytest.raises(Hold, match=expected):
            plan(COMMAND, frames)
        return
    result = plan(COMMAND, frames)
    assert result["pad"] == expected
    p = tmp_path/"mission.yaml"
    p.write_text(json.dumps(result["mission"]),encoding="utf8")
    name, frame_id, steps = load_mission_plan(str(p))
    assert name == result["mission"]["name"]
    assert plan_digest(steps,frame_id) == result["digest"]
    assert [s.type.value for s in steps] == ["NAVIGATE","WAIT","NAVIGATE"]
    assert steps[1].seconds == 2
    assert steps[0].x == (-2 if case=="swap" else 0)
    assert steps[2].x == -2
    assert all(math.dist(xy,(steps[0].x,0)) < .025 for xy in result["observations"])


def test_changed_object():
    images = scene("normal")
    toolbox = plan("去找工具箱",images)
    files = plan("找到资料箱",images)
    assert toolbox["digest"] != files["digest"]
    assert files["pad"] == "home"
    assert len(files["mission"]["steps"]) == 1


@pytest.mark.parametrize("command",["别去找工具箱","去找工具箱和资料箱","去找手机","去找资料箱，等31秒","去找工具箱，等0秒"])
def test_reject(command):
    with pytest.raises(Hold,match="unsupported_command"):
        plan(command,[])


def test_frames():
    with pytest.raises(Hold,match="need_three_frames"):
        plan(COMMAND,scene("normal")[:2])
    with pytest.raises(Hold,match="bad_frame"):
        plan(COMMAND,[None]*3)
