"""Overhead tagged-object localization for a fixed *simulation* map. No ROS I/O."""
from dataclasses import asdict
import math
import re

import cv2
import numpy as np

from .models import Step, StepType
from .store import plan_digest

# Four coplanar anchors and a fifth check point, ordered clockwise in the image.
ANCHORS = np.float32([[-3, 1], [1, 1], [1, -2], [-3, -2]])
CHECK = (-1, 0.5)
# Tag locations are staging pads. Robot stops beside the selected pad.
PADS = {"A": ((0., 0.), (0., -.5, 1.57)), "home": ((-2., 0.), (-2., -.5, 1.57))}
ITEMS = {"工具箱": 17, "资料箱": 23}
DICT = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)


class Hold(ValueError):
    """Unverified input. No plan should be issued."""


def center(corners):
    # Diagonals still intersect at the projected center under perspective.
    a, b, c, d = np.column_stack((corners.reshape(4, 2), np.ones(4)))
    h = np.cross(np.cross(a, c), np.cross(b, d))
    if abs(h[2]) < 1e-6:
        raise Hold("bad_geometry")
    return h[:2] / h[2]


def observe(image, target):
    if image is None or image.dtype != np.uint8 or image.ndim not in (2, 3):
        raise Hold("bad_frame")
    corners, ids, _ = cv2.aruco.ArucoDetector(DICT).detectMarkers(image)
    hits = {}
    for marker, quad in zip([] if ids is None else ids.flatten(), corners):
        if marker not in (0,1,2,3,4,target):
            continue
        if marker in hits:
            raise Hold("duplicate_marker")
        if abs(cv2.contourArea(quad)) < 400:
            raise Hold("marker_too_small")
        hits[int(marker)] = center(quad)
    if not set(range(5)).issubset(hits):
        raise Hold("missing_anchor")
    if target not in hits:
        raise Hold("target_missing")
    src = np.float32([hits[i] for i in range(4)])
    if (not cv2.isContourConvex(src) or
            cv2.contourArea(src, oriented=True) < image.shape[0]*image.shape[1]*.20):
        raise Hold("bad_geometry")
    transform = cv2.getPerspectiveTransform(src, ANCHORS)
    check, xy = cv2.perspectiveTransform(np.float32([[hits[4],hits[target]]]), transform)[0]
    if not np.isfinite([check,xy]).all() or math.dist(check,CHECK) > .04:
        raise Hold("calibration_error")
    pad = next((k for k,(p,_) in PADS.items() if math.dist(xy,p) <= .18), None)
    if pad is None:
        raise Hold("outside_pad")
    return pad, [float(x) for x in xy]


def plan(command, frames):
    match = re.fullmatch(r"(?:请)?(?:去找|找到|寻找|找)(工具箱|资料箱)(?:[，,]?等([1-9]|[12][0-9]|30)秒)?(?:[，,]?(返回出生点))?[。]?", command.strip())
    if not match:
        raise Hold("unsupported_command")
    item, wait, back = match.groups()
    if len(frames) != 3:
        raise Hold("need_three_frames")
    obs = [observe(frame, ITEMS[item]) for frame in frames]
    pad = obs[0][0]
    if len({p for p,_ in obs}) != 1 or max(math.dist(a,b) for _,a in obs for _,b in obs) > .05:
        raise Hold("unstable_target")
    x,y,yaw = PADS[pad][1]
    steps = [Step(0, StepType.NAVIGATE, x=x, y=y, yaw=yaw, label=f"{item}@{pad}")]
    if wait:
        steps.append(Step(len(steps), StepType.WAIT, seconds=float(wait), label="等待"))
    if back:
        steps.append(Step(len(steps), StepType.NAVIGATE, x=-2., y=-.5, yaw=3.14, label="出生点"))
    digest = plan_digest(steps, "map")
    mission = dict(name="tag_"+digest[:12], frame_id="map",
                   steps=[{k:v for k,v in asdict(s).items() if k != "index"} for s in steps])
    return dict(tag=ITEMS[item], pad=pad, observations=[p for _,p in obs],
                digest=digest, mission=mission)
