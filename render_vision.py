"""Create a self-contained replay of detector decisions from synthetic camera frames."""
import base64
import json
from pathlib import Path
import cv2
from vision_lab import COMMAND, CASES, scene, plan, Hold


def build():
    rows = []
    for key, expected in CASES.items():
        frames = scene(key, 3)
        try:
            observed = plan(COMMAND, frames)
            actual = observed["pad"]
        except Hold as exc:
            observed = None
            actual = str(exc)
        if actual != expected:
            raise RuntimeError((actual,expected))
        images = [base64.b64encode(cv2.imencode(".jpg", cv2.resize(f,(500,400),
                  interpolation=cv2.INTER_AREA),[cv2.IMWRITE_JPEG_QUALITY,82])[1]).decode() for f in frames]
        rows.append(dict(case=key, outcome=actual, result=observed, images=images))
    return rows


if __name__ == "__main__":
    root = Path(__file__).resolve().parent
    html = (root/"vision.template").read_text("utf8").replace("__ROWS__",json.dumps(build()))
    (root/"vision.html").write_text(html,encoding="utf8",newline="\n")
