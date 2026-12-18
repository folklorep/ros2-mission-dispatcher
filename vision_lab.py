"""Reproducible simulation. Renders pixels, then runs the actual ArUco detector."""
import argparse
import json
import math
from pathlib import Path
import sys

import cv2
import numpy as np
from mission_dispatcher.vision import DICT, Hold, plan

COMMAND = "去找工具箱，等2秒，返回出生点"
CASES = {"normal":"A","swap":"home","missing":"target_missing","duplicate":"duplicate_marker",
         "shift":"unstable_target","outside":"outside_pad","calibration":"calibration_error",
         "occluded":"missing_anchor"}


def frame(case, seed, i):
    rng = np.random.default_rng(seed*3+i)
    # Synthetic 5 x 4 m overhead view at 160 px/m.
    board = np.full((640,800),240,np.uint8)
    def put(tag, u, v):
        side = 60
        mark = cv2.aruco.generateImageMarker(DICT,tag,side)
        board[v-30:v+30,u-30:u+30] = np.rot90(mark, seed%4)
    for tag,(u,v) in enumerate([(80,80),(720,80),(720,560),(80,560),(400,160)]):
        if tag == 0 and case == "occluded" and i == 1:
            continue
        put(tag, u+28 if tag==4 and case=="calibration" else u, v)
    if case == "swap":
        put(17,240,240)
        put(23,560,240)
    else:
        put(17 if case=="duplicate" else 23,240,240)
        if case!="missing":
            x = 400 if case=="outside" else 560
            put(17, x+17 if case=="shift" and i==1 else x,240)
    src = np.float32([[0,0],[799,0],[799,639],[0,639]])
    dst = np.float32([[50,55],[746,58],[747,586],[48,580]]) + rng.uniform(-32,32,(4,2)).astype("float32")
    img = cv2.warpPerspective(board,cv2.getPerspectiveTransform(src,dst),(800,640),borderValue=210)
    if seed%2:
        img = cv2.GaussianBlur(img,(3,3),.8)
    noise = rng.normal(0,seed%4,img.shape).astype(np.int16)
    return np.clip(img.astype(np.int16)+noise,0,255).astype(np.uint8)


def scene(case, seed=0):
    return [frame(case,seed,i) for i in range(3)]


def benchmark():
    errors = []
    results = {}
    for case,expected in CASES.items():
        for seed in range(8):
            try:
                result = plan(COMMAND,scene(case,seed))
                outcome = result["pad"]
                expected_xy = (-2.,0.) if case=="swap" else (0.,0.)
                errors.extend(math.dist(p,expected_xy) for p in result["observations"])
            except Hold as e:
                outcome = str(e)
            if expected != outcome:
                raise RuntimeError((case,seed,expected,outcome))
            results[case] = results.get(case,0)+1
    return dict(matched=results, frames=len(CASES)*8*3, valid_sequences=len(errors)//3,
                max_error_mm=round(max(errors)*1000,2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--command",default=COMMAND)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--frames",nargs=3,type=Path)
    group.add_argument("--case",choices=CASES,default="normal")
    group.add_argument("--benchmark",action="store_true")
    parser.add_argument("--save",type=Path,help="Write accepted JSON as YAML-compatible mission to a new file")
    args=parser.parse_args()
    if args.benchmark:
        print(json.dumps(benchmark(),indent=2))
        return
    frames = [cv2.imread(str(p),cv2.IMREAD_GRAYSCALE) for p in args.frames] if args.frames else scene(args.case)
    try:
        result = plan(args.command,frames)
    except Hold as exc:
        print(json.dumps({"status":"hold","reason":str(exc)}))
        sys.exit(2)
    print(json.dumps(result,ensure_ascii=False,indent=2))
    if args.save:
        with args.save.open("x",encoding="utf8") as output:
            json.dump(result["mission"],output,ensure_ascii=False,indent=2)


if __name__ == "__main__":
    main()
