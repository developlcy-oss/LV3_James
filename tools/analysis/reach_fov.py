#!/usr/bin/env python3
"""팔이 집을 수 있는 바닥 영역과 D435 가 보는 영역이 겹치는지 계산한다.

모터 명령은 보내지 않는다. 입력은 펼쳐진 URDF(tools/expand_urdf.sh)와 tools/analysis/*.yaml.

  python3 tools/analysis/reach_fov.py                          # 현재 카메라 장착(pitch 0)
  python3 tools/analysis/reach_fov.py --camera-pitch-deg 0 20 35  # 카메라를 아래로 기울인 경우 비교

한계: 충돌은 URDF box 충돌형상(차체, 카메라)과 바닥 높이만 근사 검사한다.
팔 링크 메시·D435 마운트 메시·손가락 끝 길이는 반영하지 않는다.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from arm_ik import ArmModel  # noqa: E402
from camera import CameraFOV  # noqa: E402
from urdf_kin import Robot  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # 저장소 최상위
DEFAULT_URDF = os.path.join(ROOT, "models", "robot", "turtlebot3_manipulation_9fbf0c1.urdf")
BASE = "base_footprint"


class KeepOut:
    """URDF box 충돌형상을 base 기준 축정렬 상자로 바꾸고 margin 만큼 키운다."""

    def __init__(self, robot: Robot, links: list[str], margin: float) -> None:
        self.boxes = []
        for box in robot.boxes:
            if box.link not in links:
                continue
            T = robot.fk(BASE, box.link) @ box.origin
            half = np.abs(T[:3, :3]) @ (box.size / 2)
            self.boxes.append((box.link, T[:3, 3] - half - margin, T[:3, 3] + half + margin))

    def hit(self, p: np.ndarray, radius: float = 0.0) -> str | None:
        for name, lo, hi in self.boxes:
            if np.all(p >= lo - radius) and np.all(p <= hi + radius):
                return name
        return None


def reachable(arm: ArmModel, keepout: KeepOut, grasp: dict, xs, ys,
              floor_clearance: float) -> np.ndarray:
    pitch = math.radians(grasp["approach_pitch_deg"])
    z = grasp["height_m"]
    radius = grasp["width_m"] / 2
    mask = np.zeros((len(ys), len(xs)), bool)
    for iy, y in enumerate(ys):
        for ix, x in enumerate(xs):
            target = np.array([x, y, z])
            if keepout.hit(target, radius):
                continue
            for sol in arm.solve(target, pitch):
                pts = arm.link_points(sol.q)
                if any(p[2] < floor_clearance for n, p in pts.items() if n != arm.tip):
                    continue
                if any(keepout.hit(p) for n, p in pts.items() if n in ("link4", "link5", arm.tip)):
                    continue
                mask[iy, ix] = True
                break
    return mask


def summarize(mask: np.ndarray, xs, ys, cell: float) -> dict:
    area = float(mask.sum() * cell * cell * 1e4)  # cm²
    if not mask.any():
        return {"area_cm2": 0.0}
    iy, ix = np.nonzero(mask)
    center = np.argmin(np.abs(ys))
    on_axis = xs[mask[center]] if mask[center].any() else np.array([])
    out = {
        "area_cm2": round(area, 1),
        "x_range_m": [round(float(xs[ix].min()), 3), round(float(xs[ix].max()), 3)],
        "y_range_m": [round(float(ys[iy].min()), 3), round(float(ys[iy].max()), 3)],
    }
    if on_axis.size:
        out["x_range_on_centerline_m"] = [round(float(on_axis.min()), 3), round(float(on_axis.max()), 3)]
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default=DEFAULT_URDF)
    ap.add_argument("--objects", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "objects.yaml"))
    ap.add_argument("--camera", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "d435.yaml"))
    ap.add_argument("--camera-pitch-deg", type=float, nargs="+", default=[0.0],
                    help="camera_mount_rpy 의 pitch (양수 = 아래로). URDF 기본은 0")
    ap.add_argument("--cell", type=float, default=0.01, help="격자 간격 [m]")
    ap.add_argument("--x", type=float, nargs=2, default=[-0.30, 0.80])
    ap.add_argument("--y", type=float, nargs=2, default=[-0.50, 0.50])
    ap.add_argument("--margin", type=float, default=0.02, help="차체·카메라 상자 여유 [m]")
    ap.add_argument("--floor-clearance", type=float, default=0.01)
    ap.add_argument("--out", default=os.path.join(ROOT, "tools", "analysis", "out"))
    ap.add_argument("--no-plot", action="store_true")
    args = ap.parse_args(argv)

    with open(args.objects) as f:
        objects = yaml.safe_load(f)["objects"]
    with open(args.camera) as f:
        cam_spec = yaml.safe_load(f)

    robot = Robot.from_file(args.urdf)
    arm = ArmModel(robot)
    keepout = KeepOut(robot, ["base_link", "camera_link"], args.margin)
    xs = np.arange(args.x[0], args.x[1] + 1e-9, args.cell)
    ys = np.arange(args.y[0], args.y[1] + 1e-9, args.cell)
    X, Y = np.meshgrid(xs, ys)
    camera_joint = robot.joints["camera_joint"]
    default_rpy = camera_joint.rpy.copy()

    os.makedirs(args.out, exist_ok=True)
    results = {"urdf": os.path.relpath(args.urdf, ROOT), "cell_m": args.cell,
               "margin_m": args.margin, "camera_spec_verified":
               all(cam_spec[k].get("verified", False) for k in cam_spec["require"]),
               "cases": []}
    plots = []
    for name, obj in objects.items():
        for grasp in obj["grasps"]:
            reach = reachable(arm, keepout, grasp, xs, ys, args.floor_clearance)
            for pitch in args.camera_pitch_deg:
                camera_joint.rpy = default_rpy + np.array([0, math.radians(pitch), 0])
                fov = CameraFOV(robot, cam_spec)
                pts = np.c_[X.ravel(), Y.ravel(), np.full(X.size, grasp["height_m"])]
                seen = fov.visible(pts).reshape(X.shape)
                both = reach & seen
                case = {
                    "object": name, "grasp": grasp["name"], "camera_pitch_deg": pitch,
                    "object_measured": obj.get("measured", False),
                    "reachable": summarize(reach, xs, ys, args.cell),
                    "visible": summarize(seen, xs, ys, args.cell),
                    "reachable_and_visible": summarize(both, xs, ys, args.cell),
                }
                results["cases"].append(case)
                plots.append((case, reach, seen))
                r, v, b = (case[k]["area_cm2"] for k in ("reachable", "visible", "reachable_and_visible"))
                print(f"{name:18s} {grasp['name']:17s} cam {pitch:5.1f}°  "
                      f"집기 {r:7.1f} cm²  보임 {v:8.1f} cm²  둘다 {b:7.1f} cm²  "
                      f"집기 x {case['reachable'].get('x_range_m', '-')}")
    camera_joint.rpy = default_rpy

    with open(os.path.join(args.out, "reach_fov.json"), "w") as f:
        json.dump(results, f, ensure_ascii=False, indent=2)
    if not args.no_plot:
        plot(plots, xs, ys, keepout, args.out)
    if not results["camera_spec_verified"]:
        print("\n[주의] tools/analysis/d435.yaml 의 FOV·최소거리는 공칭값입니다 (verified: false).")
    if not all(o.get("measured") for o in objects.values()):
        print("[주의] tools/analysis/objects.yaml 의 물체 치수는 추정치입니다 (measured: false).")
    print(f"결과: {os.path.relpath(args.out, ROOT)}/reach_fov.json")
    return 0


def plot(plots, xs, ys, keepout, out_dir) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from matplotlib.patches import Rectangle
    except ImportError:
        print("matplotlib 이 없어 그림은 건너뜁니다")
        return
    extent = [xs[0], xs[-1], ys[0], ys[-1]]
    for case, reach, seen in plots:
        img = np.zeros(reach.shape + (3,))
        img[seen] = (0.65, 0.80, 1.0)
        img[reach] = (1.0, 0.75, 0.55)
        img[reach & seen] = (0.20, 0.65, 0.30)
        img[~reach & ~seen] = (1, 1, 1)
        fig, ax = plt.subplots(figsize=(7, 6))
        ax.imshow(img, origin="lower", extent=extent)
        for name, lo, hi in keepout.boxes:
            ax.add_patch(Rectangle(lo[:2], *(hi - lo)[:2], fill=False, ec="k", lw=1))
        ax.set_xlabel("x [m] (base_footprint, front +)")
        ax.set_ylabel("y [m] (left +)")
        ax.set_title(f"{case['object']} / {case['grasp']} / camera pitch {case['camera_pitch_deg']:.0f} deg\n"
                     "orange: reachable  blue: visible (RGB-D)  green: both")
        ax.set_aspect("equal")
        fname = f"{case['object']}__{case['grasp']}__cam{case['camera_pitch_deg']:.0f}.png"
        fig.savefig(os.path.join(out_dir, fname), dpi=110, bbox_inches="tight")
        plt.close(fig)


if __name__ == "__main__":
    sys.exit(main())
