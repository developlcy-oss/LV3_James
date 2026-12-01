#!/usr/bin/env python3
"""물체 폭·질량을 그리퍼 개구 폭·가반하중과 비교한다 (모터 명령 없음).

개구 폭은 URDF 의 손가락 관절 프레임 간격으로 계산한다. 손가락 안쪽 면까지의
거리는 URDF 에 없으므로 tools/analysis/objects.yaml 의 gripper.finger_inner_offset_m 을
실측해 넣기 전에는 판정을 "실측 필요" 로 둔다.

  python3 tools/analysis/grip_check.py
"""
from __future__ import annotations

import argparse
import os
import sys

import numpy as np
import yaml

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from urdf_kin import Robot  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # 저장소 최상위
DEFAULT_URDF = os.path.join(ROOT, "models", "robot", "turtlebot3_manipulation_9fbf0c1.urdf")


def finger_gap(robot: Robot, q: float) -> float:
    """gripper_left_joint = q 일 때 좌우 손가락 링크 원점 사이 거리 (mimic 반영)."""
    left = robot.fk("link5", "gripper_left_link", {"gripper_left_joint": q})[:3, 3]
    right = robot.fk("link5", "gripper_right_link", {"gripper_left_joint": q})[:3, 3]
    return float(np.linalg.norm(left - right))


def gripper_range(robot: Robot) -> tuple[float, float]:
    j = robot.joints["gripper_left_joint"]
    return finger_gap(robot, j.lower), finger_gap(robot, j.upper)


def judge(width: float, mass: float, gap_max: float, gripper: dict) -> str:
    offset = gripper.get("finger_inner_offset_m")
    inner_max = gap_max - 2 * offset if offset is not None else gap_max
    if mass > gripper["payload_kg"]:
        return "불가(무게)"
    if width > inner_max:
        return "불가(폭)"
    if offset is None:
        return "실측 필요"
    if width + gripper["required_margin_m"] > inner_max:
        return "여유 부족"
    return "가능"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--urdf", default=DEFAULT_URDF)
    ap.add_argument("--objects", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "objects.yaml"))
    args = ap.parse_args(argv)

    with open(args.objects) as f:
        cfg = yaml.safe_load(f)
    robot = Robot.from_file(args.urdf)
    gap_min, gap_max = gripper_range(robot)
    gripper = cfg["gripper"]
    offset = gripper.get("finger_inner_offset_m")
    print(f"손가락 관절 프레임 간격 (URDF): 닫힘 {gap_min * 1000:.1f} mm ~ 열림 {gap_max * 1000:.1f} mm")
    if offset is None:
        print("  손가락 안쪽 면 오프셋 미실측 → 실제 내측 폭은 이보다 작습니다\n")
    else:
        print(f"  실측 오프셋 {offset * 1000:.1f} mm 반영 → 내측 최대 {(gap_max - 2 * offset) * 1000:.1f} mm\n")

    print(f"{'물체':20s} {'파지':18s} {'폭mm':>6s} {'질량g':>6s}  판정")
    for name, obj in cfg["objects"].items():
        for g in obj["grasps"]:
            verdict = judge(g["width_m"], obj["mass_kg"], gap_max, gripper)
            note = "" if obj.get("measured") else "  (치수 추정치)"
            print(f"{name:20s} {g['name']:18s} {g['width_m'] * 1000:6.0f} "
                  f"{obj['mass_kg'] * 1000:6.0f}  {verdict}{note}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
