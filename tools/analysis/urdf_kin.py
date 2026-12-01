"""펼쳐진 URDF 를 읽어 고정/회전/직동 관절의 순기구학(FK)을 계산한다.

ROS 없이 표준 라이브러리 + numpy 만 쓴다. 관절 값과 링크 길이는 전부 URDF 에서
읽으며, 이 파일 안에는 로봇 치수를 하드코딩하지 않는다.
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field

import numpy as np


def rpy_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """URDF 규약 (고정축 X-Y-Z, R = Rz(yaw) Ry(pitch) Rx(roll))."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis / np.linalg.norm(axis)
    c, s, t = math.cos(angle), math.sin(angle), 1 - math.cos(angle)
    return np.array([
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ])


def transform(rot: np.ndarray, xyz) -> np.ndarray:
    m = np.eye(4)
    m[:3, :3] = rot
    m[:3, 3] = xyz
    return m


def _floats(text: str | None, default: str) -> list[float]:
    return [float(v) for v in (text or default).split()]


@dataclass
class Joint:
    name: str
    type: str
    parent: str
    child: str
    xyz: np.ndarray
    rpy: np.ndarray
    axis: np.ndarray
    lower: float | None = None
    upper: float | None = None
    velocity: float | None = None
    mimic: tuple[str, float, float] | None = None  # (joint, multiplier, offset)

    def origin(self) -> np.ndarray:
        return transform(rpy_matrix(*self.rpy), self.xyz)

    def motion(self, q: float) -> np.ndarray:
        if self.type in ("revolute", "continuous"):
            return transform(axis_angle_matrix(self.axis, q), np.zeros(3))
        if self.type == "prismatic":
            return transform(np.eye(3), self.axis / np.linalg.norm(self.axis) * q)
        return np.eye(4)


@dataclass
class Box:
    link: str
    size: np.ndarray
    origin: np.ndarray  # link 기준 4x4


@dataclass
class Robot:
    name: str
    joints: dict[str, Joint]
    boxes: list[Box] = field(default_factory=list)

    @classmethod
    def from_file(cls, path: str) -> "Robot":
        root = ET.parse(path).getroot()
        joints = {}
        for j in root.findall("joint"):
            origin = j.find("origin")
            axis = j.find("axis")
            limit = j.find("limit")
            mimic = j.find("mimic")
            joint = Joint(
                name=j.get("name"),
                type=j.get("type"),
                parent=j.find("parent").get("link"),
                child=j.find("child").get("link"),
                xyz=np.array(_floats(origin.get("xyz") if origin is not None else None, "0 0 0")),
                rpy=np.array(_floats(origin.get("rpy") if origin is not None else None, "0 0 0")),
                axis=np.array(_floats(axis.get("xyz") if axis is not None else None, "1 0 0")),
            )
            if limit is not None:
                for key in ("lower", "upper", "velocity"):
                    if limit.get(key) is not None:
                        setattr(joint, key, float(limit.get(key)))
            if mimic is not None:
                joint.mimic = (mimic.get("joint"), float(mimic.get("multiplier", 1)),
                               float(mimic.get("offset", 0)))
            joints[joint.name] = joint
        boxes = []
        for link in root.findall("link"):
            for col in link.findall("collision"):
                geom = col.find("geometry")
                box = geom.find("box") if geom is not None else None
                if box is None:
                    continue
                origin = col.find("origin")
                xyz = _floats(origin.get("xyz") if origin is not None else None, "0 0 0")
                rpy = _floats(origin.get("rpy") if origin is not None else None, "0 0 0")
                boxes.append(Box(link.get("name"), np.array(_floats(box.get("size"), "0 0 0")),
                                 transform(rpy_matrix(*rpy), xyz)))
        return cls(root.get("name"), joints, boxes)

    def _parent_joint(self, link: str) -> Joint | None:
        for j in self.joints.values():
            if j.child == link:
                return j
        return None

    def chain(self, base: str, tip: str) -> list[Joint]:
        """base → tip 관절 목록. tip 이 base 의 자손이 아니면 ValueError."""
        out = []
        link = tip
        while link != base:
            j = self._parent_joint(link)
            if j is None:
                raise ValueError(f"{tip} 은(는) {base} 의 자손이 아닙니다")
            out.append(j)
            link = j.parent
        return out[::-1]

    def fk(self, base: str, tip: str, q: dict[str, float] | None = None) -> np.ndarray:
        """base 프레임에서 본 tip 프레임 4x4. q 에 없는 가동 관절은 0."""
        q = q or {}
        m = np.eye(4)
        for j in self.chain(base, tip):
            value = q.get(j.name, 0.0)
            if j.mimic is not None:
                src, mult, off = j.mimic
                value = q.get(src, 0.0) * mult + off
            m = m @ j.origin() @ j.motion(value)
        return m

    def within_limits(self, q: dict[str, float], tol: float = 1e-9) -> bool:
        for name, value in q.items():
            j = self.joints[name]
            if j.lower is not None and value < j.lower - tol:
                return False
            if j.upper is not None and value > j.upper + tol:
                return False
        return True
