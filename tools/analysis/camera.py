"""D435 시야(FOV) 안에 점이 들어오는지 판정. 카메라 위치는 URDF 광학 프레임을 쓴다."""
from __future__ import annotations

import math

import numpy as np

from urdf_kin import Robot


class CameraFOV:
    def __init__(self, robot: Robot, spec: dict, base: str = "base_footprint") -> None:
        self.spec = spec
        self.sensors = {}
        for key in spec["require"]:
            s = spec[key]
            T = robot.fk(base, s["frame"])
            self.sensors[key] = (np.linalg.inv(T), s)

    def visible(self, points: np.ndarray) -> np.ndarray:
        """points: (N, 3) base 기준. require 에 적힌 모든 센서에 보이면 True."""
        pts = np.c_[points, np.ones(len(points))]
        ok = np.ones(len(points), bool)
        for T_inv, s in self.sensors.values():
            p = (T_inv @ pts.T).T  # 광학 프레임: z 전방, x 오른쪽, y 아래
            z = p[:, 2]
            with np.errstate(divide="ignore", invalid="ignore"):
                ok &= z > 1e-6
                ok &= np.abs(p[:, 0] / z) <= math.tan(math.radians(s["hfov_deg"]) / 2)
                ok &= np.abs(p[:, 1] / z) <= math.tan(math.radians(s["vfov_deg"]) / 2)
            if "min_z_m" in s:
                ok &= z >= s["min_z_m"]
            if "max_z_m" in s:
                ok &= z <= s["max_z_m"]
        return ok
