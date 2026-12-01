"""OpenManipulator-X 4축 팔의 해석적 IK (위치 + 접근 각도).

구조(joint1 = z축 회전, joint2~4 = 같은 y축 평면 회전)는 가정하지 않고 URDF 에서
검사한다. 구조가 다르면 ArmModel 생성 시 ValueError 로 멈춘다. 모든 해는
URDF 순기구학(Robot.fk)으로 다시 계산해 오차가 허용값 이하인 것만 돌려준다.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from urdf_kin import Robot

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4")


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _rot_y(theta: float, v: np.ndarray) -> np.ndarray:
    """y축 기준 +theta 회전을 (x, z) 평면 벡터에 적용 (URDF 오른손 규칙)."""
    c, s = math.cos(theta), math.sin(theta)
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1]])


@dataclass
class IKSolution:
    q: dict[str, float]
    position_error: float
    approach_error: float  # rad


class ArmModel:
    def __init__(self, robot: Robot, base: str = "base_footprint",
                 tip: str = "end_effector_link") -> None:
        self.robot = robot
        self.base = base
        self.tip = tip
        chain = robot.chain(base, tip)
        names = [j.name for j in chain if j.type != "fixed"]
        if tuple(names) != ARM_JOINTS:
            raise ValueError(f"예상한 가동 관절 {ARM_JOINTS} 와 다릅니다: {names}")
        j1, j2, j3, j4 = (robot.joints[n] for n in ARM_JOINTS)
        if not np.allclose(j1.axis, [0, 0, 1]):
            raise ValueError(f"joint1 축이 z 가 아닙니다: {j1.axis}")
        for j in (j2, j3, j4):
            if not np.allclose(j.axis, [0, 1, 0]):
                raise ValueError(f"{j.name} 축이 y 가 아닙니다: {j.axis}")
        i1 = chain.index(j1)
        for j in chain[i1 + 1:]:
            if not np.allclose(j.rpy, 0) or abs(j.xyz[1]) > 1e-9:
                raise ValueError(f"{j.name} 원점이 팔 평면 밖이거나 회전이 있습니다")
        # joint1 회전축 위치 (base 기준). 회전 전 프레임이 base 와 평행해야 한다.
        self.T_base_j1 = robot.fk(base, j1.parent) @ j1.origin()
        if not np.allclose(self.T_base_j1[:3, :3], np.eye(3)):
            raise ValueError("joint1 프레임이 base 와 평행하지 않습니다")

        def planar(joints):
            v = sum((j.xyz for j in joints), np.zeros(3))
            return np.array([v[0], v[2]])

        i2, i3, i4 = (chain.index(j) for j in (j2, j3, j4))
        # 평면 벡터 (x, z): joint1→joint2, joint2→joint3(a), joint3→joint4(b), joint4→tip(c)
        self.j2 = planar(chain[i1 + 1:i2 + 1])
        self.a = planar(chain[i2 + 1:i3 + 1])
        self.b = planar(chain[i3 + 1:i4 + 1])
        self.c = planar(chain[i4 + 1:])

    def solve(self, target, approach_pitch: float, pos_tol: float = 1e-4,
              ang_tol: float = 1e-3, check_limits: bool = True,
              outward_only: bool = True) -> list[IKSolution]:
        """target: base 기준 xyz [m].
        approach_pitch: 도구 x축(접근 방향)이 수평 아래로 기운 각도 [rad]
        (0 = 수평, pi/2 = 수직 아래).
        outward_only: 도구가 joint1 축에서 바깥쪽을 향하는 해만 (파지 접근용)."""
        p = np.asarray(target, float) - self.T_base_j1[:3, 3]
        horiz = math.hypot(p[0], p[1])
        yaw = math.atan2(p[1], p[0]) if horiz > 1e-9 else 0.0
        out = []
        # 앞쪽 가지와, joint1 을 반 바퀴 돌려 팔을 뒤로 넘기는 가지.
        # 평면 각도 s = q2+q3+q4 가 phi 면 도구가 바깥, pi-phi 면 안쪽을 향한다.
        phi = approach_pitch
        branches = [(yaw, horiz, phi), (_wrap(yaw + math.pi), -horiz, math.pi - phi)]
        if not outward_only:
            branches += [(yaw, horiz, math.pi - phi), (_wrap(yaw + math.pi), -horiz, phi)]
        for q1, r, pitch in branches:
            W = np.array([r, p[2]]) - _rot_y(pitch, self.c)
            d = W - self.j2
            A = self.a @ self.b
            B = self.a[0] * self.b[1] - self.a[1] * self.b[0]
            K = (d @ d - self.a @ self.a - self.b @ self.b) / 2
            rho = math.hypot(A, B)
            if rho < 1e-12 or abs(K / rho) > 1:
                continue
            delta = math.atan2(B, A)
            for sign in (1, -1):
                q3 = _wrap(delta + sign * math.acos(K / rho))
                v = self.a + _rot_y(q3, self.b)
                # _rot_y 는 표준 반시계 회전의 반대 방향이므로 각도 차의 부호가 뒤집힌다
                q2 = _wrap(math.atan2(v[1], v[0]) - math.atan2(d[1], d[0]))
                q4 = _wrap(pitch - q2 - q3)
                q = dict(zip(ARM_JOINTS, (q1, q2, q3, q4)))
                if check_limits and not self.robot.within_limits(q):
                    continue
                sol = self.verify(q, target, approach_pitch)
                if sol.position_error <= pos_tol and sol.approach_error <= ang_tol:
                    out.append(sol)
        return out

    def verify(self, q: dict[str, float], target, approach_pitch: float) -> IKSolution:
        """URDF FK 로 위치 오차와, 도구 x축이 수평 아래로 approach_pitch 만큼 기울었는지 확인."""
        T = self.robot.fk(self.base, self.tip, q)
        pos_err = float(np.linalg.norm(T[:3, 3] - np.asarray(target, float)))
        tool = T[:3, 0]
        pitch = math.atan2(-tool[2], math.hypot(tool[0], tool[1]))
        return IKSolution(q, pos_err, abs(pitch - approach_pitch))

    def link_points(self, q: dict[str, float]) -> dict[str, np.ndarray]:
        """충돌 근사 검사용: 팔 관절 원점과 tip 의 base 기준 위치."""
        names = ("link2", "link3", "link4", "link5", self.tip)
        return {n: self.robot.fk(self.base, n, q)[:3, 3] for n in names}
