#!/usr/bin/env python3
"""mock 모드 스모크 테스트. `ros2 launch recycle_bringup robot.launch.py mode:=mock` 이 떠 있는 상태에서 실행.

    python3 tools/mock_smoke_test.py

mock 결과는 실물 성공이 아니다. Safety Gate·팔 작업 서버의 배선과 거부 동작만 확인한다.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PointStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from recycle_interfaces.action import ArmTask
from recycle_interfaces.msg import SafetyEvent, SafetyStatus
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


class Smoke(Node):
    def __init__(self):
        super().__init__('mock_smoke_test')
        self.arm = ActionClient(self, ArmTask, '/arm_task')
        self.events = []
        self.status = None
        self.odom = None
        self.create_subscription(SafetyEvent, '/safety/events', self.events.append, 50)
        self.create_subscription(SafetyStatus, '/safety/status', lambda m: setattr(self, 'status', m), 10)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'odom', m), 10)
        self.cmd = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.traj = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
        self.estop = self.create_publisher(Bool, '/safety/estop', 10)
        self.reset = self.create_client(Trigger, '/safety/reset')
        self.results = []

    def spin_for(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, future, timeout):
        end = time.time() + timeout
        while not future.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return future.result() if future.done() else None

    def arm_task(self, task, target=None, pitch=0.0, place_pose='', timeout=90.0):
        goal = ArmTask.Goal()
        goal.task = task
        if target:
            goal.target = PointStamped()
            goal.target.header.frame_id = 'base_footprint'
            goal.target.point.x, goal.target.point.y, goal.target.point.z = target
        goal.approach_pitch_rad = pitch
        goal.place_pose = place_pose
        handle = self.wait(self.arm.send_goal_async(goal), 5.0)
        if not handle or not handle.accepted:
            return None
        res = self.wait(handle.get_result_async(), timeout)
        return res.result if res else None

    def check(self, name, ok, detail=''):
        self.results.append((name, ok))
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")


def main():
    rclpy.init()
    n = Smoke()
    n.spin_for(1.0)
    if not n.arm.wait_for_server(timeout_sec=15.0):
        print('arm_task 서버 없음 — robot.launch.py mode:=mock 을 먼저 띄우세요')
        return 1
    n.spin_for(1.0)
    n.check('Safety status 수신', n.status is not None)

    r = n.arm_task(ArmTask.Goal.HOME)
    n.check('HOME', bool(r and r.success), r.message if r else '결과 없음')

    r = n.arm_task(ArmTask.Goal.PICK, (0.0, 0.21, 0.033), math.pi / 2)
    # mock 에는 물체가 없어 그리퍼가 끝까지 닫힌다 → "빈손" 실패가 정상
    n.check('PICK 동작 + 빈손 판정', bool(r and not r.success and '빈손' in r.message),
            r.message if r else '결과 없음')

    r = n.arm_task(ArmTask.Goal.PLACE, place_pose='drop')
    n.check('PLACE(drop)', bool(r and r.success), r.message if r else '결과 없음')

    r = n.arm_task(ArmTask.Goal.PICK, (0.6, 0.0, 0.03), math.pi / 2)
    n.check('도달 불가 PICK 거부', bool(r and not r.success and 'IK' in r.message), r.message if r else '')

    # Gate 우회 시도: 너무 빠른 궤적을 컨트롤러 토픽 이름으로 직접 publish
    n.events.clear()
    t = JointTrajectory()
    t.joint_names = ['joint1', 'joint2', 'joint3', 'joint4']
    t.points = [JointTrajectoryPoint(positions=[2.0, -1.0, 0.7, 0.3], time_from_start=Duration(sec=0, nanosec=600_000_000))]
    n.traj.publish(t)
    n.spin_for(1.0)
    n.check('빠른 궤적 토픽 거부', any(e.channel == 'arm' and e.verdict == 'reject' for e in n.events),
            next((e.reason for e in n.events if e.verdict == 'reject'), ''))

    # 바퀴: 0.5 m/s 요청 → Gate 상한(0.15) 이하
    top = 0.0
    end = time.time() + 2.5
    while time.time() < end:
        m = TwistStamped()
        m.header.stamp = n.get_clock().now().to_msg()
        m.twist.linear.x = 0.5
        n.cmd.publish(m)
        n.spin_for(0.05)
        if n.odom:
            top = max(top, n.odom.twist.twist.linear.x)
    n.check('바퀴 속도 제한', 0.05 < top <= 0.151, f'최대 {top:.3f} m/s')
    n.spin_for(1.0)
    n.check('명령 끊기면 정지', n.odom is not None and abs(n.odom.twist.twist.linear.x) < 0.01,
            f'{n.odom.twist.twist.linear.x:.3f} m/s' if n.odom else '')

    # E-stop latch → 팔 거부 → reset 후 다시 허용
    n.estop.publish(Bool(data=True))
    n.spin_for(0.5)
    r = n.arm_task(ArmTask.Goal.HOME)
    n.check('E-stop 중 팔 거부', bool(r and not r.success), r.message if r else '')
    n.wait(n.reset.call_async(Trigger.Request()), 5.0)
    n.spin_for(0.5)
    r = n.arm_task(ArmTask.Goal.HOME)
    n.check('reset 후 HOME', bool(r and r.success), r.message if r else '')

    failed = [name for name, ok in n.results if not ok]
    print(f"\n{len(n.results) - len(failed)}/{len(n.results)} 통과" + (f" — 실패: {failed}" if failed else ''))
    rclpy.shutdown()
    return 1 if failed else 0


if __name__ == '__main__':
    sys.exit(main())
