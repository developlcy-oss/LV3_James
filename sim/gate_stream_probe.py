#!/usr/bin/env python3
"""Safety Gate 연속 스트림 모드 시험 (Isaac 전용). sim/run.sh 를 SAFETY_STREAM=1 ... --no-mission 으로 띄운 뒤 ROS 컨테이너 안에서:
  python3 gate_stream_probe.py [A 단계 초=20] [사인파 주기 초=6]
Safety Gate 연속 스트림 모드 시험 (Isaac). upstream ros_policy.py --execute 형식을 흉내낸다.
A: 5 Hz, 점 1개, time_from_start 0.25 s, 스텝 ≤ 0.07 rad 사인파 → 거부 수, joint1 움직임, 추종 오차
B: 작은 걸음 하나를 3 s 로 보내고 끊음 → Gate 가 0.5 s 뒤 정지 이벤트를 내는지, 관절이 멈추는지
C: 액션 경로(arm_task_server 와 같은 /safety/arm/follow_joint_trajectory) 로 3 s 동작 중 스트림 걸음 → 거부되는지
D: 50 Hz 로 방향을 뒤집는 걸음 (간격 0.1 s 미만 거부), accelerations·velocities 가 붙은 걸음 (거부)"""
import json, math, sys, time, collections, threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from recycle_interfaces.msg import SafetyEvent

HZ, DUR = 5.0, float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
PERIOD = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
ARM = ['joint1', 'joint2', 'joint3', 'joint4']

class Probe(Node):
    def __init__(self):
        super().__init__('vla_stream_probe2')
        self.q = None; self.lock = threading.Lock(); self.phase = 'A'
        self.ev = collections.Counter(); self.reasons = collections.Counter(); self.ev_t = []
        self.create_subscription(JointState, '/joint_states', self.on_js, 10)
        self.create_subscription(SafetyEvent, '/safety/events', self.on_ev, 50)
        self.arm = self.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 1)
        self.hb = self.create_publisher(Empty, '/safety/heartbeat', 10)
        self.create_timer(0.1, lambda: self.hb.publish(Empty()))
        self.act = ActionClient(self, FollowJointTrajectory, '/safety/arm/follow_joint_trajectory')
    def on_js(self, m):
        with self.lock: self.q = dict(zip(m.name, m.position))
    def on_ev(self, e):
        if e.channel != 'arm': return
        with self.lock:
            self.ev[(self.phase, e.verdict)] += 1
            if e.verdict != 'accept': self.reasons[(self.phase, e.reason[:70])] += 1
            self.ev_t.append((time.monotonic(), self.phase, e.verdict, e.reason[:70]))
    def cur(self):
        with self.lock: return [self.q[k] for k in ARM]
    def send(self, tgt, t=0.25):
        sec = int(t); ns = int((t - sec) * 1e9)
        self.arm.publish(JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
            positions=tgt, time_from_start=Duration(sec=sec, nanosec=ns))]))

def main():
    rclpy.init(); n = Probe(); ex = MultiThreadedExecutor(); ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    while n.q is None or any(k not in n.q for k in ARM): time.sleep(0.1)
    time.sleep(1.0)
    out = {}
    # A
    base = n.cur(); t0 = time.monotonic(); sent = 0; lo, hi = 9, -9; errs = []
    while (t := time.monotonic() - t0) < DUR:
        q = n.cur(); lo = min(lo, q[0]); hi = max(hi, q[0])
        goal = list(base); goal[0] = base[0] + 0.25 * math.sin(2 * math.pi * t / PERIOD)
        errs.append(abs(goal[0] - q[0]))
        step = 0.35 / HZ
        n.send([qq + max(-step, min(step, g - qq)) for qq, g in zip(q, goal)]); sent += 1
        time.sleep(1.0 / HZ)
    time.sleep(1.0)
    out['A'] = {'sent': sent, 'joint1_range_rad': round(hi - lo, 3), 'commanded_range_rad': 0.5,
                'track_err_mean_rad': round(sum(errs) / len(errs), 3), 'track_err_max_rad': round(max(errs), 3)}
    # B
    n.phase = 'B'; q0 = n.cur(); tB = time.monotonic()
    n.send([q0[0] + 0.08] + q0[1:], t=3.0)
    time.sleep(2.5); q1 = n.cur(); time.sleep(1.0); q2 = n.cur()
    stops = [round(t - tB, 2) for t, p, v, r in n.ev_t if p == 'B' and v == 'stop']
    out['B'] = {'stop_events_at_s': stops, 'moved_by_2.5s_rad': round(q1[0] - q0[0], 4),
                'moved_2.5_to_3.5s_rad': round(q2[0] - q1[0], 4), 'full_step_rad': 0.08}
    time.sleep(1.0)
    # C
    n.phase = 'C'; n.act.wait_for_server(timeout_sec=5); q0 = n.cur()
    g = FollowJointTrajectory.Goal(); g.trajectory = JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
        positions=[q0[0] - 0.15] + q0[1:], time_from_start=Duration(sec=3))])
    fut = n.act.send_goal_async(g)
    while not fut.done(): time.sleep(0.05)
    acc = fut.result().accepted; time.sleep(0.5)
    for _ in range(5):
        q = n.cur(); n.send([q[0] + 0.05] + q[1:]); time.sleep(0.2)
    rf = fut.result().get_result_async()
    while not rf.done(): time.sleep(0.05)
    q3 = n.cur()
    out['C'] = {'action_accepted': acc, 'action_result_error_code': rf.result().result.error_code,
                'joint1_moved_rad': round(q3[0] - q0[0], 3), 'action_target_rad': -0.15}
    time.sleep(1.0)
    # D: 50 Hz 로 +0.05/-0.05 번갈아 (min_period 로 막혀야), 그다음 accelerations 넣은 걸음 (거부돼야)
    n.phase = 'D'; base = n.cur()
    for i in range(50):
        n.send([base[0] + (0.05 if i % 2 == 0 else -0.05)] + base[1:]); time.sleep(0.02)
    time.sleep(1.0); q = n.cur()
    n.arm.publish(JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
        positions=[q[0] + 0.05] + q[1:], accelerations=[50.0, 0, 0, 0], time_from_start=Duration(nanosec=250000000))]))
    time.sleep(0.5); q = n.cur()
    n.arm.publish(JointTrajectory(joint_names=ARM, points=[JointTrajectoryPoint(
        positions=[q[0] + 0.05] + q[1:], velocities=[-0.6, 0, 0, 0], time_from_start=Duration(nanosec=250000000))]))
    time.sleep(1.0)
    with n.lock:
        out['events'] = {f'{p}:{v}': c for (p, v), c in n.ev.items()}
        out['reasons'] = {f'{p}:{r}': c for (p, r), c in n.reasons.items()}
    print(json.dumps(out, ensure_ascii=False, indent=1))
    rclpy.shutdown()

main()
