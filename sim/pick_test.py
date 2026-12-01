#!/usr/bin/env python3
"""팔 단독 파지 시험 (시뮬레이션 전용). 인식·이동 없이 Isaac 의 실제 물체 위치를 목표로 /arm_task PICK 을 보낸다.

각 시도: 실제 위치(+선택적 오프셋) → PICK → 들어 올린 높이 확인 → PLACE(drop) 로 내려놓기 → 다음 시도.
들어 올렸는지는 그리퍼 판정이 아니라 물체의 실제 높이로 판정한다.

  python3 pick_test.py --scenario pick_can.json --trials 3 [--offsets 0,0.01,-0.01] [--out result.jsonl]
"""
import argparse
import json
import math
import os
import sys
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.action import ActionClient
from rclpy.node import Node
from recycle_interfaces.action import ArmTask
from std_msgs.msg import String

GRASP = {  # mission.yaml 과 같은 값: (접근 각도, 파지 높이, 중심에서 로봇 쪽으로 옮긴 파지점 거리)
    'can': (math.radians(90), 0.033, 0.0),
    'pet': (math.radians(90), 0.033, 0.04),
    'carton': (math.radians(90), 0.030, 0.0),
}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class PickTest(Node):
    def __init__(self):
        super().__init__('pick_test')
        self.base = self.objs = None
        self.create_subscription(PoseStamped, '/sim/ground_truth/base', lambda m: setattr(self, 'base', m), 10)
        self.create_subscription(String, '/sim/ground_truth/objects',
                                 lambda m: setattr(self, 'objs', json.loads(m.data)), 10)
        self.arm = ActionClient(self, ArmTask, '/arm_task')

    def spin_for(self, sec):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait(self, fut, timeout):
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return fut.result() if fut.done() else None

    def task(self, goal, timeout=120.0, watch=None):
        """watch = 물체 이름: 실행 중 물체가 1 cm 이상 움직인 첫 단계를 self.moved_at 에 기록"""
        self.stage, self.moved_at = 'send', None
        p0 = self.objs.get(watch) if watch else None

        def fb(msg):
            self.stage = msg.feedback.stage
        h = self.wait(self.arm.send_goal_async(goal, feedback_callback=fb), 10.0)
        if not h or not h.accepted:
            return None
        fut = h.get_result_async()
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if p0 and self.moved_at is None:
                p = self.objs[watch]
                if math.dist(p[:2], p0[:2]) > 0.01:
                    self.moved_at = (self.stage, [round(v, 3) for v in p])
        r = fut.result() if fut.done() else None
        return r.result if r else None

    def in_base(self, p):
        b = self.base.pose
        th = yaw_of(b.orientation)
        dx, dy = p[0] - b.position.x, p[1] - b.position.y
        return (math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy, p[2])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', required=True)
    ap.add_argument('--trials', type=int, default=3)
    ap.add_argument('--offsets', default='0', help='손가락이 닫히는 방향(팔 방향에 수직, 수평) 오프셋 목록 [m]')
    ap.add_argument('--out', default='')
    args = ap.parse_args()
    sc = json.load(open(args.scenario))
    project3 = sc.get('world') == 'project3'
    if project3:  # 발제 경기장: 로봇 옆 받침대의 세운 물품 하나 (robot_start: grasp:ItemN)
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        import p3_assets
        name = sc['robot_start'].split(':', 1)[1]
        it = next(i for i in p3_assets.round_items(sc['round']) if i['name'] == name)
        sc['objects'] = [{'name': name, 'class': it['class']}]
        z, pitch_deg, width, depth = p3_assets.GRASP[it['class']]
        GRASP[it['class']] = (math.radians(pitch_deg), z, 0.0, width, depth)
    offsets = [float(v) for v in args.offsets.split(',')]

    rclpy.init()
    n = PickTest()
    if not n.arm.wait_for_server(timeout_sec=30):
        sys.exit('/arm_task 서버 없음')
    end = time.time() + 30
    while (n.base is None or n.objs is None) and time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    if n.base is None or n.objs is None:
        sys.exit('/sim/ground_truth 수신 실패')
    home = ArmTask.Goal(task=ArmTask.Goal.HOME)
    n.task(home)

    out = open(args.out, 'a') if args.out else None
    results = []
    for obj in sc['objects']:
        pitch, height, inward, *rest = GRASP[obj['class']]
        width = rest[0] if rest else 0.0
        depth = rest[1] if len(rest) > 1 else 0.0
        for off in offsets:
            for t in range(args.trials):
                n.spin_for(1.0)
                p0 = n.objs[obj['name']]
                x, y, _ = n.in_base(p0)
                # 손가락 닫힘 방향 = joint1 방향에 수직. joint1 축(base 기준 x=-0.08) 에서 본 방위로 근사
                a = math.atan2(y, x + 0.08)
                x, y = x - inward * math.cos(a), y - inward * math.sin(a)  # 긴 물체는 로봇 쪽으로 옮긴 점을 집는다
                tx, ty = x - off * math.sin(a), y + off * math.cos(a)
                g = ArmTask.Goal(task=ArmTask.Goal.PICK, approach_pitch_rad=pitch, object_width_m=width,
                                 grasp_depth_m=depth)
                g.target = PointStamped()
                g.target.header.frame_id = 'base_footprint'
                g.target.point.x, g.target.point.y, g.target.point.z = tx, ty, height
                r = n.task(g, watch=obj['name'])
                n.spin_for(1.0)
                p1 = n.objs[obj['name']]
                lifted = p1[2] - p0[2] > 0.04  # (발제 경기장은 받침대 0.07 위에서 시작)
                rec = {'object': obj['name'], 'class': obj['class'], 'offset_m': off, 'trial': t,
                       'target_base': [round(tx, 4), round(ty, 4), height],
                       'object_base': [round(v, 4) for v in (x, y, p0[2])],
                       'arm_success': bool(r and r.success), 'arm_message': r.message if r else '결과 없음',
                       'gripper': round(r.gripper_position, 4) if r else None,
                       'object_z_after': p1[2], 'lifted': lifted, 'moved_at': n.moved_at}
                if lifted:  # 들었으면 내려놓기 (옆 drop 자세)
                    pr = n.task(ArmTask.Goal(task=ArmTask.Goal.PLACE, place_pose='drop'))
                    rec['place'] = bool(pr and pr.success)
                    n.spin_for(1.5)
                    rec['object_after_place'] = n.objs[obj['name']]
                else:
                    n.task(home)
                results.append(rec)
                if out:
                    out.write(json.dumps(rec, ensure_ascii=False) + '\n')
                    out.flush()
                print(f"{obj['name']} off={off:+.3f} #{t}: {'들어올림' if lifted else '실패'} "
                      f"(arm: {rec['arm_message']}, gripper {rec['gripper']}, z {p0[2]:.3f}→{p1[2]:.3f}, "
                      f"처음 움직인 단계: {n.moved_at})", flush=True)
                if lifted:
                    break  # 물체가 옮겨졌으니 같은 자리 재시도는 의미 없음
            else:
                continue
            break
    ok = sum(r['lifted'] for r in results)
    print(f'결과: {ok}/{len(results)} 회 들어올림')
    rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
