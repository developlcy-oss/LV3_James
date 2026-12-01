#!/usr/bin/env python3
"""시나리오(JSON) → mission_manager 시뮬레이션용 파라미터 yaml.

수거함 중심 b 와 로봇 방향 θ 가 주어지면, 로봇 왼쪽 drop_offset 에 수거함이 오도록
로봇 위치 = b − drop_offset·(−sinθ, cosθ) 를 bin_pose 로 쓴다 (manipulation.yaml place.drop 이 왼쪽 옆).

  python3 sim/make_mission_params.py sim/scenarios/basic.json > mission_sim.yaml
"""
import json
import math
import os
import sys


def bin_pose(xy, yaw, offset):
    return [xy[0] + offset * math.sin(yaw), xy[1] - offset * math.cos(yaw), yaw]


def seg_dist(p, a, b):
    ax, ay = a
    bx, by = b
    dx, dy = bx - ax, by - ay
    t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
    return math.hypot(p[0] - (ax + t * dx), p[1] - (ay + t * dy))


def observe_pose(stand, walls, dist=0.55, clearance=0.30):
    """받침대 태그 면 앞 dist [m], 벽에서 clearance 이상 떨어진 자세 (받침대를 바라봄)."""
    face = math.radians(stand['yaw_deg'])
    for off in (0, 20, -20, 35, -35, 50, -50):
        a = face + math.radians(off)
        p = (stand['xy'][0] + dist * math.cos(a), stand['xy'][1] + dist * math.sin(a))
        if min(seg_dist(p, w['a'], w['b']) for w in walls) >= clearance:
            return [round(p[0], 4), round(p[1], 4), round(a + math.pi, 4)]
    raise SystemExit(f'{stand["name"]}: 벽과 떨어진 관측 자세를 찾지 못함')


# 수거함 앞 Nav2 목표를 놓기 자세(bx+0.30) 보다 동쪽으로 더 뺀 거리 [m]. 수거함 0.40 m 앞은 이웃 수거함 바로 옆이라
# 왼쪽 0.22 m footprint(옆 운반) 가 이웃 수거함(동쪽 면 bx+0.098) 에 걸려 목표가 충돌 상태가 됐다 (Isaac, Nav2 code 6).
# bx+0.40 이면 왼쪽 끝이 bx+0.18 로 이웃 수거함 면에서 8 cm 떨어진다.
BIN_APPROACH_SIDE = 0.10


def speed_lines():
    """주행 속도: ros2/recycle_bringup/config/drive_speed.yaml (Gate·Nav2 와 같은 파일) → mission 파라미터."""
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros2', 'recycle_bringup')
    sys.path.insert(0, os.path.join(root, 'launch'))
    import drive_speed
    s = drive_speed.load(os.path.join(root, 'config', 'drive_speed.yaml'))
    return ['    max_linear_mps: %.3f   # drive_speed.precise_linear' % s['precise_linear'],
            '    max_angular_rps: %.3f  # drive_speed.precise_angular' % s['precise_angular'],
            '    carry_speed_scale: %.3f  # drive_speed.carry_scale' % s['carry_scale']]


def project3(sc, use_vlm, path):
    """발제 경기장: stations 모드 (공간 1·2·3 → 수거함)."""
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import p3_assets
    a = p3_assets.arena()
    lines = ['# sim/make_mission_params.py 가 생성 (%s, 발제 에셋 좌표). 직접 고치지 말 것.' % path,
             'mission_manager:', '  ros__parameters:', '    mode: stations', '    use_nav2: true', '    map_frame: map',
             '    bin_frame: map', '    check_grasp_ik: false        # stations 는 파지 자세가 물품마다 달라 arm_task 가 IK 검사',
             '    use_vlm: %s' % ('true' if use_vlm else 'false'), '    max_cycles: 9', '    search_dwell_s: 2.0',
             '    wheel_clear_m: %.3f' % (p3_assets.WHEEL_Y + p3_assets.STAND_CLEAR),
             '    grasp_y_min_m: %.3f' % p3_assets.GRASP_Y[0], '    grasp_reach_y_m: %.3f' % p3_assets.GRASP_Y[1],
             '    stand_half_m: %.4f' % p3_assets.STAND['half'], '    grasp_x_m: %.3f' % p3_assets.GRASP_X,
             '    stations: [%s]' % ', '.join(st['name'] for st in a['stands'])] + speed_lines()
    fixed = [st['xy'] for st in a['stands']] + [b['xy'] for b in a['bins']]
    for st in a['stands']:
        heads = p3_assets.station_headings(st, a['walls'], [o for o in fixed if o != st['xy']])
        if not heads:
            raise SystemExit(f'{st["name"]}: 로봇이 설 수 있는 면이 없음')
        lines += ['    %s:' % st['name'], '      observe_pose: %s' % observe_pose(st, a['walls']),
                  '      stand: [%.4f, %.4f, %.4f]' % (st['xy'][0], st['xy'][1], p3_assets.station_heading(st)),
                  '      grasp_headings: [%s]   # 벽에 막히지 않는 면 (물품에 가까운 면을 고름)' %
                  ', '.join('%.4f' % h for h in heads)]
    for b in a['bins']:
        cls = b['class']
        z, pitch, width, depth = p3_assets.GRASP[cls]
        bx, by = b['xy']
        lines += ['    %s:' % cls,
                  '      bin_pose: [%.4f, %.4f, %.4f]   # 수거함을 로봇 왼쪽에 (place.bin)' % (bx + 0.30, by, math.pi / 2),
                  '      bin_approach_pose: [%.4f, %.4f, %.4f]   # Nav2 목표: 이웃 수거함에서 옆으로 떨어진 곳 (마지막은 odom)'
                  % (bx + 0.30 + BIN_APPROACH_SIDE, by - 0.40, math.pi / 2),
                  '      bin_region: %s' % b['name'],
                  '      bin_verify_pose: [%.4f, %.4f, %.4f]   # 앞 턱 쪽에서 수거함 안을 봄' % (bx + 0.75, by, math.pi),
                  '      grasp_height_m: %.4f' % z, '      approach_pitch_deg: %.1f' % pitch,
                  '      grasp_width_m: %.4f' % width, '      grasp_depth_m: %.4f' % depth,
                  '      grasp_reach_y_m: %.3f' % p3_assets.REACH_Y[cls],
                  '      grasp_inward_m: 0.0', '      object_length_m: 0.0', '      place_pose: bin']
    print('\n'.join(lines))


def main(path, use_vlm=True):
    sc = json.load(open(path))
    if sc.get('world') == 'project3':
        return project3(sc, use_vlm, path)
    sx, sy, syaw = sc['robot_start']
    if abs(sx) > 1e-9 or abs(sy) > 1e-9 or abs(syaw) > 1e-9:
        sys.exit('robot_start 는 (0,0,0) 이어야 한다 (odom = world 가정)')
    offset = sc.get('drop_offset_m', 0.26)
    lines = ['# sim/make_mission_params.py 가 생성 (%s). 직접 고치지 말 것.' % path,
             'mission_manager:', '  ros__parameters:',
             '    use_vlm: %s' % ('true' if use_vlm else 'false'),
             '    max_cycles: %d' % (len(sc['objects']) * 3)] + speed_lines()
    for b in sc['bins']:
        p = bin_pose(b['xy'], b['robot_yaw'], offset)
        lines += ['    %s:' % b['class'], '      bin_pose: [%.4f, %.4f, %.4f]' % tuple(p)]
    print('\n'.join(lines))


if __name__ == '__main__':
    main(sys.argv[1], use_vlm='--no-vlm' not in sys.argv[2:])
