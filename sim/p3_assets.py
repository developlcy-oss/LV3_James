"""발제 에셋(project3_isaac_assets)의 좌표·치수를 읽는다. 에셋의 tools/build_usd.py 상수를 그대로 쓴다 (값을 복사하지 않음).

pxr 없이 동작한다 (ast 로 상수만 읽음). 장면·지도·미션 파라미터·요약이 모두 이 모듈을 쓴다.
"""
import ast
import json
import math
import os
from pathlib import Path

DEFAULT_ROOT = Path(__file__).resolve().parent.parent / 'models' / 'arena'
MM = 0.001

# 물품 치수 (에셋 props 설명과 같은 값; build_usd.py 는 함수 안에 있어 ast 로 못 읽음)
ITEMS = {
    'can_slim':   {'class': 'can',    'radius': 0.0265, 'height': 0.134, 'mass': 0.011},
    'pet_bottle': {'class': 'pet',    'radius': 0.0325, 'height': 0.210, 'mass': 0.015, 'neck_radius': 0.014,
                   'neck_z': (0.175, 0.192)},
    'paper_pack': {'class': 'carton', 'half': 0.0275, 'height': 0.095, 'mass': 0.010},
}
STAND = {'half': 0.1025, 'height': 0.070}
BIN = {'depth': 0.196, 'width': 0.246, 'wall': 0.003, 'height': 0.160, 'lip': 0.025}
BIN_CLASS = {'can': 'can', 'pet': 'pet', 'paper': 'carton'}  # 에셋 binType → 우리 클래스


def root():
    return Path(os.environ.get('P3_ASSETS', DEFAULT_ROOT))


def constants(assets=None):
    """build_usd.py 의 모듈 수준 상수 (OUTER_C, INNER_WALLS, STANDS, BINS, OBSTACLES, ROBOT_START, ...)."""
    src = ((Path(assets) if assets else root()) / 'tools' / 'build_usd.py').read_text()
    out = {}
    for node in ast.parse(src).body:
        if not (isinstance(node, ast.Assign) and len(node.targets) == 1):
            continue
        target = node.targets[0]
        try:
            value = ast.literal_eval(node.value)
        except ValueError:
            continue
        if isinstance(target, ast.Name) and target.id.isupper():
            out[target.id] = value
        elif isinstance(target, ast.Tuple):  # WALL_T, INNER_H, OUTER_H = 30, 380, 390
            for t, v in zip(target.elts, value):
                if isinstance(t, ast.Name) and t.id.isupper():
                    out[t.id] = v
    if 'OUTER_C' not in out and 'OUTER' in out:
        out['OUTER_C'] = (out['OUTER'][0] - 30, out['OUTER'][1] - 30)
    return out


def arena(assets=None):
    """m 단위로 정리한 경기장."""
    c = constants(assets)
    stands = [{'name': n, 'tag': t, 'xy': (x * MM, y * MM), 'yaw_deg': yaw} for n, t, x, y, yaw in c['STANDS']]
    bins = [{'name': n, 'class': BIN_CLASS[k], 'xy': (x * MM, y * MM)} for n, k, x, y in c['BINS']]
    walls = [{'name': n, 'a': (x1 * MM, y1 * MM), 'b': (x2 * MM, y2 * MM)} for n, x1, y1, x2, y2 in c['INNER_WALLS']]
    fx, fy = c['OUTER_C'][0] * MM, c['OUTER_C'][1] * MM
    walls += [{'name': 'South', 'a': (0, 0), 'b': (fx, 0)}, {'name': 'North', 'a': (0, fy), 'b': (fx, fy)},
              {'name': 'West', 'a': (0, 0), 'b': (0, fy)}, {'name': 'East', 'a': (fx, 0), 'b': (fx, fy)}]
    obstacles = {k: {'xy': (x * MM, y * MM), 'yaw_deg': yaw, 'size': (0.300, 0.200)} for k, (x, y, yaw) in
                 c['OBSTACLES'].items()}
    sx, sy, syaw = c['ROBOT_START']
    return {'size': (fx, fy), 'wall_t': c['WALL_T'] * MM, 'walls': walls, 'stands': stands, 'bins': bins,
            'obstacles': obstacles, 'robot_start': (sx * MM, sy * MM, math.radians(syaw))}


def round_items(round_json, assets=None):
    """회차 JSON → [{'name','asset','class','space','xy','yaw'}]. Item 번호는 draw_round.py 와 같은 순서."""
    path = Path(round_json)
    if not path.is_absolute():
        path = (Path(assets) if assets else root()) / path
    plan = json.loads(path.read_text())['items']
    return [{'name': f'Item{i}', 'asset': p['item'], 'class': ITEMS[p['item']]['class'], 'space': p['space'],
             'xy': (p['x_m'], p['y_m']), 'yaw': math.radians(p['yaw_deg'])} for i, p in enumerate(plan, 1)]


# ---------------------------------------------------------------- 받침대 옆 파지 자세 (mission stations 모드와 같은 규칙)
# 세운 물품은 옆에서 수평으로 집는다. 받침대는 로봇 왼쪽. 팔이 닿는 y ≈ 0.15~0.36 m (analysis, 9fbf0c1).
GRASP = {  # 클래스: (파지 높이 [바닥 기준 m], 접근 각도 [deg], 손가락 사이 폭 [m], 파지 깊이 [m])
    # 파지 깊이: 물체 중심을 EE 보다 손가락 뿌리 쪽에 둔다. 손끝 패드는 완전히 닫아도 안쪽 약 30 mm,
    # 중간(link5 x≈0.097) 은 약 16 mm, 뿌리 블록(x≈0.082) 은 0 mm (gripper_left_palm.stl 측정).
    # 캔·팩(53~55 mm)은 손끝 패드로 충분. 깊이를 주면 손목이 더 뻗어야 해 도달 한계(y≈0.35)를 넘는다.
    'can': (STAND['height'] + 0.075, 0.0, 0.053, 0.0),
    # 페트: 병목(z 0.175~0.192) 높이로 가면 손가락 뿌리 블록(위아래 ±29 mm)이 어깨(z≈0.16, 반지름 22 mm)를 쳐
    # 병이 넘어졌다 (Isaac). 뚜껑(z 0.192~0.210, Ø30) 가운데를 손가락 중간 부위(최소 ≈18 mm)로 집는다.
    'pet': (STAND['height'] + 0.200, 0.0, 0.030, 0.03),
    'carton': (STAND['height'] + 0.075, 0.0, 0.055, 0.0),   # 낮으면 손목이 차체 충돌 상자에 걸림
}
WHEEL_Y = 0.153          # 바퀴 바깥 (base_footprint y)
STAND_CLEAR = 0.03       # 받침대 가까운 면과 바퀴 사이 여유
GRASP_Y = (0.26, 0.345)  # end_effector_link 가 갈 y 범위 기본값 (팔 도달, 관절 여유 0.06 rad 포함)
GRASP_X = -0.03          # x=-0.03 에서 캔·팩 높이(0.145) 는 y 0.365 까지 닿음 (analysis)
REACH_Y = {'can': 0.36, 'carton': 0.36, 'pet': 0.345}  # 클래스(파지 높이)별 EE y 한계


def station_heading(stand):
    """받침대 태그 면 쪽에서, 받침대가 로봇 왼쪽에 오도록 하는 방향 [rad]."""
    face = math.radians(stand['yaw_deg'])  # 태그 면 법선 방향 (받침대 local +X)
    return face + math.pi - math.pi / 2  # 로봇 왼쪽(θ+90°) = 받침대 쪽(face+180°)


def grasp_pose(item_xy, stand, cls=None):
    """물품(map) 과 받침대 → (로봇 x, y, θ), 물품의 base 기준 (x, y). 받침대 가까운 면이 바퀴+여유 밖.
    cls 를 주면 파지 깊이만큼 EE 가 더 뻗는 것까지 도달 범위로 검사한다."""
    depth = GRASP[cls][3] if cls else 0.0
    th = station_heading(stand)
    left = (-math.sin(th), math.cos(th))
    # 물품이 받침대 중심보다 로봇 쪽(왼쪽의 반대)으로 얼마나 나와 있나
    toward_robot = -((item_xy[0] - stand['xy'][0]) * left[0] + (item_xy[1] - stand['xy'][1]) * left[1])
    y = max(GRASP_Y[0], WHEEL_Y + STAND_CLEAR + STAND['half'] - toward_robot)
    reach = REACH_Y.get(cls, GRASP_Y[1]) if cls else GRASP_Y[1]
    if y + depth > reach:
        raise ValueError(f'물품이 받침대 안쪽 깊이 있어 팔이 닿지 않음 (EE y {y + depth:.3f} > {reach})')
    c, s = math.cos(th), math.sin(th)
    rx = item_xy[0] - (c * GRASP_X - s * y)
    ry = item_xy[1] - (s * GRASP_X + c * y)
    return (rx, ry, th), (GRASP_X, y)


def station_headings(stand, walls, others=(), y_nom=0.2855, pre=0.40, clearance=0.27):
    """받침대 네 면 중 로봇이 설 수 있는 면의 파지 방향들 [rad]. 기본(태그 면)을 먼저.
    물품이 받침대 가운데 있다고 보고 파지 자세와 pre-pose 가 벽·다른 고정물에서 clearance 이상인지 본다."""
    def seg(p, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        t = 0.0 if dx == dy == 0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)))
        return math.hypot(p[0] - a[0] - t * dx, p[1] - a[1] - t * dy)
    out = []
    base = station_heading(stand)
    for k in range(4):
        h = base + k * math.pi / 2
        c, s = math.cos(h), math.sin(h)
        robot = (stand['xy'][0] + s * y_nom, stand['xy'][1] - c * y_nom)
        pre_pose = (robot[0] - c * pre, robot[1] - s * pre)
        ok = all(min(seg(p, w['a'], w['b']) for w in walls) >= clearance for p in (robot, pre_pose))
        ok = ok and all(math.dist(p, o) >= clearance + 0.12 for p in (robot, pre_pose) for o in others)
        if ok:
            out.append(math.atan2(s, c))
    return out


def virtual_walls(a):
    """Nav2 지도에만 넣는 가상 벽 [((x1,y1),(x2,y2), 이유)].
    W7 서쪽 끝(0.75, 3.2)과 캔 수거함 북동 모서리 사이 틈은 대각선 약 0.44 m 로, 로봇(폭 0.32 m, 옆 운반 시 ≈0.38 m)이
    지나면 벽·수거함에 닿는다. Isaac 에서 Nav2 가 이 틈으로 경로를 만든 뒤 경로 검증에 계속 실패해 멈췄다.
    막으면 수거함은 남쪽(시작 구역 쪽)에서만 접근한다."""
    w7 = next(w for w in a['walls'] if w['name'] == 'W7')
    west = w7['a'] if w7['a'][0] < w7['b'][0] else w7['b']
    can = next(b for b in a['bins'] if b['class'] == 'can')
    corner = (can['xy'][0] + BIN['depth'] / 2, can['xy'][1] + BIN['width'] / 2)
    return [(west, corner, 'W7 서쪽 끝 ↔ 캔 수거함 사이 좁은 틈 (≈0.44 m)')]
