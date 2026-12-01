#!/usr/bin/env python3
"""자연어 명령 → VLM(Ollama) 이 정해진 동작 중 하나로 해석 → 시뮬레이션 로봇에 실행. sim/say.sh 가 부른다.

VLM 은 아래 동작·장소 중에서만 고른다 (JSON 스키마 enum). 고른 결과를 보여 주고, 움직이는 동작은 확인 후 실행.
검증: VLM 이 확실하지 않다고 하거나(clear=false), 해석한 종류·구역·장소가 문장에 없는 말이면 실행하지 않고
"다시 말씀해 주세요" 와 되물을 질문을 출력한다 (종료 코드 3). 멈춤·위험 말은 VLM 없이 바로 처리한다.
실제 이동은 Nav2(경로 계획·장애물 회피) → collision_monitor → Safety Gate 를 그대로 거친다.
E-stop 해제(/safety/reset) 는 사람만 한다 (여기서는 하지 않음).

  동작      go(장소로 이동) | collect(지정 종류[·구역]만 수거, /mission/collect) | mission_start(전부 수거) | mission_stop
            | estop | ask(카메라 장면 질문) | none(해석 불가)
  장소      start, Space1~3 (관측 자세), bin_can·bin_pet·bin_carton (수거함 앞 확인 자세)
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
import urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import make_mission_params  # noqa: E402  (observe_pose)
import p3_assets  # noqa: E402


def places():
    """장소 이름 → (x, y, yaw) map. 미션과 같은 규칙으로 계산 (make_mission_params)."""
    a = p3_assets.arena()
    out = {'start': a['robot_start']}
    for st in a['stands']:
        out[st['name']] = tuple(make_mission_params.observe_pose(st, a['walls']))
    for b in a['bins']:
        out['bin_' + b['class']] = (b['xy'][0] + 0.75, b['xy'][1], math.pi)  # bin_verify_pose 와 같음
    return out


ACTIONS = ['go', 'collect', 'mission_start', 'mission_stop', 'estop', 'ask', 'none']
CLASSES = ['can', 'pet', 'carton']
STATIONS = [st['name'] for st in p3_assets.arena()['stands']]
SYSTEM = """너는 분리수거 로봇의 명령 해석기다. 사용자 문장을 아래 JSON 으로만 답한다.
action: go(장소로 이동) | collect(특정 종류만 수거: "페트병 수거해", "캔 치워줘")
        | mission_start(종류를 말하지 않고 전부 수거: "다 치워", "정리해") | mission_stop(멈춰, 그만)
        | estop(비상정지, 위험) | ask(카메라로 보이는 것 질문) | none(해석 불가)
place: go 일 때 장소. start(시작 구역), Space1·Space2·Space3(받침대 1·2·3), bin_can(캔 수거함), bin_pet(페트 수거함),
       bin_carton(종이팩 수거함). go 가 아니면 "".
classes: collect 일 때 수거할 종류. can(알루미늄·음료 캔), pet(페트병·플라스틱 병), carton(우유팩·종이팩). 아니면 [].
stations: collect 일 때 사용자가 구역(받침대)을 말했으면 그 구역 Space1·Space2·Space3 (구역 1·2·3). 말하지 않았으면 [].
question: ask 일 때 카메라에 물을 질문 (한국어). 아니면 "".
clear: 문장이 무엇을(종류·장소)·어떻게 할지 하나로 분명하면 true. 무엇인지 모르는 물건, 없는 장소, 여러 뜻으로 읽힘,
       허용 동작 밖이면 false (추측해서 채우지 말 것).
reask: clear 가 false 일 때 사용자에게 되물을 짧은 한국어 질문. 아니면 "".
reason: 그렇게 해석한 이유 한 문장."""

# 해석 결과가 문장에 근거가 있는지 (VLM 이 추측으로 채운 종류·구역·장소를 막는다)
CLASS_WORDS = {'can': ['캔', '깡통', 'can'], 'pet': ['페트', '병', '플라스틱', '생수', 'pet', 'bottle'],
               'carton': ['우유', '종이팩', '종이 팩', '팩', '주스', '카톤', 'carton', 'milk']}
# 한국어 수사 일·이·삼 은 조사·다른 낱말에 흔해 쓰지 않는다 (숫자, 하나·둘·셋, 첫·두·세 번째)
STATION_WORDS = {'Space1': ['1', '하나', '첫번째', '첫구역'], 'Space2': ['2', '둘', '두번째'], 'Space3': ['3', '셋', '세번째']}
ZONE_WORDS = ['구역', '공간', 'space', '받침대', '번째']
ALL_WORDS = ['다치워', '다수거', '다정리', '다주워', '전부', '모두', '전체', '싹', '정리', '몽땅', '남김없이', '모든']
POINT_WORDS = ['저거', '이거', '그거', '저것', '이것', '그것', '저기있는', '여기있는']
STOP_WORDS = ['멈춰', '멈춰라', '정지', '그만', '스톱', 'stop']
# 장면 질문 ("앞에 뭐가 보여?") 은 말 해석을 건너뛰고 바로 카메라 질문 (해석만 27~42 s 걸려 멈춘 것처럼 보였음)
SCENE_WORDS = ['보여', '보이', '뭐가있', '뭐있', '무엇이있', '뭐가놓', '뭐야', '뭐지', '무엇인']
ACTION_WORDS = ['수거', '치워', '치우', '정리', '주워', '집어', '옮겨', '가줘', '가라', '로가', '으로가', '멈', '정지']
ESTOP_WORDS = ['위험', '비상', '긴급']


def grounded(cmd, text):
    """해석이 문장에 근거하는가. (True, '') 또는 (False, 되물을 말)."""
    t = text.lower().replace(' ', '')
    has = lambda words: any(w.lower().replace(' ', '') in t for w in words)  # noqa: E731
    if cmd['action'] == 'collect':
        for c in cmd.get('classes') or []:
            if not has(CLASS_WORDS[c]):
                return False, f'"{c}" 로 해석했지만 문장에 그 물건 말이 없습니다. 무엇을 수거할까요? (캔 / 페트병 / 우유팩)'
    if cmd['action'] in ('collect', 'mission_start', 'go') and has(POINT_WORDS) and not cmd.get('classes'):
        return False, '"저거·이거" 가 무엇인지 모르겠습니다. 물건 이름으로 말해 주세요 (캔 / 페트병 / 우유팩, 또는 "다 치워")'
    if cmd['action'] == 'mission_start' and not has(ALL_WORDS):
        return False, '전부 수거할까요, 특정 물건만 수거할까요? (예: "다 치워" / "우유팩 수거해줘")'
    zone_said = has(ZONE_WORDS)
    stations = cmd.get('stations') or []
    if cmd['action'] == 'collect' and stations and not zone_said:
        return False, '구역을 말하지 않았는데 구역이 정해졌습니다. 어느 구역인가요? (1·2·3, 또는 "모든 구역")'
    if cmd['action'] == 'collect' and zone_said and not stations:
        return False, '구역을 말한 것 같은데 알아듣지 못했습니다. 구역 1·2·3 중 어디인가요?'
    for st in stations:
        if not has(STATION_WORDS[st]):
            return False, f'{st} 로 해석했지만 문장의 구역 번호와 맞지 않습니다. 구역 1·2·3 중 어디인가요?'
    if cmd['action'] == 'go':
        place = cmd.get('place', '')
        if place.startswith('Space') and not (has(ZONE_WORDS) and has(STATION_WORDS[place])):
            return False, '어느 구역으로 갈까요? (구역 1·2·3)'
        if place.startswith('bin_') and not (has(['수거함', '통', 'bin']) and has(CLASS_WORDS[place[4:]])):
            return False, '어느 수거함으로 갈까요? (캔 / 페트 / 우유팩)'
        if place == 'start' and not has(['시작', '처음', '출발', '원래', 'start', '홈']):
            return False, '어디로 갈까요? (시작 위치 / 구역 1·2·3 / 수거함)'
    return True, ''


def interpret(text, url, model, names):
    schema = {'type': 'object', 'required': ['action', 'place', 'classes', 'stations', 'question', 'clear', 'reask',
                                             'reason'], 'properties': {
        'action': {'type': 'string', 'enum': ACTIONS}, 'place': {'type': 'string', 'enum': names + ['']},
        'classes': {'type': 'array', 'items': {'type': 'string', 'enum': CLASSES}},
        'stations': {'type': 'array', 'items': {'type': 'string', 'enum': STATIONS}},
        'question': {'type': 'string'}, 'clear': {'type': 'boolean'}, 'reask': {'type': 'string'},
        'reason': {'type': 'string'}}}
    body = {'model': model, 'stream': False, 'think': False, 'format': schema, 'options': {'temperature': 0},
            'keep_alive': '10m', 'messages': [{'role': 'system', 'content': SYSTEM}, {'role': 'user', 'content': text}]}
    req = urllib.request.Request(url.rstrip('/') + '/api/chat', json.dumps(body).encode(),
                                 {'Content-Type': 'application/json'})
    t = time.time()
    out = json.load(urllib.request.urlopen(req, timeout=90))['message']['content']
    cmd = json.loads(out)
    # 스키마를 어긴 답은 실행하지 않는다
    classes = cmd.get('classes') or []
    bad = (cmd.get('action') not in ACTIONS or (cmd['action'] == 'go' and cmd.get('place') not in names)
           or (cmd['action'] == 'collect' and (not classes or any(c not in CLASSES for c in classes)))
           or any(n not in STATIONS for n in cmd.get('stations') or []))
    if bad:
        cmd = {'action': 'none', 'place': '', 'classes': [], 'stations': [], 'question': '', 'clear': False,
               'reask': '', 'reason': f'해석 결과가 허용 범위 밖: {out[:120]}'}
    return cmd, time.time() - t


def ros(container, domain, command, interactive=False):
    """ROS 명령 실행. sim/common.sh 가 넘긴 SIM_MODE·ENV_ROS 를 쓴다 (native = 이 PC, docker = 컨테이너)."""
    env = os.environ.get('ENV_ROS') or (f'export ROS_DOMAIN_ID={domain} ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; '
                                         'source /root/lv3_ws/install/setup.bash')
    if os.environ.get('SIM_MODE', 'native') == 'native':
        return subprocess.call(['bash', '-c', env + '; ' + command])
    return subprocess.call(['docker', 'exec'] + (['-it'] if interactive and sys.stdin.isatty() else []) +
                           [container, 'bash', '-c', env + '; ' + command])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('text')
    ap.add_argument('-y', '--yes', action='store_true', help='움직이는 동작도 확인 없이 실행')
    ap.add_argument('--dry-run', action='store_true', help='해석만 하고 실행하지 않음')
    args = ap.parse_args()
    url = os.environ.get('OLLAMA_URL', 'http://localhost:11434')
    model = os.environ.get('VLM_MODEL', 'qwen3-vl:4b')
    container = os.environ.get('ROS_CONTAINER', 'isaacRosDocker')
    domain = os.environ.get('SIM_DOMAIN_ID', '99')

    # 멈춤·위험은 VLM 해석을 기다리지 않는다 (해석이 수 초 걸리고, Ollama 가 죽어 있어도 멈춰야 함)
    t = args.text.lower().replace(' ', '')
    if any(w in t for w in ESTOP_WORDS):
        print('위험 말 → E-stop (VLM 거치지 않음)')
        return ros(container, domain, "ros2 topic pub --once -w 1 /safety/estop std_msgs/msg/Bool '{data: true}'"
                   " && echo 'E-stop 걸림. 해제는 사람이: ros2 service call /safety/reset std_srvs/srv/Trigger'")
    if any(w in t for w in STOP_WORDS):
        print('멈춤 말 → 미션 정지 (VLM 거치지 않음)')
        return ros(container, domain, 'ros2 service call /mission/stop std_srvs/srv/Trigger')

    if any(w in t for w in SCENE_WORDS) and not any(w in t for w in ACTION_WORDS):
        print('카메라 장면 질문 → VLM 에 바로 물음 (5~20 초)', flush=True)
        return 0 if args.dry_run else subprocess.call([os.path.join(HERE, 'ask_vlm.sh'), args.text])

    pl = places()
    print(f'명령 해석 중 ({model}, 보통 5~40 초)...', flush=True)
    cmd, dt = interpret(args.text, url, model, list(pl))
    print(f'해석 ({model}, {dt:.1f} s): {json.dumps(cmd, ensure_ascii=False)}')
    action = cmd['action']
    # 검증: 확실하지 않거나 문장에 근거가 없으면 움직이지 않고 다시 묻는다
    if action == 'none' or not cmd.get('clear', False):
        print('다시 말씀해 주세요: ' + (cmd.get('reask') or '무엇을 할지 알아듣지 못했습니다. '
              '예) "우유팩 수거해줘", "구역 2 캔 치워줘", "구역 1로 가"'))
        return 3
    ok, reask = grounded(cmd, args.text)
    if not ok:
        print('다시 말씀해 주세요: ' + reask)
        return 3
    if args.dry_run:
        return 0

    if action == 'estop':  # 멈추는 쪽은 확인 없이 바로
        return ros(container, domain, "ros2 topic pub --once /safety/estop std_msgs/msg/Bool '{data: true}'"
                   " && echo 'E-stop 걸림. 해제는 사람이: ros2 service call /safety/reset std_srvs/srv/Trigger'")
    if action == 'mission_stop':
        return ros(container, domain, 'ros2 service call /mission/stop std_srvs/srv/Trigger')
    if action == 'ask':
        return subprocess.call([os.path.join(HERE, 'ask_vlm.sh'), cmd['question'] or args.text])

    if action == 'go':
        x, y, yaw = pl[cmd['place']]
        what = f"Nav2 로 {cmd['place']} ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°) 이동"
    elif action == 'collect':
        classes = sorted(set(cmd['classes']))
        stations = sorted(set(cmd.get('stations') or []))
        where = ', '.join(stations) if stations else '모든 구역 (가까운 곳부터)'
        what = (f"{', '.join(classes)} 만 수거 @ {where} — 하나씩: 집으면 바로 해당 수거함에 놓고 다음 구역. "
                "다른 종류는 건드리지 않음. 실행 중이면 지금 작업 뒤 대기열")
    else:
        what = '전부 수거 미션 시작 (받침대 → VLM 판단 → 파지 → 수거함, 자동)'
    if not args.yes:
        try:
            if input(f'{what} — 실행할까요? [y/N] ').strip().lower() not in ('y', 'yes', 'ㅛ'):
                print('취소')
                return 1
        except EOFError:
            print('확인 입력이 없어 취소 (-y 로 생략 가능)')
            return 1
    if action == 'mission_start':
        return ros(container, domain, 'ros2 service call /mission/start std_srvs/srv/Trigger')
    if action == 'collect':
        return ros(container, domain, "ros2 service call /mission/collect recycle_interfaces/srv/Collect "
                   f"'{{classes: [{', '.join(classes)}], stations: [{', '.join(stations)}]}}'")
    goal = ('{pose: {header: {frame_id: map}, pose: {position: {x: %.4f, y: %.4f}, '
            'orientation: {z: %.6f, w: %.6f}}}}' % (x, y, math.sin(yaw / 2), math.cos(yaw / 2)))
    return ros(container, domain, f"ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose '{goal}'",
               interactive=True)


if __name__ == '__main__':
    sys.exit(main())
