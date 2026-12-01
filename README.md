# LV3_James — 분리수거 로봇

TurtleBot3 Waffle + OpenManipulator-X 로 발제 경기장의 받침대(Space1~3)에 놓인 **알루미늄 캔 · 빈 페트병(500 ml) · 우유 종이팩**을
찾아 집고 종류별 수거함에 넣는 ROS 2 Lyrical 프로젝트입니다. 말로 지시합니다 ("종이팩 수거해줘").
로봇 모델·드라이버·컨트롤러는 [SpartaPA/waffle-mpx-lyrical](https://github.com/SpartaPA/waffle-mpx-lyrical) 를 **수정 없이** 쓰고,
이 저장소는 그 위에 Safety Gate · 팔 작업 · 인지 · VLM · 미션을 얹습니다.

> **팀 공유 문서**: [docs/overview2.html](docs/overview2.html) — 노드 구조, 상세 명세, 실행 방법, TODO, 지금까지 결과.
> 실물 로봇을 켜기 전에 [KNOWN_ISSUES.md](KNOWN_ISSUES.md) 와 [docs/real_robot_test.md](docs/real_robot_test.md) 를 읽어 주세요.
> 현재 검증: Isaac Sim 에서 종이팩 수거 성공 (캔·페트병은 아직 실패, 원인은 todo.md 15절). **실물 로봇은 미시험.**

## 폴더

| 경로 | 내용 |
|---|---|
| `ros2/` | ROS 2 패키지 8개 (아래 표) |
| `sim/` | Isaac Sim 시뮬레이션: 한 줄 실행(`console.sh`, `run.sh`), 장면, 시나리오, 결과 판정 |
| `docs/` | 팀 공유 문서(overview2.html), Pi 설정, 실물 시험 절차, 구조 |
| `tools/` | 보조: 실물 터미널 환경(`robot_env.bash`), URDF 펼치기, mock 시험, 오프라인 분석과 그 입력(카메라·물품 치수, `tools/analysis/`) |
| `models/arena/` | 발제 경기장 에셋 (맵·받침대·수거함·물품·회차, project3_isaac_assets 원본 그대로) |
| `models/robot/` | 로봇 URDF (upstream 9fbf0c1 에서 펼친 한 벌, 테스트·분석용) |
| `waffle.repos` | upstream 고정 커밋 (9fbf0c1) |

| 패키지 | 언어 | 역할 |
|---|---|---|
| `recycle_interfaces` | msg/srv/action | 물체·미션·안전·팔 작업 인터페이스 |
| `recycle_kinematics` | C++ | URDF 순기구학, OpenManipulator-X 해석적 IK, 충돌 근사 |
| `recycle_safety_gate` | C++ | 모든 바퀴·팔·그리퍼 명령이 지나는 안전 검사 |
| `recycle_manipulation` | C++ | `/arm_task` 액션 (pick · place · home · carry), 빈손 판정 |
| `recycle_perception` | C++ | 받침대·수거함 위 물체 위치·종류 (깊이 기반) |
| `recycle_perception_py` | Python | VLM 물체 확인 (Ollama) |
| `recycle_mission` | C++ | 미션: 대기열 · 받침대 선택 · 집기 · 운반 · 확인 |
| `recycle_bringup` | launch·설정 | 로봇 / Nav2 / 기록 launch, 지도, **주행 속도(`config/drive_speed.yaml`)** |

## 설치 (docker 없이, PC 에 직접)

필요한 것: Ubuntu 24.04, **ROS 2 Lyrical**, **Isaac Sim 6.x** (pip venv 또는 설치본), **Ollama**, NVIDIA GPU 8 GB 이상, `python3-opencv`.

```bash
mkdir -p ~/lv3_ws && cd ~/lv3_ws
git clone https://github.com/developlcy-oss/LV3_James.git
vcs import src < LV3_James/waffle.repos     # upstream waffle-mpx-lyrical @ 9fbf0c1 → 모두 같은 로봇 모델(URDF)
rosdep install --from-paths src LV3_James --ignore-src -y
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
ollama pull qwen3-vl:4b                     # 기본 VLM (다른 모델로 바꾸는 법은 아래)
```

**로봇 URDF**: 저장소에 따로 넣지 않습니다. 시뮬레이션이 매번 upstream 고정 커밋(9fbf0c1)의 xacro·메시에서 만들어 쓰므로,
`vcs import` 로 받은 모든 PC 가 같은 로봇이 됩니다. (`models/robot/` 의 URDF 는 단위 테스트·분석용으로 펼친 한 벌)

경로가 다르면 `LV3_James/sim/sim.env` 를 고칩니다: `LV3_WS` (워크스페이스), `ISAAC_PYTHON` (Isaac Sim 파이썬).

## 시뮬레이션 (Isaac Sim + VLM)

```bash
cd ~/lv3_ws/LV3_James
sim/console.sh                  # Isaac 창 + 자연어 명령 창 (1~2 분 뒤 "준비 완료")
```

명령 창에서: `종이팩 수거해줘` · `구역 2 캔 치워줘` · `구역 1로 가` · `앞에 뭐가 보여?` · `멈춰` · `:상태` · `:끝`
(알아듣지 못한 말은 실행하지 않고 다시 묻습니다. 로봇은 시작 구역에서 출발해 주행합니다.)

그 밖에: `sim/run.sh` (사람 없이 전부 수거하고 결과 판정, 종료 코드 0 = 전부 성공), `sim/console.sh --record` (rosbag 기록),
결과는 `sim/runs/<시각>/`.

### VLM 바꾸기

```bash
ollama pull <모델이름>                          # 영상을 받는(vision) 모델
VLM_MODEL=<모델이름> sim/console.sh            # 이번 실행만
```

계속 쓰려면 `sim/sim.env` 의 `VLM_MODEL=` 한 줄을 바꿉니다. 물체 확인 · 명령 해석 · 장면 질문이 모두 이 모델을 씁니다.
Ollama 가 다른 PC 에 있으면 `OLLAMA_URL` 을 바꿉니다.

## 실물 로봇 (Pi)

[docs/pi_setup.md](docs/pi_setup.md), [docs/real_robot_test.md](docs/real_robot_test.md). 실물 첫 시험 전에
`ros2/recycle_bringup/config/drive_speed.yaml` 의 속도를 낮추세요 (지금 값은 시뮬레이션 기준 0.26 m/s).

```bash
ros2 launch recycle_bringup robot.launch.py require_heartbeat:=true
# 비상: ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: true}"
```

하드웨어 없이 배선 확인: `ros2 launch recycle_bringup robot.launch.py mode:=mock` + `python3 tools/mock_smoke_test.py`

## 테스트

```bash
colcon build --cmake-args -DBUILD_TESTING=ON && colcon test && colcon test-result --all   # ROS 103개
python3 -m pytest LV3_James/tools/analysis                                                  # 분석 8개 (ROS 불필요)
```
