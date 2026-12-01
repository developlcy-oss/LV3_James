# 구조와 인터페이스 규약

## 노드와 실행 위치

| 노드 | 패키지 | 언어 | 기본 실행 위치 |
|---|---|---|---|
| waffle 하드웨어·컨트롤러, LiDAR, D435 | waffle-mpx-lyrical (재사용) | C++ | Pi |
| `safety_gate` | recycle_safety_gate | C++ | **Pi** (Wi-Fi 가 끊겨도 동작해야 함) |
| `arm_task_server` | recycle_manipulation | C++ | Pi |
| 2D 탐지기 (미정, todo.md #2) / `sim_color_detector` (시뮬레이션 전용) | recycle_perception_py | Python | 노트북 GPU |
| `vlm_verifier` (VLM 작업 대상 판단, Ollama) | recycle_perception_py | Python | 노트북 |
| `object_localizer` | recycle_perception | C++ | **Pi** (깊이 원본을 Wi-Fi 로 보내지 않기 위해. 노트북은 compressed 컬러만 받고 탐지 결과만 돌려준다) |
| `mission_manager` | recycle_mission | C++ | Pi 또는 노트북 |

> Pi 와 노트북에 노드가 나뉘므로 **시계 동기화(chrony)가 필요**하다. localizer 가 탐지 stamp 로 깊이·TF 를 맞춘다.

## 토픽 · 액션 · 서비스

### 명령 경로 (Safety Gate 를 반드시 지남)

| 이름 | 타입 | 발행/서버 | 구독/클라이언트 | 비고 |
|---|---|---|---|---|
| `/cmd_vel` | geometry_msgs/TwistStamped | Nav2, teleop, mission | **safety_gate** | 원래 diff_drive 입력 이름. Gate 가 가로챈다 |
| `/safety/cmd_vel_out` | TwistStamped | safety_gate | diff_drive_controller | recycle_bringup 이 remap |
| `/arm_controller/joint_trajectory` | trajectory_msgs/JointTrajectory | (외부) | **safety_gate** | JTC 쪽은 `/safety/internal/...` 로 remap |
| `/safety/arm/follow_joint_trajectory` | control_msgs/FollowJointTrajectory (action) | safety_gate | arm_task_server | 검사 후 `/arm_controller/follow_joint_trajectory` 로 전달 |
| `/safety/gripper/follow_joint_trajectory` | 〃 | safety_gate | arm_task_server | 검사 후 `/gripper_controller/follow_joint_trajectory` 로 |
| `/arm_task` | recycle_interfaces/ArmTask (action) | arm_task_server | mission_manager | pick / place / home / carry |

### 안전

| 이름 | 타입 | 설명 |
|---|---|---|
| `/safety/estop` | std_msgs/Bool | true 를 받으면 latch: 바퀴 0, 팔 goal 취소·거부 |
| `/safety/reset` | std_srvs/Trigger | latch 해제 (사람이 호출) |
| `/safety/heartbeat` | std_msgs/Empty | `require_heartbeat:=true` 이면 끊길 때 정지 |
| `/safety/status` | recycle_interfaces/SafetyStatus | 상태 |
| `/safety/events` | recycle_interfaces/SafetyEvent | accept/clip/reject/stop 기록 (rosbag) |

### 인식

| 이름 | 타입 | 설명 |
|---|---|---|
| `/camera/color/image_raw` (또는 `/compressed`) | sensor_msgs/Image | realsense |
| `/camera/aligned_depth_to_color/image_raw` | sensor_msgs/Image (16UC1, mm) | realsense align_depth |
| `/camera/color/camera_info` | sensor_msgs/CameraInfo | |
| `/recycle/detections_2d` | vision_msgs/Detection2DArray | 2D 탐지기 (시뮬레이션: sim_color_detector). `results[0].hypothesis.class_id` = can/pet/carton |
| `/recycle/vlm_check` | recycle_interfaces/CheckObject (srv) | vlm_verifier. mission 이 재관측 후 호출 |
| `/recycle/vlm_log` | std_msgs/String (JSON) | VLM 요청·원출력·판단 기록 |
| `/recycle/objects` | recycle_interfaces/DetectedObjectArray | object_localizer. frame 은 파라미터 (기본 `odom`) |

### 미션

| 이름 | 타입 | 설명 |
|---|---|---|
| `/mission/start` | std_srvs/Trigger | 사람이 시작 |
| `/mission/stop` | std_srvs/Trigger | 즉시 정지 (바퀴 0, 팔 현재 위치 유지) |
| `/mission/status` | recycle_interfaces/MissionStatus | |

## 좌표계

- `odom → base_footprint`: diff_drive_controller. 실물 지도가 생기면 `map → odom` (Nav2/AMCL).
- 물체 위치는 `odom` 에 저장한다. 차체가 움직여도 물체는 제자리라 odom 기준이 자연스럽다.
- 팔 IK 는 `base_footprint` 기준. arm_task_server 가 TF 로 변환한다.

## 파지 전략 (기본: 보고 → 접근 → 보지 않고 집기)

D435 시야(x ≥ 약 0.40 m)와 팔 도달 영역이 겹치지 않으므로 (tools/analysis/reach_fov.py):

1. 탐색: 제자리 회전하며 `/recycle/objects` 수집 → 목표 선택
2. 대기점: 물체 정면 `standoff_m` (기본 0.55 m) 에 정지
3. 재관측: N 프레임 평균으로 odom 기준 위치 확정
4. 최종 이동: 물체가 base_footprint 기준 `grasp_cell` (차체 옆, 클래스별 설정) 에 오도록 odom 으로만 이동
5. 집기: arm_task PICK → 그리퍼 닫힌 값으로 빈손 판정
6. 수거함 이동 → PLACE → 원래 자리를 다시 보고 물체가 사라졌는지 확인
