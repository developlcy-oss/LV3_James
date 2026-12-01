# 실물 시험 절차

mock 에서 통과한 것은 배선·거부 동작뿐입니다. 실물에서는 **한 단계씩** 확인하고 다음으로 넘어갑니다.
각 단계 결과(통과/실패, 측정값)를 기록해 두세요.

## 0. 시작 전 (매번)

- [ ] OpenCR 전원 스위치에 손이 닿는다. 이상하면 **전원부터 끈다** (소프트웨어 E-stop 은 보조).
- [ ] 팔을 손으로 **살짝 편 자세**로 옮겨 둔다. 접힌 휴식 자세(j2≈-2.06, j3≈1.54, j4≈-1.84)는 main 9fbf0c1 관절 한계 밖이다 (KNOWN_ISSUES #4).
- [ ] 팔 아래·카메라 앞에 손·물건이 없다. 바닥 1 m 반경을 비운다.
- [ ] 통신 오류·종료 시 팔 토크가 꺼져 떨어질 수 있다 (KNOWN_ISSUES #1). 팔을 받칠 사람이 옆에 있다.
- [ ] 같은 네트워크의 다른 로봇과 `ROS_DOMAIN_ID` 가 다르다.

## 1. 기동 (카메라 없이)

```bash
ros2 launch recycle_bringup robot.launch.py camera:=false
```

- [ ] `ros2 control list_controllers` → 4개 active (+ imu_broadcaster)
- [ ] `ros2 topic echo /safety/status --once` → estop_latched false, joint_state_ok true
- [ ] `ros2 action list` 에 `/arm_controller/follow_joint_trajectory` 가 **없다** (Gate 우회 차단)

## 2. E-stop

```bash
ros2 topic pub --once /safety/estop std_msgs/msg/Bool "{data: true}"
ros2 topic echo /safety/status --once            # estop_latched: true
ros2 service call /safety/reset std_srvs/srv/Trigger
```

## 3. 팔 (작은 동작부터)

```bash
ros2 action send_goal /arm_task recycle_interfaces/action/ArmTask "{task: home}" --feedback
```

- [ ] 천천히 운반 자세로 간다. 카메라·차체에 닿지 않는다.
- [ ] `ros2 topic echo /safety/events` 에 accept 기록.

그리퍼: 손으로 물체를 손가락 사이에 대고 pick 을 시험하기 전에, 열기/닫기만 먼저.

```bash
ros2 action send_goal /safety/gripper/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
 "{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [0.018], time_from_start: {sec: 2}}]}}"
```

- [ ] **그리퍼 안쪽 폭을 자로 재서** `tools/analysis/objects.yaml` 에 기록 (todo.md #6).

## 4. 바퀴

```bash
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.05}}}"
# Ctrl-C 하면 0.3 s 안에 감속 정지해야 함
```

- [ ] `/odom` 속도가 0.15 m/s 를 넘지 않는다. 명령을 끊으면 멈춘다.

## 5. 카메라 + 인식

```bash
ros2 launch recycle_bringup robot.launch.py          # 카메라 포함 (Pi)
ros2 launch recycle_perception perception.launch.py model_path:=...   # 노트북
```

- [ ] 물체를 로봇 앞 0.5 / 0.7 / 1.0 m 에 두고 `/recycle/objects` 위치를 줄자 값과 비교 (오차 기록).
- [ ] D435 최소 측정거리 실측 → `tools/analysis/d435.yaml`.

## 6. 집기 (차체 고정)

물체를 손으로 `grasp_cell` 위치(예: base_footprint 기준 x=0.0, y=0.21)에 놓고:

```bash
ros2 action send_goal /arm_task recycle_interfaces/action/ArmTask \
 "{task: pick, target: {header: {frame_id: base_footprint}, point: {x: 0.0, y: 0.21, z: 0.033}}, approach_pitch_rad: 1.5708}" --feedback
```

- [ ] 집음/빈손 판정이 실제와 맞는다. 10회 성공률 기록.

## 7. 미션 (물체 1개, 수거함 1개)

- [ ] 수거함 위치를 odom(또는 map) 기준으로 재서 `mission.yaml` 의 `bin_pose` 에 기록.
- [ ] `ros2 launch recycle_bringup record.launch.py` 로 기록 시작.
- [ ] `ros2 launch recycle_mission mission.launch.py` → `ros2 service call /mission/start std_srvs/srv/Trigger`
- [ ] 결과 로그(`~/.ros/recycle_logs/*.jsonl`)에서 사이클 시간·성공 여부 확인.
