# 로봇 모델 (TurtleBot3 Waffle + OpenManipulator-X)

`turtlebot3_manipulation_9fbf0c1.urdf` — upstream [waffle-mpx-lyrical](https://github.com/SpartaPA/waffle-mpx-lyrical) 고정 커밋
9fbf0c1 (`waffle.repos`) 의 xacro 를 펼친 한 파일 (`use_fake_hardware:=true`, 카메라 광학 프레임 포함).

- 쓰는 곳: 단위 테스트(kinematics · safety_gate · manipulation · mission)와 `tools/analysis/` 의 IK·시야 분석.
- 메시(STL)는 들어 있지 않고 `package://turtlebot3_manipulation_description/...` 를 가리킨다 → `vcs import` 로 받은 upstream 에 있음.
- Isaac 시뮬레이션은 이 파일을 쓰지 않고, 실행할 때마다 upstream `tools/export_urdf.py` 로 같은 커밋에서 새로 만든다 (메시 경로 포함).
- upstream 을 다른 커밋으로 올리면 다시 만든다: `tools/expand_urdf.sh` (xacro 필요). 관절 한계가 바뀌면 테스트가 알려 준다.
