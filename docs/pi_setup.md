# Raspberry Pi 설치 (Ubuntu 26.04 arm64 + ROS 2 Lyrical)

> 이 절차는 **Pi 에서 직접 검증하지 않았습니다.** 노트북의 Lyrical 컨테이너(x86)에서 빌드·mock 실행만 확인했습니다.
> 패키지 이름·가용성(특히 `realsense2_camera` arm64)은 Pi 에서 확인이 필요합니다.

## 1. ROS 2 Lyrical

[ROS 2 Lyrical Ubuntu 설치](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html) 절차로 저장소를 등록한 뒤:

```bash
sudo apt install ros-lyrical-ros-base ros-dev-tools \
  ros-lyrical-ros2-control ros-lyrical-ros2-controllers ros-lyrical-xacro \
  ros-lyrical-robot-state-publisher ros-lyrical-urdf ros-lyrical-tf2-ros ros-lyrical-tf2-geometry-msgs \
  ros-lyrical-vision-msgs ros-lyrical-cv-bridge ros-lyrical-image-transport-plugins \
  ros-lyrical-realsense2-camera ros-lyrical-rosbag2 ros-lyrical-nav2-msgs
```

빠진 의존성은 아래 3번의 `rosdep install` 이 채웁니다.

## 2. 장치 권한

```bash
sudo usermod -aG dialout $USER        # OpenCR(/dev/ttyACM0), LDS-03(/dev/ttyUSB0)
ls -l /dev/ttyACM0 /dev/ttyUSB0       # 포트가 다르면 launch 인자로 지정
```

## 3. 워크스페이스

```bash
mkdir -p ~/lv3_ws && cd ~/lv3_ws
git clone https://github.com/developlcy-oss/LV3_James.git
vcs import src < LV3_James/waffle.repos          # waffle-mpx-lyrical @ 9fbf0c1
source LV3_James/tools/robot_env.bash              # ROS_DOMAIN_ID 기본 11 (각자 바꾸기)
rosdep install --from-paths src LV3_James --ignore-src -y
colcon build --symlink-install --parallel-workers 2 \
  --packages-up-to recycle_bringup --cmake-args -DBUILD_TESTING=OFF
echo 'export WAFFLE_WS=~/lv3_ws; source ~/lv3_ws/LV3_James/tools/robot_env.bash' >> ~/.bashrc
```

Pi 메모리가 부족하면 `--parallel-workers 1`, 또는 `MAKEFLAGS=-j1`.

## 4. 네트워크

- Pi 와 노트북을 같은 서브넷에, 같은 `ROS_DOMAIN_ID` 로.
- `tools/robot_env.bash` 가 `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET` 을 설정합니다.
- AP 격리·멀티캐스트 차단이 있는 Wi-Fi 에서는 서로 안 보일 수 있습니다 (`ros2 topic list` 로 확인).
- 카메라 영상을 노트북으로 보낼 때는 유선을 권장합니다 (todo.md #2).

## 5. 실행

실물 시험 순서는 [real_robot_test.md](real_robot_test.md) 를 따르세요.

```bash
# Pi
ros2 launch recycle_bringup robot.launch.py
# 노트북 (인식)
ros2 launch recycle_perception perception.launch.py model_path:=/path/to/model.onnx
# 노트북 또는 Pi (미션)
ros2 launch recycle_mission mission.launch.py
```
