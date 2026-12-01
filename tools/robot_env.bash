# source tools/robot_env.bash
# 로봇(Pi)·노트북·컨테이너 공통 ROS 2 환경. 값은 미리 export 하면 그 값이 우선한다.
#
#   ROS_DOMAIN_ID   기본 11 (이 저장소 관리자 기준). 같은 네트워크에서 다른 사람 로봇과
#                   섞이지 않게 각자 다른 값을 쓰세요. 예: export ROS_DOMAIN_ID=23
#   WAFFLE_WS       waffle-mpx-lyrical 를 빌드한 colcon 워크스페이스 (install/ 가 있는 곳)

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-11}"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-SUBNET}"

if [ -z "${ROS_DISTRO:-}" ]; then
  for f in /opt/ros/lyrical/setup.bash "$HOME/ros2_lyrical/install/setup.bash"; do
    if [ -f "$f" ]; then source "$f"; break; fi
  done
fi
[ -n "${ROS_DISTRO:-}" ] || echo "[robot_env] ROS 2 를 찾지 못했습니다 (/opt/ros/lyrical)" >&2

if [ -n "${WAFFLE_WS:-}" ] && [ -f "$WAFFLE_WS/install/setup.bash" ]; then
  source "$WAFFLE_WS/install/setup.bash"
fi

echo "[robot_env] ROS_DISTRO=${ROS_DISTRO:-없음} ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
