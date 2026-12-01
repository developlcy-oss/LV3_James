# sim 스크립트 공통 (source 해서 쓴다): 설정 읽기, 실행 방식, 경로, ROS 명령 실행.
#
# 실행 방식 (sim/sim.env 의 ROS_MODE · ISAAC_MODE)
#   native    ROS 2 Lyrical 과 Isaac Sim 을 이 PC 에 직접 설치 (팀 기본, docker 불필요)
#   container 이미 있는 docker 컨테이너 사용 (작성자 PC)
#   image     docker 이미지로 컨테이너를 만들어 사용
# ROS_MODE 와 ISAAC_MODE 는 둘 다 native 이거나 둘 다 docker 계열이어야 한다.

SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(dirname "$SIM_DIR")"
# 명령줄에서 준 값이 sim.env 보다 우선 (예: VLM_MODEL=qwen3-vl:8b sim/console.sh)
_CALLER_VLM_MODEL="${VLM_MODEL:-}"
source "$SIM_DIR/sim.env"
[ -f "$SIM_DIR/sim.local.env" ] && source "$SIM_DIR/sim.local.env"
if [ "$ROS_MODE" != native ] && [ -f "$REPO_ROOT/docker/docker.env" ]; then  # 작성자 PC docker 설정
  source "$REPO_ROOT/docker/docker.env"
  [ -f "$SIM_DIR/sim.local.env" ] && source "$SIM_DIR/sim.local.env"   # 개인 값이 우선
fi
[ -n "$_CALLER_VLM_MODEL" ] && VLM_MODEL="$_CALLER_VLM_MODEL"
export VLM_MODEL OLLAMA_URL SIM_DOMAIN_ID

if [ "$ROS_MODE" = native ] || [ "$ISAAC_MODE" = native ]; then
  [ "$ROS_MODE" = native ] && [ "$ISAAC_MODE" = native ] \
    || { echo "sim.env: ROS_MODE 와 ISAAC_MODE 는 둘 다 native 이거나 둘 다 docker 계열이어야 합니다" >&2; return 2 2>/dev/null || exit 2; }
  SIM_MODE=native
  SIM_WORK="${SIM_WORK:-/tmp/lv3sim-$(id -un)}"   # 실행 중 로그·생성 파일 (끝나면 sim/runs/ 로 복사)
  ROS_WORK="$SIM_WORK/ros"
  ISAAC_WORK="$SIM_WORK/isaac"
  ROS_WS="$LV3_WS"
  ROS_ASSETS="$P3_ASSETS"
else
  SIM_MODE=docker
  USER_TAG="$(id -un)"
  ROSC="$ROS_CONTAINER"; [ "$ROS_MODE" = image ] && ROSC="lv3-ros-$USER_TAG"
  ISAAC="$ISAAC_CONTAINER"; [ "$ISAAC_MODE" = image ] && ISAAC="lv3-isaac-$USER_TAG"
  ROS_WORK=/root/lv3sim
  ISAAC_WORK=/tmp/lv3sim
  ROS_WS=/root/lv3_ws
  ROS_ASSETS=/root/lv3sim/assets
fi
ENV_ROS="export ROS_DOMAIN_ID=$SIM_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST P3_ASSETS=$ROS_ASSETS; \
source $ROS_WS/install/setup.bash"

# ROS 환경에서 명령 실행 (끝날 때까지 기다림)
ros_sh() {
  if [ "$SIM_MODE" = native ]; then bash -c "$ENV_ROS; $1"
  else docker exec "$ROSC" bash -c "$ENV_ROS; $1"; fi
}
# 터미널에서 Ctrl-C 를 받아야 하는 명령 (예: Nav2 goal 보내고 기다리기)
ros_sh_tty() {
  if [ "$SIM_MODE" = native ]; then bash -c "$ENV_ROS; $1"
  elif [ -t 0 ]; then docker exec -it "$ROSC" bash -c "$ENV_ROS; $1"
  else docker exec "$ROSC" bash -c "$ENV_ROS; $1"; fi
}
# ROS 쪽 작업 폴더의 파일 내용 (로그 확인용)
ros_cat() {
  if [ "$SIM_MODE" = native ]; then cat "$ROS_WORK/$1" 2>/dev/null
  else docker exec "$ROSC" cat "$ROS_WORK/$1" 2>/dev/null; fi
}
