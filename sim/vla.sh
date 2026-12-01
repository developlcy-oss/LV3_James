#!/usr/bin/env bash
# 떠 있는 Isaac 시뮬레이션에 upstream VLA 실행기(learning/ros_policy.py --execute)를 붙인다 (호스트 터미널에서 실행).
# 미션과는 연결돼 있지 않은 단독 실행이다. 실행 방식은 sim/sim.env (native: VLA_PYTHON, docker: 작성자 PC 컨테이너).
#
#   SAFETY_STREAM=1 sim/console.sh       # 1) 다른 터미널에서 (Gate 스트림 모드 필수). 로봇은 시작 구역에서 출발
#   명령> 구역 3으로 가                    # 2) 명령 창에서 물품 앞(관측 자세)까지 주행 — VLA 는 바퀴를 쓰지 않는다
#   sim/vla.sh                           # 3) 도착한 뒤 VLA 60 초 실행
#   sim/vla.sh --seconds 120 --instruction pick_and_place
#   sim/vla.sh --setup      # 준비 안내 (native) / 컨테이너에 VLA 실행 환경 복사 (docker, 약 7 GB, 내려받기 없음)
#
# native 준비 (upstream learning/README.md): VLA_PYTHON(Isaac Lab venv)에 learning/requirements.txt,
#   SmolVLM2-500M-Video-Instruct (rev 4cde9d2) 를 Hugging Face 캐시에 (첫 실행 때 받거나 미리 받기).
#
# 안전: 팔·그리퍼 명령은 Safety Gate(연속 스트림 모드)를 지난다. 바퀴 명령은 기본으로 막는다
#       (VLA 바퀴는 collision_monitor 를 거치지 않음). Ctrl-C 로 끝내면 0.5 s 안에 Gate 가 팔을 멈춘다.
# GPU: 8 GB 에서 Isaac + VLM(qwen3-vl) + VLA 를 함께 올릴 수 없어 실행 전에 Ollama 의 VLM 을 내린다.
#      VLM 은 다음 질문 때 다시 올라온다 (그동안 VLA 와 겹치면 VLA 가 메모리 부족으로 죽을 수 있음).
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # 실행 방식, ros_sh, ROS_WS·ROS_WORK, VLM_MODEL
LAB="${ISAAC_CONTAINER:-isaac-lab-base}"
OLLAMA="$OLLAMA_URL"
UPSTREAM="$ROS_WS/src/waffle-mpx-lyrical/learning"
LEARNING_DEPS="${LEARNING_DEPS:-$ROS_WS/.learning-deps}"   # native: upstream 이 추가 패키지를 두는 곳
HF_MODEL=models--HuggingFaceTB--SmolVLM2-500M-Video-Instruct   # upstream policy.py MODEL (rev 4cde9d2)

SECONDS_RUN=60 INSTRUCTION=pick_and_place ALLOW_BASE=0 SETUP=0
while [ $# -gt 0 ]; do
  case "$1" in
    --seconds) SECONDS_RUN="$2"; shift ;;
    --instruction) INSTRUCTION="$2"; shift ;;
    --allow-base) ALLOW_BASE=1 ;;
    --setup) SETUP=1 ;;
    -h|--help) sed -n 2,13p "$0"; exit 0 ;;
    *) echo "모르는 옵션: $1 (--help)" >&2; exit 2 ;;
  esac
  shift
done
[[ "$SECONDS_RUN" =~ ^[0-9]+$ ]] || { echo "--seconds 는 정수" >&2; exit 2; }
if [ "$SIM_MODE" = docker ]; then
  command -v docker >/dev/null || { echo "호스트 터미널에서 실행하세요" >&2; exit 2; }
fi

if [ "$SETUP" = 1 ] && [ "$SIM_MODE" = native ]; then
  echo "직접 설치(native) VLA 준비 — upstream $UPSTREAM/README.md 의 절차:"
  echo "  1) Isaac Lab venv(sim.env 의 VLA_PYTHON=$VLA_PYTHON)에: \$VLA_PYTHON -m pip install -r $UPSTREAM/requirements.txt"
  echo "     (또는 upstream 처럼 $LEARNING_DEPS 에 설치하고 PYTHONPATH 로)"
  echo "  2) SmolVLM2-500M-Video-Instruct (rev 4cde9d2, 약 2 GB) 를 Hugging Face 캐시에 — 첫 실행 때 자동으로 받거나 미리 받기"
  echo "  3) 체크포인트는 upstream 에 들어 있음: $UPSTREAM/checkpoints/waffle-hf-vla.pt"
  exit 0
fi
if [ "$SETUP" = 1 ]; then
  # 같은 PC 에 있는 것만 복사 (인터넷에서 받지 않음): Isaac Lab 의 torch(CUDA) + upstream 학습 의존성 + SmolVLM 캐시
  echo "torch 복사 ($LAB → $ROSC:/root/vla_py) ..."
  docker exec "$ROSC" mkdir -p /root/vla_py /root/.cache/huggingface/hub
  docker exec "$LAB" bash -c 'cd /opt/isaaclab-venv/lib/python3.12/site-packages; tar -c cuda functorch nvidia torch torchgen \
    torchvision torchvision.libs triton sympy networkx jinja2 markupsafe mpmath \
    $(ls -d torch-*.dist-info nvidia_*.dist-info cuda_*.dist-info triton-*.dist-info 2>/dev/null)' \
    | docker exec -i "$ROSC" tar -x -C /root/vla_py || exit 1
  deps="${LEARNING_DEPS:-$HOME/git/mpx/.learning-deps}"
  [ -d "$deps" ] || { echo "upstream 학습 의존성 폴더 없음: $deps (LEARNING_DEPS 로 지정)" >&2; exit 1; }
  tar -C "$deps" -c . | docker exec -i "$ROSC" tar -x -C /root/vla_py || exit 1
  cache="${HF_HUB_CACHE:-$HOME/.cache/huggingface/hub}"
  [ -d "$cache/$HF_MODEL" ] || { echo "SmolVLM 캐시 없음: $cache/$HF_MODEL" >&2; exit 1; }
  tar -C "$cache" -ch "$HF_MODEL" | docker exec -i "$ROSC" tar -x -C /root/.cache/huggingface/hub || exit 1
  echo "준비 완료."
  exit 0
fi

if [ "$SIM_MODE" = native ]; then
  [ -x "$VLA_PYTHON" ] || { echo "VLA 파이썬 없음: $VLA_PYTHON (sim.env 의 VLA_PYTHON, sim/vla.sh --setup)" >&2; exit 1; }
  PYTHONPATH="$LEARNING_DEPS:${PYTHONPATH:-}" "$VLA_PYTHON" -c "import torch, transformers" 2>/dev/null \
    || { echo "$VLA_PYTHON 에서 torch·transformers 를 못 읽음 — sim/vla.sh --setup 안내 참고" >&2; exit 1; }
  [ -f "$UPSTREAM/checkpoints/waffle-hf-vla.pt" ] \
    || { echo "체크포인트 없음: $UPSTREAM/checkpoints/waffle-hf-vla.pt (vcs import 로 upstream 을 받았나?)" >&2; exit 1; }
  OFFLINE=0; [ -d "${HF_HUB_CACHE:-$HOME/.cache/huggingface/hub}/$HF_MODEL" ] && OFFLINE=1
else
  docker exec "$ROSC" test -d /root/vla_py/torch -a -d "/root/.cache/huggingface/hub/$HF_MODEL" \
    || { echo "VLA 실행 환경이 없습니다. 먼저: sim/vla.sh --setup" >&2; exit 1; }
  docker exec "$ROSC" test -f "$UPSTREAM/checkpoints/waffle-hf-vla.pt" \
    || { echo "체크포인트 없음: $UPSTREAM/checkpoints/waffle-hf-vla.pt (docker/container_build.sh 로 빌드)" >&2; exit 1; }
  OFFLINE=1
fi
# 시뮬레이션이 실제로 떠 있고 Gate 스트림 모드가 켜져 있는지 노드에 직접 묻는다
# (예전 로그 파일로 판단하면 꺼진 시뮬레이션에 붙어 영상을 한 장도 못 받는다)
STREAM=$(ros_sh "timeout 15 ros2 param get /safety_gate stream.enabled 2>&1")
case "$STREAM" in
  *True*) ;;
  *False*)
    echo "Safety Gate 연속 스트림 모드가 꺼져 있습니다 (VLA 명령이 전부 거부됨). 시뮬레이션을 다시 띄우세요:" >&2
    echo "  SAFETY_STREAM=1 sim/console.sh" >&2
    exit 1 ;;
  *)
    echo "시뮬레이션이 떠 있지 않습니다 (/safety_gate 응답 없음). 먼저 다른 터미널에서:" >&2
    echo "  SAFETY_STREAM=1 sim/console.sh   # \"준비 완료\" 뒤 명령 창에서 \"구역 3으로 가\", 도착하면 vla.sh" >&2
    exit 1 ;;
esac
ros_sh "timeout 10 ros2 topic echo /camera/color/image_raw --once --field encoding >/dev/null 2>&1" \
  || { echo "카메라 영상(/camera/color/image_raw)이 오지 않습니다. Isaac 이 떠 있는지 확인하세요." >&2; exit 1; }
STATE=$(ros_sh "timeout 5 ros2 topic echo /mission/status --once --field state 2>/dev/null | head -1")
case "$STATE" in
  ''|IDLE|DONE|CONFIG_ERROR) ;;
  *) echo "미션이 실행 중입니다 ($STATE). 팔을 같이 쓰므로 먼저 멈추세요 (명령 창에서 '멈춰')." >&2; exit 1 ;;
esac

echo "GPU 확보: Ollama 의 $VLM_MODEL 내림"
curl -s "$OLLAMA/api/generate" -d "{\"model\":\"$VLM_MODEL\",\"keep_alive\":0}" >/dev/null || true
sleep 2

BASE_REMAP='-r cmd_vel:=/vla/cmd_vel_blocked'
[ "$ALLOW_BASE" = 1 ] && { BASE_REMAP=''; echo "주의: VLA 바퀴 명령을 Gate 로 보냄 (장애물 검사 없음)"; }
TRACE="$ROS_WORK/vla_trace_$(date +%H%M%S).jsonl"
FILTER="grep -v -i -E 'warn|^ *\$|Loading weights|LOAD REPORT|UNEXPECTED|^Key|^---|^Notes|can be ignored|Kwargs passed'"
POLICY_ARGS="--policy checkpoints/waffle-hf-vla.pt --instruction '$INSTRUCTION' --execute --hz 5 --trace $TRACE \
  --ros-args -p use_sim_time:=true $BASE_REMAP"
if [ "$SIM_MODE" = native ]; then
  # 자기 프로세스 그룹으로 띄워 Ctrl-C·시간 초과 때 그룹째 끈다 (ros_policy 는 INT 를 받으면 바퀴 0 을 보내고 끝남)
  stop_vla() { [ -n "${VLA_PID:-}" ] && { kill -INT -- "-$VLA_PID" 2>/dev/null; sleep 2; kill -KILL -- "-$VLA_PID" 2>/dev/null; }; return 0; }
  trap 'echo; echo "VLA 중단"; stop_vla' INT TERM
  echo "VLA 실행 ${SECONDS_RUN}s, 지시문 '$INSTRUCTION' ($VLA_PYTHON, Ctrl-C 로 중단). 기록: $TRACE"
  setsid bash -c "$ENV_ROS; export HF_HUB_OFFLINE=$OFFLINE; cd $UPSTREAM; \
    PYTHONPATH=$LEARNING_DEPS:\$PYTHONPATH:/usr/lib/python3/dist-packages \
    timeout -s INT $SECONDS_RUN $VLA_PYTHON ros_policy.py $POLICY_ARGS 2>&1 | $FILTER" < /dev/null &
  VLA_PID=$!
  wait "$VLA_PID"
  stop_vla
  trap - INT TERM
  python3 - "$TRACE" <<'EOF' || echo "기록 없음: $TRACE"
import json, sys
r = [json.loads(l) for l in open(sys.argv[1])]
if not r: raise SystemExit('기록 없음 (영상·관절 상태를 못 받았거나 바로 죽음)')
lat = [x['inference_s'] for x in r]; g = [x['predicted'][6] for x in r]
print(f'요약: 프레임 {len(r)}, 적용 {sum(1 for x in r if x["applied"])}, 추론 평균 {sum(lat)/len(lat):.3f} s, '
      f'그리퍼 예측 {min(g):.4f}~{max(g):.4f} m (열림 약 0.015 · 닫힘 약 -0.009)')
EOF
  exit 0
fi
# docker: 호스트에서 Ctrl-C 를 눌러도 docker exec 안의 프로세스는 남는다 → 컨테이너 안의 실행기에 INT (바퀴 0 을 보내고 끝남)
# (docker exec 로 pkill 을 직접 실행: pkill 은 자기 자신을 잡지 않는다. 컨테이너 안 bash -c 를 거치면 그 bash 가 패턴에 걸림)
stop_vla() {
  docker exec "$ROSC" pkill -INT -f "python3 ros_policy.py --policy" 2>/dev/null
  sleep 2
  docker exec "$ROSC" pkill -KILL -f "python3 ros_policy.py --policy" 2>/dev/null
  return 0
}
trap 'echo; echo "VLA 중단"; stop_vla' INT TERM
echo "VLA 실행 ${SECONDS_RUN}s, 지시문 '$INSTRUCTION' (Ctrl-C 로 중단). 기록: $ROSC:$TRACE"
docker exec "$ROSC" bash -c "$ENV_ROS; export HF_HUB_OFFLINE=1; cd $UPSTREAM; PYTHONPATH=/root/vla_py:\$PYTHONPATH \
  timeout -s INT $SECONDS_RUN python3 ros_policy.py $POLICY_ARGS 2>&1 | $FILTER"
stop_vla  # 어떤 이유로 끝났든 (시간 초과·Ctrl-C·docker exec 끊김) 컨테이너 안에 남기지 않는다
trap - INT TERM
# 요약: 적용한 걸음, 추론 시간, 그리퍼 예측 (0.015 근처면 열림 유지)
docker exec "$ROSC" python3 -c "
import json
r = [json.loads(l) for l in open('$TRACE')]
if not r: raise SystemExit('기록 없음 (영상·관절 상태를 못 받았거나 바로 죽음)')
lat = [x['inference_s'] for x in r]; g = [x['predicted'][6] for x in r]
print(f'요약: 프레임 {len(r)}, 적용 {sum(1 for x in r if x[\"applied\"])}, 추론 평균 {sum(lat)/len(lat):.3f} s, '
      f'그리퍼 예측 {min(g):.4f}~{max(g):.4f} m (열림 약 0.015 · 닫힘 약 -0.009)')
" 2>/dev/null || echo "기록 없음: $TRACE"
