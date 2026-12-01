#!/usr/bin/env bash
# Isaac Sim + ROS 스택을 띄우고, 준비되면 자연어 명령 입력 창을 연다.
# 실행 방식(직접 설치 native / docker)은 sim/sim.env. VLM 은 sim.env 의 VLM_MODEL (또는 VLM_MODEL=모델 sim/console.sh).
#   sim/console.sh                      # Isaac 창(GUI) + 명령 창
#   sim/console.sh --headless           # 창 없이
#   sim/console.sh --scenario p3_round001_bypass
#
# 명령 창에서:
#   페트병 수거해줘 / Space3 캔 치워 / 다 치워 / Space2로 가 / 앞에 뭐가 보여? / 멈춰 / 위험해
#   (움직이는 명령은 해석 결과를 보여 주고 y 로 확인. 실행 중에 새 수거 지시를 하면 대기열에 들어감)
#   :상태   미션 상태·최근 진행      :로그   최근 미션 로그 20줄
#   :끝     시뮬레이션 정리하고 종료 (Ctrl-D 도 같음)
set -uo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # 설정·실행 방식·ros_sh·ros_cat

# 내부용: 미션이 IDLE·DONE 이 되면 이유를 띄운다 (VLM 확인 실패로 멈춰 다시 지시를 기다릴 때 등)
if [ "${1:-}" = --watch-status ]; then
  ros_sh "export PYTHONUNBUFFERED=1; ros2 topic echo /mission/status" 2>/dev/null \
    | awk '/^state:/ {st=$2} /^message:/ {sub(/^message: /, ""); msg=$0
           key=st "|" msg
           if (key != last) { if (last != "" && (st == "IDLE" || st == "DONE")) { gsub(/^\x27|\x27$/, "", msg)
               printf "\n[미션] %s: %s\n명령> ", st, msg; fflush() }
             last = key } }'
  exit 0
fi

SCENARIO=p3_round001 GUI=--gui EXTRA=()
while [ $# -gt 0 ]; do
  case "$1" in
    --headless) GUI= ;;
    --scenario) SCENARIO="$2"; shift ;;
    *) EXTRA+=("$1") ;;
  esac
  shift
done

if [ "$SIM_MODE" = docker ]; then
  command -v docker >/dev/null || { echo "호스트 터미널에서 실행하세요 (컨테이너 안이 아니라)" >&2; exit 2; }
fi
echo "VLM: $VLM_MODEL ($OLLAMA_URL) · 실행 방식: $SIM_MODE"
if pgrep -f "sim/run.sh" >/dev/null; then
  echo "시뮬레이션이 이미 실행 중입니다 (pgrep -af sim/run.sh). 그 터미널에서 Ctrl-C 로 끝낸 뒤 다시 실행하세요." >&2
  exit 2
fi

LOG="$HERE/runs/_console.out"
mkdir -p "$HERE/runs"
echo "시뮬레이션 시작 ($SCENARIO${GUI:+, Isaac 창}) — 1~2 분 걸립니다. 진행: $LOG"
# run.sh 는 자기 프로세스 그룹에서 (Ctrl-C 를 명령 창이 받도록)
setsid "$HERE/run.sh" --scenario "$SCENARIO" $GUI --no-mission "${EXTRA[@]}" > "$LOG" 2>&1 < /dev/null &
RUN_PID=$!

stop_sim() {
  [ -n "${WATCH_PID:-}" ] && kill -- "-$WATCH_PID" 2>/dev/null
  if kill -0 "$RUN_PID" 2>/dev/null; then
    echo "시뮬레이션 정리 중..."
    kill -TERM "$RUN_PID" 2>/dev/null
    for _ in $(seq 1 60); do kill -0 "$RUN_PID" 2>/dev/null || break; sleep 1; done
    if kill -0 "$RUN_PID" 2>/dev/null; then  # 정리가 걸리면 그룹째 끝낸다 (시뮬레이션이 GPU 를 잡고 남지 않게)
      echo "정리가 60 s 넘게 걸려 강제 종료합니다"
      kill -KILL -- -"$RUN_PID" 2>/dev/null || kill -KILL "$RUN_PID" 2>/dev/null
    fi
  fi
  echo "종료. 결과: $(grep -o '결과: .*' "$LOG" | tail -1)"
}
trap 'stop_sim; exit 0' EXIT
trap 'exit 0' HUP TERM  # 터미널을 닫아도 EXIT 에서 시뮬레이션을 정리
trap 'echo; echo "(명령 입력 중 Ctrl-C 는 무시합니다. 끝내려면 :끝)"' INT

# 준비될 때까지
while ! grep -q 'Ctrl-C 로 정리합니다' "$LOG" 2>/dev/null; do
  if ! kill -0 "$RUN_PID" 2>/dev/null || grep -q '중단:' "$LOG" 2>/dev/null; then
    echo "시뮬레이션이 뜨지 않았습니다:" >&2
    tail -5 "$LOG" >&2
    exit 1
  fi
  sleep 3
  printf '.'
done
echo
echo "준비 완료. 자연어로 명령하세요 (:상태 :로그 :끝)."
echo "(알아듣지 못한 명령은 실행하지 않고 다시 묻습니다. 미션이 멈추거나 끝나면 [미션] 으로 알립니다)"

setsid "$0" --watch-status < /dev/null &   # 자기 프로세스 그룹 → 끝낼 때 그룹째 정리
WATCH_PID=$!

ros() { ros_sh "export PYTHONUNBUFFERED=1; $1" 2>/dev/null; }

while true; do
  if ! kill -0 "$RUN_PID" 2>/dev/null; then
    echo "시뮬레이션이 끝났습니다:"; tail -3 "$LOG"; exit 1
  fi
  IFS= read -r -e -p "명령> " line || break
  line="${line#"${line%%[![:space:]]*}"}"
  [ -z "$line" ] && continue
  history -s "$line"
  case "$line" in
    :끝|:q|:quit|:exit) break ;;
    :상태|:status)
      ros "timeout 5 ros2 topic echo /mission/status --once --field state; \
           timeout 5 ros2 topic echo /mission/status --once --field message" | grep -v '^---'
      ros_cat mission.log | grep -E '→|다음 받침대|대기|집을' | tail -5 \
        | sed -E 's/^\[[A-Z]+\] \[[0-9.]+\] \[mission_manager\]: /  /' ;;
    :로그|:log)
      ros_cat mission.log | tail -20 | sed -E 's/^\[([A-Z]+)\] \[[0-9.]+\] \[mission_manager\]: /  [\1] /' ;;
    :*) echo "모르는 명령: $line (:상태 :로그 :끝)" ;;
    *) "$HERE/say.sh" "$line" ;;
  esac
done
