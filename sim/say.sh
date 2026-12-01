#!/usr/bin/env bash
# 자연어로 시뮬레이션 로봇에 명령 (VLM 이 정해진 동작 중 하나로 해석 → 확인 → 실행). sim/run.sh 가 떠 있을 때.
#   sim/say.sh "Space2 로 가"            # Nav2 이동 (실행 전 확인)
#   sim/say.sh "페트병 수거해줘"         # 페트병만 집어 페트 수거함에 (실행 전 확인)
#   sim/say.sh "다 치워줘"               # 전부 수거 미션 (실행 전 확인)
#   sim/say.sh "멈춰"                    # 미션 정지 (바로)
#   sim/say.sh "앞에 뭐가 보여?"         # 카메라 장면 질문 (sim/ask_vlm.sh)
#   sim/say.sh --dry-run "캔 수거함 앞으로"   # 해석만
#   sim/say.sh -y "시작 구역으로 돌아가"  # 확인 생략
# 동작·장소 목록과 안전 규칙: sim/say.py 맨 위
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # VLM_MODEL·OLLAMA_URL·실행 방식 (sim/sim.env)
export SIM_MODE ENV_ROS ROS_CONTAINER="${ROSC:-}" P3_ASSETS="${P3_ASSETS:-}"
[ -n "$P3_ASSETS" ] || unset P3_ASSETS
exec python3 "$HERE/say.py" "$@"
