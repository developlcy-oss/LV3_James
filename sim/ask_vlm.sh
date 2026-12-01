#!/usr/bin/env bash
# 로봇 카메라에 지금 보이는 장면을 VLM(Ollama)에게 묻는다. 시뮬레이션(sim/run.sh) 이 떠 있을 때.
#   sim/ask_vlm.sh "앞에 보이는 물체가 뭐야?"
#   sim/ask_vlm.sh "캔이 있으면 위치를 말해줘" > answer.txt
# 로봇을 움직이지는 않는다 (질문·답만). 이미지는 sim/runs/_vlm_last.jpg 에 남는다.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
source "$HERE/common.sh"   # VLM_MODEL (VLM_MODEL=... sim/ask_vlm.sh 로 준 값이 우선)·실행 방식
URL="$OLLAMA_URL"
MODEL="$VLM_MODEL"
Q="${1:?질문을 따옴표로 주세요. 예) sim/ask_vlm.sh \"앞에 보이는 물체가 뭐야?\"}"
OUT="$HERE/runs/_vlm_last.jpg"
mkdir -p "$HERE/runs"

# 카메라 한 장 (/camera/color/image_raw → JPEG, base64)
ros_sh "timeout 15 python3 -c \"
import rclpy, cv2, numpy as np, sys
from sensor_msgs.msg import Image
rclpy.init(); n = rclpy.create_node('ask_vlm_snap'); box = []
n.create_subscription(Image, '/camera/color/image_raw', box.append, 1)
while not box: rclpy.spin_once(n, timeout_sec=0.2)
m = box[-1]; a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, -1)
a = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == 'rgb8' else a
sys.stdout.buffer.write(cv2.imencode('.jpg', a)[1].tobytes())
\"" > "$OUT" || { echo "카메라 이미지를 못 받음 (시뮬레이션이 떠 있나?)" >&2; exit 1; }

start=$(date +%s.%N)
python3 - "$Q" "$OUT" "$MODEL" <<'EOF' | curl -s -m 90 "$URL/api/chat" -d @- | python3 -c "import json,sys; print(json.load(sys.stdin)['message']['content'])"
import base64, json, sys
q, img, model = sys.argv[1:4]
print(json.dumps({'model': model, 'stream': False, 'think': False, 'options': {'temperature': 0},
                  'messages': [{'role': 'user', 'content': q + '\n(로봇 카메라 영상이다. 보이는 물건과 위치를 한국어 한두 문장으로 답해줘)',
                                'images': [base64.b64encode(open(img, 'rb').read()).decode()]}]}))
EOF
echo "($(awk -v a="$start" -v b="$(date +%s.%N)" 'BEGIN {printf "%.1f", b - a}') s, 이미지: $OUT)" >&2
