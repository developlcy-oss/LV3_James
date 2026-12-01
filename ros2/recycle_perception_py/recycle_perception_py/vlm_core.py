"""VLM 판단의 순수 로직 (ROS·네트워크 없이 테스트 가능)."""
import json
import math
import re

LABELS = ('can', 'pet', 'carton', 'other')

# 물체는 받침대 위에 있다. 재관측 위치 오차로 자른 영상의 가운데에서 벗어나면 "바닥 위·가운데" 를 전제한
# 이전 문구는 종이팩을 other 로 답했다 (Isaac 2026-12-01: 어긋난 자르기 5개 중 2개 other → 이 문구로 5/5 carton).
PROMPT = (
    'This image is cropped from a recycling robot camera around one object, usually standing on a small box-shaped stand. '
    'Ignore the stand and its square marker tag. Classify the main object on top into exactly one label:\n'
    '- can: aluminum or steel beverage can (metal cylinder)\n'
    '- pet: plastic PET drink bottle (transparent or translucent bottle with a cap)\n'
    '- carton: paper milk or juice carton (rectangular paper box, often white or plain with a colored band, logo or printing)\n'
    '- other: none of the above, or no object\n'
    'Reply with JSON only: {"label": "<can|pet|carton|other>", "reason": "<short reason>"}'
)

# Ollama structured output 스키마 (format 필드)
SCHEMA = {
    'type': 'object',
    'properties': {
        'label': {'type': 'string', 'enum': list(LABELS)},
        'reason': {'type': 'string'},
    },
    'required': ['label'],
}


def project(point_cam, fx, fy, cx, cy):
    """광학 프레임(z 전방, x 오른쪽, y 아래)의 점을 픽셀로. 카메라 뒤면 None."""
    x, y, z = point_cam
    if not (z > 1e-6) or not all(map(math.isfinite, (x, y, z))):
        return None
    return fx * x / z + cx, fy * y / z + cy


def crop_box(u, v, z, f, width, height, size_m=0.25, min_px=96, max_px=400):
    """물체 크기 size_m 가 z 거리에서 차지할 정사각형 (u0, v0, u1, v1). 화면 밖이면 None."""
    side = int(min(max(f * size_m / z, min_px), max_px))
    if not (0 <= u < width and 0 <= v < height):
        return None
    u0 = int(min(max(u - side / 2, 0), max(width - side, 0)))
    v0 = int(min(max(v - side / 2, 0), max(height - side, 0)))
    return u0, v0, min(u0 + side, width), min(v0 + side, height)


def parse_answer(text):
    """모델 출력에서 라벨을 뽑는다. 실패하면 ('error', 이유)."""
    try:
        data = json.loads(text)
        label = str(data.get('label', '')).strip().lower()
        if label in LABELS:
            return label, str(data.get('reason', ''))
    except (ValueError, AttributeError):
        pass
    # JSON 이 깨졌을 때: 라벨 단어가 정확히 하나만 나오면 그것을 쓴다
    found = {w for w in re.findall(r'[a-z]+', text.lower()) if w in LABELS}
    if len(found) == 1:
        return found.pop(), 'JSON 아님, 단어로 판단'
    return 'error', '라벨을 읽을 수 없음'


def ollama_request(model, image_b64, keep_alive='10m'):
    """Ollama /api/chat 요청 본문."""
    return {
        'model': model,
        'messages': [{'role': 'user', 'content': PROMPT, 'images': [image_b64]}],
        'stream': False,
        'think': False,
        'format': SCHEMA,
        'options': {'temperature': 0},
        'keep_alive': keep_alive,
    }
