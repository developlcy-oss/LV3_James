import json

import cv2
import numpy as np
import pytest

from recycle_perception_py import vlm_core
from recycle_perception_py.sim_color_detector_node import detect, parse_ranges


def test_project_and_behind_camera():
    assert vlm_core.project((0.0, 0.0, 1.0), 500, 500, 320, 240) == (320, 240)
    u, v = vlm_core.project((0.1, -0.05, 0.5), 500, 500, 320, 240)
    assert u == pytest.approx(420) and v == pytest.approx(190)
    assert vlm_core.project((0.0, 0.0, -1.0), 500, 500, 320, 240) is None


def test_crop_box_inside_and_clamped():
    box = vlm_core.crop_box(320, 240, 1.0, 500, 640, 480, size_m=0.25)
    assert box == (257, 177, 382, 302)  # 125 px 정사각형, 시작점은 내림
    edge = vlm_core.crop_box(5, 5, 0.3, 500, 640, 480, size_m=0.25, max_px=400)
    assert edge[0] == 0 and edge[1] == 0 and edge[2] - edge[0] == edge[3] - edge[1]
    assert vlm_core.crop_box(700, 240, 1.0, 500, 640, 480) is None


def test_parse_answer():
    assert vlm_core.parse_answer('{"label": "can", "reason": "metal"}') == ('can', 'metal')
    assert vlm_core.parse_answer('{"label": "PET"}')[0] == 'pet'
    assert vlm_core.parse_answer('It is a carton.')[0] == 'carton'
    assert vlm_core.parse_answer('can or pet?')[0] == 'error'
    assert vlm_core.parse_answer('')[0] == 'error'


def test_request_body_is_json_and_has_schema():
    body = vlm_core.ollama_request('qwen3-vl:4b', 'AAAA')
    json.dumps(body)
    assert body['format']['properties']['label']['enum'] == ['can', 'pet', 'carton', 'other']
    assert body['messages'][0]['images'] == ['AAAA'] and body['stream'] is False


def test_color_detector_finds_colored_blocks():
    img = np.full((240, 320, 3), 128, np.uint8)
    cv2.rectangle(img, (20, 30), (60, 90), (0, 0, 220), -1)     # 빨강 (BGR)
    cv2.rectangle(img, (150, 100), (200, 140), (220, 80, 0), -1)  # 파랑
    cv2.rectangle(img, (250, 150), (300, 220), (0, 220, 230), -1)  # 노랑
    ranges = parse_ranges(['can:0,120,60,8,255,255', 'can:172,120,60,180,255,255',
                           'pet:100,120,60,125,255,255', 'carton:20,120,80,35,255,255'])
    found = {d[0]: d[1:5] for d in detect(img, ranges, 100)}
    assert set(found) == {'can', 'pet', 'carton'}
    assert found['can'] == (20, 30, 41, 61)


def test_parse_ranges_rejects_bad_format():
    with pytest.raises(ValueError):
        parse_ranges(['can:1,2,3'])
