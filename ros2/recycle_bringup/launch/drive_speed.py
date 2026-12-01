"""config/drive_speed.yaml 읽기 (launch 파일 공용, launch 파일이 아님).

주행 속도를 한 파일에서 정하고 Safety Gate · Nav2 · mission 이 같은 값을 쓰게 한다.
하드웨어 상한(TurtleBot3 Waffle diff_drive 0.26 m/s, 1.82 rad/s)을 넘거나 Nav2 가 Gate 보다 빠르면 시작을 거부한다.
"""
from pathlib import Path

import yaml

HW_MAX_LINEAR = 0.26    # m/s   upstream diff_drive 상한
HW_MAX_ANGULAR = 1.82   # rad/s
KEYS = ('max_linear', 'max_angular', 'max_linear_accel', 'max_angular_accel', 'nav_angular_accel',
        'precise_linear', 'precise_angular', 'carry_scale')


def default_path():
    from ament_index_python.packages import get_package_share_directory
    return str(Path(get_package_share_directory('recycle_bringup')) / 'config/drive_speed.yaml')


def load(path=None):
    """dict(KEYS → float). 값이 빠졌거나 범위를 벗어나면 ValueError."""
    path = path or default_path()
    data = (yaml.safe_load(Path(path).read_text()) or {}).get('drive_speed') or {}
    missing = [k for k in KEYS if k not in data]
    if missing:
        raise ValueError(f'{path}: drive_speed 에 {missing} 없음')
    s = {k: float(data[k]) for k in KEYS}
    checks = [
        (0 < s['max_linear'] <= HW_MAX_LINEAR, f'max_linear 는 (0, {HW_MAX_LINEAR}]'),
        (0 < s['max_angular'] <= HW_MAX_ANGULAR, f'max_angular 는 (0, {HW_MAX_ANGULAR}]'),
        (0 < s['precise_linear'] <= s['max_linear'], 'precise_linear 는 (0, max_linear]'),
        (0 < s['precise_angular'] <= s['max_angular'], 'precise_angular 는 (0, max_angular]'),
        (s['max_linear_accel'] > 0 and s['max_angular_accel'] > 0, '가속은 > 0'),
        (0 < s['nav_angular_accel'] <= s['max_angular_accel'], 'nav_angular_accel 는 (0, max_angular_accel]'),
        (0 < s['carry_scale'] <= 1, 'carry_scale 는 (0, 1]'),
    ]
    bad = [msg for ok, msg in checks if not ok]
    if bad:
        raise ValueError(f'{path}: ' + ', '.join(bad))
    return s
