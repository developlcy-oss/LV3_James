"""시뮬레이션 전용 2D 탐지: Isaac 장면의 색칠된 물체를 HSV 색 범위로 찾는다.

실물에서는 쓰지 않는다 (sim/README.md). 출력은 실제 탐지기와 같은 /recycle/detections_2d 이므로
object_localizer 이후 경로는 실물과 같다.

color_ranges 항목: "클래스:h_lo,s_lo,v_lo,h_hi,s_hi,v_hi" (OpenCV HSV, H 0~180). 같은 클래스를 여러 번 써도 된다.
"""
import threading

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose


def parse_ranges(items):
    """["can:0,120,60,10,255,255", ...] → [(cls, lo(3), hi(3)), ...]. 형식이 틀리면 ValueError."""
    out = []
    for item in items:
        cls, _, nums = item.partition(':')
        vals = [int(v) for v in nums.split(',')]
        if not cls or len(vals) != 6:
            raise ValueError(f'color_ranges 형식 오류: {item!r}')
        out.append((cls.strip(), np.array(vals[:3], np.uint8), np.array(vals[3:], np.uint8)))
    return out


def detect(bgr, ranges, min_area):
    """[(cls, x, y, w, h, area_ratio)] — 클래스별 마스크의 외곽선 bbox."""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    masks = {}
    for cls, lo, hi in ranges:
        m = cv2.inRange(hsv, lo, hi)
        masks[cls] = m if cls not in masks else cv2.bitwise_or(masks[cls], m)
    found = []
    kernel = np.ones((3, 3), np.uint8)
    for cls, m in masks.items():
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, kernel)
        contours, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < min_area:
                continue
            x, y, w, h = cv2.boundingRect(c)
            found.append((cls, x, y, w, h, area / float(w * h)))
    return found


class SimColorDetector(Node):
    def __init__(self):
        super().__init__('sim_color_detector')
        self.ranges = parse_ranges(self.declare_parameter('color_ranges', [
            'can:0,120,60,8,255,255', 'can:172,120,60,180,255,255',
            'pet:100,120,60,125,255,255',
            'carton:20,120,80,35,255,255']).value)
        self.min_area = float(self.declare_parameter('min_area_px', 120.0).value)
        rate = float(self.declare_parameter('max_rate_hz', 5.0).value)
        self.bridge = CvBridge()
        self.latest = None
        self.lock = threading.Lock()
        self.create_subscription(Image, self.declare_parameter('image_topic', '/camera/color/image_raw').value,
                                 self.on_image, qos_profile_sensor_data)
        self.pub = self.create_publisher(Detection2DArray, '/recycle/detections_2d', 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().warning('시뮬레이션 전용 색상 탐지기입니다. 실물 로봇에서는 쓰지 마세요.')

    def on_image(self, msg):
        with self.lock:
            self.latest = msg

    def tick(self):
        with self.lock:
            msg, self.latest = self.latest, None
        if msg is None:
            return
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        out = Detection2DArray(header=msg.header)
        for cls, x, y, w, h, fill in detect(bgr, self.ranges, self.min_area):
            d = Detection2D(header=msg.header)
            d.id = f'sim_color:{cls}'
            d.bbox.center.position.x = x + w / 2.0
            d.bbox.center.position.y = y + h / 2.0
            d.bbox.size_x, d.bbox.size_y = float(w), float(h)
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = cls
            hyp.hypothesis.score = float(min(1.0, 0.5 + fill / 2))
            d.results.append(hyp)
            out.detections.append(d)
        self.pub.publish(out)  # 빈 배열도 발행 (물체가 사라졌는지 확인용)


def main():
    rclpy.init()
    node = SimColorDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
