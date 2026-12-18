"""Synchronize validated metric image and mask, and publish ground hypotheses."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from .common import publish_json, stamp_seconds
from .parking_math import detect_slots


class Detector(Node):
    def __init__(self):
        super().__init__("slot_detector")
        self.declare_parameter("view_m", 4.0)
        self.declare_parameter("search_width_m", [0.55, 1.10])
        self.declare_parameter("search_length_m", [0.65, 1.65])
        self.declare_parameter("max_image_age_s", 0.65)
        self.parts = {}
        self.slots = self.create_publisher(String, "slots/detected", 5)
        self.preview_slots = self.create_publisher(String, "slots/preview_px", 2)
        self.create_subscription(CompressedImage, "bev/preview/compressed", self.on_preview, 2)
        self.create_subscription(Image, "bev/metric", lambda x: self.receive("image", x), 4)
        self.create_subscription(Image, "bev/valid_mask", lambda x: self.receive("mask", x), 4)

    def hypothesis(self, image, mask):
        return detect_slots(image, mask, self.get_parameter("view_m").value,
                            self.get_parameter("search_width_m").value,
                            self.get_parameter("search_length_m").value)

    def on_preview(self, msg):
        try:
            image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        except cv2.error:
            return
        if image is None or image.shape != (600, 600, 3):
            return
        # Pixel-only overlay. This mask excludes dark workbench filler and is
        # deliberately not a geometrical validity or coverage mask.
        screen_mask = np.uint8(np.max(image, axis=2) > 70) * 255
        scale = image.shape[0] / self.get_parameter("view_m").value
        center = image.shape[0] / 2
        publish_json(self.preview_slots, {
            "stamp": stamp_seconds(msg.header.stamp), "image_size": [600, 600], "metric": False,
            "slots": [{"corners_px": [[round(center-y*scale, 1), round(center-x*scale, 1)]
                                       for x, y in slot.corners]}
                      for slot in self.hypothesis(image, screen_mask)],
        })

    def receive(self, kind, msg):
        stamp = stamp_seconds(msg.header.stamp)
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        if not 0 <= age <= self.get_parameter("max_image_age_s").value:
            return
        if msg.header.frame_id != "base_footprint":
            return
        expected = "bgr8" if kind == "image" else "mono8"
        pixels = 3 if kind == "image" else 1
        if (msg.encoding != expected or msg.width != 600 or msg.height != 600
                or msg.step != msg.width*pixels or len(msg.data) != msg.step*msg.height):
            return
        shape = (msg.height, msg.width, 3) if pixels == 3 else (msg.height, msg.width)
        stamp_ns = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        pair = self.parts.setdefault(stamp_ns, {})
        pair[kind] = np.frombuffer(msg.data, np.uint8).reshape(shape)
        self.parts = {t: self.parts[t] for t in sorted(self.parts)[-6:]}
        if len(pair) != 2:
            return
        self.parts.pop(stamp_ns, None)
        result = self.hypothesis(pair["image"], pair["mask"])
        publish_json(self.slots, {
            "stamp": stamp, "stamp_ns": stamp_ns, "frame_id": "base_footprint",
            "slots": [{"entrance": s.entrance, "end": s.end, "width": s.width,
                       "length": s.length, "yaw": s.yaw, "corners": s.corners} for s in result],
        })


def main():
    rclpy.init()
    node = Detector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
