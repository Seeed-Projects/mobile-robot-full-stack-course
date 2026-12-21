"""Read-only HTTP clients for the installed workbench and DM-H65 SDK."""
import json
import ipaddress
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor
from urllib.request import build_opener, ProxyHandler, HTTPRedirectHandler

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String

from .common import publish_json

from .session import ROLES, local_http, same_verified_session


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class Adapter(Node):
    def __init__(self):
        super().__init__("bev_adapter")
        self.declare_parameter("workbench", "http://127.0.0.1:18090")
        self.declare_parameter("sdk", "http://127.0.0.1:8765")
        self.declare_parameter("max_camera_age_s", 0.30)
        self.declare_parameter("max_poll_latency_s", 0.65)
        self.declare_parameter("metric_source_approved", False)
        self.workbench = local_http(self.get_parameter("workbench").value)
        self.primary_workbench = self.workbench
        self.discovery_at = 0.0
        self.sdk = local_http(self.get_parameter("sdk").value)
        self.approved = self.get_parameter("metric_source_approved").value
        self.age = self.get_parameter("max_camera_age_s").value
        self.max_latency = self.get_parameter("max_poll_latency_s").value
        self.opener = build_opener(ProxyHandler({}), NoRedirect())
        self.pool = ThreadPoolExecutor(max_workers=2)
        self.jobs = {}
        self.preview = self.create_publisher(CompressedImage, "bev/preview/compressed", 2)
        self.metric = self.create_publisher(Image, "bev/metric", 2)
        self.valid = self.create_publisher(Image, "bev/valid_mask", 2)
        self.health = self.create_publisher(String, "bev/status", 5)
        self.chassis = self.create_publisher(String, "chassis/status", 5)
        self.create_timer(.25, lambda: self.poll("bev", self.get_bev, self.consume_bev, self.health))
        self.create_timer(.10, lambda: self.poll("sdk", self.get_sdk, self.consume_sdk, self.chassis))

    def fetch(self, origin, path, max_bytes=2_500_000):
        with self.opener.open(origin + path, timeout=0.6) as response:
            body = response.read(max_bytes + 1)
        if not body or len(body) > max_bytes:
            raise ValueError("invalid or oversized HTTP response")
        return body

    def get_bev(self):
        started = time.monotonic()
        try:
            before = json.loads(self.fetch(self.workbench, "/api/status"))
        except (OSError, ValueError):
            if started < self.discovery_at:
                raise
            self.discovery_at = started + 3.0
            # The existing workbench also binds the board's physical LAN IPs.
            result = subprocess.run(["ip", "-j", "-4", "addr", "show", "up"],
                                    capture_output=True, timeout=1, check=False)
            origins = [self.primary_workbench, "http://127.0.0.1:8090"]
            for device in json.loads(result.stdout or b"[]"):
                if device["ifname"] in ("eno1", "wlP1p1s0"):
                    for addr in device["addr_info"]:
                        ip = ipaddress.IPv4Address(addr["local"])
                        origins.append(f"http://{ip}:8090")
            for origin in dict.fromkeys(origins):
                try:
                    status = json.loads(self.fetch(origin, "/api/status"))
                    if set(status.get("cameras", {})) == ROLES:
                        self.workbench, before = origin, status
                        break
                except (OSError, ValueError):
                    continue
            else:
                raise ValueError("no local four-camera workbench")
        preview = self.fetch(self.workbench, "/api/bev?mode=edge_preview&format=jpeg")
        packet = {"preview": preview, "before": before, "metric": None}
        if not self.approved or before.get("accepted") is not True:
            return packet
        blend = self.fetch(self.workbench, "/api/bev?mode=blend")
        mask = self.fetch(self.workbench, "/api/bev?mode=mask")
        after = json.loads(self.fetch(self.workbench, "/api/status"))
        if not same_verified_session(before, after, self.age):
            return packet
        color = cv2.imdecode(np.frombuffer(blend, dtype=np.uint8), cv2.IMREAD_COLOR)
        regions = cv2.imdecode(np.frombuffer(mask, dtype=np.uint8), cv2.IMREAD_COLOR)
        if color is None or regions is None or color.shape != (600, 600, 3) or regions.shape != color.shape:
            raise ValueError("unexpected workbench raster")
        valid = np.all(regions == np.array([147, 191, 91], dtype=np.uint8), axis=2)
        if valid.any() and time.monotonic() - started <= self.max_latency:
            packet["metric"] = color, valid.astype(np.uint8) * 255
        return packet

    def get_sdk(self):
        state = json.loads(self.fetch(self.sdk, "/api/state", 100_000))
        drive = state.get("drive", {})
        motors = state.get("motors", {})
        return {
            "online": state.get("service_online") is True,
            "simulation": state.get("simulation"),
            "control_mode": state.get("control_mode"),
            "can_state": state.get("can_state"),
            "enabled": drive.get("enabled"),
            "estop": drive.get("emergency_stop"),
            "ros2": state.get("ros2"),
            "odometry": {k: value for k, value in (state.get("wheel_odometry") or {}).items()
                         if k in ("fresh", "seq", "stream", "stamp", "x", "y", "yaw", "stationary_s")},
            "wheels": {side: {k: value.get(k) for k in ("online", "velocity_rad_s", "bus_voltage_v")}
                       for side, value in motors.items() if side in ("left", "right")},
        }

    def consume_sdk(self, payload):
        publish_json(self.chassis, payload)

    def poll(self, key, fetch, consume, publisher):
        job = self.jobs.get(key)
        if job is not None and not job.done():
            return
        if job is not None:
            try:
                consume(job.result())
            except (OSError, ValueError, TypeError, KeyError, cv2.error) as exc:
                publish_json(publisher, {"online": False, "metric_ready": False, "error": str(exc)[:160]})
        self.jobs[key] = self.pool.submit(fetch)

    def consume_bev(self, packet):
        stamp = self.get_clock().now().to_msg()
        preview = CompressedImage(format="jpeg", data=packet["preview"])
        preview.header.stamp = stamp
        self.preview.publish(preview)
        state = packet["before"]
        publish_json(self.health, {
            "online": True, "accepted": state.get("accepted") is True,
            "metric_ready": packet["metric"] is not None,
            "cameras": state.get("cameras", {}), "revision": state.get("revision"),
            "unobserved_pct": state.get("unobserved"), "preview_coverage_pct": state.get("preview_coverage_pct"),
        })
        if packet["metric"] is None:
            return
        color, valid = packet["metric"]
        for raster, encoding, pub in ((color, "bgr8", self.metric), (valid, "mono8", self.valid)):
            row_bytes = raster.shape[1] * (3 if encoding == "bgr8" else 1)
            msg = Image(height=raster.shape[0], width=raster.shape[1],
                        encoding=encoding, step=row_bytes, data=raster.tobytes())
            msg.header.frame_id = "base_footprint"
            msg.header.stamp = stamp
            pub.publish(msg)


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pool.shutdown(wait=True, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
