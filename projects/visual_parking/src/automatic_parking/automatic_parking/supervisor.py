"""Fail-closed planning supervisor. Its sole velocity output is a replay topic."""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .common import publish_json, stamp_seconds, yaw_of
from .controller import Tracker, pose_is_inside
from .parking_math import EvidenceGrid, Slot, parking_path, rectangular_samples, swept_state, wrap


def transform_points(xyz, transform):
    q, a = transform.rotation, transform.translation
    vector = np.array([q.x, q.y, q.z])
    cross = 2*np.cross(vector, xyz)
    return xyz + q.w*cross + np.cross(vector, cross) + [a.x, a.y, a.z]


class Supervisor(Node):
    def __init__(self):
        super().__init__("parking_supervisor")
        defaults = {
            "cloud_topic": "/livox/lidar", "odom_topic": "/task/navigation/odom",
            "odom_frame": "odom", "base_frame": "base_footprint",
            "cloud_age_s": 0.40, "odom_age_s": 0.35, "bev_age_s": 0.90,
            "sdk_age_s": 1.0, "geometry_verified": False, "replay_execution": False,
            "internal_odom_tf": False,
            "body_length_m": 0.49, "body_width_m": 0.49, "body_height_m": 0.26, "clearance_m": 0.06,
            "cell_m": 0.055, "ground_tolerance_m": 0.035,
            "obstacle_min_z_m": 0.036, "obstacle_max_z_m": 0.65,
            "max_task_s": 60.0, "max_vision_lidar_skew_s": 0.28,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = {k: self.get_parameter(k).value for k in defaults}
        if (not self.p["cloud_topic"].startswith("/") or not self.p["odom_topic"].startswith("/")
                or self.p["cell_m"] <= 0 or not 0 < self.p["ground_tolerance_m"] < self.p["obstacle_min_z_m"]
                or self.p["obstacle_min_z_m"] >= self.p["obstacle_max_z_m"]):
            raise ValueError("invalid cloud, odometry or evidence parameters")
        self.latest = {}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(String, "bev/status", lambda m: self.on_json("bev", m), 5)
        self.create_subscription(String, "chassis/status", lambda m: self.on_json("sdk", m), 5)
        self.create_subscription(String, "slots/detected", lambda m: self.on_json("slots", m), 5)
        self.create_subscription(Odometry, self.p["odom_topic"], self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.p["cloud_topic"], lambda m: self.remember("cloud", m), qos_profile_sensor_data)
        self.state = self.create_publisher(String, "state", 5)
        self.slots_pub = self.create_publisher(String, "slots/occupancy", 5)
        self.path_pub = self.create_publisher(Path, "trajectory", 3)
        self.prepark_pub = self.create_publisher(PoseStamped, "prepark_pose", 3)
        self.velocity = self.create_publisher(Twist, "shadow_cmd_vel", 1)
        self.create_service(Trigger, "replay/start", self.start)
        self.create_service(Trigger, "stop", self.stop)
        self.create_service(Trigger, "estop", self.estop)
        self.create_service(Trigger, "reset", self.reset)
        self.latched = False
        self.phase = "idle"
        self.active = None
        self.planned = None
        self.running_since = 0.0
        self.fault = ""
        self.cloud_stamp = None
        self.grid = None
        self.create_timer(0.20, self.tick)

    def remember(self, key, msg):
        self.latest[key] = (time.monotonic(), msg)

    def on_odom(self, msg):
        if self.p["internal_odom_tf"]:
            if (msg.header.frame_id != self.p["odom_frame"] or msg.child_frame_id != self.p["base_frame"]
                    or not self.is_current(stamp_seconds(msg.header.stamp), self.p["odom_age_s"])):
                return
            pose = msg.pose.pose
            edge = TransformStamped(header=msg.header, child_frame_id=msg.child_frame_id)
            edge.transform.translation.x, edge.transform.translation.y, edge.transform.translation.z = (
                pose.position.x, pose.position.y, pose.position.z)
            edge.transform.rotation = pose.orientation
            # Private to this planning buffer; never change the navigation TF tree.
            self.tf.set_transform(edge, "parking_odometry")
        self.remember("odom", msg)

    def on_json(self, key, msg):
        try:
            parsed = json.loads(msg.data)
            if isinstance(parsed, dict):
                self.remember(key, parsed)
        except (ValueError, TypeError):
            self.latest.pop(key, None)

    def fresh(self, key, age):
        arrival, msg = self.latest.get(key, (0, None))
        return msg if time.monotonic()-arrival <= age else None

    def is_current(self, stamp, limit):
        now = self.get_clock().now().nanoseconds/1e9
        return stamp > 0 and -0.015 <= now-stamp <= limit

    def lookup(self, source, stamp):
        if not source:
            raise ValueError("empty source frame")
        return self.tf.lookup_transform(self.p["odom_frame"], source, stamp).transform

    def gather(self):
        reasons = []
        bev = self.fresh("bev", self.p["bev_age_s"])
        sdk = self.fresh("sdk", self.p["sdk_age_s"])
        odom = self.fresh("odom", self.p["odom_age_s"])
        cloud = self.fresh("cloud", self.p["cloud_age_s"])
        slots = self.fresh("slots", self.p["bev_age_s"])
        if not bev or bev.get("metric_ready") is not True:
            reasons.append("metric_bev_unavailable")
        if not self.p["geometry_verified"]:
            reasons.append("vehicle_geometry_unverified")
        if not sdk or sdk.get("online") is not True:
            reasons.append("sdk_feedback_unavailable")
        elif sdk.get("estop") is not False:
            reasons.append("sdk_estop_active")
        elif (sdk.get("can_state") != "up" or not isinstance(sdk.get("wheels"), dict)
              or any(sdk["wheels"].get(side, {}).get("online") is not True for side in ("left", "right"))):
            reasons.append("wheel_feedback_unavailable")
        if cloud is None or not self.is_current(stamp_seconds(cloud.header.stamp), self.p["cloud_age_s"]):
            reasons.append("cloud_unavailable")
        if (odom is None or not self.is_current(stamp_seconds(odom.header.stamp), self.p["odom_age_s"])
                or odom.header.frame_id != self.p["odom_frame"] or odom.child_frame_id != self.p["base_frame"]):
            reasons.append("odometry_unavailable")
        if self.latched:
            reasons.append("parking_estop_latched")
        if not self.p["replay_execution"]:
            reasons.append("execution_disabled")
        elif not sdk or sdk.get("simulation") is not True:
            reasons.append("replay_requires_simulated_chassis")
        return reasons, cloud, odom, slots

    def geometry(self, cloud, odom, slots):
        cstamp = stamp_seconds(cloud.header.stamp)
        sstamp_ns = int(slots["stamp_ns"])
        sstamp = sstamp_ns / 1e9
        if not self.is_current(sstamp, self.p["bev_age_s"]):
            raise ValueError("slot_timestamp_invalid")
        if abs(sstamp-cstamp) > self.p["max_vision_lidar_skew_s"]:
            raise ValueError("vision_lidar_skew")
        if slots["frame_id"] != self.p["base_frame"]:
            raise ValueError("slot frame mismatch")
        pos = odom.pose.pose.position
        pose = (pos.x, pos.y, yaw_of(odom.pose.pose.orientation))
        if not all(map(math.isfinite, (*pose, pos.z))):
            raise ValueError("nonfinite odometry")
        if self.cloud_stamp != cstamp:
            tf = self.lookup(cloud.header.frame_id, Time.from_msg(cloud.header.stamp))
            records = point_cloud2.read_points(cloud, field_names=("x", "y", "z"), skip_nans=True)
            data = np.column_stack([records[k] for k in ("x", "y", "z")])
            if not len(data):
                raise ValueError("empty lidar return")
            xyz = transform_points(data, tf)
            xyz[:, 2] -= pos.z
            self.grid = EvidenceGrid(xyz, self.p["cell_m"], self.p["ground_tolerance_m"],
                                     self.p["obstacle_min_z_m"], self.p["obstacle_max_z_m"])
            self.cloud_stamp = cstamp
        tf = self.lookup(slots["frame_id"], Time(nanoseconds=sstamp_ns))
        ground = []
        for candidate in slots["slots"][:6]:
            e, b = candidate["entrance"], candidate["end"]
            points = transform_points(np.array([[*e, 0], [*b, 0]], dtype=float), tf)
            width = float(candidate["width"])
            slot = Slot(tuple(points[0, :2]), tuple(points[1, :2]), width)
            if (np.isfinite(points).all() and math.isfinite(width)
                    and 0.1 < width < 3.0 and 0.1 < slot.length < 4.0):
                ground.append(slot)
        return pose, ground

    def select(self, pose, slots):
        body_l, body_w, clearance = self.dimensions()
        entries = []
        options = []
        for slot in slots:
            region = rectangular_samples(slot.at(slot.length/2), slot.yaw, slot.length,
                                         slot.width, self.grid.cell/2)
            occupied = self.grid.classify(region)
            route = parking_path(slot, pose, body_l, body_w, clearance, self.grid.cell/2)
            sweep = swept_state(self.grid, route, body_l, body_w, clearance)
            entries.append({"frame_id": self.p["odom_frame"], "corners": slot.corners,
                            "entrance": slot.entrance, "occupancy": occupied, "swept_path": sweep})
            if occupied == sweep == "free":
                options.append((slot, route))
        if options:
            options.sort(key=lambda option: len(option[1]))
        return entries, options[0] if options else None

    def dimensions(self):
        return (self.p["body_length_m"], self.p["body_width_m"], self.p["clearance_m"])

    def tick(self):
        reasons, cloud, odom, slots = self.gather()
        entries, path = [], None
        self.planned = None
        pose = None
        if (slots and cloud is not None and odom is not None and
                not {"metric_bev_unavailable", "cloud_unavailable", "odometry_unavailable"} & set(reasons)):
            try:
                pose, ground = self.geometry(cloud, odom, slots)
                entries, self.planned = self.select(pose, ground)
                if self.planned:
                    path = self.planned[1]
            except TransformException as exc:
                reasons.append("tf_unavailable")
                self.get_logger().debug(str(exc))
            except (ValueError, TypeError, KeyError, AssertionError) as exc:
                known = {"vision_lidar_skew", "slot_timestamp_invalid"}
                reasons.append(str(exc) if str(exc) in known else "fusion_unavailable")
                self.get_logger().debug(str(exc))
        if self.planned is None:
            reasons.append("no_verified_slot_and_path")
        velocity = Twist()
        if self.active:
            slot, tracker = self.active
            body_l, body_w, clearance = self.dimensions()
            current_slot = self.planned[0] if self.planned else None
            if (current_slot is None or math.dist(slot.entrance, current_slot.entrance) > 0.16
                    or abs(wrap(slot.yaw-current_slot.yaw)) > 0.22):
                reasons.append("selected_slot_lost")
            if time.monotonic()-self.running_since > self.p["max_task_s"]:
                reasons.append("execution_timeout")
            if not reasons:
                current_footprint = rectangular_samples(pose[:2], pose[2],
                    body_l+2*clearance, body_w+2*clearance, self.grid.cell/2)
                if self.grid.classify(current_footprint) != "free" or (
                    swept_state(self.grid, tracker.route, body_l, body_w, clearance) != "free"
                ):
                    reasons.append("path_no_longer_clear")
            if reasons:
                self.abort(", ".join(reasons))
            else:
                velocity.linear.x, velocity.angular.z, self.phase = tracker.update(pose)
                path = tracker.route
                if self.phase == "verify":
                    twist = odom.twist.twist
                    stopped = abs(twist.linear.x) <= 0.015 and abs(twist.angular.z) <= 0.035
                    within = pose_is_inside(slot, pose, body_l, body_w, 0.11)
                    if not within:
                        self.abort("final_pose_outside_slot")
                    elif stopped:
                        self.active = None
                        self.phase = "complete"
        elif self.phase in ("idle", "search", "ready"):
            self.phase = "ready" if self.planned is not None else "search"
        self.velocity.publish(velocity)
        publish_json(self.state, {"phase": self.phase, "blockers": reasons, "fault": self.fault,
                                   "control_owner": "replay" if self.active else None,
                                   "estop_latched": self.latched, "output": "shadow_only"})
        publish_json(self.slots_pub, {"frame_id": self.p["odom_frame"], "slots": entries})
        self.publish_path(path or [])

    def publish_path(self, route):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = self.p["odom_frame"]
        for x, y, a, _ in route:
            p = PoseStamped()
            p.header = path.header
            p.pose.position.x, p.pose.position.y = float(x), float(y)
            p.pose.orientation.z, p.pose.orientation.w = math.sin(a/2), math.cos(a/2)
            path.poses.append(p)
        self.path_pub.publish(path)
        align = [pose for pose, state in zip(path.poses, route) if state[3] == "align"]
        if align:
            self.prepark_pub.publish(align[-1])

    def abort(self, reason):
        self.active = None
        self.planned = None
        self.fault = reason
        self.phase = "stopped"
        self.velocity.publish(Twist())

    def start(self, _request, response):
        reasons, _, _, _ = self.gather()
        if (self.active is not None or self.phase in ("stopped", "complete") or reasons or self.planned is None):
            response.message = ", ".join(reasons) or "reset or a verified plan is required"
            return response
        slot, route = self.planned
        self.active = (slot, Tracker(route))
        self.running_since = time.monotonic()
        self.phase = "approach"
        response.success, response.message = True, "isolated replay trajectory started"
        return response

    def stop(self, _request, response):
        self.abort("stop requested")
        response.success, response.message = True, "shadow output stopped"
        return response

    def estop(self, _request, response):
        self.latched = True
        return self.stop(_request, response)

    def reset(self, _request, response):
        if self.active is not None:
            response.message = "stop the current replay first"
            return response
        self.latched, self.fault, self.phase = False, "", "idle"
        response.success, response.message = True, "reset; issue a separate start to run again"
        return response


def main():
    rclpy.init()
    node = Supervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
