"""Local wheel pose with MID-360 gyro aiding and a stationary gravity check."""
import json
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .common import publish_json, stamp_seconds
from .parking_math import wrap


def rotate_vector(values, q):
    vector = np.array([q.x, q.y, q.z])
    cross = 2 * np.cross(vector, values)
    return values + q.w * cross + np.cross(vector, cross)


class ParkingPose(Node):
    def __init__(self):
        super().__init__("parking_pose")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.create_subscription(Imu, "/livox/imu", self.on_imu, qos_profile_sensor_data)
        self.create_subscription(String, "chassis/status", self.on_wheels, 5)
        self.pose = self.create_publisher(Odometry, "odom", qos_profile_sensor_data)
        self.status = self.create_publisher(String, "pose/status", 5)
        self.create_timer(.20, self.report)
        self.wheel_time = 0.
        self.imu_time = 0.
        self.imu_stamp = 0.
        self.key = None
        self.xyz_yaw = None
        self.wheel_sample = None
        self.yaw = None
        self.gravity = None
        self.gravity_time = 0.
        self.stationary = False
        self.bias = None

    def imu_fresh(self, now):
        return now - self.imu_time < .25

    def on_imu(self, msg):
        now = time.monotonic()
        stamp = stamp_seconds(msg.header.stamp)
        age = self.get_clock().now().nanoseconds / 1e9 - stamp
        if not msg.header.frame_id or not -.03 <= age <= .35:
            return
        try:
            q = self.tf.lookup_transform("base_footprint", msg.header.frame_id,
                                         Time.from_msg(msg.header.stamp)).transform.rotation
        except TransformException:
            return
        angular = rotate_vector(np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z]), q)
        accel = rotate_vector(np.array([msg.linear_acceleration.x, msg.linear_acceleration.y,
                                        msg.linear_acceleration.z]), q)
        if not np.isfinite(angular).all() or not np.isfinite(accel).all():
            return
        dt = stamp - self.imu_stamp
        if dt <= 0:
            return
        self.imu_stamp, self.imu_time = stamp, now
        if self.stationary and now - self.wheel_time < .6:
            norm = np.linalg.norm(accel)
            if norm > 0 and np.linalg.norm(angular) < .10:
                unit = accel / norm
                self.gravity = unit if self.gravity is None else .97 * self.gravity + .03 * unit
                self.gravity_time = now
                vertical_rate = float(angular @ (self.gravity / np.linalg.norm(self.gravity)))
                self.bias = vertical_rate if self.bias is None else self.bias + .02 * (vertical_rate - self.bias)
        elif self.yaw is not None and self.bias is not None and now - self.wheel_time < .6 and dt <= .08:
            vertical_rate = float(angular @ (self.gravity / np.linalg.norm(self.gravity)))
            self.yaw = wrap(self.yaw + (vertical_rate - self.bias) * dt)

    def on_wheels(self, msg):
        try:
            packet = json.loads(msg.data)
            odom = packet.get("odometry", {})
            key = (odom["stream"], int(odom["seq"]))
            x, y, heading, still_s, stamp = (float(odom[k]) for k in ("x", "y", "yaw", "stationary_s", "stamp"))
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
            return
        if packet.get("online") is not True or odom.get("fresh") is not True:
            self.wheel_time = 0.
            return
        if key == self.key or not all(map(math.isfinite, (x, y, heading, still_s, stamp))):
            return
        now = time.monotonic()
        age = now - stamp
        if not -.02 <= age < .35:
            return
        self.stationary = still_s >= .8
        reset = self.key is None or key[0] != self.key[0] or key[1] <= self.key[1] or now-self.wheel_time >= .6
        if reset or self.stationary or not self.imu_fresh(now) or self.bias is None:
            self.yaw = heading
        else:
            self.yaw = wrap(self.yaw + .20 * wrap(heading - self.yaw))
        previous = self.wheel_sample
        self.wheel_sample = (x, y, heading, stamp)
        self.xyz_yaw = (x, y, heading)
        self.key, self.wheel_time = key, now
        if previous is None or reset or not .001 < stamp-previous[3] < .65:
            return
        dt = stamp - previous[3]
        linear = ((x-previous[0])*math.cos(heading) + (y-previous[1])*math.sin(heading)) / dt
        angular = wrap(heading-previous[2]) / dt
        msg = Odometry()
        stamp_ns = self.get_clock().now().nanoseconds-int(age*1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.header.frame_id = "parking_odom"
        msg.child_frame_id = "base_footprint"
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(self.yaw / 2)
        msg.pose.pose.orientation.w = math.cos(self.yaw / 2)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = linear, angular
        for index in (0, 7, 14, 21, 28, 35):
            msg.pose.covariance[index] = 1e6  # No field-validated covariance yet.
            msg.twist.covariance[index] = 1e6
        self.pose.publish(msg)

    def report(self):
        now = time.monotonic()
        wheel_fresh = self.xyz_yaw is not None and now-self.wheel_time < .6
        aiding = self.imu_fresh(now) and self.bias is not None
        tilt = None
        if wheel_fresh and self.stationary and self.gravity is not None and now-self.gravity_time < .5:
            gx, gy, gz = self.gravity
            tilt = [math.degrees(math.atan2(gy, gz)), math.degrees(math.atan2(-gx, math.hypot(gy, gz)))]
        publish_json(self.status, {"wheel_fresh": wheel_fresh, "imu_fresh": self.imu_fresh(now),
                                  "gyro_aiding_ready": aiding, "stationary": wheel_fresh and self.stationary,
                                  "yaw_deg": math.degrees(self.yaw) if wheel_fresh else None,
                                  "wheel_yaw_deg": math.degrees(self.xyz_yaw[2]) if wheel_fresh else None,
                                  "tilt_roll_pitch_deg": tilt, "pose_source": "local_wheel_gyro" if aiding else "local_wheel"})


def main():
    rclpy.init()
    node = ParkingPose()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
