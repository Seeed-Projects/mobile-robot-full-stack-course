"""ROS graph replay acceptance with synthetic sensors and simulated odometry."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from automatic_parking.common import stamp_seconds


class Replay(Node):
    def __init__(self):
        super().__init__("parking_synthetic_replay")
        prefix = "/automatic_parking/"
        self.create_subscription(String, prefix+"state", self.on_state, 5)
        self.create_subscription(Twist, prefix+"shadow_cmd_vel", self.on_cmd, 5)
        self.odom = self.create_publisher(Odometry, "/task/navigation/odom", qos_profile_sensor_data)
        self.cloud = self.create_publisher(PointCloud2, "/livox/lidar", qos_profile_sensor_data)
        self.sdk = self.create_publisher(String, prefix+"chassis/status", 5)
        self.bev = self.create_publisher(String, prefix+"bev/status", 5)
        self.slots = self.create_publisher(String, prefix+"slots/detected", 5)
        self.replay_clients = {name: self.create_client(Trigger, prefix+name)
                         for name in ("replay/start", "reset", "estop")}
        self.dynamic_tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.state = {}
        self.speed = self.turn = 0.0
        self.minimum_speed = 0.0
        self.previous_tick = time.monotonic()
        self.x, self.y, self.yaw = .295, 0.0, math.pi
        self.obstacle = self.drop_cloud = False
        self.clear_points = [((i+.5)*.055-.25, (j+.5)*.055, 0.)
                             for i in range(-18, 46) for j in range(-21, 22)]
        lidar = TransformStamped()
        lidar.header.stamp = self.get_clock().now().to_msg()
        lidar.header.frame_id, lidar.child_frame_id = "odom", "lidar_replay"
        lidar.transform.translation.x = .25
        lidar.transform.rotation.w = 1.
        self.static_tf.sendTransform(lidar)
        self.create_timer(.075, self.publish_inputs)

    def on_state(self, message):
        self.state = json.loads(message.data)

    def on_cmd(self, message):
        self.speed, self.turn = message.linear.x, message.angular.z
        self.minimum_speed = min(self.minimum_speed, self.speed)

    def publish_inputs(self):
        now = time.monotonic()
        dt = min(.1, now-self.previous_tick)*4
        self.previous_tick = now
        self.yaw += dt*self.turn
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        self.x += dt*self.speed*c
        self.y += dt*self.speed*s
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, "odom"
        odom.child_frame_id = "base_footprint"
        p, q = odom.pose.pose.position, odom.pose.pose.orientation
        p.x, p.y = self.x, self.y
        q.z, q.w = math.sin(self.yaw/2), math.cos(self.yaw/2)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = self.speed, self.turn
        tf = TransformStamped()
        tf.header, tf.child_frame_id = odom.header, odom.child_frame_id
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation = q
        self.dynamic_tf.sendTransform(tf)
        self.odom.publish(odom)
        if not self.drop_cloud:
            points = self.clear_points + ([(.80-.25, .10, .18)] if self.obstacle else [])
            self.cloud.publish(create_cloud_xyz32(Header(stamp=stamp, frame_id="lidar_replay"), points))
        self.sdk.publish(String(data=json.dumps({"online":True, "simulation":True, "estop":False,
                    "can_state":"up", "wheels":{side:{"online":True} for side in ("left","right")}})))
        self.bev.publish(String(data='{"metric_ready":true}'))

        def to_base(x):
            dx, dy = x-self.x, -self.y
            return (dx*c+dy*s, -dx*s+dy*c)
        self.slots.publish(String(data=json.dumps({"stamp":stamp_seconds(stamp), "stamp_ns":stamp.sec*1000000000+stamp.nanosec,
            "frame_id":"base_footprint", "slots":[{"entrance":to_base(.60), "end":to_base(1.35), "width":.86}]})))

    def until(self, condition, seconds=8):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.08)
            if condition():
                return
        raise AssertionError(f"condition timed out with state={self.state}, pose={(self.x, self.y, self.yaw)}")

    def trigger(self, endpoint):
        client = self.replay_clients[endpoint]
        self.until(client.service_is_ready)
        future = client.call_async(Trigger.Request())
        self.until(future.done)
        return future.result()


def main():
    rclpy.init()
    replay = Replay()
    try:
        ready = lambda: replay.state.get("phase")=="ready" and replay.state.get("blockers")==[]
        stopped = lambda: replay.state.get("phase")=="stopped" and replay.speed==replay.turn==0.
        replay.until(ready)
        assert replay.trigger("replay/start").success
        assert not replay.trigger("replay/start").success
        replay.until(lambda: replay.speed < -.01)
        replay.obstacle = True
        replay.until(stopped)
        print("PASS: synthetic obstacle produced a latched stop and zero shadow output", flush=True)
        replay.obstacle = False
        assert not replay.trigger("replay/start").success
        assert replay.trigger("reset").success
        replay.until(ready)
        assert replay.trigger("replay/start").success
        replay.until(lambda: replay.speed < -.01)
        replay.drop_cloud = True
        replay.until(stopped)
        assert any(x in replay.state["fault"] for x in ("cloud_unavailable", "vision_lidar_skew")), replay.state
        replay.until(lambda: "cloud_unavailable" in replay.state.get("blockers", []))
        print("PASS: stale cloud stopped replay", flush=True)
        replay.drop_cloud = False
        assert replay.trigger("reset").success
        replay.until(ready)
        assert replay.trigger("replay/start").success
        replay.until(lambda: replay.speed < -.01)
        assert replay.trigger("estop").success
        replay.until(lambda: stopped() and replay.state.get("estop_latched") is True)
        assert not replay.trigger("replay/start").success
        assert replay.trigger("reset").success
        replay.until(ready)
        assert replay.speed == replay.turn == 0.
        print("PASS: replay E-stop during motion latched, stopped, and required a new start", flush=True)
        assert replay.trigger("replay/start").success
        replay.until(lambda: replay.state.get("phase")=="complete" and replay.speed==replay.turn==0., 16)
        assert abs(replay.x-1.045) < .06
        print(f"PASS: simulated reverse and final footprint/stop check, x={replay.x:.3f} m, "
              f"minimum shadow speed={replay.minimum_speed:.3f} m/s", flush=True)
    finally:
        replay.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
