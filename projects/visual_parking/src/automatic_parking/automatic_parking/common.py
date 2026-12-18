import json
import math

from std_msgs.msg import String


def publish_json(publisher, data):
    publisher.publish(String(data=json.dumps(data, allow_nan=False, separators=(",", ":"))))


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def yaw_of(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
