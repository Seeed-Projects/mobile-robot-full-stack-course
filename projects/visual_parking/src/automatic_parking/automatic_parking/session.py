"""Validate the local BEV source without importing ROS."""
from urllib.parse import urlsplit

ROLES = {"front_left", "front_right", "rear_left", "rear_right"}


def local_http(value):
    parts = urlsplit(value)
    if (parts.scheme != "http" or parts.hostname != "127.0.0.1" or not parts.port
            or parts.username or parts.password or parts.path or parts.query or parts.fragment):
        raise ValueError("HTTP origin must be http://127.0.0.1:<port>")
    return value


def cameras_fresh(status, max_age):
    cameras = status.get("cameras", {})
    return (
        set(cameras) == ROLES and all(
            info.get("online") is True and isinstance(info.get("serial"), int)
            and info["serial"] > 0 and isinstance(info.get("age"), (int, float))
            and 0 <= info["age"] <= max_age
            for info in cameras.values()
        )
    )


def same_verified_session(before, after, max_age):
    return (
        before.get("accepted") is True and after.get("accepted") is True
        and isinstance(before.get("id"), str) and bool(before["id"])
        and isinstance(before.get("revision"), int)
        and all(before.get(k) == after.get(k) for k in ("id", "revision", "layout"))
        and cameras_fresh(before, max_age) and cameras_fresh(after, max_age)
        and all(after["cameras"][r]["serial"] >= before["cameras"][r]["serial"] for r in ROLES)
    )
