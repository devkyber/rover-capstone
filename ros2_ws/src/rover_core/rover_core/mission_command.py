"""Validate the JSON mission contract shared by Station, the manager and the recovery selector."""
import math


def finite_coordinate(value):
    if isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if math.isfinite(number) else None


def normalize_mission_command(message, *, max_patrol_points=None):
    if not isinstance(message, dict):
        return None
    action = message.get("action")
    if action in ("explore", "home", "resume", "pause", "cancel"):
        return {"action": action}
    if action == "save_map":
        return {"action": action, "name": message.get("name")}
    if action == "goto":
        x, y = finite_coordinate(message.get("x")), finite_coordinate(message.get("y"))
        if x is None or y is None:
            return None
        command = {"action": action, "x": x, "y": y}
        if message.get("yaw") is not None:
            yaw = finite_coordinate(message["yaw"])
            if yaw is None:
                return None
            command["yaw"] = yaw
        return command
    if action == "patrol":
        points = message.get("points")
        if not isinstance(points, (list, tuple)):
            return None
        valid = []
        for point in points[:max_patrol_points]:
            if isinstance(point, (list, tuple)) and len(point) >= 2:
                x, y = finite_coordinate(point[0]), finite_coordinate(point[1])
                if x is not None and y is not None:
                    valid.append([x, y])
        if valid:
            return {"action": action, "points": valid, "loop": bool(message.get("loop", True))}
    return None
