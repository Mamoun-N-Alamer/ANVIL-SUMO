"""Simulation-only decision logic. Each call returns (linear m/s, angular rad/s, state)."""
import math

IR_NAMES = ("front", "left", "right")
EDGE_NAMES = ("front_left", "front_right", "rear_left", "rear_right")

def choose_command(ir, edge):
    """ir: distance m (inf = clear); edge: white ring detected (bool).
    Return zero if data is missing; the caller also checks freshness.
    """
    if any(k not in ir for k in IR_NAMES) or any(k not in edge for k in EDGE_NAMES):
        return 0., 0., "WAIT_SENSORS"
    if any(math.isnan(ir[k]) or ir[k] < 0 for k in IR_NAMES):
        return 0., 0., "INVALID_SENSOR"
    front = edge["front_left"] or edge["front_right"]
    back = edge["rear_left"] or edge["rear_right"]
    if front and back:
        return 0., 0., "EDGE_STOP"
    if front:
        yaw = -1.8 if edge["front_left"] else 1.8
        return -.20, yaw, "AVOID_FRONT"
    if back:
        yaw = -1.8 if edge["rear_left"] else 1.8
        return .20, yaw, "AVOID_REAR"
    if ir["front"] < .45:
        return .38, 0., "PUSH"
    if min(ir["left"], ir["right"]) < .55:
        return 0., 1.8 if ir["left"] <= ir["right"] else -1.8, "ALIGN"
    return 0.05, 1.2, "SEARCH"
