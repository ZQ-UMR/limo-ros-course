"""Distance-based speed limits. Parameters are provisional until vehicle validation."""

import math

DEFAULT_MOTION = {
    "acceleration_mps2": 0.40,
    "deceleration_mps2": 0.50,
    "lateral_acceleration_mps2": 0.30,
    "lateral_deceleration_mps2": 0.40,
    "response_time_s": 0.30,
    "stop_buffer_m": 0.008,
}
BOUNDS = {
    "acceleration_mps2": (0.05, 0.60),
    "deceleration_mps2": (0.05, 0.80),
    "lateral_acceleration_mps2": (0.05, 0.60),
    "lateral_deceleration_mps2": (0.05, 0.80),
    "response_time_s": (0.08, 0.50),
    "stop_buffer_m": (0.004, 0.03),
}


def motion_settings(values=None):
    result = dict(DEFAULT_MOTION)
    if values is not None:
        if not isinstance(values, dict):
            raise ValueError("motion parameters must be an object")
        if set(values) - set(result):
            raise ValueError("unknown motion parameters")
        result.update(values)
    for key, (low, high) in BOUNDS.items():
        result[key] = float(result[key])
        if not math.isfinite(result[key]) or not low <= result[key] <= high:
            raise ValueError("invalid motion parameter: " + key)
    return result


def stopping_speed(distance, deceleration, response_time, buffer):
    available = max(0.0, distance - buffer)
    return max(
        0.0,
        math.sqrt((deceleration * response_time) ** 2 + 2 * deceleration * available)
        - deceleration * response_time,
    )


def ramp_vector(previous, target, dt, acceleration, deceleration):
    old = math.hypot(*previous)
    new = math.hypot(*target)
    slowing = new < old or sum(a * b for a, b in zip(previous, target)) < 0
    budget = (deceleration if slowing else acceleration) * dt
    dx, dy = target[0] - previous[0], target[1] - previous[1]
    norm = math.hypot(dx, dy)
    scale = min(1.0, budget / norm) if norm else 1.0
    return previous[0] + dx * scale, previous[1] + dy * scale
