"""Ordinary-wheel differential control: body lateral command is always zero."""

import math
from speed_profile import motion_settings, stopping_speed, ramp_vector


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, a, b):
    return max(a, min(b, x))


class Controller:
    def __init__(self, config, count=3, speed=0.2):
        self.legs = config["segments"]
        self.count = count
        self.meta = config["meta"]
        self.motion = motion_settings()
        self.speeds = [float(s.get("speed_mps", speed)) for s in self.legs]
        if not 1 <= count <= len(self.legs):
            raise ValueError("invalid count")
        if any(not math.isfinite(s) or not 0.02 <= s <= 1.0 for s in self.speeds):
            raise ValueError("invalid speed")
        self.heading_trim_deg = float(self.meta.get("straight_trim_deg", 0.0))
        if (
            not math.isfinite(self.heading_trim_deg)
            or not -5 <= self.heading_trim_deg <= 5
        ):
            raise ValueError("invalid heading trim")
        self.lane_warnings = []
        self.index = 0
        self.state = "turning"
        self.debug = {}
        self.hold = None
        self.previous = (0.0, 0.0)
        self.last_t = None
        self.turn_anchor = None

    def unit(self, i):
        a, b = self.legs[i]["start"], self.legs[i]["end"]
        n = math.hypot(b[0] - a[0], b[1] - a[1])
        if n < 0.03:
            raise ValueError("short leg")
        return ((b[0] - a[0]) / n, (b[1] - a[1]) / n)

    def step(self, x, y, psi, t, stationary=False, measured_body_velocity=None):
        if not all(math.isfinite(v) for v in [x, y, psi, t]):
            raise RuntimeError("nonfinite pose")
        if self.state == "done":
            return 0.0, 0.0, 0.0
        dt = 0.04 if self.last_t is None else t - self.last_t
        self.last_t = t
        if not 0 < dt < 0.25:
            raise RuntimeError("control timing gap")
        u = self.unit(self.index)
        end = self.index
        while end + 1 < self.count and self.unit(end + 1) == u:
            end += 1
        while self.index < end:
            b = self.legs[self.index]["end"]
            if (x - b[0]) * u[0] + (y - b[1]) * u[1] < 0:
                break
            self.index += 1
        a, b = self.legs[self.index]["start"], self.legs[end]["end"]
        n = (-u[1], u[0])
        cross = (x - a[0]) * n[0] + (y - a[1]) * n[1]
        remain = (b[0] - x) * u[0] + (b[1] - y) * u[1]
        error = math.hypot(b[0] - x, b[1] - y)
        target = math.atan2(u[1], u[0])
        heading = wrap(target - psi)
        limit = (
            self.meta["lane_width_m"] / 2
            - self.meta["safety_margin_m"]
            - self.meta["body_wid_m"] / 2
        )
        speed = min(self.speeds[self.index : end + 1])
        self.debug = {
            "segment": self.index + 1,
            "name": self.legs[self.index]["name"],
            "cross": cross,
            "allowed_cross": limit,
            "goal_error": error,
            "target_speed_mps": speed,
            "target_heading_deg": math.degrees(target),
            "heading_error_deg": math.degrees(heading),
        }
        if self.state == "turning":
            if self.turn_anchor is None:
                self.turn_anchor = (x, y)
            if math.hypot(x - self.turn_anchor[0], y - self.turn_anchor[1]) > 0.03:
                raise RuntimeError("translation during in-place turn")
            if abs(heading) < math.radians(1.5) and stationary:
                if self.hold is None:
                    self.hold = t
                if t - self.hold > 0.3:
                    self.state = "moving"
                    self.hold = None
                    self.turn_anchor = None
                return 0.0, 0.0, 0.0
            self.hold = None
            w = clamp(1.8 * heading, -0.30, 0.30)
            if abs(heading) > math.radians(1.5) and abs(w) < 0.07:
                w = math.copysign(0.07, w)
            return 0.0, 0.0, w
        footprint = 0.5 * (
            self.meta["body_wid_m"] * abs(math.cos(heading))
            + self.meta["body_len_m"] * abs(math.sin(heading))
        )
        limit = self.meta["lane_width_m"] / 2 - self.meta["safety_margin_m"] - footprint
        self.debug["allowed_cross"] = limit
        if abs(cross) > self.meta["lane_width_m"] / 2:
            raise RuntimeError("straight center tracking lost")
        if limit <= 0 or abs(cross) > limit:
            self.lane_warnings.append("straight")
        if abs(heading) > math.radians(12):
            raise RuntimeError("driving heading deviation")
        if remain < -0.035:
            raise RuntimeError("goal overshoot")
        if abs(remain) <= 0.012 and abs(cross) <= 0.015:
            self.previous = (0.0, 0.0)
            self.state = "settling"
            if stationary:
                if self.hold is None:
                    self.hold = t
                if t - self.hold > 0.5:
                    self.index = end + 1
                    self.hold = None
                    self.state = "done" if self.index == self.count else "turning"
            else:
                self.hold = None
            return 0.0, 0.0, 0.0
        self.state = "moving"
        self.hold = None
        v = min(
            speed,
            max(
                min(0.02, 2 * abs(remain)), stopping_speed(abs(remain), 0.6, 0.2, 0.008)
            ),
        )
        if remain < 0:
            v = -v
        applied_trim = self.heading_trim_deg * clamp(remain / 0.40, 0.0, 1.0)
        correction = clamp(-4.0 * cross, -0.10, 0.10)
        aim = wrap(target + math.radians(applied_trim) + correction)
        self.debug.update(
            straight_trim_deg=applied_trim,
            steering_heading_target_deg=math.degrees(aim),
        )
        w = clamp(1.8 * wrap(aim - psi), -0.18, 0.18)
        v *= clamp((math.radians(10) - abs(heading)) / math.radians(6), 0.0, 1.0)
        v, _ = ramp_vector(self.previous, (v, 0.0), dt, 0.40, 0.60)
        self.previous = (v, 0.0)
        return v, 0.0, w
