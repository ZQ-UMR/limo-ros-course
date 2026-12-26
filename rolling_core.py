"""Differential straight/arc blends. No lateral command or lidar localization."""

import math
from differential_core import Controller as Base, wrap, clamp
from speed_profile import ramp_vector
from plan import corner_options


def polygon_area(p):
    return (
        abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(p, p[1:] + p[:1]))) / 2
        if p
        else 0.0
    )


def clip(p, r):
    for axis, value, greater in [
        (0, r[0], True),
        (0, r[2], False),
        (1, r[1], True),
        (1, r[3], False),
    ]:
        if not p:
            return []
        out = []
        for a, b in zip(p, p[1:] + p[:1]):
            ia = a[axis] >= value if greater else a[axis] <= value
            ib = b[axis] >= value if greater else b[axis] <= value
            if ia:
                out.append(a)
            if ia != ib:
                q = (value - a[axis]) / (b[axis] - a[axis])
                out.append((a[0] + q * (b[0] - a[0]), a[1] + q * (b[1] - a[1])))
        p = out
    return p


def rect(a, b, h):
    return (
        min(a[0], b[0]) - h,
        min(a[1], b[1]) - h,
        max(a[0], b[0]) + h,
        max(a[1], b[1]) + h,
    )


class Controller(Base):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.arc = None
        self.last_omega = 0.0
        self.corner_speed = float(self.meta.get("corner_speed_mps", 0.10))
        if (
            not math.isfinite(self.corner_speed)
            or not 0.03 <= self.corner_speed <= 1.00
        ):
            raise ValueError("invalid corner speed")
        opts = corner_options(self.meta)
        self.entry_speed = opts["entry_speed_mps"]
        self.exit_hold = opts["exit_hold_s"]
        # Equal low targets opt into cruise. Higher targets retain the fast profile.
        self.cruise = self.corner_speed <= 0.20 and all(
            abs(v - self.corner_speed) < 1e-6 for v in self.speeds[: self.count]
        )

    def corner(self):
        first = end = self.index
        u = self.unit(first)
        while end + 1 < self.count and self.unit(end + 1) == u:
            end += 1
        if end + 1 == self.count:
            return None
        nxt = end + 1
        v = self.unit(nxt)
        if abs(u[0] * v[0] + u[1] * v[1]) > 1e-6:
            return None
        last = nxt
        while last + 1 < self.count and self.unit(last + 1) == v:
            last += 1
        incoming = (
            sum(math.dist(s["start"], s["end"]) for s in self.legs[first : end + 1])
            if hasattr(math, "dist")
            else sum(
                math.hypot(s["end"][0] - s["start"][0], s["end"][1] - s["start"][1])
                for s in self.legs[first : end + 1]
            )
        )
        outgoing = sum(
            math.hypot(s["end"][0] - s["start"][0], s["end"][1] - s["start"][1])
            for s in self.legs[nxt : last + 1]
        )
        r = min(0.14, incoming / 3, outgoing / 3)
        if r < 0.06:
            return None
        b = self.legs[end]["end"]
        center = (b[0] - r * u[0] + r * v[0], b[1] - r * u[1] + r * v[1])
        h = self.meta["lane_width_m"] / 2 - self.meta["safety_margin_m"]
        return {
            "end": end,
            "next": nxt,
            "u": u,
            "v": v,
            "r": r,
            "b": b,
            "center": center,
            "start_angle": math.atan2(-v[1], -v[0]),
            "sign": 1 if u[0] * v[1] - u[1] * v[0] > 0 else -1,
            "roads": [
                rect(self.legs[first]["start"], b, h),
                rect(b, self.legs[last]["end"], h),
            ],
        }

    def clear(self, x, y, psi, a):
        hx = self.meta["body_len_m"] / 2
        hy = self.meta["body_wid_m"] / 2
        c, s = math.cos(psi), math.sin(psi)
        p = [
            (x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in [(-hx, -hy), (hx, -hy), (hx, hy), (-hx, hy)]
        ]
        r1, r2 = a["roads"]
        return (
            polygon_area(clip(p, r1))
            + polygon_area(clip(p, r2))
            - polygon_area(clip(clip(p, r1), r2))
            >= polygon_area(p) - 1e-8
        )

    def step(self, x, y, psi, t, stationary=False, measured_body_velocity=None):
        self.lane_warnings.clear()
        old_t = getattr(self, "command_time", None)
        dt = 0.04 if old_t is None else t - old_t
        if not 0 < dt < 0.25:
            raise RuntimeError("command timing gap")
        old_heading = getattr(self, "previous_heading", psi)
        rate = wrap(psi - old_heading) / dt
        self.filtered_rate = 0.5 * rate + 0.5 * getattr(self, "filtered_rate", rate)
        self.previous_heading = psi
        had_arc = self.arc is not None
        old_speed = self.previous[0]
        v, lat, w = self._step(x, y, psi, t, stationary, measured_body_velocity)
        if had_arc and self.arc is None and self.state == "moving":
            self.exit_until = t + self.exit_hold
            self.align_until = t + 0.20
            self.exit_speed = max(0.03, min(old_speed, self.corner_speed))
        if self.state == "moving" and t < getattr(self, "exit_until", 0):
            v = min(v, self.exit_speed)
            self.previous = (v, 0.0)
        if self.state == "moving" and t < getattr(self, "align_until", 0):
            w = clamp(w - 0.45 * self.filtered_rate, -0.6, 0.6)
            self.debug.update(
                exit_alignment=True, estimated_yaw_rate_rps=self.filtered_rate
            )
        if self.state in ("done", "settling"):
            w = 0.0
        else:
            slew = (
                30.0
                if abs(w) < abs(self.last_omega) or w * self.last_omega < 0
                else 8.0
            )
            w = clamp(w, self.last_omega - slew * dt, self.last_omega + slew * dt)
        if self.arc and not self.clear(
            x + 0.15 * v * math.cos(psi),
            y + 0.15 * v * math.sin(psi),
            wrap(psi + 0.15 * w),
            self.arc,
        ):
            self.lane_warnings.append("smoothed_prediction")
        self.last_omega = w
        self.command_time = t
        return v, lat, w

    def _step(self, x, y, psi, t, stationary=False, measured_body_velocity=None):
        if not all(math.isfinite(z) for z in [x, y, psi, t]):
            raise RuntimeError("nonfinite arc pose")
        if self.state == "done":
            return 0.0, 0.0, 0.0
        a = self.arc or self.corner()
        if a and self.arc is None and self.state != "turning":
            remain = (a["b"][0] - x) * a["u"][0] + (a["b"][1] - y) * a["u"][1]
            if 0 <= remain <= a["r"] + 0.003:
                self.arc = a
                self.hold = None
            elif remain > a["r"]:
                old = self.speeds[:]
                old_trim = self.heading_trim_deg
                try:
                    distance_to_arc = remain - a["r"]
                    self.heading_trim_deg = old_trim * clamp(
                        (distance_to_arc - 0.20) / 0.55, 0.0, 1.0
                    )
                    normal = a["r"] >= 0.14
                    entry = (
                        min(self.entry_speed, self.corner_speed)
                        if normal
                        else min(0.65 * self.corner_speed, a["r"])
                    )
                    entry = min(entry, min(old[self.index : a["next"] + 1]))
                    if not (self.cruise and normal):
                        distance = max(0.0, distance_to_arc - 0.01)
                        approach = max(
                            entry,
                            math.sqrt(
                                (0.45 * 0.15) ** 2 + entry**2 + 2 * 0.45 * distance
                            )
                            - 0.45 * 0.15,
                        )
                        # An elevated approach request still needs braking distance to the arc.
                        arc_limit = min(1.5 * a["r"], math.sqrt(0.35 * a["r"]))
                        if normal and entry > arc_limit:
                            brake = max(
                                arc_limit,
                                math.sqrt(
                                    (0.55 * 0.15) ** 2
                                    + arc_limit**2
                                    + 2 * 0.55 * distance
                                )
                                - 0.55 * 0.15,
                            )
                            approach = min(approach, brake)
                        for i in range(self.index, a["end"] + 1):
                            self.speeds[i] = min(old[i], approach)
                    v, lat, w = super().step(
                        x, y, psi, t, stationary, measured_body_velocity
                    )
                    # Lead the steering response while still on the approach.
                    if normal and distance_to_arc < v * 0.10:
                        w = a["sign"] * min(1.5, v / a["r"])
                        if not self.clear(x, y, psi, a) or not self.clear(
                            x + 0.15 * v * math.cos(psi),
                            y + 0.15 * v * math.sin(psi),
                            wrap(psi + 0.15 * w),
                            a,
                        ):
                            self.lane_warnings.append("approach")
                    return v, lat, w
                finally:
                    self.speeds = old
                    self.heading_trim_deg = old_trim
        if self.arc is None:
            return super().step(x, y, psi, t, stationary, measured_body_velocity)
        a = self.arc
        r = a["r"]
        cx, cy = a["center"]
        theta = a["sign"] * wrap(math.atan2(y - cy, x - cx) - a["start_angle"])
        if theta < -0.3 or theta > math.pi / 2 + 0.3:
            raise RuntimeError("arc progress envelope")
        ex, ey = a["b"][0] + r * a["v"][0], a["b"][1] + r * a["v"][1]
        if theta >= math.pi / 2 - 0.02 and math.hypot(x - ex, y - ey) < 0.018:
            self.index = a["next"]
            self.arc = None
            self.state = "moving"
            self.hold = None
            return super().step(x, y, psi, t, stationary, measured_body_velocity)
        if not self.clear(x, y, psi, a):
            self.lane_warnings.append("arc_current")
        dt = 0.04 if self.last_t is None else t - self.last_t
        if not 0 < dt < 0.25:
            raise RuntimeError("arc timing gap")
        self.last_t = t
        angle = a["start_angle"] + a["sign"] * clamp(theta, 0.0, math.pi / 2)
        target = wrap(angle + a["sign"] * math.pi / 2)
        err = wrap(target - psi)
        radial = math.hypot(x - cx, y - cy) - r
        if abs(radial) > self.meta["lane_width_m"] / 2:
            raise RuntimeError("arc center tracking lost")
        if abs(err) > math.radians(15):
            raise RuntimeError("arc tangent heading deviation")
        desired = min(
            self.corner_speed,
            1.5 * r,
            math.sqrt(0.35 * r),
            self.speeds[self.index],
            self.speeds[a["next"]],
        )
        if theta < 0.30 and r < 0.14:
            desired = min(desired, max(0.05, r * (abs(self.filtered_rate) + 0.25)))
        desired *= clamp((math.radians(14) - abs(err)) / math.radians(8), 0.35, 1.0)
        v, _ = ramp_vector(self.previous, (desired, 0.0), dt, 0.40, 0.60)
        w = clamp(a["sign"] * v / r + 2.2 * err + a["sign"] * 1.8 * radial, -1.8, 1.8)
        final_heading = math.atan2(a["v"][1], a["v"][0])
        remaining_heading = a["sign"] * wrap(final_heading - psi)
        predicted_heading_remaining = (
            remaining_heading - max(0.0, a["sign"] * self.filtered_rate) * 0.10
        )
        angular_cap = math.sqrt(2 * 4.0 * max(0.0, predicted_heading_remaining))
        if remaining_heading < 0.40 and a["sign"] * w > 0:
            w = a["sign"] * min(abs(w), angular_cap)
        if not self.clear(
            x + 0.15 * v * math.cos(psi),
            y + 0.15 * v * math.sin(psi),
            wrap(psi + 0.15 * w),
            a,
        ):
            self.lane_warnings.append("arc_prediction")
        self.previous = (v, 0.0)
        self.state = "arc"
        self.debug = {
            "segment": self.index + 1,
            "name": "rolling_" + self.legs[a["end"]]["name"],
            "cross": radial,
            "allowed_cross": 0.0,
            "goal_error": math.hypot(x - ex, y - ey),
            "target_speed_mps": desired,
            "target_heading_deg": math.degrees(target),
            "heading_error_deg": math.degrees(err),
            "arc_radius_m": r,
        }
        return v, 0.0, w
