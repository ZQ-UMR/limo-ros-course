"""Consistent short-run dead reckoning, not ground truth or external localization."""

import math


class MotionEstimate:
    def __init__(self):
        self.last = None
        self.raw_delta = self.jump_limit = 0.0
        self.jump = False

    def step(self, t, yaw, vx, vy, raw_x, raw_y):
        if not all(map(math.isfinite, [t, yaw, vx, vy, raw_x, raw_y])):
            raise RuntimeError("nonfinite motion data")
        if self.last is None:
            # The calibrated start is the origin even if the odom frame resets before launch.
            self.x, self.y = 0.0, 0.0
        else:
            old_t, old_yaw, old_vx, old_vy, old_x, old_y = self.last
            dt = t - old_t
            if not 0 <= dt <= 0.2:
                raise RuntimeError("motion integration timing gap")
            speed_bound = max(math.hypot(vx, vy), math.hypot(old_vx, old_vy))
            self.jump_limit = max(0.06, 1.5 * speed_bound * dt + 0.02)
            # Pose is diagnostic only. Never rebase the route on a discontinuous odom frame.
            self.raw_delta = math.hypot(raw_x - old_x, raw_y - old_y)
            self.jump = self.raw_delta > self.jump_limit
            angle = old_yaw + 0.5 * math.atan2(
                math.sin(yaw - old_yaw), math.cos(yaw - old_yaw)
            )
            ax, ay = 0.5 * (vx + old_vx), 0.5 * (vy + old_vy)
            self.x += (ax * math.cos(angle) - ay * math.sin(angle)) * dt
            self.y += (ax * math.sin(angle) + ay * math.cos(angle)) * dt
        self.last = (t, yaw, vx, vy, raw_x, raw_y)
        return self.x, self.y
