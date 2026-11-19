"""Soft fence repulsion and a clearance check for cow motion commands."""

import math


MODEL_RADIUS_M = math.hypot(1.0, 0.4)
CLEARANCE_M = 0.15


class Fence:
    def __init__(self, bounds, half_thickness):
        if (len(bounds) != 4 or not all(math.isfinite(v) for v in bounds)
                or not math.isfinite(half_thickness) or half_thickness < 0.0
                or bounds[0] >= bounds[1] or bounds[2] >= bounds[3]):
            raise ValueError('Expected ordered pasture bounds and a nonnegative fence thickness')
        self.bounds = bounds
        self.half_thickness = half_thickness
        self.retreats = {}

    def gaps(self, x, y, radius):
        left, right, bottom, top = self.bounds
        inset = self.half_thickness + radius
        return (x - left - inset, right - x - inset,
                y - bottom - inset, top - y - inset)

    def steer(self, name, x, y, radius, fx, fy, strength, speed, dt, braking):
        left, right, bottom, top = self.gaps(x, y, radius)
        # Keep retreating until clear so sustained pressure cannot cancel the
        # inward force before an outward-facing cow has finished its turn.
        active = self.retreats.get(name, (0, 0))
        turning = min(0.9, max(0.75, CLEARANCE_M + speed * dt + speed ** 2 / (2 * braking)))

        def axis(force, low, high, previous):
            center_gap = (low + high) / 2
            if previous and (low if previous > 0 else high) < min(1.2, center_gap):
                return previous * max(strength, previous * force), previous
            sign = 1 if low < high else -1
            gap = min(low, high)
            near = min(turning, center_gap * 0.75)
            if gap <= min(0.45, near) or (gap <= near and sign * force < 0.0):
                return sign * max(strength, sign * force), sign
            repulsion = max(0.0, 1.0 - low) ** 2 - max(0.0, 1.0 - high) ** 2
            return force + strength * repulsion, 0

        fx, x_retreat = axis(fx, left, right, active[0])
        fy, y_retreat = axis(fy, bottom, top, active[1])
        self.retreats[name] = x_retreat, y_retreat
        return fx, fy

    def permits(self, x, y, yaw, radius, command, dt, braking):
        linear, angular = command
        if linear == 0.0:
            return True  # The circumscribed footprint permits turning in place.
        vx = linear * math.cos(yaw)
        vy = linear * math.sin(yaw)
        for gap, outward_speed in zip(self.gaps(x, y, radius), (-vx, vx, -vy, vy)):
            # Bound the outward velocity over the entire curved control step.
            outward = max(0.0, outward_speed + abs(linear * angular) * dt)
            if outward * dt + outward ** 2 / (2 * braking) > max(0.0, gap - CLEARANCE_M) + 1e-9:
                return False
        return True
