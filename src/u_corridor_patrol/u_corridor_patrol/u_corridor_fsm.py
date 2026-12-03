"""Deterministic U-corridor controller, independent of ROS and hardware."""
import math


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def clip(value, bound):
    return max(-bound, min(bound, value))


class UCorridorFSM:
    """Drive A-B-C-D forward and D-C-B-A in reverse."""

    def __init__(self, side=23.0, top=22.0, speed=0.08,
                 max_angular_speed=0.20):
        if (not all(math.isfinite(v) and v > 0 for v in
                    (side, top, speed, max_angular_speed)) or speed > 0.20):
            raise ValueError('dimensions must be positive; commissioning speed <= 0.20 m/s')
        self.legs = [
            ('A', 'B', (0.0, 0.0), (side, 0.0), 0.0, 1),
            ('B', 'C', (side, 0.0), (side, -top), -math.pi / 2, 1),
            ('C', 'D', (side, -top), (0.0, -top), -math.pi, 1),
            ('D', 'C', (0.0, -top), (side, -top), -math.pi, -1),
            ('C', 'B', (side, -top), (side, 0.0), -math.pi / 2, -1),
            ('B', 'A', (side, 0.0), (0.0, 0.0), 0.0, -1),
        ]
        self.speed = speed
        self.max_angular_speed = max_angular_speed
        self.index = 0
        self.state = 'ALIGN'
        self.reason = 'START'
        self.visits = ['A']
        self.stable = 0
        self.entered = None
        self.progress_time = None
        self.progress_pose = None
        self.last_now = None

    def fail(self, reason):
        self.state, self.reason = 'FAILED', reason
        return 0.0, 0.0

    def change(self, state, now):
        self.state, self.reason = state, state
        self.entered = self.progress_time = now
        self.stable = 0
        self.progress_pose = None

    def status(self):
        start, goal, *_ = self.legs[self.index]
        return {'state': self.state, 'reason': self.reason,
                'leg': f'{start}->{goal}',
                'direction': 'FORWARD' if self.index < 3 else 'REVERSE',
                'visits': list(self.visits)}

    def step(self, pose, measured, points, now):
        if self.state in ('DONE', 'FAILED'):
            return 0.0, 0.0
        if not all(math.isfinite(v) for v in (*pose, *measured, now)):
            return self.fail('INVALID_ODOMETRY')
        if self.last_now is not None and now < self.last_now:
            return self.fail('CLOCK_RESET')
        self.last_now = now
        if self.entered is None:
            self.entered = self.progress_time = now
        if len(points) < 100:
            return self.fail('INSUFFICIENT_SCAN')

        start_name, goal_name, start, goal, heading, direction = self.legs[self.index]
        x, y, yaw = pose
        error = wrap(heading - yaw)
        dx, dy = goal[0] - start[0], goal[1] - start[1]
        length = math.hypot(dx, dy)
        ux, uy = dx / length, dy / length
        along = (x - start[0]) * ux + (y - start[1]) * uy
        cross = -(x - start[0]) * uy + (y - start[1]) * ux
        remaining = length - along
        if abs(cross) > 0.55:
            return self.fail('CROSS_TRACK_LIMIT')

        v = w = 0.0
        if self.state == 'ALIGN':
            if abs(measured[0]) < 0.025 and abs(error) > 0.025:
                w = clip(1.2 * error, self.max_angular_speed)
            self.stable = (self.stable + 1 if abs(error) <= 0.025 and
                           abs(measured[1]) < 0.05 else 0)
            if self.stable >= 4:
                self.change('DRIVE', now)
            elif now - self.entered > 30.0:
                return self.fail('TURN_TIMEOUT')
        elif self.state == 'DRIVE':
            if remaining < -0.15:
                return self.fail('WAYPOINT_OVERSHOOT')
            if remaining <= 0.035:
                self.change('SETTLE', now)
            else:
                travel_heading = math.atan2(dy, dx)
                desired = travel_heading - math.atan2(1.3 * cross, 0.7)
                if direction < 0:
                    desired += math.pi
                steer = wrap(desired - yaw)
                if abs(steer) > 0.6:
                    return self.fail('HEADING_LIMIT')
                v = direction * min(self.speed, max(0.025, 0.8 * remaining))
                v *= max(0.25, math.cos(steer))
                w = clip(1.4 * steer, self.max_angular_speed)
        elif self.state == 'SETTLE':
            self.stable = (self.stable + 1 if abs(measured[0]) < 0.015 and
                           abs(measured[1]) < 0.025 else 0)
            if self.stable >= 8 and now - self.entered >= 1.0:
                self.visits.append(goal_name)
                if self.index == len(self.legs) - 1:
                    self.change('DONE', now)
                else:
                    self.index += 1
                    self.change('ALIGN', now)
            elif now - self.entered > 10.0:
                return self.fail('STOP_TIMEOUT')

        # Conservative body clearance checks, using points in base_link.
        if abs(w) > 0.01 and any(math.hypot(px, py) < 0.46 for px, py in points):
            return self.fail('ROTATION_BLOCKED')
        if v:
            reach = 0.35 + abs(v) * 0.35 + v * v / (2 * 0.35)
            sign = 1 if v > 0 else -1
            if any(-0.25 < sign * px < reach and abs(py) < 0.34
                   for px, py in points):
                return self.fail('TRAVEL_BLOCKED')
        if v or w:
            if self.progress_pose is None:
                self.progress_pose, self.progress_time = pose, now
            px, py, pa = self.progress_pose
            if (math.hypot(x - px, y - py) > 0.02 or
                    abs(wrap(yaw - pa)) > 0.035):
                self.progress_pose, self.progress_time = pose, now
            elif now - self.progress_time > 4.0:
                return self.fail('NO_PROGRESS')
        else:
            self.progress_pose, self.progress_time = None, now
        return v, w
