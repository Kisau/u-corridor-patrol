"""Point-to-line wall matcher for a rectangular U corridor map."""
import math
import numpy as np

from .u_corridor_fsm import wrap


class WallLocalizer:
    """Fuse incremental odometry with known corridor wall segments."""

    def __init__(self, side, top, width):
        half = width / 2.0
        # (axis, coordinate, lower endpoint, upper endpoint), in A-relative map.
        self.segments = [
            (1, half, 0.0, side), (1, -half, 0.0, side),
            (0, side - half, -top, 0.0),
            (0, side + half, -top, 0.0),
            (1, -top + half, 0.0, side),
            (1, -top - half, 0.0, side),
            (0, -half, -top - half, -top + half),
            (0, side + half, -top - half, -top + half),
        ]
        self.pose = (0.0, 0.0, 0.0)
        self.last_raw = None
        self.quality = {}

    def predict(self, raw):
        if self.last_raw is None:
            self.last_raw = tuple(raw)
            return self.pose
        dx, dy = raw[0] - self.last_raw[0], raw[1] - self.last_raw[1]
        dyaw = wrap(raw[2] - self.last_raw[2])
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        self.pose = (self.pose[0] + c * dx - s * dy,
                     self.pose[1] + s * dx + c * dy,
                     wrap(self.pose[2] + dyaw))
        self.last_raw = tuple(raw)
        return self.pose

    def correct(self, points):
        source = np.asarray(points[::4], dtype=float)
        if len(source) < 100:
            return False
        pose = np.asarray(self.pose, dtype=float)
        prior = pose.copy()
        for _ in range(15):
            c, s = math.cos(pose[2]), math.sin(pose[2])
            rotated = source @ np.array([[c, s], [-s, c]])
            xy = rotated + pose[:2]
            best = np.full(len(source), np.inf)
            axes = np.zeros(len(source), dtype=int)
            values = np.zeros(len(source))
            for axis, value, lo, hi in self.segments:
                perpendicular = xy[:, axis] - value
                outside = np.maximum(np.maximum(lo - xy[:, 1 - axis],
                                                xy[:, 1 - axis] - hi), 0.0)
                distance = np.hypot(perpendicular, outside)
                use = (distance < best) & (outside < 0.04)
                best[use], axes[use], values[use] = distance[use], axis, value
            keep = best < 0.35
            if np.count_nonzero(keep) < 100:
                return False
            idx, axis = np.nonzero(keep)[0], axes[keep]
            residual = xy[idx, axis] - values[keep]
            jac = np.zeros((len(idx), 3))
            jac[np.arange(len(idx)), axis] = 1.0
            jac[:, 2] = np.where(axis == 0, -rotated[idx, 1], rotated[idx, 0])
            weights = np.minimum(1.0, 0.04 / np.maximum(np.abs(residual), 1e-6))
            update, _, rank, _ = np.linalg.lstsq(
                jac * weights[:, None], -residual * weights, rcond=None)
            if rank < 3:
                return False
            pose += update
            pose[2] = wrap(pose[2])
            if np.linalg.norm(update) < 1e-5:
                break
        rms = float(np.sqrt(np.mean(residual ** 2)))
        correction = float(np.linalg.norm(pose[:2] - prior[:2]))
        yaw_correction = wrap(pose[2] - prior[2])
        self.quality = {'inliers': int(np.count_nonzero(keep)), 'rms_m': rms,
                        'correction_m': correction,
                        'correction_yaw': float(yaw_correction)}
        if rms > 0.08 or correction > 0.12 or abs(yaw_correction) > 0.08:
            return False
        self.pose = tuple(float(value) for value in pose)
        return True
