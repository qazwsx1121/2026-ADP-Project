"""Scan-to-map pose refinement (no ground truth).

The particle filter pose arrives 30-40 ms after the scan it describes and has
a heading error of about 2 degrees, which shifts wall points 6 m away by more
than 0.2 m. Starting from the PF pose propagated to the scan time, this module
aligns the current scan with the static Berlin map by Gauss-Newton on the
signed distance field of the walls:

    min_{x,y,yaw}  sum_i rho( D(R(yaw) p_i + t) )

where p_i are the scan points in the base frame and rho truncates points far
from any wall (obstacles, outliers). The refined pose is valid at the scan
time, so it is both fresher and more accurate than the PF output.
"""
import math

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates

SCAN_OFFSET = 0.27
BEAM_STEP = 2            # use every second beam
MAX_RANGE = 10.0
INLIER_DISTANCE = 0.25   # residuals beyond this are not walls (obstacles/outliers)
ITERATIONS = 6
DAMPING = 1e-3
MIN_INLIERS = 80


class ScanRefiner:
    def __init__(self, free, resolution, origin):
        """free: boolean grid (rows = y) of free space; origin: map origin (x, y)."""
        outside = distance_transform_edt(free)          # free cells: distance to wall
        inside = distance_transform_edt(~free)          # wall cells: distance to free
        self.sdf = (outside - inside) * resolution
        gy, gx = np.gradient(self.sdf, resolution)
        self.gx, self.gy = gx, gy
        self.resolution = resolution
        self.origin = np.asarray(origin, dtype=float)

    def _sample(self, grid, px, py):
        col = (px - self.origin[0]) / self.resolution - 0.5
        row = (py - self.origin[1]) / self.resolution - 0.5
        return map_coordinates(grid, [row, col], order=1, mode='nearest')

    def refine(self, ranges, angle_min, angle_increment, pose):
        """Return (refined pose, info) or (None, info) if the alignment is unreliable."""
        ranges = np.asarray(ranges, dtype=float)[::BEAM_STEP]
        angles = angle_min + BEAM_STEP * angle_increment * np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges > 0.05) & (ranges < MAX_RANGE)
        # Scan points in the base frame.
        bx = SCAN_OFFSET + ranges[valid] * np.cos(angles[valid])
        by = ranges[valid] * np.sin(angles[valid])
        x, y, yaw = map(float, pose)
        inliers = 0
        for _ in range(ITERATIONS):
            c, s = math.cos(yaw), math.sin(yaw)
            px = x + c * bx - s * by
            py = y + s * bx + c * by
            r = self._sample(self.sdf, px, py)
            keep = np.abs(r) < INLIER_DISTANCE
            inliers = int(np.count_nonzero(keep))
            if inliers < MIN_INLIERS:
                return None, {'inliers': inliers}
            gx = self._sample(self.gx, px[keep], py[keep])
            gy = self._sample(self.gy, px[keep], py[keep])
            dyaw = -gx * (py[keep] - y) + gy * (px[keep] - x)
            J = np.column_stack((gx, gy, dyaw))
            H = J.T @ J + DAMPING * np.eye(3) * inliers
            step = np.linalg.solve(H, -J.T @ r[keep])
            x, y, yaw = x + step[0], y + step[1], yaw + step[2]
            if abs(step[0]) + abs(step[1]) < 1e-3 and abs(step[2]) < 1e-4:
                break
        residual = float(np.median(np.abs(r[keep])))
        info = {'inliers': inliers, 'residual': residual,
                'shift': math.hypot(x - pose[0], y - pose[1]), 'turn': yaw - pose[2]}
        # Reject jumps the PF would not make: the refinement is a local correction.
        if info['shift'] > 0.5 or abs(info['turn']) > 0.15:
            return None, info
        return np.array([x, y, math.remainder(yaw, 2 * math.pi)]), info
