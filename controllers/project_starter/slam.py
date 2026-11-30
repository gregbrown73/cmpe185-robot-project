"""Local LiDAR scan-matching SLAM, without any pre-supplied wall map.

Pose is predicted with encoder deltas, corrected by matching current LiDAR
endpoints against the map built from *past* scans, then the map is updated
at the corrected pose. This is real map-pose feedback, unlike MCL mapping.
It is a lightweight scan-matching SLAM implementation, NOT graph SLAM.
"""
from __future__ import annotations

import math

from mapping import StudentMapper
from odometry import Pose2D, wrap_angle


class ScanMatchingSLAM:
    def __init__(self, initial_pose, *, bounds=(-4., -3., 4., 3.),
                 resolution=0.05, lidar_max_range=4.0, update_every=5,
                 correct_every=10):
        self.pose = Pose2D(*initial_pose)
        self.mapper = StudentMapper(bounds=bounds, resolution=resolution,
                                    max_range=lidar_max_range)
        self.update_every = max(1, int(update_every))
        self.correct_every = max(1, int(correct_every))
        self.step_count = 0
        self.corrections = 0
        self.latest_correction_m = 0.
        self.latest_correction_rad = 0.
        self.status = 'INITIALIZING'

    def predict(self, delta_motion):
        distance, dtheta = delta_motion
        heading = self.pose.theta + dtheta * 0.5
        self.pose = Pose2D(self.pose.x + distance * math.cos(heading),
                           self.pose.y + distance * math.sin(heading),
                           wrap_angle(self.pose.theta + dtheta))
        return self.pose

    def _score(self, pose, observations):
        """Likelihood-field objective, using only previously learned walls."""
        grid = self.mapper
        ct, st = math.cos(pose.theta), math.sin(pose.theta)
        total = 0.
        matched = 0
        for forward, left in observations:
            x = pose.x + ct * forward - st * left
            y = pose.y + st * forward + ct * left
            r, c = grid.world_to_cell(x, y)
            if not grid.in_bounds(r, c):
                continue
            # Capture a wall despite +/- one-cell discretization jitter.
            best = -1.0
            for dr, dc in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)):
                rr, cc = r + dr, c + dc
                if grid.in_bounds(rr, cc) and grid.observed(rr, cc):
                    best = max(best, grid.log_odds[rr][cc])
            if best > 0:
                matched += 1
                total += min(1., best / 2.5)
            else:
                total += -0.20
        return total, matched

    def correct(self, scan_points):
        if self.mapper.scan_count < 5 or self.mapper.occupied_count() < 12:
            return False
        hits = [(f, l) for f, l in scan_points
                if math.isfinite(f) and math.isfinite(l)
                and 0.10 <= math.hypot(f, l) < self.mapper.max_range - 0.08]
        if len(hits) < 12:
            return False
        stride = max(1, math.ceil(len(hits) / 30))
        beams = hits[::stride]
        prior = self.pose
        original_score, original_matched = self._score(prior, beams)
        if original_matched < 5:
            return False
        best = (original_score, prior)
        # Small bounded local optimization. Never apply a giant correction
        # on weak/ambiguous evidence, unlike a global pose search.
        for dx in (-0.06, 0., 0.06):
            for dy in (-0.06, 0., 0.06):
                for dt in (-0.06, 0., 0.06):
                    if dx == dy == dt == 0:
                        continue
                    candidate = Pose2D(prior.x + dx, prior.y + dy,
                                       wrap_angle(prior.theta + dt))
                    score, matched = self._score(candidate, beams)
                    if matched < 5:
                        continue
                    penalized = score - 1.6 * ((dx * dx + dy * dy) / 0.06 ** 2) - 1.0 * (dt / 0.06) ** 2
                    if penalized > best[0]:
                        best = (penalized, candidate)
        if best[1] is prior or best[0] < original_score + 0.35:
            self.latest_correction_m = 0.
            self.latest_correction_rad = 0.
            return False
        self.pose = best[1]
        self.latest_correction_m = math.hypot(self.pose.x - prior.x, self.pose.y - prior.y)
        self.latest_correction_rad = abs(wrap_angle(self.pose.theta - prior.theta))
        self.corrections += 1
        return True

    def update(self, delta_motion, scan_points):
        self.predict(delta_motion)
        self.step_count += 1
        if self.step_count % self.update_every != 0:
            return self.pose
        if self.step_count % self.correct_every == 0:
            self.correct(scan_points)
        self.mapper.update(self.pose, scan_points, max_beams=90)
        self.status = ('SCAN_MATCHING' if self.corrections else 'ODOMETRY_AND_LIDAR')
        return self.pose
