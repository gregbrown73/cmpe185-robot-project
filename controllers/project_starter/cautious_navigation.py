"""Conservative T5 bridge from kidnapped recovery to low-speed route following.

Never declares MCL TRACKING or uses Supervisor ground truth. A single compact
winner must persist through several *translated* LiDAR views. Continuing to
observe MCL while driving can then resolve the strict scan-margin check.
"""
from __future__ import annotations

from math import hypot, pi


def _wrap(a):
    return (a + pi) % (2.0*pi) - pi


class CautiousNavigationGate:
    def __init__(self, *, enabled=True, min_views=15, min_translation_m=0.65,
                 stable_views=6, min_probability=0.995, max_second=0.005,
                 minimum_scan_score=0.85, max_position_spread_m=0.16,
                 max_heading_spread_rad=0.25, min_dominant_particle_fraction=0.90):
        self.enabled = bool(enabled)
        self.min_views = int(min_views)
        self.min_translation_m = float(min_translation_m)
        self.stable_views = int(stable_views)
        self.min_probability = float(min_probability)
        self.max_second = float(max_second)
        self.minimum_scan_score = float(minimum_scan_score)
        self.max_position_spread_m = float(max_position_spread_m)
        self.max_heading_spread_rad = float(max_heading_spread_rad)
        self.min_dominant_particle_fraction = float(min_dominant_particle_fraction)
        self.active = False
        self._stable_count = 0
        self._last_observation_count = -1
        self._last_pose = None
        self._last_odometry_pose = None
        self._last_recovery_count = None
        self.transition = ''
        self.reason = 'waiting_for_evidence'

    def update(self, mcl_state, diagnostics, hypotheses, *, odometry_pose=None, mapped_occlusion=False) -> bool:
        self.transition = ''
        if mcl_state == 'TRACKING':
            if self.active:
                self.transition = 'promoted'
            self.active = False
            self._stable_count = 0
            self.reason = 'mcl_tracking'
            return False
        recovery_id = diagnostics.get('recovery_count', 0)
        if self._last_recovery_count != recovery_id:
            self._stable_count = 0
            self._last_pose = None
            self._last_odometry_pose = None
            self._last_observation_count = -1
            self._last_recovery_count = recovery_id
            if self.active:
                self.transition = 'demoted'
            self.active = False
        # Hysteresis: once a compact, well-observed mode has passed the strict
        # entry gate, minor per-scan probability fluctuations should not make
        # the robot repeatedly stop/restart A*. Strong alternatives, poor
        # scans, spread, or a pose jump still immediately revoke permission.
        continuing = self.active
        min_probability = 0.970 if continuing else self.min_probability
        max_second = 0.030 if continuing else self.max_second
        # A confirmed obstacle absent from the static map can lower the raw
        # scan score while the hypothesis remains geometrically stable. Only
        # tolerate this during an already-established cautious route, with a
        # short-lived, locally confirmed occluder (never for initial entry).
        minimum_scan_score = (0.65 if continuing and mapped_occlusion
                              else 0.80 if continuing
                              else self.minimum_scan_score)
        max_position_spread = 0.19 if continuing else self.max_position_spread_m
        max_heading_spread = 0.32 if continuing else self.max_heading_spread_rad
        min_dominant_fraction = 0.85 if continuing else self.min_dominant_particle_fraction
        eligible = (
            self.enabled and mcl_state == 'LOCALIZING'
            and bool(diagnostics.get('recovery_active', False))
            and bool(hypotheses)
            and float(hypotheses[0][0]) >= min_probability
            and (len(hypotheses) < 2 or float(hypotheses[1][0]) <= max_second)
            and float(diagnostics.get('recovery_translation_m', 0.0)) >= self.min_translation_m
            and int(diagnostics.get('recovery_observation_count', 0)) >= self.min_views
            and float(diagnostics.get('measurement_score', 0.0)) >= minimum_scan_score
            # Measure the winner's *local* cloud, not the global RMS spread
            # dragged upward by tiny, distant recovery hypotheses. Never
            # relax the original MCL TRACKING acceptance criterion.
            and float(diagnostics.get('dominant_position_spread_m', 999.0)) <= max_position_spread
            and float(diagnostics.get('dominant_heading_spread_rad', 999.0)) <= max_heading_spread
            and float(diagnostics.get('dominant_particle_fraction', 0.0)) >= min_dominant_fraction
        )
        if not eligible:
            if self.active:
                self.transition = 'demoted'
            self.active = False
            self._stable_count = 0
            self._last_pose = None
            self._last_odometry_pose = None
            self.reason = 'ambiguous_or_weak_evidence'
            return False

        observation = int(diagnostics['recovery_observation_count'])
        pose = hypotheses[0][1]
        current_pose = (float(pose.x), float(pose.y), float(pose.theta))
        current_odometry = ((float(odometry_pose.x), float(odometry_pose.y),
                             float(odometry_pose.theta)) if odometry_pose is not None else None)
        if observation != self._last_observation_count:
            if self._last_pose is not None:
                position_step = hypot(current_pose[0]-self._last_pose[0],
                                      current_pose[1]-self._last_pose[1])
                heading_step = abs(_wrap(current_pose[2]-self._last_pose[2]))
                if current_odometry is not None and self._last_odometry_pose is not None:
                    # An observation may be separated by seconds of legitimate
                    # rotation. Compare *unexplained* motion with encoders,
                    # not absolute heading change at two sensing viewpoints.
                    encoder_step = hypot(
                        current_odometry[0]-self._last_odometry_pose[0],
                        current_odometry[1]-self._last_odometry_pose[1])
                    encoder_turn = _wrap(current_odometry[2]-self._last_odometry_pose[2])
                    position_jump = position_step > encoder_step + 0.18
                    heading_jump = abs(_wrap(
                        _wrap(current_pose[2]-self._last_pose[2]) - encoder_turn
                    )) > 0.6
                else:
                    position_jump = position_step > 0.18
                    heading_jump = heading_step > 0.6
                if position_jump or heading_jump:
                    # Unexplained winner switch or pose jump: gather more views.
                    # Do not immediately re-enter on this same observation,
                    # even if a test config sets stable_views=1.
                    self._stable_count = 0
                    if self.active:
                        self.transition = 'demoted'
                    self.active = False
                    self._last_pose = current_pose
                    self._last_odometry_pose = current_odometry
                    self._last_observation_count = observation
                    self.reason = 'unexplained_pose_jump'
                    return False
            self._stable_count += 1
            self._last_pose = current_pose
            self._last_odometry_pose = current_odometry
            self._last_observation_count = observation
        if not self.active and self._stable_count >= self.stable_views:
            self.active = True
            self.transition = 'entered'
        self.reason = 'provisional_compact_mode' if self.active else 'collecting_stable_views'
        return self.active
