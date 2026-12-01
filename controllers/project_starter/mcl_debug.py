"""Temporary Task 1 MCL CSV logger.

This file is intentionally isolated from localization/control so it can be
removed after kidnapped-robot behavior is verified in Webots.
"""

from __future__ import annotations

import csv
from datetime import datetime
from pathlib import Path


class MCLDebugLogger:
    FIELDNAMES = [
        "time_s",
        "mcl_x_m",
        "mcl_y_m",
        "mcl_theta_rad",
        "state",
        "confidence",
        "ess",
        "position_spread_m",
        "heading_spread_rad",
        "dominant_position_spread_m",
        "dominant_heading_spread_rad",
        "dominant_particle_fraction",
        "measurement_score",
        "bad_measurement_count",
        "recovery_active",
        "recovery_ambiguous",
        "recovery_count",
        "recovery_hypothesis_count",
        "wall_rejected_particles_step",
        "wall_rejected_modes_step",
        "wall_rejected_total",
        "recovery_translation_m",
        "recovery_observation_count",
        "recovery_distinctive_observation_count",
        "recovery_distinctive_total_hits",
        "recovery_distinctive_last_hits",
        "recovery_scan_alignment_count",
        "tracking_robust_scan_input_beams",
        "tracking_robust_scan_used_beams",
        "tracking_robust_scan_active",
        "tracking_boundary_hold_distance_m",
        "tracking_boundary_hold_count",
        "tracking_heading_refinement_count",
        "tracking_heading_refinement_total_rad",
        "tracking_heading_refinement_last_rad",
        "tracking_heading_refinement_last_improvement",
        "recovery_top_mean_score",
        "recovery_best_competing_mean_score",
        "top_hypothesis_probability",
        "second_hypothesis_probability",
        "third_hypothesis_probability",
        "top_hypothesis_x_m",
        "top_hypothesis_y_m",
        "top_hypothesis_theta_rad",
        "second_hypothesis_x_m",
        "second_hypothesis_y_m",
        "second_hypothesis_theta_rad",
        "third_hypothesis_x_m",
        "third_hypothesis_y_m",
        "third_hypothesis_theta_rad",
        "just_recovered",
        "recovery_competitor_score_margin",
        "recovery_evidence_ready",
        "cautious_navigation_active",
        "cautious_navigation_reason",
        "active_exploration_strategy",
        "active_exploration_stop_reason",
        "active_exploration_action_count",
        "active_exploration_fallback_count",
        "active_exploration_selected_turn_rad",
        "active_exploration_predicted_gain",
        "active_exploration_lookahead_m",
        "recovery_global_refresh_count",
        "recovery_global_new_modes",
        "active_exploration_used_fallback",
    ]

    def __init__(self, project_root: Path, enabled: bool = True, output_path: Path | None = None) -> None:
        self.enabled = enabled
        self.handle = None
        self.writer = None
        self.path = None
        if not enabled:
            return
        if output_path is None:
            from run_storage import create_run_directory
            self.path = create_run_directory(project_root) / "mcl.csv"
        else:
            output_path.parent.mkdir(parents=True, exist_ok=True)
            self.path = output_path
        self.handle = self.path.open("w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.handle, fieldnames=self.FIELDNAMES)
        self.writer.writeheader()
        self.handle.flush()

    def write(self, time_s: float, pose, state: str, confidence: float, diagnostics: dict, hypotheses) -> None:
        if self.writer is None:
            return
        top = hypotheses[0][0] if hypotheses else 0.0
        second = hypotheses[1][0] if len(hypotheses) > 1 else 0.0
        third = hypotheses[2][0] if len(hypotheses) > 2 else 0.0
        top_pose = hypotheses[0][1] if hypotheses else None
        second_pose = hypotheses[1][1] if len(hypotheses) > 1 else None
        third_pose = hypotheses[2][1] if len(hypotheses) > 2 else None
        self.writer.writerow(
            {
                "time_s": f"{time_s:.3f}",
                "mcl_x_m": f"{pose.x:.6f}",
                "mcl_y_m": f"{pose.y:.6f}",
                "mcl_theta_rad": f"{pose.theta:.6f}",
                "state": state,
                "confidence": f"{confidence:.6f}",
                "ess": diagnostics.get("ess", ""),
                "position_spread_m": diagnostics.get("position_spread_m", ""),
                "heading_spread_rad": diagnostics.get("heading_spread_rad", ""),
                "dominant_position_spread_m": diagnostics.get("dominant_position_spread_m", ""),
                "dominant_heading_spread_rad": diagnostics.get("dominant_heading_spread_rad", ""),
                "dominant_particle_fraction": diagnostics.get("dominant_particle_fraction", ""),
                "measurement_score": diagnostics.get("measurement_score", ""),
                "bad_measurement_count": diagnostics.get("bad_measurement_count", ""),
                "recovery_active": int(bool(diagnostics.get("recovery_active", False))),
                "recovery_ambiguous": int(bool(diagnostics.get("recovery_ambiguous", False))),
                "recovery_count": diagnostics.get("recovery_count", ""),
                "recovery_hypothesis_count": diagnostics.get(
                    "recovery_hypothesis_count", ""
                ),
                "wall_rejected_particles_step": diagnostics.get("wall_rejected_particles_step", 0),
                "wall_rejected_modes_step": diagnostics.get("wall_rejected_modes_step", 0),
                "wall_rejected_total": diagnostics.get("wall_rejected_total", 0),
                "recovery_translation_m": diagnostics.get("recovery_translation_m", ""),
                "recovery_observation_count": diagnostics.get("recovery_observation_count", ""),
                "recovery_distinctive_observation_count": diagnostics.get(
                    "recovery_distinctive_observation_count", 0
                ),
                "recovery_distinctive_total_hits": diagnostics.get(
                    "recovery_distinctive_total_hits", 0
                ),
                "recovery_distinctive_last_hits": diagnostics.get(
                    "recovery_distinctive_last_hits", 0
                ),
                "recovery_scan_alignment_count": diagnostics.get("recovery_scan_alignment_count", 0),
                "tracking_robust_scan_input_beams": diagnostics.get(
                    "tracking_robust_scan_input_beams", 0
                ),
                "tracking_robust_scan_used_beams": diagnostics.get(
                    "tracking_robust_scan_used_beams", 0
                ),
                "tracking_robust_scan_active": int(bool(diagnostics.get(
                    "tracking_robust_scan_active", False
                ))),
                "tracking_boundary_hold_distance_m": f"{float(diagnostics.get(
                    "tracking_boundary_hold_distance_m", 0.0
                )):.6f}",
                "tracking_boundary_hold_count": int(diagnostics.get(
                    "tracking_boundary_hold_count", 0
                )),
                "tracking_heading_refinement_count": int(diagnostics.get(
                    "tracking_heading_refinement_count", 0
                )),
                "tracking_heading_refinement_total_rad": f"{float(diagnostics.get(
                    'tracking_heading_refinement_total_rad', 0.0
                )):.6f}",
                "tracking_heading_refinement_last_rad": f"{float(diagnostics.get(
                    'tracking_heading_refinement_last_rad', 0.0
                )):.6f}",
                "tracking_heading_refinement_last_improvement": f"{float(diagnostics.get(
                    'tracking_heading_refinement_last_improvement', 0.0
                )):.6f}",
                "recovery_top_mean_score": (
                    "" if diagnostics.get("recovery_top_mean_score") is None
                    else f"{diagnostics['recovery_top_mean_score']:.6f}"
                ),
                "recovery_best_competing_mean_score": (
                    "" if diagnostics.get("recovery_best_competing_mean_score") is None
                    else f"{diagnostics['recovery_best_competing_mean_score']:.6f}"
                ),
                "top_hypothesis_probability": top,
                "second_hypothesis_probability": second,
                "third_hypothesis_probability": third,
                "top_hypothesis_x_m": "" if top_pose is None else f"{top_pose.x:.6f}",
                "top_hypothesis_y_m": "" if top_pose is None else f"{top_pose.y:.6f}",
                "top_hypothesis_theta_rad": "" if top_pose is None else f"{top_pose.theta:.6f}",
                "second_hypothesis_x_m": "" if second_pose is None else f"{second_pose.x:.6f}",
                "second_hypothesis_y_m": "" if second_pose is None else f"{second_pose.y:.6f}",
                "second_hypothesis_theta_rad": "" if second_pose is None else f"{second_pose.theta:.6f}",
                "third_hypothesis_x_m": "" if third_pose is None else f"{third_pose.x:.6f}",
                "third_hypothesis_y_m": "" if third_pose is None else f"{third_pose.y:.6f}",
                "third_hypothesis_theta_rad": "" if third_pose is None else f"{third_pose.theta:.6f}",
                "just_recovered": int(bool(diagnostics.get("just_recovered", False))),
                "recovery_competitor_score_margin": (
                    "" if diagnostics.get("recovery_competitor_score_margin") is None
                    else f"{diagnostics['recovery_competitor_score_margin']:.6f}"
                ),
                "recovery_evidence_ready": int(bool(diagnostics.get("recovery_evidence_ready", False))),
                "cautious_navigation_active": int(bool(diagnostics.get("cautious_navigation_active", False))),
                "cautious_navigation_reason": diagnostics.get("cautious_navigation_reason", ""),
                "active_exploration_strategy": diagnostics.get("active_exploration_strategy", "disabled"),
                "active_exploration_stop_reason": diagnostics.get("active_exploration_stop_reason", ""),
                "active_exploration_action_count": diagnostics.get("active_exploration_action_count", ""),
                "active_exploration_fallback_count": diagnostics.get("active_exploration_fallback_count", ""),
                "active_exploration_selected_turn_rad": diagnostics.get("active_exploration_selected_turn_rad", ""),
                "active_exploration_predicted_gain": diagnostics.get("active_exploration_predicted_gain", ""),
                "active_exploration_lookahead_m": diagnostics.get("active_exploration_lookahead_m", ""),
                "recovery_global_refresh_count": diagnostics.get("recovery_global_refresh_count", 0),
                "recovery_global_new_modes": diagnostics.get("recovery_global_new_modes", 0),
                "active_exploration_used_fallback": (
                    int(bool(diagnostics["active_exploration_used_fallback"]))
                    if "active_exploration_used_fallback" in diagnostics else ""
                ),
            }
        )

    def flush(self) -> None:
        if self.handle is not None:
            self.handle.flush()

    def close(self) -> None:
        """Flush and release the debug CSV after a Webots session ends."""
        if self.handle is not None and not self.handle.closed:
            self.handle.close()
