"""Summarize a Webots MCL/kidnap trial without changing any experiment files.

This is an OFFLINE analysis tool.  Only the evaluator (never the controller)
may use Supervisor ground-truth logs to check the final estimated pose.
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parents[1]


def read_csv(path: Path) -> list[dict[str, str]]:
    with path.open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def numeric(row: dict, key: str, default: float = 0.0) -> float:
    try:
        return float(row.get(key, ""))
    except (TypeError, ValueError):
        return default


def inspect(rows: list[dict[str, str]]) -> list[str]:
    if not rows:
        raise ValueError("No MCL rows were found")
    final = rows[-1]
    observed_states = [row.get("state", "") for row in rows]
    loss_events = sum(
        current == "LOST" and (index == 0 or observed_states[index - 1] != "LOST")
        for index, current in enumerate(observed_states)
    )
    recovered_events = sum(int(numeric(row, "just_recovered")) for row in rows)
    active = int(numeric(final, "recovery_active"))
    ambiguous = int(numeric(final, "recovery_ambiguous"))
    count = int(numeric(final, "recovery_hypothesis_count"))
    distance = numeric(final, "recovery_translation_m")
    observations = int(numeric(final, "recovery_observation_count"))
    top = numeric(final, "top_hypothesis_probability")
    second = numeric(final, "second_hypothesis_probability")
    margin = numeric(final, "recovery_competitor_score_margin", float("nan"))
    score = numeric(final, "measurement_score")
    evidence_ready = distance >= 0.35 and observations >= 10
    lines = [
        f"Duration: {numeric(final, 'time_s'):.2f} s ({len(rows)} MCL samples)",
        f"States observed: {', '.join(sorted(set(observed_states)))}",
        f"LOST transitions: {loss_events}; one-shot recovery signals: {recovered_events}",
        f"Final state: {final.get('state', 'UNKNOWN')} "
        f"(recovery_active={active}, recovery_ambiguous={ambiguous})",
        f"Hypotheses: {count}; p1={top:.3f}, p2={second:.3f}, "
        f"LiDAR score={score:.3f}",
        f"Exploration: {distance:.3f} m / {observations} translated views; "
        f"evidence_ready={'yes' if evidence_ready else 'no'}",
    ]
    if "wall_rejected_total" in final:
        lines.append(
            "Wall-collision filter: "
            f"{int(numeric(final, 'wall_rejected_total'))} total rejected "
            "particle/mode trajectories "
            f"(last sample: {int(numeric(final, 'wall_rejected_particles_step'))} "
            f"particle, {int(numeric(final, 'wall_rejected_modes_step'))} mode)."
        )
    if math.isfinite(margin):
        lines.append(f"Best-to-most-scan-consistent-alternative score gap: {margin:.3f}")
    # New active-exploration fields are optional for backward compatibility
    # with every historical MCL CSV retained in results/archive/runlogs/.
    if "active_exploration_action_count" in final:
        action_count = max(int(numeric(row, "active_exploration_action_count")) for row in rows)
        fallback_used = any(numeric(row, "active_exploration_used_fallback") > 0 for row in rows)
        fallback_count = max(int(numeric(row, "active_exploration_fallback_count")) for row in rows)
        phases = sorted(set(row.get("active_exploration_strategy", "") for row in rows))
        lines.append(
            f"Active exploration: {action_count} selected action(s); "
            f"fixed-pattern fallback={'yes' if fallback_used else 'no'} "
            f"({fallback_count} cycle(s)); "
            f"phases={', '.join(phase for phase in phases if phase)}"
        )
        stop_reason = final.get("active_exploration_stop_reason", "")
        if stop_reason:
            lines.append(
                f"Recovery MOTION STOPPED: {stop_reason}. "
                "Webots continues; MCL may still be searching, but the robot is stationary."
            )
    if "recovery_global_refresh_count" in final:
        lines.append(
            f"Global scan-match refresh: "
            f"{max(int(numeric(row, 'recovery_global_refresh_count')) for row in rows)} "
            f"event(s); "
            f"{max(int(numeric(row, 'recovery_global_new_modes')) for row in rows)} "
            f"new hypothesis proposal(s)."
        )
    if "active_exploration_lookahead_m" in final:
        max_lookahead = max(numeric(row, "active_exploration_lookahead_m") for row in rows)
        if max_lookahead > 0:
            lines.append(
                f"Active exploration lookahead: up to {max_lookahead:.3f} m "
                "predicted; executed actions remain short and LiDAR-checked."
            )
    if "dominant_particle_fraction" in final:
        fraction = numeric(final, "dominant_particle_fraction")
        if fraction > 0:
            lines.append(
                "Dominant recovery cluster (not global belief): "
                f"particle mass={fraction:.3f}, "
                f"position RMS={numeric(final, 'dominant_position_spread_m'):.3f} m, "
                f"heading RMS={numeric(final, 'dominant_heading_spread_rad'):.3f} rad."
            )
    if "cautious_navigation_active" in final:
        cautious_samples = sum(numeric(row, "cautious_navigation_active") > 0 for row in rows)
        starts = sum(
            numeric(row, "cautious_navigation_active") > 0
            and (i == 0 or numeric(rows[i-1], "cautious_navigation_active") == 0)
            for i, row in enumerate(rows)
        )
        lines.append(
            f"Cautious MCL routing: {starts} entry/entries, {cautious_samples} sample(s), "
            f"currently={'active (UNCONFIRMED pose)' if numeric(final, 'cautious_navigation_active') > 0 else 'inactive'}"
        )
    if loss_events == 0:
        lines.append("Interpretation: no LOST transition recorded; do not treat this as a kidnap recovery test.")
    elif final.get("state") == "TRACKING" and recovered_events:
        lines.append("Interpretation: MCL reports recovered TRACKING; check accuracy against Supervisor truth.")
    elif numeric(final, "cautious_navigation_active") > 0:
        lines.append("Interpretation: provisional low-speed routing while MCL keeps testing the pose; not a verified recovery.")
    elif ambiguous and final.get("state") == "LOCALIZING":
        lines.append("Interpretation: still ambiguous. This is a SAFE non-recovery, not a unique pose.")
    elif active and not evidence_ready:
        lines.append("Interpretation: gathering translated views; continue the single-K test.")
    elif active:
        lines.append("Interpretation: MCL is still searching; do not trust the displayed pose.")
    else:
        lines.append("Interpretation: recovery motion or search inactive without confirmed recovery; inspect controller state.")
    return lines


def verify_truth(mcl: dict[str, str], evaluation_rows: list[dict[str, str]]) -> str:
    """Optional evaluation-only final-pose check; no truth is fed to MCL."""
    if not evaluation_rows:
        return "Supervisor truth: no evaluation samples"
    t = numeric(mcl, "time_s")
    gt = min(evaluation_rows, key=lambda row: abs(numeric(row, "time_s") - t))
    if not all(key in gt for key in ("gt_x_m", "gt_y_m", "gt_theta_rad")):
        return "Supervisor truth: required gt_x_m/gt_y_m/gt_theta_rad fields missing"
    distance = math.hypot(
        numeric(mcl, "mcl_x_m") - numeric(gt, "gt_x_m"),
        numeric(mcl, "mcl_y_m") - numeric(gt, "gt_y_m"),
    )
    heading = abs((numeric(mcl, "mcl_theta_rad") - numeric(gt, "gt_theta_rad") + math.pi)
                  % (2 * math.pi) - math.pi)
    status = mcl.get("state", "")
    return (
        f"Supervisor comparison (evaluation only): pose error={distance:.3f} m, "
        f"heading error={heading:.3f} rad at t~{numeric(gt, 'time_s'):.1f}s. "
        + ("TRACKING pose must be accurate." if status == "TRACKING" else
           "Pose error is not meaningful as a single estimate while belief is ambiguous.")
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mcl", nargs="?", type=Path, help="MCL CSV; defaults to newest results/run_*/mcl.csv (archived legacy logs supported)")
    parser.add_argument("--evaluation", type=Path, help="Optional ground-truth CSV; auto-detected from matching new run folder")
    args = parser.parse_args()
    if args.mcl is None:
        choices = list((PROJECT_ROOT / "results").glob("run_*/mcl.csv"))
        choices += list((PROJECT_ROOT / "results" / "archive" / "runlogs").glob("mcl_*.csv"))
        if not choices:
            parser.error("No MCL CSV found under results/; run Webots first or supply a path")
        args.mcl = max(choices, key=lambda file: file.stat().st_mtime)
    rows = read_csv(args.mcl)
    print(f"MCL log: {args.mcl}")
    for line in inspect(rows):
        print(line)
    evaluation = args.evaluation
    if evaluation is None and args.mcl.name == "mcl.csv":
        matched = sorted(args.mcl.parent.glob("evaluation*.csv"))
        if matched:
            evaluation = matched[-1]
    if evaluation is not None:
        print(f"Evaluation log: {evaluation}")
        print(verify_truth(rows[-1], read_csv(evaluation)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
