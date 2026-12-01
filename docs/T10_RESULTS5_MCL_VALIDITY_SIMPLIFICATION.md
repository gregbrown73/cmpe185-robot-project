# T10 Results(5): MCL pose-validity simplification

The results(5) batch showed that five runs destroyed an accurate TRACKING cloud because all 200 particles failed the full-body footprint check in one update near a mapped wall. The map metadata also supplied a 0.20 m planning inflation radius to MCL global free-space sampling, which biases localization away from legitimate near-wall robot centers.

This revision separates localization geometry from navigation clearance:

- A*/navigation retains the physical robot footprint and the existing planning clearances.
- MCL pose validity uses only a small 1 cm center clearance (`validity_robot_radius_m = 0.01`) rather than the full physical body disk.
- MCL global sampling uses no planner inflation (`validity_inflation_radius_m = 0`).
- Low scan agreement must persist for 20 measurement updates before declaring LOST, rather than 8, so a transient red-blocker view does not immediately trigger map-wide recovery. Kidnapping still produces persistent disagreement and therefore still reaches recovery.

No Supervisor pose or evaluation data is available to the robot controller.
