# T10 Results(11) LiDAR / Recovery Consistency Fix

The full seed-1 Task10 suite showed two related failures despite successful
nominal and blocked-route runs:

- uncertain_start could localize correctly, later drift, and accept Goal A with
  a poor full-scan/static-map score (~0.45), poisoning the ordered goal sequence;
- kidnapped_robot could remain TRACKING on the pre-kidnap pose because a trusted
  dynamic-obstacle layer forced bad_measurement_count back to zero even while
  the full static-map scan score stayed near 0.28-0.35.

This revision keeps the full LiDAR scan for MCL and makes three targeted changes:

1. A trusted dynamic obstacle suppresses only moderate static-map mismatch.
   A severe full-scan mismatch (<0.50) still accumulates toward LOST.
2. Only trusted T7 dynamic cells, never provisional cells from an unconfirmed
   pose, may soften MCL loss detection.
3. TRACKING goal handoff requires measurement_score >=0.60. This does not use
   Supervisor truth and does not change the physical goal tolerance.
4. Active exploration checks static-map safety for plausible retained modes
   (>=2% posterior or explicit scan-tied alternatives), not every numerical
   posterior ghost. Live LiDAR remains the final physical safety check.

No Supervisor pose, GPS, evaluation metrics, or oracle blocker location is used
by the robot controller.
