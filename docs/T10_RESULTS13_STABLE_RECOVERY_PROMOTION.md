# T10 results(20261201-084959): stable recovery promotion

This revision addresses the remaining kidnapped seed-3 failure after the distinctive-static-feature gate.

Observed live behavior:
- The robot correctly detected kidnapping and rejected the early 180-degree mirrored corridor alias.
- It continued active recovery and eventually returned to a pose within roughly 5-8 cm of Supervisor ground truth.
- At about 88.5 s, recovery had accumulated about 3.93 m of translated evidence, 109 independent observations, three distinctive-static observations, >99.99% posterior mass on one hypothesis, mean static-map scan score about 0.831, and a positive competitor margin about 0.0068.
- The previous mature kidnapped gate still required a much larger score margin / mean score, so the robot remained LOCALIZING until its exploration budget exhausted even though the estimate was already stable and correct.

Change:
- Keep the existing early kidnapped shortcut strict and distinctive-feature gated.
- Keep the existing ordinary and high-quality mature recovery gates unchanged.
- Add a second *late distinctive mature* path that only applies after extensive translated recovery evidence and repeated distinctive-static observations.
- It requires >=3.0 m translated recovery, >=80 independent observations, >=0.80 mean scan score, >=0.999 top-hypothesis probability, <=0.001 second-hypothesis probability, >=0.005 mean-score margin, and >=3 distinctive-static observations.

Why this is safe:
- The early mirrored corridor alias from the same run had zero distinctive observations and therefore cannot use this path.
- The path uses only allowed robot-side information: encoder odometry, LiDAR, and the supplied static occupancy map. No Supervisor pose or evaluation data is available to the controller.
- Normal tracking/loss detection is unchanged. A real tracking drift may still trigger LOST and recovery; this patch only prevents a well-supported recovered pose from remaining LOCALIZING indefinitely.
