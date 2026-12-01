# T10 results(8): heading stabilization + kidnapped recovery follow-up

Observed Webots smoke results from results(8):

- nominal seed 1: A+B reached, final pose error 0.0149 m, final heading error 0.0027 rad.
- uncertain_start seed 2: A+B reached, final pose error 0.0061 m, final heading error 0.0013 rad.
- blocked_route seed 1: A+B reached, final pose error 0.0074 m, final heading error 0.0016 rad.
- kidnapped_robot seed 2: stalled at 0 goals, but by about 40 s the recovered pose was already close to ground truth and remained close through the stop.

The tracking heading refinement never applied in any of the four runs. Its real candidate score gains peaked around 0.007-0.014, below the previous 0.020 application threshold. The minimum score gain is therefore reduced to 0.005 while preserving the narrow +/-0.03 rad search, heading-only correction, 0.015 rad/event maximum, and dynamic-obstacle/recovery disable guards.

The kidnapped run ended with approximately 0.545 m translated recovery evidence, 15 observations, top mean scan score 0.937, competitor mean score 0.908, and effectively all posterior probability on the winning hypothesis. A new strong-evidence kidnapped promotion path accepts this class of recovery after >=0.50 m and >=15 observations only when the winning mode is high-quality and overwhelmingly dominant. The historical early false-convergence case (~0.22 m / 6 views) remains rejected.

No Supervisor pose, evaluation truth, GPS, or oracle obstacle location is used by the robot controller.
