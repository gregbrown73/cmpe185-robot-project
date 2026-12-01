# T6/T7 A* route-display refinements (2026-11-29)

## Diagnosis from user Webots logs and screenshots

- **This is primarily a rendering issue, not evidence of a broken A* search.** The former student display drew every point of each installed route, including already-reached segments. With a moving robot this looked like a route originating at a stale position.
- T6 A* is **event-driven**. It runs when a mission goal changes, a confirmed dynamic obstacle triggers replanning, a path becomes invalid, or localization recovers. It does not run every 32-ms control tick.
- In the uploaded mission/obstacle bundle, the evaluation Supervisor recorded four ground-truth goals reached and zero collisions in each case. The obstacle case recorded 15 blocked-route replans. These do **not** imply that the final controller `mission_complete` flag was set: it remained false when the automated Supervisor ended the test after ground-truth HOME reached tolerance. Treat this as a separate follow-up when verifying the final goal completion handshake.

## Display changes

1. Draw only the **remaining** route polyline, from the active route target through future points, in solid blue. Previously traversed segments no longer linger on screen.
2. Draw a **dashed light-blue connector** from the current estimated robot pose to its active follower target. This is not a new A* path and may cross areas the local avoidance controller steers around. Solid blue remains the A* plan; dashed blue is current pose-to-target visualization only.
3. Hide the route when MCL is not trustworthy or the mission is complete. In that case the header reports the route as paused.
4. Show `A* route vN` in the student display to identify discrete replanning events; show `route target` rather than a potentially confusing mission waypoint number.
5. Reduce the student robot marker diameter from ten pixels to six pixels, and shorten its heading arrow. Reduce MCL pose and odometry markers likewise; retain the distinct particles and hypothesis-heading arrows. This changes **only the display**, not the robot footprint, localization confidence, sensing, or navigation controls.

## Testing

Run in the project root:

```cmd
py tools\validate_project.py
py -m unittest discover -s tests -v
py tools\run_task67_scenarios.py --scenario all --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

Inspect the student display in a full mission and an obstacle trial: blue solid lines should lose completed legs as the robot advances; the dashed segment should follow the current red pose and point toward the next active target, and `A* route vN` should change only on a new plan. The smaller red marker should obscure fewer cyan LiDAR points. Capture the `results/task67_bundles/` ZIP for comparison.

Webots is not installed in the development environment; live display verification must occur on the user's workstation.
