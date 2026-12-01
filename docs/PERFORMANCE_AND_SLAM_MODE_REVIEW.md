# Performance tuning and learned-map mode review (November 30, 2026)

## Runtime config experiment

- `localization.particle_count_recommendation`: **300 -> 150**.
- `localization.maximum_lidar_beams`: **60 -> 40**.
- Full maximum likelihood score workload: **18,000 -> 6,000 particle x beam pairings/update (67% fewer)**. Overall simulator speedup may be much smaller because this is one of many workloads.
- These two settings affect the static-map MCL controller (including its `occupancy_mapping` extension); **they do not change the separate `slam` mode**. SLAM's mapping, scan matching, and navigation use their own cadence and LiDAR sampling settings.
- The MCL reduction is a speed/accuracy tradeoff. Test nominal tracking and uncertain-start/kidnapped recovery before adopting these settings for the required final evaluation dataset. Reducing particles can harm global recovery.
- Webots Fast mode is already the maximum permitted simulation mode; measured 2.24x is simulation elapsed time divided by wall-clock elapsed time, not the robot's physical motor speed. Do not increase wheel speed to mask CPU bottlenecks.

## Assignment clarification

Primary assignment: `docs/8 CMPE 185 Group Project.pdf`, pages 10, 13 and 15.
- Page 15 accepts **occupancy-grid mapping OR full SLAM** as the selected extension; both are not required by the PDF.
- Pages 10 and 13 require kidnapping recovery in the core MCL-localization system and scenario tests. They do **not** require a kidnapped-robot recovery feature inside the SLAM extension.
- The proposal/task plan selected full SLAM, which is a team commitment beyond the PDF's either/or minimum.

## Mapping vs. SLAM: same appearance, different pose source

- `occupancy_mapping`: MCL uses the **supplied static occupancy map** to localize, then LiDAR points build an independent visualization-only learned grid. The generated grid does not correct pose or drive A*.
- `slam`: no supplied obstacle map. Wheel odometry predicts the pose, LiDAR matches against **previously learned** occupied cells to adjust the estimate, and the corrected pose updates the grid. A* plans through observed-free cells and the controller explores frontiers when needed to navigate known goal *coordinates*. This is lightweight local scan-matching SLAM, not pose-graph SLAM with global loop closure.
- Both modes can show known A, B, C, HOME markers because knowing target positions is not equivalent to knowing the walls or current pose.
- If K teleports the robot in SLAM mode, the local scan matcher does not perform global re-localization. New scans can be projected using a wrong pose and corrupt the map; disconnected, shifted walls are an expected limitation. **Do not test kidnapping in SLAM mode** for this project. Use the original MCL mode for the required kidnapping scenario.

## Submitted run review

Input archive: `run_20261129_232728_979617_p23024.zip`.
- Occupancy mapping/MCL run: finished 4/4 goals at about 397.7 simulated seconds, zero Supervisor collision episodes, and about 0.027 m final position error.
- SLAM run: manually interrupted at about 526.85 simulated seconds while targeting B; ground-truth progress 1/4, no recorded collision episodes, and final position error about 1.16 m. This is **not** evidence of successful full-building SLAM navigation. The run is further complicated by the user-triggered kidnapping event, which SLAM is intentionally not designed to recover from.
- The screenshot showed `[WinError 5] Access is denied` while writing a `live.json` snapshot. A brief atomic-file-replace retry has been added in `mapping.py` to handle short viewer/file-handle contention on Windows. The controller already continues even if a snapshot cannot be updated; permanent access-denied conditions may still require checking folder permissions/antivirus locks.

## Verification and next test

From project root on Windows CMD:

```
py tools\run_checks.py --full --baseline
py tools\launch_mapping_demo.py --mode occupancy_mapping
py tools\launch_mapping_demo.py --mode slam
```

Close Webots before switching modes. During SLAM run, start at HOME and **do not press K**. Observe progress through all four goals and provide the new run folder if the learned map drifts or navigation stalls. The original student MCL Display is not populated by the SLAM controller, so it may appear black; the independent learned-map popup is the useful display for SLAM.
