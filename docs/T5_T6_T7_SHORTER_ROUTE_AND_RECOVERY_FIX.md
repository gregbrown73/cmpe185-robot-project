# T5/T6/T7: shorter-route review, temporary obstacle cleanup, and cautious recovery

This patch follows the Nov 29 Webots run archive `run_20261129_200004_981405_p20572.zip`.

## Findings from that run

- In one mission the controller reached Goals A/B/C, then tried to reach HOME by the upper corridor and repeatedly returned `INVALID_START` at about `(0.28, 0.30) m`. A saved planning-grid snapshot classified that otherwise free static-map cell as dynamically inflated obstacle (value `2`).
- Another recorded mission used the lower corridor and reached approximately 0.14 m from HOME. Thus the controller does not have a hardcoded upper pass-through point: A* generates the intermediate points based on current grid occupancy.
- The unblocked static-map A* C-to-HOME path is approximately 7.86 m and passes through the lower corridor.
- Kidnapped recovery alternated between `CAUTIOUS_NAVIGATION_STARTED` and `CAUTIOUS_NAVIGATION_STOPPED` four times; recovery eventually exhausted its budget without verifying `TRACKING`.

## Code updates

1. **Temporary LiDAR occupancy**: confirmed cells can be removed after three consecutive scans with a ray continuing more than 0.20 m beyond that cell. Real surfaces still extend their TTL on fresh hits. This is a bounded, conservative free-space update, not a hardcoded blocker position.
2. **Blocked start**: if the current position lies in *temporary inflated padding* but is physically clear, allow a bounded grid escape (up to 12 cardinal cells), with an approximately 0.055 m close-range footprint margin and existing live LiDAR safety. Do not open occupied physical cells. The prior five-cell short static-margin escape is unchanged.
3. **Shorter-route replacement**: when temporary occupancy changes, occasionally compare the active remaining route against a freshly computed A* path. Only replace it if the new path is over 0.60 m and 15% shorter. This can switch from an unnecessary upper detour to a newly available lower route **without fixed transit waypoints**. Printed `T6` messages include generated route length, point count, temporary cells, and replanning reason.
4. **Cautious localization**: after strict entry criteria have been met, allow small probability/particle-spread fluctuations without immediately stopping A*. Immediately revoke permission for substantial ambiguity, bad scans, a major winner-pose jump, or leaving `LOCALIZING` for a bad state. This does **not** declare `TRACKING` and does not alter MCL's original final recovery criteria.
5. **Unconfirmed pose isolation**: during cautious navigation, do not insert new world-positioned temporary obstacles using the provisional kidnapped pose. Real-time LiDAR collision avoidance remains enabled. Verified `TRACKING` continues normal T7 obstacle learning.

## Validation

The original and additional Python unit tests, static validator, and offline deterministic mission should pass. The deterministic baseline trace has unchanged bytes relative to the immediately preceding fine-map version. Historical `reference/` and `results/` files are not modified.

These are offline checks, not proof of full Webots completion or kidnapped recovery. The new 0.055 m start-padding exception warrants particular attention to physical clearance in Webots.

## Webots check (CMD)

Run only the T7 blocker test (no unnecessary clean mission):

```cmd
py tools\run_task67_scenarios.py --scenario obstacle --bundle-results --rendering --webots "C:\Users\natch\AppData\Local\Programs\Webots\msys64\mingw64\bin\webots.exe"
```

Look for: correct continuation around a moved red block, a shorter replacement path after the temporary cells clear, and no repeated `INVALID_START` from a free but temporarily padded start. If still stuck, share the new run folder, including `last_no_path_grid.csv` and `last_no_path.json`.

For T5, use one manual `K` kidnapping and observe whether the controller stays in `cautious_drive` longer, returns to `TRACKING`, or legitimately stops after its movement budget. Do not treat a provisional pose as confirmed.
