# Results(9) recovery stall-timer fix

- Active localization/recovery no longer triggers the navigation stall timer.
- Exiting localization resets the navigation stall window so route-following gets a fresh chance to resume.
- Controller localization, heading stabilization, max-speed travel, obstacle logic, and recovery thresholds are otherwise unchanged.
- Motivated by kidnapped seed 2 in results(9): TRACKING recovered at ~129.5 s, max-speed drive resumed at ~135.8 s, but the old 95 s stall timer terminated at 136.256 s.
