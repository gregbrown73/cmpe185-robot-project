# T10 results(6): goal-completion stability update

The primary success criterion is physical goal-to-goal navigation.  The results(6)
smoke batch reached A+B in 5/8 trials, including both kidnapped_robot trials.
Normal route translation was already at the configured 0.1256 m/s maximum in
nearly all moving samples, so this revision preserves that speed policy.

Two targeted changes were made from the saved evidence:

1. Known-start nominal initialization now uses a tighter Gaussian prior
   (0.10 m position, 0.15 rad heading) around the configured HOME pose.  The
   uncertain_start matrix case still forces global_free_space initialization.
   This addresses nominal seed 2, which entered TRACKING immediately with about
   0.16 m position bias and then falsely handed off A/B/C while Supervisor had
   confirmed no goals.

2. Full-scan MCL is retained, but the bad-static-scan kidnapping counter is
   suppressed while the independent trusted T7 obstacle layer has a confirmed
   temporary obstacle active.  The red blocker is intentionally absent from the
   static map, so its returns are expected to reduce static-map scan agreement.
   The obstacle TTL is bounded; ordinary loss detection resumes immediately when
   it expires.  Particle/map validity and spread checks remain active, and no
   Supervisor/evaluation ground truth is used.

This targets uncertain-start seed 1 and blocked-route seed 2, which both became
LOST near confirmed temporary obstacle activity even though they later recovered
near the correct physical pose.

Validation: 408 Python tests pass, static project validation passes, and the
deterministic baseline completes all four ordered goals with no collision.
