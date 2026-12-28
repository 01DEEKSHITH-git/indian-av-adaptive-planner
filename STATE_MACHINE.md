# Behavioral State Machine & Path Replanner

The vehicle continuously evaluates Time-To-Collision (TTC) and lateral drivable clearance to switch between 4 discrete states:

1. **`CRUISE`** — Clear path ahead; tracks target speed (`8.0 m/s`) along the road centerline.
2. **`NUDGE_OVERTAKE`** — Triggered when a static or slow obstacle (pothole, auto-rickshaw) blocks the centerline with sufficient lateral clearance; executes a smooth offset (`5.8 m/s`).
3. **`YIELD_OR_CREEP`** — Triggered by unpredictable hazards (cattle, pedestrians) within the caution zone; reduces speed (`3.5 m/s`) while monitoring clearance.
4. **`EMERGENCY_BRAKE`** — Triggered when TTC drops below the critical safety threshold with no safe lateral bypass.
