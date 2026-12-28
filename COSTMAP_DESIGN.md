# Risk-Aware Asymmetric Costmap Design

Instead of applying a uniform bounding box buffer to every obstacle, our planner inflates safety radii dynamically based on hazard predictability:

| Hazard Class | Safety Inflation Radius | Rationale |
|---|---|---|
| `cattle`, `pedestrian` | **2.5 m** | Highest unpredictability; sudden lateral movement |
| `auto_rickshaw`, `two_wheeler` | **1.8 m** | Moderate weaving and sudden turning behavior |
| `pothole`, `pushcart`, `barricade` | **1.2 m** | Static or slow-moving; tight passing clearance |

This minimizes unnecessary braking while keeping a wide safety margin around vulnerable road users.'
