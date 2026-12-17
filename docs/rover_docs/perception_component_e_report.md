# Component E — passive perception health

**Implemented for review; stop before F.**

- Adds `/diagnostics`: STARTING, HEALTHY, DEGRADED, UNAVAILABLE, with
  **0.300 s warning / 0.500 s unavailable** liveness thresholds. Tracks raw
  receipt, processing, acquisition/TF validity and actual costmap activity;
  valid empty output differs from failed/all-invalid input.
- Stale/invalid inputs cannot enter marking/clearing. Expired prerequisites
  freeze updates and retain occupied cells. Fresh input recovers normal outages;
  **rewind requires a full bringup restart**, matching localization. C&C is unchanged.
- Four-package build/regression, followed by final perception rebuild/regression:
  **160 reported tests, zero errors/failures/skips** (includes wrappers).
- Full 80 mm-cube approach, **1.5→0.497 m**: **130/130 marking cells matched**;
  first confirmation **0.712 m**, then no misses. Health reported startup/fault
  intervals and recovery; this is not an always-healthy run or safety acceptance.

**Flags:** corrected mixed-motion smoke still failed its far-field marking audit
(confirmed returns at 5.3–7.6 m); cause remains unresolved. All failed runs are
retained. Clearing stays **disabled**. The approach still had **31 unconfirmed
scans inside 1 m** before first detection; stopping margin remains unverified.

Launch: `ros2 launch launch/perception/terrain_sim.launch.py` from the sourced
container's Rover workspace. Inspect `/diagnostics`, especially
`perception/pipeline`; HEALTHY describes data liveness/validity. Consumers must
also check diagnostic receipt freshness for process failure.

[Shared record](terrain_perception_handoff.md#component-e-implementation-and-review-checkpoint--december-17-2026)
has reproduction, implementation details and the remaining gates.
