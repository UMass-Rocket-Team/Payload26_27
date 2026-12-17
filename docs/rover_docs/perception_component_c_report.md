# Component C — classification

December 16, 2026. **Implemented; simulation sensing coverage blocks progression to D.**

- Uses B's plane with fixed provisional **5/15 mm thresholds**, **2 distinct
  candidate points** and an experimental **4 cm** support radius. Duplicate
  returns and unrelated ground points do not provide extra support.
- Publishes original-record obstacle clouds and optional category clouds.
  Clearing remains empty pending D's pass-over validation; missing data is not free space.
- The tested **100 Hz wheel-TF setting is now applied** to simulation bringup.
- Validation: **4 packages built; 126 reported colcon tests, zero failures**;
  separate Python **131 passed / 11 expected GUI skips**. Verified category
  partitions on **280 live scans**; classification took at most **5.3 ms** in these runs.

**Major blocker: stock simulated vertical sampling misses near-field hazards.**
Two stationary angular placements gave:

| Block height × width | Distance from body center | Confirmed placements |
| --- | --- | --- |
| 150 × 150 mm | 1 m | 2/2 |
| 80 × 80 mm | 1 m | **0/2** |
| 40 × 80 mm | 0.5 m | **0/2** |
| 20 × 30 mm | 0.25 m | **0/2** |
| 40 × 80 mm | 0.25 m | 2/2 |
| 80 × 80 mm | 0.5 m | 2/2 |

Missed cases had no matched target returns; nominal and GPU-pixel ray geometry
also found no intersections before the floor. Changing C's thresholds/support
cannot recover those missing measurements. Next: revise and benchmark the
simulated vertical scan coverage within 1 m before D or safety acceptance.

Repeated stationary scans are not independent placements. Matching uses a 5 mm
box-volume margin and world height above 5 mm. Existing tilt/clock/timing limits
remain. No Pi, moving-approach, real-hardware or autonomous-safety acceptance.
Evidence: `Rover/artifacts/perception/component-c/` (ignored); restart details in
the [shared handoff](terrain_perception_handoff.md).

**Approach follow-up:** two drives from 1.5 m to 0.5 m front clearance eventually
confirmed the 80 mm block at ~0.71 m, then had zero further misses. Each remained
unconfirmed for 31 scans (~2.8 s) after entering 1 m. Review the required stopping
margin before treating this as adequate coverage. See the
[short experiment report](perception_approach_experiment.md).
