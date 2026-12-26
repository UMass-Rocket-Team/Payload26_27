# Navigation D first lane with the S/v2 selector

December 26, 2026, Eastern time. **Both scorers returned FAIL.** The tracker
canceled the only FollowPath after its original 37 s steady deadline. The
rover stopped in FAULT. **The one approved attempt is exhausted.** Component D
remains PARTIAL and the goal is paused for review before further driving.

[L, the complete recording and analysis](../../Rover/artifacts/navigation/d-selector-first-lane-20261226T165144049214056Z/)
contains `first-lane/`, the only trial. [S](../../Rover/artifacts/navigation/d-selector-timing-20261226T014441699576759Z/)
is the [qualified stationary set](navigation_component_d_selector_timing_report.md).
The [earlier failed lane](navigation_component_d_phase3_first_lane_report.md)
remains separate. Paths below are relative to L.

## One early command, held and released

All 733 track stamps in `first-lane/commands.json` match the selector's own
receipt trace in order. There were 730 immediate forwards, one release
and two zero commands received after revocation. No track stamp was zero.
Exactly one receipt had negative age. The armed selector read ROS **11.493 s**
for stamp **11.494 s**. It held the command and released it once after its
local clock reached 11.494 s. No early command was rejected or expired.
The matching selected message retained stamp, frame, 0.15 m/s linear speed
and −0.00000214001 rad/s angular speed.

| Selector event | Steady ns from receipt |
| --- | ---: |
| Pending slot recorded | 44,750 |
| Local clock post-update hook | 216,250 |
| Release decision | 683,998 |
| Trace after publish returned | 730,248 |
| Expiry boundary | 2,000,000 |

See `first-lane/selector-timing.json`, `first-lane/selected.json` and
`authority-review.json`. These measure the selector. The gateway publishes
on its own cadence. One release cannot establish sufficiency of 2 ms for
other runs or recover the missing callback timing in the earlier lane.

## Why the rover kept moving

The only request was segment 0 of the original 2.4 m lane, followed by
one cancellation and two stop requests. The controller slowed near the
target, kept issuing positive forward commands, then increased speed and
steered away during that same FollowPath. There was no Spin request,
additional segment or re-arm. The first tracker fault was
`action deadline exceeded`, with no earlier loss of authority or input latch.

The strongest evidence for missed completion is a discrepancy in **lateral
velocity near the goal**. The fixture uses StoppedGoalChecker with 0.05 m
and 5° pose tolerances, 0.01 m/s translation and 0.03 rad/s rotation.
Using the recorded reference at ROS 9.272999999 s gives an odom-frame
target of (2.408495, 0.000000) m. All 41 matched /odom and TF samples
inside the pose tolerances (26.273–29.910 s) exceeded 0.01 m/s in planar
speed. The minimum was **0.012228 m/s**.

| At ROS 27.728 s, the closest estimated pose | Value |
| --- | ---: |
| Estimated distance to target | 0.003128 m |
| Estimated body forward / lateral velocity | −0.000163 / +0.013236 m/s |
| Estimated planar speed / yaw rate | 0.013237 m/s / −0.000055 rad/s |
| Simulated planar speed / absolute lateral velocity | 0.005000 m/s / <0.000001 m/s |
| Physical x in the simulation | 2.418910 m |

At ten consecutive samples between 27.455 and 28.273 s, simulated planar
speed was at most 0.01 m/s. Absolute simulated lateral velocity was below
0.000001 m/s, while estimated lateral velocity was 0.011530–0.013236 m/s.
Estimated yaw rate magnitude stayed below 0.000076 rad/s at those samples.
The upstream enriched and canonical linear vectors were identical at all
41 stamps. Five qualified forward wheel updates occurred in the pose
window. At the first, 27.728 s, the logged filter y velocity went from
0.013237 to 0.013246 m/s. The discrepancy was already present before that
update. The evidence places it upstream of the canonical adapter.

`review-lane.py` computes physical velocity offline by centered differences
of the 1 ms physics positions at each pose stamp (at most 1 ns rounding),
then projects onto the simulated body axes. Simulator truth never fed the
runtime. The recorded velocities are consistent with the stopped-speed
check blocking completion. The exact pose and velocity used on each
controller cycle, the checker result and the filter mechanism producing
the lateral error remain unobserved. A close intermediate pose cannot
substitute for the final endpoint.

## Full attempt and stop

The request at ROS 9.660 s timed out at 41.160 s after 37.00055 steady
seconds. Cancellation was acknowledged. The selector's first sustained
zero had stamp 41.160 s (178 remaining zeros), and downstream sustained
zero began at 41.585 s (163 remaining zeros). The immediate fault
snapshot had `stopped=false`. The tracker verified stopped at 42.222 s
and retained FAULT. The zero-request marker was 41.190 s. The complete
scoring window spans 9.383–46.312 s and includes the full six steady
seconds of observation after that marker.

| Original gate | Measured result |
| --- | --- |
| Input fidelity | PASS, 36,930 native, received and callback IMUs with zero missing, duplicates, future callbacks or stamp error |
| Integration | 37,336 intervals, 36.929 s, no gaps, overlaps or negative intervals |
| Intake | Peak ROS age 65 ms, steady age 71.902 ms, queue 65, no latch |
| Tracking | FAIL, deadline exceeded |
| Physical endpoint | FAIL, (3.170324, −1.273141) m in the initial body frame, error 1.488048 m against 0.10 m |
| Heading and cross-track | FAIL, 1.901682 rad against 10° and 1.273141 m p95 against 0.10 m |
| Physical late stop | PASS, 4,123 samples, peak linear and angular speeds zero |
| Estimated late stop | PASS, 45 samples, peaks 0.002642 m/s and 0.000184 rad/s |

`original-score.json` and `qualified-score.json` agree on every numerical
field and status. The unchanged P3 `export-scores.py` calls both full
`score()` functions and converts NumPy int64 to exact JSON integers with
a round-trip check. The original scorer hash is
`82cd1962e2d24148131f5f898c7ffc40bf1f4d73501e85dd72e181d010cb0761`.
The qualified scorer hash is
`02c8abcea660fd5f51d3b720827b82a57259de91ff2392519f8e889f679f0e47`.

## Preflight, transport and preservation

- `preflight.json` includes all 63 S pins plus three saved S estimator
  copies. Re-scoring reproduced all three reports exactly. Schema checks,
  roles, partitions, selector and procedure identities passed twice before
  launch. All 66 files were rechecked after the run.
- The supervisor used S/v2 and the S aided-2 command with the original
  estimator, all four loopback profiles, `--experimental-track-clock-wait`,
  the three S reports, domain 219 and seed 42. It would interrupt startup
  if any transport remained unverified at the ownership checkpoint.
  The last live identity check finished 9.688 s before validation began.
  Each process matched its expected executable, loaded libraries and XML.
  Sampled DDS receivers used 127.0.0.1 with no observed SHM threads.
  Samples bracketed the full window. One transient /proc thread read
  failure remains in the network audit. See `live-checks.jsonl` and
  `first-lane-transport-validation.json`.
- The installed selector files and launch setting matched S. All 53 drive
  controller parameters matched. Of 83 estimator parameters only the
  run-specific log directory differed. Model, geometry, ownership, route,
  thresholds and guards were unchanged. All eight lifecycle transitions
  were acknowledged and the three supervised processes exited zero.
  The simulation log retains a disarmed startup gateway timestamp rejection
  and gateway and body odometry exits of −2 after teardown SIGINT.
- All 535 cloud hashes matched. The trial logs, original candidate logs,
  initial and final manifests and source snapshots are preserved. The
  original candidate logs and stopped container state were restored.
  See `closeout.json` and `final-changes.json`.

The following commands document the completed sequence. Preserve L and S.
No repeat is authorized. The supervisor refuses to reuse this destination.

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
S=$PWD/artifacts/navigation/d-selector-timing-20261226T014441699576759Z
L=$PWD/artifacts/navigation/d-selector-first-lane-20261226T165144049214056Z
source "$S/v2/install/local_setup.bash"
python3 -B "$L/preflight.py"
python3 -B "$L/run-once.py"
python3 -B "$L/audit_lane.py" first-lane
python3 -B "$L/export-scores.py"
python3 -B "$L/review-lane.py"
```

## Next review decision

Consider an **offline-only investigation** of this recording. Compare the
lateral velocity buildup with attitude, IMU propagation, scan registration
and wheel updates, then check which controller inputs can be reconstructed.
If per-cycle goal-checker inputs cannot be recovered, propose a separate
trace for review. No repair, limit change, retry, turn, default adoption
or further driving is approved. Any relevant implementation change requires
fresh stationary qualification.
