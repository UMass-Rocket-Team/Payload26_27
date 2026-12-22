# Simulated actuator-response experiment (test only)

The launch default remains the stock plugin. Build `rover_sim_response` to use
`experimental_motor_response_tau_s:=0.05 experimental_motor_response_order:=2`.
This uncalibrated velocity response preserves the command interface; it models neither motor torque
nor electrical dynamics. `off` selects the original model; `0` instruments stock
behavior through the same physics callback. The stock hardware plugin still
writes targets in PreUpdate at priority 0; the experiment filters those targets
at priority 100 before Physics::Update. It uses Gazebo UpdateInfo timing, not the
hardware-interface ROS clock (which can lag/repeat). No sensor averaging or restamping.
The earlier 50 ms candidate is rejected; its recordings remain available.
The 100 ms first-order candidate passes capture but fails the full route. The
current two-stage experiment uses `--tau 0.05 --order 2` in `run_capture.py`, or
`--motor-response-tau 0.05 --motor-response-order 2` in the perception runner.
Tau is per pole; two 50 ms poles have 100 ms total mean lag. The stock/default
order remains 1 and response remains off unless explicitly requested.

Before recording, the numerical capture gate is:

- Every settled start/stop transition: signed X impulse residual against native
  pose-derived velocity change <= max(0.01 m/s, 5% of |delta velocity|), for
  published 100 Hz data AND each of ten offline instantaneous sampling phases.
- The physics-rate integral must agree within 0.005 m/s, to validate the oracle.
- Full active-window sampled residual <= 0.01 m/s; no missing/duplicate/out-of-order
  1 ms physics or 10 ms IMU stamps within the complete active interval.
- Each nonzero held speed must be within 0.01 m/s of requested speed after
  settling. Settled means native speed within 0.005 m/s of the held value for
  0.2 s. Report settling time and stopping distance; these are characterization,
  not braking acceptance limits. Report both source and downstream timeouts.
- Published/native IMU and physics-component alignment must be checked explicitly.
  Offline phases are diagnostic resampling only, never runtime sensor changes.

The 0.01 m/s impulse floor is 3.3% of the full 0.30 m/s transition; it is a
bounded simulation input-fidelity target, not a mission/localization tolerance.
The 5% relative criterion limits systematic acquisition bias. The 0.005 m/s
physics check is stricter so an invalid oracle cannot validate the candidate.
No candidate is accepted from plots or freshness alone. Preserve whole failures.

## Authorized closeout gates

The user requested all remaining work after reviewing the 50 ms failure. Test
100 ms with the SAME capture criteria above, at request offsets 3 and 7 ms.
Before reading those results, the additional bounded simulation checks are:

- Nominal 0.30 m/s stop: settle within 1.5 s and travel <=0.20 m.
- Source silence at 0.20 m/s: settle within 1.5 s and travel <=0.16 m.
- Gateway exit at 0.20 m/s: settle within 1.0 s and travel <=0.14 m.
- Start/hold at 0.30 m/s: settle within 1.5 s, with the original steady-speed
  criterion. These allow the existing 1 s commanded ramp plus bounded actuator
  lag; timeout limits include existing watchdog delay. They are simulation
  characterization limits, not real-motor calibration or hardware safety limits.
- Then run stock/candidate localization smoke and complete stock-LiDAR routes.
  Candidate smoke peak canonical/native disagreement <=0.30 m XY / 5 degrees;
  full route <=0.50 m XY / 5 degrees throughout the complete script. These
  development gates require useful accuracy along this short route, and do not
  substitute for mission tolerances. No changing thresholds after observing runs.
- Keep the existing nine native route checkpoint tolerances (0.25 m / 0.25 rad),
  require all nine and zero conservative footprint-overlap samples. Keep missing
  small-target detections in the results; motor dynamics must not be called a
  LiDAR sampling fix. Inspect TF, sensor, odometry and health gaps independently.
- Target development-host RTF >=0.8, peak summed process RSS <2.5 GiB, and mean
  CPU <300% of one core for the integrated candidate. Report matched workload
  overhead; these broad VM checks are not rover-compute acceptance.

Do not automatically adopt a default to claim closure. Close the tested
simulation candidate only to the extent supported by these gates, and retain
any localization, health, perception or hardware limitation explicitly.

Inside the sourced Jazzy container, from `Rover/`:

```bash
colcon build --base-paths src --packages-select rover_sim_response --executor sequential
source install/local_setup.bash
cmake -S tests/motor_response/observer -B artifacts/motor-response/observer-build
cmake --build artifacts/motor-response/observer-build -j2
python3 tests/motor_response/run_capture.py --tau off --phase-ms 0 \
  --output artifacts/motor-response/NEW-stock
python3 tests/motor_response/run_capture.py --tau 0.05 --order 2 --phase-ms 0 \
  --output artifacts/motor-response/NEW-candidate
python3 tests/motor_response/score_capture.py artifacts/motor-response/NEW-stock \
  artifacts/motor-response/NEW-candidate
```

Requests use simulation-clock timing through `/rover/cmd_vel`, with the unchanged
gateway as sole downstream publisher. The complete recording includes initial
settling, forward/reverse start/hold/stop, request-source silence, recovery,
gateway exit, controller timeout, and final settling. The gateway still ramps
using monotonic wall time. Identical request scripts do not guarantee identical
realized gateway traces under different scheduling; compare the recorded traces.
Stock LiDAR runs, but the estimator and perception pipeline do not run in this
acceleration gate. All native pose/orientation and physics signals are offline
evidence. The observer requests wheel feedback and reads IMU acceleration at
every physics step; it does not use cached base-link velocity as truth.


## User acceptance — December 21, 2026

The user accepted the measured two-stage stock-LiDAR result as a pass and closed
this simulation component with accepted limitations. The complete repeat passed
9/9 native checkpoints with complete IMU/TF records and zero conservative
overlaps, while peak XY disagreement was 0.70016 m. The original 0.50 m gate
and scorer remain unchanged and still report FAIL for that measurement. The
separate dense profile remains rejected. Response defaults remain off; hardware
calibration and default adoption are separate decisions. See the
[final validation record](../../../docs/rover_docs/simulation_motor_response_closeout.md).
