# Navigation D: velocity cause and proposed correction

December 23, 2026. **False-velocity mechanism located; fix PROPOSED ONLY.
D remains PARTIAL / not accepted.** The user authorized investigation until
the cause and a concrete proposal were supported, not production adoption.
No production runtime source, dependency patch, sensor configuration, threshold
or default changed in this checkpoint.

The [full route](navigation_component_d_distributed_route_report.md) failed
before its first turn: physical first-lane error was 5.9 mm, but canonical
velocity stayed around 3.2 cm/s after actual motion stopped. This investigation
separates output conversion, sensor capture, filter receipt and filter state
evolution rather than assuming one of them explains the entire failure.

## What is wrong and why position can still look correct

Point-LIO estimates position, orientation, velocity, accelerometer bias and
gravity as separate state components. The rover's output patch reads the
active IMU-input filter's velocity and rotates it into the sensor/body frame.
The body adapter then projects it into `base_link` and publishes `/odom`.
It does not differentiate the corrected position to obtain velocity.

The remaining false velocity is generated **inside that filter state**.
An incorrect small tilt rotates part of gravity into horizontal acceleration.
The propagation step integrates that fictitious acceleration into velocity.
LiDAR corrections then counteract much of the resulting position/velocity
drift, without making the internal velocity state a reliable stopped-motion
measurement. A close endpoint and a biased velocity can therefore coexist.

The source implements the IMU-input velocity derivative as:

```text
velocity_derivative = estimated_rotation * (measured_acceleration - estimated_bias)
                      + estimated_gravity
```

This is the intended estimator equation, not an identified arithmetic typo.
The problem is the inaccurate attitude/bias/gravity combination used in it
under this simulation/trajectory. LiDAR directly observes pose/extrinsic
components; velocity is inferred through propagation and covariance coupling.
There is no independent wheel/low-speed/stationary measurement in this filter.

Source pointers, relative to `Rover/`:

| Area | Evidence |
| --- | --- |
| `patches/point_lio/0003-export-rover-imu-odometry.patch` | Reads active `kf_input.x_.vel`; applies `R.transpose()`; does not mutate filter state |
| `src/rover_localization/cpp/body_odometry.cpp` | Canonical frame/twist projection |
| `src/external/point_lio/src/Estimator.cpp` | `get_f_input`, state derivative above; `h_model_input`, direct LiDAR pose/extrinsic rows |
| `src/external/point_lio/src/Estimator.h` | Separate velocity, accelerometer-bias and gravity states |
| `src/external/point_lio/src/laserMapping.cpp` | Single-thread callback/processing loop, prediction and LiDAR updates |

The vendor checkout stays pinned to `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`
with the existing reviewed patches. It was not edited. Instrumentation and
counterfactuals were compiled in an isolated artifact-local copy.

## Evidence chain

### The output conversion is not introducing the measured bias

The earlier failed route has 362 exact same-stamp enriched/canonical linear
vectors with zero difference for the identity-mounted model. Diagnostic
recordings also capture the native world-frame velocity: rotating it into
the enriched body frame reproduces the output to numerical precision
(5.6e-17 m/s maximum in the first 1,000 Hz diagnostic). Filter logs themselves
contain the nonzero velocity. Replacing the adapter's conversion is not
supported as the remedy.

### Stock 100 Hz acquisition misses real acceleration

In the retained interrupted stock probe, physical speed increases by
0.149999999995 m/s and later decreases by the same amount. The passive 1 ms
physics/sensor-component integral reproduces both changes. Published 100 Hz
IMU acceleration integrates to approximately −2.6e-9 and +3.5e-9 m/s instead.
Significant forward pulses occur at phases 1/2/3 ms modulo the 10 ms controller
period; the 100 Hz samples occur at phase 0. The information is missing before
the estimator receives it. Filtering those already-published samples cannot
recover the missed impulse.

That probe was interrupted by the existing strict future-command race, not
completed successfully. Its actual start and authority-fault braking windows
are explicitly scored as interrupted diagnostic measurements. This is fresh
evidence on the twelve-roller model, consistent with the prior D2 finding.

### Higher acquisition rate exposes callback queue loss

The baseline IMU subscription uses `SensorDataQoS`, with a five-message queue.
The same thread also performs LiDAR processing. Passive accepted-callback
tracing in the isolated binary measures:

| Diagnostic | Native samples in control window | Missing at filter callback | Maximum acquisition gap |
| --- | --- | --- | --- |
| 1,000 Hz, depth 5 | 22,640 | 1,396, about 6.17% | 25.000001 ms |
| 1,000 Hz, depth 2,000 | 25,696 | **0** | 1.000001 ms |

Native and accepted callback acceleration payloads match exactly for common
samples. The pinned callback converts timestamps through floating seconds,
sometimes truncating one nanosecond; the offline comparison explicitly bounds
and normalizes that difference. An earlier exact-nanosecond matching analysis
overcounted losses and is retained as superseded; use the corrected analysis.
The strict runtime timestamp policy is unchanged.

The larger queue is a diagnostic setting, not a qualified production backlog
budget. Complete callback receipt alone does not prove correct propagation or
estimator accuracy. It does provide the counterexample needed next.

### Complete input still produces false velocity

With all 25,696 sensor samples accepted and acceleration/braking impulses
matching the native stream, the first action still aborts with Nav2 error 105.
After physical stop, reported linear speed stays **0.035905–0.040243 m/s**.
Therefore neither the 100 Hz aliasing nor queue loss is a complete explanation
or a complete fix for the persistent stopped-state bias.

A separate fully traced complete-input run has **29 late stopped samples**,
all reporting **0.043446–0.047717 m/s**, while offline physical speed is at
numerical zero. Its propagation trace separates the contributions over the
entire predefined late-stop window, 37.076–39.674 s:

| Contribution to forward velocity change | Measured |
| --- | --- |
| Raw sensor acceleration using actual prediction intervals | −2.4e-12 m/s |
| Estimated-attitude projection error | **−0.247743 m/s** |
| Estimated accelerometer-bias contribution | +0.099650 m/s |
| Estimated gravity-vector error | +0.005992 m/s |
| Total propagation change | **−0.142101 m/s** |
| LiDAR update change | **+0.146494 m/s** |

The large opposing changes explain how a biased state can persist while
position remains constrained. The attitude term corresponds to roughly a
half-degree tilt error. The measured prediction equation residual is at most
2.7e-16 m/s in that window. No negative prediction intervals occur.

The trace also shows a smaller braking-integration discrepancy: actual
prediction intervals weight the raw forward impulse to about −0.154971 m/s,
versus approximately −0.150000 m/s physically. Thus complete receipts are not
relabeled as proof of exact integration. That secondary timing/holding detail
remains a qualification concern; it does not explain away the much larger
gravity-projection terms measured at rest.

This identifies the mechanism producing the false velocity. It does not
uniquely identify which individual LiDAR correspondences first induce the
tilt, or establish a general SLAM accuracy guarantee.

## Alternatives tested and rejected as complete fixes

- **Direct 1,000 Hz IMU:** restores the initial acceleration impulse, and one
  first-lane action succeeds. Later stopped velocity still reaches
  0.042778–0.046815 m/s. Increasing rate alone is insufficient.
- **Native 1,000 Hz averaged into 100 Hz before ROS transport:** the prototype
  reproduces acceleration/braking impulses of about +0.1500000002 /
  −0.1500001807 m/s. First-lane action succeeds, but late false speed remains
  0.040672–0.044996 m/s. One 20 ms recorder gap is reported, not hidden; this
  is not proof of complete filter receipt. The complete-input experiment
  above separately rules out missing samples as the sole cause.
- **Larger IMU queue alone:** complete receipt, but the stopped failure remains.
- **Fixed ideal accelerometer bias and gravity:** only an isolated simulation
  counterfactual. Initial covariance rows/columns for bias/gravity and bias
  process noise are zeroed, preserving their initial values rather than
  injecting truth. Tilt error still generates false acceleration, speed stays
  0.061778–0.061932 m/s at rest, and the lane hits its action deadline. This
  rules out recommending a simple calibration freeze.

The earlier continuous actuator-response idea can help prevent the narrow
acceleration pulses. It is separate from the pivot contact-model fix and
cannot be assumed to correct the residual filter drift demonstrated with
complete inputs. The existing front-only response plugin remains incompatible
with twelve driven rollers; no extension or combined profile was adopted.

## Concrete fix proposal: independent low-speed motion measurements

Recommend a **default-off wheel-aided measurement update inside localization**,
keeping Point-LIO pose, canonical frames, acquisition stamps, matched TF and
the existing navigation guards. Do not replace outgoing twist with wheel
odometry or force it to zero when a stop command is sent.

The proposed implementation has three parts:

1. Add a bounded, freshness-checked wheel/IMU/pose evidence buffer. Derive
   measured forward speed from actual joint/encoder state and model geometry.
   Align acquisition times and account for averaging/delay in any wheel-odom
   input. Compare against LiDAR pose change and gyro motion; treat stale,
   inconsistent, slipping or geometrically degenerate evidence as unavailable.
2. Add a covariance-aware velocity observation to the filter at qualified low
   speed. Use measured **nonzero** wheel speed during the slow approach; at
   independently verified rest, use a zero-velocity observation. Update the
   filter state/covariance so velocity and its coupled attitude/bias estimates
   are constrained by actual motion evidence. A direct twist overwrite would
   leave the faulty internal propagation untouched.
3. Separately repair IMU acquisition/receipt fidelity in the opt-in validation
   profile: native-rate acquisition or a qualified pre-downsampling method,
   plus a measured bounded queue/processing policy. Keep age/backlog rejection;
   do not blindly adopt the diagnostic depth of 2,000 as a production budget.

The low-speed observation is necessary before the first action completes:
RPP can still request its 0.005 m/s minimum approach speed while the raw filter
velocity blocks StoppedGoalChecker. A rest-only update that waits for exactly
zero wheels would not reliably unblock this phase. Measured low-speed motion
and confirmed rest must therefore remain distinct cases.

The recordings support the availability of independent evidence, not a
validated fusion implementation. For the original failed lane, the wheel
odom's low-speed forward error has P95 0.000712 m/s, but a transient maximum
0.014793 m/s; do not ignore its averaging/timing error. Offline wheel + gyro +
pose-change checks identify 42 windows where independent near-stationary
evidence exists while reported speed exceeds the threshold in that recording.
The same simple classifier has **one borderline false qualification** in the
separate state-trace recording (actual 0.010219 m/s). It is not a shippable
detector and is not an adopted threshold. A zero-velocity measurement needs
stricter evidence of rest than merely being below the navigation stopped limit.

This is a reviewed estimator/measurement architecture change, not a one-line
bug fix or a promise that every remaining navigation issue disappears.
Hardware wheel slip, externally pushed/coasting motion, feature-poor LiDAR,
unknown calibration and measurement correlation require qualification.

### Proposed first implementation gate

Implement only the default-off measurement helper, validity checks and filter
update, then test moving/low-speed/rest/reverse transitions, stationary wheel
spin, zero-wheel body sliding, turns, stale/missing messages, clock resets,
time alignment, uncertainty and covariance validity. Preserve the original
filter as a comparison. Verify no false zero during motion and no stale
measurement reuse. Then run the original first lane with complete input and
a full stopped window, followed by isolated turns with slip/gating checks.
Run the full route only after that bounded gate passes and is reviewed.

No threshold relaxation, command-based zeroing, simulator truth as runtime
input, unconditional wheel substitution or default adoption is proposed.
Hardware calibration and target-board performance remain separate work.

## Complete experiment record and preservation

Local ignored evidence root, unavailable in a clean clone:
`Rover/artifacts/navigation/d-velocity-cause-20261223T062555272560Z/`.
All eleven trial folders are retained; `COLLECTED` means data collection,
not navigation/stop acceptance:

| Trial | Outcome |
| --- | --- |
| `stock-100hz-1` | Pre-motion controller parameter discovery failure |
| `stock-100hz-2` | Pre-motion expired/future control request after a blocking diagnostic query |
| `stock-100hz-3` | Strict future-selected-command interruption; retained start/fault-stop impulse evidence |
| `route-1000hz-1` | First action succeeds; false late stopped velocity remains |
| `route-100hz-1` | First action succeeds; diagnostic revoke request fails; no complete late-stop window |
| `averaged-100hz-1` | Pre-motion readiness fails; prototype launch leaked 1,000 Hz settings into the 100 Hz estimator interval |
| `averaged-100hz-2` | Corrected scoped launch uses 0.01 s; action succeeds, late stop fails |
| `traced-1000hz-depth5-1` | Action succeeds; callback loss and late stop fail |
| `traced-1000hz-depth2000-1` | Complete receipt; action aborts/error 105; late stop fails |
| `state-1000hz-depth2000-1` | Action succeeds; complete-input state trace proves gravity leak and late stop failure |
| `fixed-calibration-1000hz-1` | Action deadline; ideal calibration counterfactual does not fix stopped feedback |

Read-only diagnostic discovery was changed to use a fresh CLI graph, and the
harness pumps clock/feedback again after blocking inspection before arming.
Neither changes strict runtime timing policy or retries an ambiguous state
mutation. The averaging prototype's launch scoping error is repaired only in
its artifact-local launcher. No trial sends a Spin or proceeds to later lanes.

Key artifacts: `initial-*`, `before/`, `trial-outcomes.json`, `probe*.py`,
`averaged_probe.py`, `queued_probe.py`, `analyze*.py`, analysis JSON/logs,
`stationarity-evidence.json`, `wheel-evidence.json`, observer build/source,
isolated source/build/install, three instrumentation diffs, baseline and
versioned diagnostic binaries with `binary-manifest.json`. Trials retain their
source snapshots, configs, actual model/controller lists, native/ROS IMU,
canonical/native odometry, measured joints, commands, actions, state logs,
physics trace and cleanup. Filter traces never feed navigation or control.

Early analyzer failures and superseded outputs remain retained: whole-file
native/ROS matching initially included teardown after native unsubscribe;
NumPy integer serialization required correction; the averaging completeness
assertion exposed its recorder gap; exact nanosecond callback matching needed
the bounded float-conversion correction. Use the final named JSON analyses,
not superseded exact-match counts. Source/analysis hashes identify inputs.

All diagnostic builds succeed; existing compiler warnings are retained.
The initial 32-file snapshot preserves prior dirty work. The original vendor
sources are unchanged, and the three generated logs the baseline executable
opens automatically are restored from their pre-investigation copies after
retaining each diagnostic's logs. The installed baseline binary is untouched;
overlays are isolated, with versioned binaries archived. `COLCON_IGNORE`
prevents accidental workspace discovery of artifact-local package copies.
No dependency install, image change, commit, reset or deletion occurred.

Final preservation/source checks and process/container audit are retained.
The existing container is restored to stopped. The prior 278-case regression
is not counted as a new test; no production runtime change needed a repeat
of it here. This investigation establishes a mechanism and a concrete next
proposal, not D acceptance, a successful whole route, or a hardware-ready fix.
