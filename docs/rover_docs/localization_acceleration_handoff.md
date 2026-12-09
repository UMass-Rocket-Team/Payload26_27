# Localization acceleration investigation — fresh-chat handoff

Updated December 3, 2026. Host checkout: `/home/adi-sath/Payload26_27`, outside
the ROS container. Branch `localization`, HEAD `453ff77` (`Add reproducible
config`). Preserve uncommitted documentation changes; no new commits or pushes.

## Current decision and next gate

**Current December 7 closeout:** the lead approved the one-check limitation
closeout with **“proceed with the closeout.” F is CLOSED WITH ACCEPTED STARTUP
LIMITATIONS.** The final check confirmed a real publication-side startup gap
(240 ms wheel gap, publication call up to 225.960 ms), seen by both lightweight
receivers and the original recorder. It occurred before motion and before IMU
exit; the full strict recording remains failed. Exact middleware cause and
continuous delivery are deferred. The experimental timing patch remains
unadopted; 100 Hz / 0.01 s and the D2 deferral remain. Read the final validation
closeout and `f-closeout/` evidence. Stop before separately authorized G or
production dependency adoption. Older PARTIAL statements below are historical.

**Earlier December 7 complete-package follow-up:** the next “go” authorized the
isolated full dependency build and regressions. The complete manager candidate
builds; all seven focused timestamp cases pass. Real rover clock-delay tests
show **354 ms stock / 20 ms candidate** gaps. Four of five strict motion/fault
scenarios pass, but an IMU-exit capture retains a 220 ms startup gap before
movement/failure injection. The full upstream suite retains strict wall-timing
failures; paired repeats also fail on stock. **F stays PARTIAL; the candidate is
not adopted.** The combined correction/tests patch and full evidence are under
ignored `Rover/artifacts/localization/f-package/`. Review the newest validation
section before dependency adoption or G. No D2 reopening or 100 Hz change.

**December 7 focused F follow-up:** controller timing was traced to late ROS
clock reads replacing directly supplied Gazebo simulation time. A review-only
dependency candidate passed a controlled clock-delay comparison and full F
motion probe, but it is not installed; independent ROS publication/delivery
stalls remain. F stays PARTIAL. Read the newest validation section and
`complete_localization_handoff.md` before choosing dependency changes or G.
This does not reopen the deferred IMU/acceleration work or change 100 Hz.

**December 4 update: E's operator visual review passed; the lead then authorized
F with “go.” F verification is PARTIAL.** Wheel feedback/motion/TF and
independence checks passed in evaluated motion intervals, but full recordings
retain 0.14–0.351 s startup cadence gaps. No production settings changed. Read
the latest F checkpoint in `localization_validation.md` and current
`complete_localization_handoff.md`; review F before corrective changes or G.
Older next-gate statements below are historical.

The lead explicitly directed **“keep 100 hz and proceed.”** Production remains
**100 Hz / `mapping.imu_time_inte=0.01`**; 1,000 Hz is diagnostic only. Further
D2 tuning/sampling investigation is deferred by approval, with the aliasing and
accuracy limitations below retained. Do not resume those experiments or adopt
a sensor/noise/filter/vendor correction from an older STOP/next-step paragraph.
No measured Pi-overload conclusion was established.

**D3 startup integration has now been implemented and tested.** Read the latest
D3 checkpoint in [localization_validation.md](localization_validation.md), then
[complete_localization_handoff.md](complete_localization_handoff.md) and
`Rover/config/localization/README.md`. New shared and simulation launch files
compose model-derived calibration, keep 100 Hz, wait for fresh sensors/TF/native
initialized poses, then start existing C&C. A shared `robot_model.py` preserves
view-only configuration behavior. Localization opts into independent bridge
failure handling; standalone launches keep their original shutdown policy.

D3 nominal motion/rerun, missing-input gates, each bridge exit, estimator exit
and pause/resume pass. **Time-only reset remains a measured limitation:** clock
and LiDAR resume, IMU does not in the observed interval, native Point-LIO rejects
earlier stamps and health correctly fails. The original failed continuity test
is retained. Full bringup restart in the same ROS domain restores healthy data
and gated motion. No automatic recovery, runtime driving policy or health daemon.
Build, **58 startup/sensor tests**, **37 colcon tests** and **11 headless lifecycle
cases** pass; no fresh GUI acceptance is claimed.

**Latest progression: E1 was reviewed, then the lead authorized “go head, then rigorously test.”** Component E now implements canonical full 3D body `/odom` and sole `odom -> base_link` TF through a small C++ converter. Reviewed output patch 0003 supplies a separate IMU-axis velocity/bias-corrected gyro/covariance message; original native output stays diagnostic. Active-filter covariance and configured gyro noise produce a documented conservative model-based twist uncertainty, not calibrated accuracy or pitch clipping. Mounting geometry comes from the expanded model. Native TF is isolated; localization-only controller overrides retain independent wheel messages in `wheel_odom` without wheel TF. Standalone defaults remain unchanged.

Read the latest E checkpoint in `localization_validation.md`, the current complete handoff and `Rover/config/localization/README.md` before acting. Ignored E evidence is `Rover/artifacts/localization/e2/`. Stock and rotated/translated-mount motion, exact message/TF conversion, covariance projection and standalone C&C checks passed. A publisher lifetime crash found during teardown was corrected; the original failed run is retained. The final E checkpoint records 25 new localization cases, 60 sensor/startup cases, 11 headless lifecycle cases, 8 failure scenarios, the existing C&C suite and same-domain full-restart motion, all passing their stated expectations. Time-reset continuity itself remains unresolved, including stopped wheel messages in that observation. One enriched estimate was withheld for stale gyro in the mounted run; no live input-completeness or calibrated uncertainty claim is made.

**Stop at the E review before F/G.** Retain 100 Hz, D2's approved deferral and the full-restart clock-reset limitation; do not apply the deletion-box draft or resume sampling/filter/map tuning. No commits, pushes or PRs were requested. The earlier D3 checkpoint criterion and lack of continuous runtime driving supervision remain documented.

The remainder is historical acceleration-investigation evidence; current lead
approval supersedes its older instructions to hold D3 or choose more tuning.

## Confirmed findings and limits

- Earlier moving-run Point-LIO pitch reached about −10.7° over 15 minutes,
  while the simulator stayed level. Tracing showed LiDAR updates learning gyro
  bias, then prediction accumulating false pitch using `raw gyro - bias`.
  The raw IMU did not report actual several-degree rotation.
- The requested stationary control had exactly constant full simulator pose,
  12,000 near-zero-gyro IMUs and 1,320 byte-identical LiDAR clouds. Point-LIO
  stayed near −0.000470° pitch, changing only 2.884e-6° over 120 s. The large
  moving-run tilt did not reproduce at rest.
- **The missing dynamic acceleration is now traced to sampling aliasing.**
  Physics runs at 1,000 Hz; drivetrain control is 100 Hz. During gradual ramps,
  all **360** significant physics-step IMU acceleration samples occur at
  **1, 2, 3 ms modulo 10 ms** (120 in each phase). The default **100 Hz** IMU
  samples at phase zero and misses every pulse. At its actual publication
  instants it agrees with the sensor component. ROS preserves those values.
- Integrating the IMU component at every physics step matches all four actual
  start/stop speed changes, approximately ±0.299999984 m/s. The 100 Hz native
  output integral is ~0. A temporary **1,000 Hz** native IMU captures every
  pulse and its integral matches motion to about 1e-12 m/s in this test.
- This does not establish whether corrected sampling fixes LIO tilt. The
  1,000 Hz live recorder saw **35,530 native / 34,815 ROS** IMUs, maximum ROS gap
  **189 ms**. Estimator callback coverage was unmeasured. Live tilt is not a
  clean corrected-input accuracy comparison; do not claim a remaining LIO
  defect has been proven with complete correct inputs.
- A complete replay capture was prepared from **actual recorded native IMU
  values**, checking all decoded header/measurement/covariance fields against
  every one of the **34,815** captured ROS counterparts. All fields match.
  Original ROS buffers are retained where present. No interpolation, invented
  measurements, truth input, averaging or restamping. Settled window
  **5.000–35.511 s** contains **30,512 IMUs / 335 original ROS clouds**.
- That replay at requested 0.25x **failed ingestion**: received **30,505 IMUs /
  335 clouds**, seven IMUs missing. Runner exited **1**, estimator exited **0**.
  Do not use its pose metrics for corrected-input accuracy conclusions.
- The receipt-paced retry **`replay-native-1000-ack-full-v2` passed delivery**:
  **30,512 IMUs / 335 clouds**, all **30,847** original-stamp receipts checked,
  unchanged original input-sequence SHA-256, zero resend. Runner/estimator exited
  **0 / 0**; 186.272 wall seconds for 30.511 recorded seconds. All **332** poses
  are finite/normalized/increasing; all original clouds after the first three
  initialization clouds have output. This proves accepted callback insertion,
  not live throughput or correct integration of every individual IMU sample.
- Residual pitch reaches **−0.445805° at 21.910 s**, ending **+0.000126°**.
  Saved native/simulator pitch stays below about **5e-8°**. At the peak, cumulative
  pitch changes are **−0.104736° prediction / −0.341069° LiDAR corrections**;
  gyro Y bias is **+0.000674376 rad/s** despite effectively zero raw gyro. All
  332 traced LiDAR updates succeed; no map shifts or negative scan prediction
  intervals. This does not isolate the remaining cause or prove long-run tilt
  is fixed. Do not adopt tuning or a sensor remedy from this single short run.
- Latest paired test scores **1,314 common poses over 119.364 s**, with one
  initial full-pose alignment and **19.3715 m** actual forward/reverse travel.
  Both input/output gates pass, with only `mapping.imu_time_inte=0.001 / 0.01`
  differing among 41 read-back parameters. Full-rate max/final 3D position
  error is **0.1452 / 0.1076 m**, versus control **0.1183 / 0.0796 m**. Full-rate
  pitch stays within about 0.475° raw and ends about −0.316°; this is bounded
  observed behavior for two minutes, not a 15-minute or mission acceptance.
  Zero-noise settings do not remove discretization/model/matching error. No
  extra filter was added; smoothing published pitch would not fix internal
  state. The native input contains **1,935 acceleration pulse samples**, while
  the 100 Hz phase control contains none. Its lower position error does not
  validate the pulse-missing inertial stream.

Upstream context: https://github.com/gazebosim/gz-sensors/issues/490 discusses
instantaneous IMU downsampling/aliasing. Our local physics/sample trace proves
this case. Filtering already-published zero acceleration cannot restore missed
pulses. A production remedy may retain physics-rate IMU data or filter before
downsampling; neither option has been adopted or approved as a default.

## Runtime and unchanged production baseline

- Container **`f3c1455b7984`**, user **`rover`**, mount
  **`/workspaces/Payload26_27`**. Check its status; interruptions have stopped
  it. Restart the existing container if needed; no rebuild is needed. Last
  cleanup found no managed test processes or temporary worlds. ~23 GiB free.
- Source `/opt/ros/jazzy/setup.bash`; live rover/C&C also sources
  `Rover/install/local_setup.bash`. Host lacks ROS/NumPy. Docker needs tool
  sandbox escalation, prefix `['docker']`. One automatic review timed out;
  retry succeeded, with no remaining blocker.
- Gazebo Sim **8.15.0**, actually loaded physics **DART plugin 7.9.0 / DART
  6.13.2**, confirmed by saved process library mappings.
- Pinned Point-LIO fork `dfloreaa/point_lio_ros2`, commit
  `a8e2d0d5090af97ead8dd4fac3d37cf3dbb33ff7`. Production source is
  `Rover/src/external/point_lio`, only approved patches 0001/0002. Verify with
  `bash Rover/scripts/localization/apply_point_lio_patches.sh Rover/src/external/point_lio`.
- Production IMU remains **100 Hz**, zero injected noise; LiDAR is **11 Hz**,
  instantaneous snapshots. Existing IMU-input mode and provisional filter
  covariances remain unchanged. Model-derived fixed extrinsics are in
  `Rover/launch/localization/calibration.py`; YAML in `Rover/config/localization/`.
- Ramp tests use cube 100 m, scan/map voxels 0.5 m. Production YAML cube is still
  200 m. The 1,000 Hz test changed only its temporary sensor YAML and matching
  `mapping.imu_time_inte=0.001`. No permanent sensor rate, filter or patch change.
- `d2/PROPOSED-clear-map-deletion-boxes.patch` remains unapplied/untested and is
  separate from sampling and demonstrated pre-deletion drift. No integrated
  launch or canonical `/odom` implementation yet.

Example host command:

```bash
docker exec -u rover -w /workspaces/Payload26_27 f3c1455b7984 bash -lc \
  'source /opt/ros/jazzy/setup.bash; source Rover/install/local_setup.bash; ...'
```

## Existing evidence and diagnostic code

All paths in this section are under ignored `Rover/artifacts/localization/`.
Preserve evidence and choose **new run names**; runners refuse overwrites.

- **`d2-acceleration/`** holds this investigation: `capture_ramp.py`,
  `analyze_ramp.py`, original recordings, full XYZ/quaternion truth, native IMU,
  commands, clock, estimator output/logs and summaries. Native JSON rows are
  `[stamp_ns, wx, wy, wz, ax, ay, az, qx, qy, qz, qw]`.
- Capture uses the existing headless landmark fixture and C&C gateway. Requests
  increase by 0.01 m/s every 0.1 **wall** seconds to ±0.3 m/s, hold and return
  gradually to zero. Analysis uses actual acquisition stamps and truth, never
  requested duration/speed as motion truth. Options include `--observe` and
  `--imu-rate`; no production file is changed.
- **`ramp-physics-bound/physics.csv`** is the valid 1 ms observer trace. C++
  source/build: `observer/observer.cpp`, `observer/build/`; temporary-world shim:
  `observer-bin/gz`, `add_observer.py`. It reads data only, never commands,
  forces or sensor values. Link observation checks are enabled for diagnosis.
- **Do not use `ramp-physics/physics.csv`:** the first observer failed to bind
  the sensor and recorded no rows. Enumerate `components::Imu` by type; a
  default-valued component query compares configured SDF data and didn't match.
  Initial observer header-name compile failure was also corrected; logs remain.
- **Do not integrate stale base_link ECM acceleration/velocity as fresh truth.**
  Those separately requested components can retain old values after pose stops
  changing. Actual IMU component is scored every step and matches truth. The
  code records both; summary fields explicitly flag this caveat.
- **`ramp-native/`**: baseline 100 Hz. **`ramp-physics-bound/`**: passive observer
  at 100 Hz. **`ramp-1000/`**: native 1,000 Hz. Each has `ramp-summary.json`.
  `sampling-closeup.png` / `.pdf` clearly illustrates pulse/sample timing;
  100 Hz closeup was visually inspected. Native/ROS values match on shared stamps.
- **`prepare_native_replay.py`** created **`native-complete-1000/capture.sqlite`**
  and provenance metadata. An initial strict byte comparison failed on arbitrary
  **CDR padding bytes 25–27** while decoded messages were equal. Final code
  checks all decoded fields and preserves existing byte buffers. Do not confuse
  padding with changed measurements. Failed-preparation folder/logs are retained.
- Failed replay: **`d2-acceleration/replay-native-1000/`**, logs beside it.
- Receipt delivery work: **`receipt-tooling/README.md`**, before files/diffs,
  build/regression logs, split-line and timeout checks. Both three-second prefixes
  passed (3,001 IMUs / 33 clouds / 30 poses). First acknowledged full attempt
  **`replay-native-1000-ack-full`** failed on a partially written receipt line;
  its second teardown assertion prevented standard JSON reporting. Raw evidence
  and `failure-summary.json` remain. The reader now accumulates fragments within
  the same deadline and retains failure metadata. This was a diagnostic reader
  issue, not demonstrated IMU loss.
- Accepted full result: **`replay-native-1000-ack-full-v2/`**, including
  `input-receipts.txt`, `measurements.json`, state/output files,
  **`accuracy-summary.json`** and visually inspected **`accuracy-results.png` /
  `.pdf`**. **`analyze_ack_replay.py`** independently checks every receipt and
  sequence hash before offline native/full-truth scoring. The expected-failure
  **`replay-ack-timeout-control`** sent/received only one IMU, no resend or advance,
  then exited 1 at a one-second receipt deadline; estimator exited 0.
- Two-minute follow-up: **`accumulation-120-native/`**, **`accumulation-120-pair/`**,
  **`accumulation-120-replay-1000/`**, **`accumulation-120-replay-100/`** and
  **`accumulation-120-comparison/`**, all under `d2-acceleration/`. Final folder
  has `comparison-summary.json`, CSV/NPZ error series and visually inspected
  **`accumulation-comparison.png` / `.pdf`**. Helpers are
  `capture_accumulation.py`, `prepare_accumulation_pair.py`,
  `query_accumulation_params.py` and `analyze_accumulation_pair.py`; exact commands
  and limitations are in the latest validation section. Domains 230/231/232,
  all acquisition/preparation/replay/query/analysis processes exit 0. Replays
  take 336.360 / 156.799 wall s respectively; accepted output counts 1,317 /
  1,314 (different initialization coverage). No map shifts in either run.
- Replay harness: **`d2-followup/replay_benchmark.py`**. It waits for discovery
  and parameter service roundtrip, paces relative intervals without bursts,
  preserves stamps/order/clock, hashes inputs and enforces native final counts.
  Runs are written relative to `d2-followup/`; argument `../d2-acceleration/...`
  directs output here.
- Isolated traced source: **`d2-followup/trace/src/point_lio/src/laserMapping.cpp`**;
  binary **`d2-followup/trace/install/point_lio/lib/point_lio/pointlio_mapping`**.
  It logs `D2_INPUT`, `D2_FINAL_INPUT`, and state via `D2_TRACE_PATH`. Use this
  real independent Git clone, not the older D2 shared clone whose host absolute
  Git-object alternate path does not resolve inside the container.
- Earlier long/state/stationary evidence remains in `d2/`, `d2-followup/` and
  `d2-stationary/`; no need to repeat the 15-minute course to reestablish drift.

## Historical delivery checkpoint and deferred accuracy follow-up

The optional **`--receipt-barrier`** uses `D2_RECEIPT_PATH` in the isolated traced
source. Each accepted callback appends sequence/kind/original stamp/both counts.
Replay waits at most ten wall seconds for each complete receipt, then retains
the original acquisition spacing before sending the next input. No resend,
measurement synthesis, restamping, filter/map correction or count relaxation.
Only the isolated source was rebuilt, with **one compiler job, C++17 and
`-D_GLIBCXX_ASSERTIONS`** (exit 0, 29.6 s).

Full command is the historical command below with a new output name,
`--domain 228` and **`--receipt-barrier`**. The accepted run name is
`../d2-acceleration/replay-native-1000-ack-full-v2`; use new names/domains for
future runs. Add `--duration 3` for a prefix. Analysis command:

```bash
python3 Rover/artifacts/localization/d2-acceleration/analyze_ack_replay.py \
  Rover/artifacts/localization/d2-acceleration/replay-native-1000-ack-full-v2
```

Input delivery and the requested two-minute paired comparison passed their
measurement gates. **D2 remains PARTIAL with the lead's approved deferral.**
The current 100 Hz/D3 decision is recorded at the top; the following potential
accuracy work has not been selected. A focused test-only audit of
per-IMU propagation timing/consumption and LiDAR residuals during repeated motion
remains a candidate before geometry/noise changes. No further experiment has
been chosen or started. Keep production sampling remedies at their separate
design/ownership gate and the deletion-box draft unapplied. D3 is now at its
own checkpoint review; E/later work remain held.
Sensor/calibration regressions: **46 passed, 11 opt-in lifecycle tests skipped**;
normal colcon/lifecycle suites were not repeated for diagnostic-only changes.
Full measurements, reader failure, timeout control and scope limits are in the
latest validation section. **STOP — present this checkpoint for review.**

Failed replay command, for reference only; use a new name/domain for retries:

```bash
python3 Rover/artifacts/localization/d2-followup/replay_benchmark.py \
  ../d2-acceleration/replay-native-1000 \
  --capture Rover/artifacts/localization/d2-acceleration/native-complete-1000 \
  --domain 224 --speed 0.25 \
  --binary /workspaces/Payload26_27/Rover/artifacts/localization/d2-followup/trace/install/point_lio/lib/point_lio/pointlio_mapping \
  --params '{"cube_side_length":100.0,"mapping.imu_time_inte":0.001}'
```

It took **151.645 wall seconds** and correctly failed seven missing IMUs.
Keep Gazebo/other publishers out of the replay domain. Current runnable
artifacts depend on previous ignored helpers; clean-clone tooling remains G.
The validation record lists regression/check results and all retained failures.
