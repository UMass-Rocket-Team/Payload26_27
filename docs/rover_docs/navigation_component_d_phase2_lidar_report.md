# Navigation D Phase 2 LiDAR comparison and stationary qualification

December 25, 2026. **Stationary set FAIL. Phase 2 and the overall goal remain
incomplete. Component D remains PARTIAL.** Pause for review. No Phase 3, driving,
turns, route, defaults or later components were exercised.

All six new recordings, including both startup failures, are under **L2** at
`Rover/artifacts/navigation/d-lidar-phase2-20261225T200923195078690Z/`. See the
[prior diagnosis](navigation_component_d_phase2_delivery_report.md) for the
original LiDAR stalls. The new approval covered a LiDAR-only transport
comparison, passive estimator intake tracing and bounded Phase 2 work. The
estimator kept its existing participant policy throughout.

## What the three serial diagnostics showed

All attempts were aided and disarmed. Each requested a 15-second wall window
after readiness. Times below include startup through the first scheduling latch
or window end. Publication maxima include calls started by the cutoff even if
they returned later.

| Attempt | Outcome | Clock max ms | IMU max ms | LiDAR max ms | Longest IMU executor wait ms | Intake / filter peaks |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| `lidar-loopback-1` | FAIL before window, IMU gap or ordering | 2.671 | 1.910 | 2.235 | 333.963 | 51 / 110 |
| `lidar-loopback-2` | COLLECTED 15.022 s | 5.427 | 2.986 | 2.536 | 11.330 | 38 / 104 |
| `lidar-localhost-reversal` | COLLECTED 15.023 s | 3.989 | 3.932 | 5.381 | 9.007 | 43 / 108 |

The original-policy control in the previous batch blocked inside LiDAR
publication for 332.406 ms and returned after a filter overflow. An earlier
aided run also had 317.283 and 252.897 ms waits. Neither new loopback attempt
had such a span, and the reversal was also short. That supports evaluating
the isolated change for that failure mode. This comparison cannot establish
causality, recurrence rate or a cure.

The first loopback run separates the estimator gap from LiDAR publication.

- All 2,339 successful IMU takes through the latch match the estimator's
  pre-admission or receive journal by stamp and order. The longest take was
  0.668 ms. The largest delay from take return to receipt was 1.608 ms.
  The other runs matched all 18,744 and 18,583 takes respectively.
- On intake TID 740 the executor spent 333.962989 ms inside `rcl_wait` after
  IMU stamp 3.491 s and another 213.328345 ms after 3.504 s. These calls used
  13.416 and 10.959 microseconds of thread CPU. All 62 and 41 thread samples
  respectively showed sleep in `futex_do_wait`. Each wait returned to a
  contiguous stamp. The executor then took a burst of older data.
- During those waits the independent ROS observer saw 311 and 207 IMUs,
  three clouds in each interval, and advancing clock. The largest middleware
  receive-minus-source time was 533.715 ms. Only differences within that
  timestamp pair are used. Those clocks are separate from steady time.
- The later jump from 3.557 to 4.011 s is already present at successful
  `rcl_take` return. All 453 skipped stamps appear in native acquisition,
  completed IMU publication and independent ROS receipt **before** the latch.
  It fired at steady 18119116429588 ns with estimator ROS time 3.557 s.
  The independent ROS clock had reached 4.011 s. One clock publication
  at 4.012 s returned 0.302 ms after it began, crossing the latch. A 0.149 ms
  clock call also crossed the second run's window end. No IMU or LiDAR
  publication crossed any cutoff, and no publication start lacked a return.
- Last scan received was 3.546 s, last scan callback 3.455 s, last integrated
  IMU 3.454 s. The independent cloud observer reached 4.000 s. By latch,
  2,279 of 2,280 admitted IMUs had drained. The original filter overflow
  did not recur.

The earliest measured delay is now in the estimator's wait for work, before
successful takes and callback processing. The wait can sleep normally while
no work is signaled. It does not identify which receive thread, socket,
middleware queue, signal or lock delayed delivery. The missing stamps cannot
be attributed to a particular drop point. The phase label on the main thread
is insufficient to diagnose the dedicated IMU executor. Probe overhead also
cannot be excluded.

## Bounded opt-in and the complete fresh qualification batch

The only transport intervention added to the tested clock and IMU profiles
was the isolated LiDAR bridge XML. The strict runner used all three bridge
profiles, original clock instrumentation and **no** sensor or intake interposers.
The one aid-off control and two aided attempts shared the same configuration
identity and estimator binary. Wheel aiding was the designated control variable.
Each requested the existing ten-second wall window. No retries or cropped
intervals were used.

| Strict attempt | Full result | ROS window s | IMUs native / receive / callback | Max ROS / receipt age ms | Intake peak | Stationary and geometry |
| --- | --- | --- | --- | --- | ---: | --- |
| `stationary-control` | PASS | 6.131–15.168 | 9038 / 9038 / 9038 | 34 / 46.861 | 41 | 99 canonical samples, geometry off |
| `stationary-aided-1` | PASS | 6.077–15.143 | 9067 / 9067 / 9067 | 26 / 47.517 | 36 | 100 canonical samples, 34/34 valid and applied, max coverage gap 273 ms |
| `stationary-aided-2` | FAIL before window | none | incomplete | unavailable | 44 before latch | no qualifying window |

Both completed windows have zero missing, duplicate or future callbacks, zero
integration gap or overlap and 1 ms maximum native spacing. Control and first
aided canonical peak speeds were 0.00002366 and 0.000000849 m/s. The saved
**original scorer** independently produced identical numerical results and
PASS, PASS, FAIL. All three reports are required. No first-lane readiness.

The second aided run paused between receipts of 3.474 and 3.475 s for
**333.581422 ms**, then jumped from 3.569 to 3.798 s, skipping 228 stamps.
It latched IMU gap or ordering at steady 18462308743651 ns, ROS 3.569 s.
Last scan callback was 3.455 s and integration reached 3.454 s. Filter peak
was 101. Clock publication max was 2.206 ms and stamp 3.798 s returned before
latch. All 228 skipped stamps occur exactly once in both the native and
independent ROS IMU recordings. These strict observers lack steady receipts.
Their arrival relative to the latch and the exact wait site in this run
remain unknown. This similar failure without the probes prevents treating
the diagnostic failure as only a tracing artifact.

## Implementation, isolation and evidence

- The prepared XML matched the installed Jazzy Fast DDS schema before wiring.
  L2/`schema.json` records both hashes. The new fixture's SHA-256 is
  `4d2881b7aa6e3b78c2ec3a4cf3cc66f4a036a81e104a4fdb24006428b041b192`.
  The shared trial helper applies XML and discovery settings per child.
  ROS arguments, timestamps, QoS and the 150 ms and 256-sample limits stay
  unchanged. Domain 219, distinct Gazebo partitions, seed 42, the original
  scan model and the opt-in 1,000 Hz validation profile were retained.
- All six process and socket audits passed. Clock and IMU stayed on loopback.
  Intervened DDS receive sockets were bound to 127.0.0.1 with no observed SHM
  threads. The reversal restored LiDAR LOCALHOST, wildcard UDP and SHM.
  Point-LIO retained LOCALHOST, no profile override and observed SHM threads
  in all six process audits. DDS sockets were identified by receiver thread
  ports. Snapshots cannot prove uninterrupted behavior between samples.
  The LiDAR graph showed one BEST_EFFORT, VOLATILE publisher. Graph history
  was UNKNOWN with depth 0, so depth preservation rests on unchanged config.
  Every recorded authority status was disarmed and all request lists empty.
- Under `Rover/tests/navigation/`, `delivery_probe/intake_probe.cpp` forwards
  the original calls once. It times IMU takes and subsequent waits on the
  identified intake thread. The six-message smoke preserved contents and
  stamp order. `clock_bridge_trial.py` and `diagnose_wheel_delivery.py`
  isolate the profile and tracing. `run_wheel_aid_gate.py` and
  `score_wheel_aid_gate.py` bind bridge executable, library, profile, procedure
  and runtime evidence. The opt-in motion guard requires three distinct
  passing stationary partitions with matching identities. No thresholds changed.
- L2/`phase2-source.diff` contains the changes against the dirty entry tree.
  `protocol.json`, `stationary-protocol.json`, `batch-review.json`,
  `strict-stamp-coverage.json`, `*-transport-validation.json`,
  `*-network-audit.json`, `*-analysis.json`, `*-intake.json`,
  `*-score.json` and original per-run journals contain the full evidence.
  Each attempt has a saved command array, effective launch scripts and copied
  sources. The diagnostic helper predates the strict identity additions.
  Use its saved version for historical reconstruction. Never overwrite a run.

## Reproduction and closeout

The following records the procedure already executed inside the existing
Jazzy container. Batch scripts refuse existing destinations. Any newly approved
batch requires a fresh artifact root and reviewed hashes. Do not replay these
commands over the preserved recordings.

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
L2=artifacts/navigation/d-lidar-phase2-20261225T200923195078690Z
python3 -c 'from lxml import etree as e; import sys; e.XMLSchema(e.parse("/opt/ros/jazzy/share/fastRTPS_profiles.xsd")).assertValid(e.parse(sys.argv[1]))' \
  artifacts/navigation/d-delivery-phase2-20261225T193647570211Z/proposed-lidar-loopback.xml
cmake -S tests/navigation/delivery_probe -B "$L2/build" -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build "$L2/build" --target intake_probe probe_smoke --parallel 1
python3 -m pytest -q tests/navigation/test_{clock_bridge_trial,wheel_aid_scoring,delivery_input_analysis}.py
python3 "$L2/run-comparison.py"
python3 -B "$L2/audit_trial_transports.py" lidar-loopback-1 lidar-loopback-2 lidar-localhost-reversal
for name in lidar-loopback-1 lidar-loopback-2 lidar-localhost-reversal
do
  python3 -B tests/navigation/analyze_delivery_inputs.py "$L2/$name" --output "$L2/$name-analysis.json"
done
python3 -B "$L2/align-intake.py"
# After the strict runner changes
python3 -m pytest -q tests/navigation/test_{clock_bridge_trial,wheel_aid_scoring,delivery_input_analysis}.py
python3 "$L2/run-stationary.py"
python3 -B "$L2/audit_stationary.py" stationary-control stationary-aided-1 stationary-aided-2
python3 -B "$L2/batch-review.py"
```

Isolation tests passed 14/14 before diagnostics and 16/16 before qualification.
All 970 saved clouds matched their manifest hashes. Each attempt's generated
logs were saved before restoration. The existing container `thirsty_easley`
returned to its entry state, stopped with PID 0 and exit code 0. See
`closeout.json` and `verified-changes.json` for restoration and source checks.
The preservation check found no change to the 27,755 prior navigation
artifact entries, 78 vendor files or three original candidate logs.

## Decision for review

The bridge-only candidate failed the complete set. **No estimator transport
change is authorized or implemented.** The proposed next Phase 2 experiment
would change only the Point-LIO participant to the same explicit Fast DDS
loopback UDP policy, keeping all three bridge profiles fixed. Run two aided,
disarmed 15-second diagnostics followed by one estimator LOCALHOST reversal.
Use the same passive wait, take, publication and receipt timing. Schema-check
and isolate the XML first, then audit effective sockets, libraries and SHM
for all four processes. Preserve every startup and failure, with no changes
to QoS, limits, timestamps, backend or defaults.

This would test whether the mixed estimator transport contributes to the
wait. It would also affect other endpoints in that participant. Clean windows
alone cannot establish a fix. Compare first-latch timing, receipt continuity
and scan progress, and stop for review if unresolved. Any new candidate needs
fresh control and two aided qualification runs. No Phase 3 or motion approval
is requested here.
