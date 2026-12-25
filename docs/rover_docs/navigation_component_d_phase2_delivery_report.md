# Navigation D: Phase 2 delivery diagnosis checkpoint

December 25, 2026. **Phase 2 remains incomplete; overall goal incomplete;
Component D PARTIAL / not accepted.** The user approved Phase 2 diagnosis and a
bounded evidence-supported repair, while explicitly requiring unchanged LiDAR
transport policy, QoS, timestamps and limits. No repair consistent with those
constraints is established by this checkpoint. No stationary qualification,
driving test or Phase 3 ran. Pause for review of the new scope decision below.

## Implementation and preservation

All new evidence is under **P2**:

`Rover/artifacts/navigation/d-delivery-phase2-20261225T193647570211Z/`

Before edits/runtime, dirty tracked/untracked outer source and vendor state were
copied and inventoried: 316 outer files, 78 vendor files, three original isolated
candidate logs and 25,886 prior artifact entries. The previous Phase 1 failures,
passing diagnostics and analyses remain intact.

Added an opt-in LiDAR `rcl_publish` interposer, built separately under P2. It
forwards the original PointCloud2 pointer and allocation exactly once, retaining
the installed bridge executable/library, transport/discovery policy and QoS.
The bounded mmap journal records original acquisition stamp, steady time and
thread CPU at entry, immediately before publication and after return. Lazy
journal allocation occurs before the first entry record and is startup overhead.
A passive sampler records the identified publisher thread during long calls;
no debugger, process suspension or sensor pacing was used.

`diagnose_wheel_delivery.py` now records native cloud acquisition/steady callback
receipts and independent ROS cloud callback receipts. The latter timestamp is
taken before CDR serialization. Estimator scan receipt/drain, IMU receipt/drain,
integration and phase journals are unchanged. `analyze_delivery_inputs.py`
correlates these stages at the **first scheduling latch**, separately retaining
later publication returns and complete recordings. Diagnostic identity includes
the LiDAR probe, so it cannot silently qualify the strict motion runner.

Trackable additions/changes are under `Rover/tests/navigation/`:

- `delivery_probe/lidar_publish_probe.cpp`, `lidar_probe_smoke.cpp`, and isolated
  target definitions in its `CMakeLists.txt`.
- `clock_bridge_trial.py`, `diagnose_wheel_delivery.py`, `sample_clock_thread.py`.
- `analyze_delivery_inputs.py`, `test_delivery_input_analysis.py`, and the
  LiDAR environment/argument isolation regression in `test_clock_bridge_trial.py`.

No estimator/vendor repair, model, production launcher, default, global backend,
numerical guard or strict wheel runner changed. The 150 ms/256-sample limits,
original scan/wheel/selector contracts and timestamp ordering remain enforced.

## Declared batches and every result

The approved initial batch contains one aid-off and one aided 15-second
disarmed diagnostic. Both complete without reproducing a latch. A second,
bounded pair was declared before execution to extend the observation horizon
to 60 seconds, using the same setup. Both follow-up attempts instead fail during
startup, **before any collection window starts**. Their 60-second setting cannot
explain those startup failures; it only affects collection after readiness.
No attempt was repeated to select a passing subset.

| Attempt under P2 | Full result | Max clock publication | Max IMU publication | Max LiDAR publication |
| --- | --- | --- | --- | --- |
| `phase2-diagnostic-aid-off-1` | COLLECTED, full 15.021515 s wall window | 2.941793 ms | 3.501418 ms | 1.631000 ms |
| `phase2-diagnostic-aided-1` | COLLECTED, full 15.022875 s wall window | 3.943251 ms | 6.309753 ms | 1.562917 ms |
| `phase2-long-diagnostic-aid-off-1` | FAIL before window: filter IMU buffer overflow, phase 3 | 5.490211 ms | 5.874794 ms | 332.406074 ms, returns after latch |
| `phase2-long-diagnostic-aided-1` | FAIL before window: IMU gap or ordering, phase 7 | 3.261043 ms | 2.840293 ms | 317.283110 ms, earlier startup span |

Maxima include publications begun before the first estimator latch, or collection
end for completed diagnostics. All full journals, startup, post-latch receipts,
cleanup and generated estimator logs remain retained. The original scorer was
not run on these diagnostics; COLLECTED does not mean qualification PASS.

## Earliest failing stage in the aid-off reproduction

`phase2-long-diagnostic-aid-off-1` gives a complete causal chain:

1. Native cloud stamp **7.182 s** arrives at steady **16345953842478 ns**.
2. LiDAR publication begins at **16345955824563 ns**, following entry/conversion
   through the installed bridge.
3. The call takes **332.406074 ms**, with only **0.043875 ms thread CPU**. All
   **58 passive samples** show its identified thread sleeping at `futex_do_wait`
   with unchanged scheduling counters. No newer ROS cloud or estimator scan is
   received during this span, while native cloud acquisitions advance.
4. The estimator first latches at **16346116433847 ns**, ROS time **7.348 s**,
   while publication is still in flight. Before that latch, the wait overlaps
   one newer native cloud, 158 native IMUs, 161 independent ROS IMUs, 145 ROS
   clock receipts and 162 estimator IMU receipts.
5. Publication returns at **16346288230637 ns**, after the latch; the independent
   ROS observer receives this cloud at **16346288818012 ns**, also after latch.
   Those late receipts cannot rescue the failed run.

The last estimator scan receipt is stamp **7.091 s**; filter integration reaches
that boundary. All **5,072 admitted IMUs** continue through callbacks in exact
1 ms order through **7.348 s**. Intake peak is **39**, while the distinct filter
buffer reaches **257**. The missing scan and stopped scan-driven consumption
therefore follow a **blocked LiDAR publication**, rather than absent native
acquisition or a simultaneous clock/IMU publication wait, in this reproduction.

The publication path and passive futex sleep are measured. The mutex owner and
exact internal Fast DDS call chain are **not** established; do not import the
older clock debugger stack as proof of this LiDAR stack. This is also not proof
that every prior missing scan had the same cause.

## Separate aided failure

`phase2-long-diagnostic-aided-1` independently records a **317.283110 ms** LiDAR
publication for stamp **1.728 s**, with **0.054833 ms thread CPU** and 53 sleeping
futex samples. It returns before the later latch; its existence is not proof
that it causes the later IMU ordering failure.

Later, estimator IMU receipts pause **334.099493 ms**, between receipts for
stamps 3.436 and 3.437 s. During that interval native observers receive 316 IMUs,
the independent ROS observer receives 315 IMUs and four clouds, and ROS clock
receives 291 updates. Clock and IMU publication calls remain short. The cloud
stamped 3.455 s publishes and reaches the independent observer promptly, but
enters the estimator about 300 ms later.

The estimator then receives a burst through 3.531 s followed by **3.752 s**,
missing the intervening **220 acquisitions** at its receipt boundary. Its own
clock still reads 3.437 s at the first latch **16361345307343 ns**. Intake peak
is **94**, filter peak **100**; this is not either queue overflowing. The existing
ordering guard correctly rejects the gap. Native/ROS observers are not evidence
of estimator integration or lossless intake.

The earliest unresolved boundary for this later failure is delivery/dispatch at
the estimator participant: upstream acquisitions, publications and independent
ROS callbacks continue. The intake executor runs on its own thread. The phase-7
label is the concurrent main thread's phase, and its short recorded span does
not prove long filter work or long `rate.sleep()`. No identified estimator-thread
wait samples or mutex-owner trace exist in these recordings. The earlier
aid-off processing-age failure also remains retained and unexplained.

## Effective transport, QoS and identities

All **four** process/library/profile/thread/socket audits pass. Both clock and
IMU use the unchanged tested XML profiles with SYSTEM_DEFAULT discovery,
`RMW_FASTRTPS_USE_QOS_FROM_XML=0`, no observed SHM threads and only 127.0.0.1
DDS receive endpoints. LiDAR retains LOCALHOST discovery, original SHM transport
threads and wildcard DDS bindings in every attempt. Raw audits retain all
process sockets; DDS receive sockets are identified using `dds.udp.*` ports.
No global discovery or transport setting was changed.

The graph confirms one LiDAR publisher, BEST_EFFORT and VOLATILE. Its graph
history/depth reports UNKNOWN/0; that is not evidence of effective depth zero.
The original `lidar_bridge.yaml` publisher/subscriber queues remain 5 and its
SHA256 remains `5a570b9c65db006fabb8a8c4f3666fbf3fcbaa287fc8b045a5cbb4a50708b311`.

The actual installed estimator remains
`a24e974b6703eb0cb13380f1c792222d047bbe23c9b73334c85c672bbd146406`.
Actual clock executable/library remain `e5b1a25052e5d112f7e32cfc62109611c5eff1ef151add85ff4a332fe6b604e1`
and `3a43df29b02f7ff8d1991f961d47aabd07d73f7a9db8df11e9e35fcf87217cd5`.
IMU and LiDAR use installed executable/library
`0f086751ca577738a9caf84b5a74c705b690170d165865652f7a018ba3cb99c7`
and `72f201d9166e184781e0388ef9da8461645e578932606953cf4678440086ab1b`.
LiDAR's separate loaded probe is
`7ebd84733e35b88e4421ec00ca739f906b44683874b6d88d344c21017bdd56dd`.
The existing IMU probe remains `2a2d21497fb4783b2da35c1afd1aae34f619d6fab720ca1298c4fe70df649283`.
Clock/IMU profile hashes remain the original `9c3dc31b…` / `6d7aed17…` values;
all full hashes and loaded RMW/library identities are in the per-trial manifests
and `*-transport-validation.json`.

## Repair and qualification decision

**No repair selected; fresh qualification not attempted.** A publication wait
has been located, but a supported repair preserving the explicitly fixed LiDAR
transport policy has not been established. Switching LiDAR to loopback UDP would
extend participant policy scope; asynchronous publication, QoS changes, queue
growth or larger deadlines would change other reserved contracts. None was
silently used as a repair. No middleware lock-owner fix is justified by a futex
observation alone. The separate estimator receipt gap remains another blocker.

The strict runner still lacks IMU-profile qualification support. Before any
future qualification, a selected repair must be implemented opt-in and bind
actual IMU executable/library/XML/procedure identities into the original scoring
and motion prerequisites. Then freshly pass one complete aid-off control and
two aided stationary runs on that exact configuration. Old passes and these
diagnostics cannot satisfy the gate. First-lane readiness remains **NO**.

## Concrete next review decision

P2 contains **proposed, unexecuted** `proposed-lidar-loopback.xml`, a structural
copy of the tested clock profile with LiDAR-specific names, plus
`proposed-next-review.json`. It is not wired into a launcher. No participant has
used it. XML parsing/structural comparison can be checked offline; this new copy
has not been independently schema-validated or runtime-qualified.

Recommended next scope: extend the same selected Fast DDS loopback UDP/unicast
policy to **only LiDAR** for two serial aided 15-second disarmed diagnostics and
an original-LiDAR-policy aided reversal, keeping the clock/IMU profiles fixed.
Require actual executable/library/XML/environment/socket audits, preserve every
full result, and do not call two clean samples a universal fix. Also add read-only
identified estimator intake-thread sampling/callback timing to locate the
separate receipt gap, without extending the estimator transport policy.

**This requires a new decision because the current user instruction explicitly
requires unchanged LiDAR transport policy.** It is not a request to repeat the
wheel, clock, IMU or Phase 2 approvals already given. No new policy comparison,
qualification or driving may run from this checkpoint without the new scope
decision. Overall goal and Phase 2 remain incomplete.

## Checks, reproduction and closeout

The six-cloud smoke verifies complete semantic equality, order and exact stamps
with 18 ordered entry/pre/return records. All **13 targeted tests pass** in
0.21 s, including child-only LiDAR probe isolation, unchanged arguments/policy,
motion identity rejection, existing scoring and first-latch/post-latch analysis.
No compiler/test suite ran concurrently with Gazebo.

Inside the existing Jazzy container, after sourcing Jazzy and the main workspace,
the executed commands were:

```bash
cd /workspaces/Payload26_27/Rover
python3 artifacts/navigation/d-delivery-phase2-20261225T193647570211Z/run-diagnostic-batch.py
python3 artifacts/navigation/d-delivery-phase2-20261225T193647570211Z/run-long-diagnostic-batch.py
```

Do not rerun these against existing outputs; their absence assertions prevent
reuse. Exact child commands, pinned source/binary/profile identities and declared
evaluation rules are in P2's `*-command.json`, `diagnostic-protocol.json` and
`long-diagnostic-protocol.json`. Offline analysis reproduction uses
`tests/navigation/analyze_delivery_inputs.py TRIAL --output NEW_OUTPUT.json`;
the output must not already exist.

Key audit files: `all-attempts-review.json`, four `*-analysis.json`, four
`*-transport-validation.json`, `aided-receipt-gap-review.json`,
`lidar-probe-smoke-audit.json`, `final-targeted-tests.log`, and
`WORKING_STATE.md`. Native and ROS cloud timestamps are in each trial's
`native_clouds.json` and `cloud_manifest.json`; original CDR payloads remain.

All four generated estimator-log sets were retained before restoring original
candidate logs. No simulator/bridge/estimator remained; the domain-219 daemon
was explicitly stopped. Container `thirsty_easley` is restored exited, PID 0,
exit 0. Final source/vendor/prior-artifact preservation checks are in P2.
Only declared diagnostic/test/document changes are allowed; no prior failure is
deleted or relabeled. Goal pauses for review before Phase 3 or any driving.
