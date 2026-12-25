# Navigation D: Phase 1 IMU transport comparison

December 25, 2026. **Phase 1 executed; overall goal incomplete; Component D
PARTIAL / not accepted.** The user approved only the prepared disarmed IMU
profile comparison and explicitly requested a goal pause for review before
Phase 2. No stationary qualification, lane, turn or other motion ran.

## Evidence and procedure

**PROFILE** is `Rover/artifacts/navigation/d-clock-profile-20261225T184553167611Z/`.
The prepared protocol and script there were inspected and executed unchanged:
`proposed-imu-profile-protocol.json` and `run-proposed-imu-profile.py`.
All assertions passed; all proposed trial directories, logs, command files,
network audits and the exit-code journal were absent before execution.

**PHASE1** is `Rover/artifacts/navigation/d-imu-profile-phase1-20261225T191835327482Z/`.
It holds the new source/vendor snapshots, original candidate logs, entry
identities, analysis scripts/results, tests, preservation checks and closeout.
The snapshot inventories 315 outer source files, 78 vendor files, three original
candidate logs and 24,195 prior navigation artifact entries, including symlinks.
Every prior failure remains retained.

Runtime used the existing `thirsty_easley` container, verified full ID
`7568f46f9e2fe536f0930129a4c98a199ad41cb9f468e114098f3c2e92789a9c`.
Jazzy and the main workspace were sourced; no global bridge overlay was sourced.
The three attempts ran serially, domain 219, distinct recorded Gazebo partitions,
seed 42, the existing 1,000 Hz validation profile and original scans. All used
the wheel-aided candidate and disarmed command authority. No concurrent build,
test suite or replay ran with Gazebo. Clock retained its tested loopback profile.
Only the first two attempts changed the IMU participant's discovery/transport.
Original QoS, timestamps, queue depths, 150 ms/256-sample guards and command
contracts were unchanged. No runtime source or production defaults changed.

## All attempts

Timing maxima include startup and all publications **begun before the first
estimator latch**, or diagnostic end for a completed collection. Full recordings
also retain the interval after latch and cleanup. A collection result is not a
stationary or motion score.

| Attempt in PROFILE | Complete result | Collection elapsed to boundary | Max IMU publication | Max clock publication |
| --- | --- | --- | --- | --- |
| `imu-profile-loopback-1` | COLLECTED, exit 0 | 15.021609 s | 3.676743 ms | 4.857032 ms |
| `imu-profile-loopback-2` | FAILED, exit 1: filter IMU buffer overflow, phase 3 | 2.814155 s before latch; requested window incomplete | 2.141371 ms | 3.554619 ms |
| `imu-profile-localhost-reversal-1` | COLLECTED, exit 0 | 15.021613 s | 3.017495 ms | 3.528161 ms |

The failed collector reports the latch about 12 seconds later, after its bounded
pump returns. Causal analysis uses scheduling CSV latch **15013369506554 ns**,
not collector error time 15025556171473 ns. None of the clock/IMU publication
spans begun before these analysis boundaries returns after its boundary; none
is unmatched. The scripts explicitly count/retain those cases if present.

## Effective transport and identities

Both intervened participants pass actual process/environment/XML/library/thread
and socket checks in both loopback attempts. Clock also passes in the reversal.
There are no observed SHM transport threads in those processes, and every DDS
receive endpoint identified from `dds.udp.*` threads binds to **127.0.0.1**.
Audit coverage is 32/31/35 snapshots per process respectively, including startup
and teardown; active DDS snapshots bracket every analysis boundary. Portless
snapshots occur only before participant creation or after DDS teardown and are
listed explicitly. The original IMU reversal has `dds.shm.*` threads and wildcard
DDS endpoints, with LOCALHOST discovery and no profile environment variable.
This is an effective transport comparison.

| Process / attempts | Observed DDS receive ports |
| --- | --- |
| Clock, loopback 1 and 2 | 7005, 62170, 62171, all 127.0.0.1 |
| IMU, loopback 1 | 7003, 62166, 62167, all 127.0.0.1 |
| IMU, loopback 2 | 7004, 62168, 62169, all 127.0.0.1 |
| Clock, reversal | 7003, 62166, 62167, all 127.0.0.1 |
| IMU, reversal | 7005, 62170, 62171, all 0.0.0.0; SHM active |

Every process socket is retained in raw `*-network-audit.json`; unrelated
Gazebo sockets can bind wildcard addresses. The table identifies DDS receive
sockets from named transport threads, rather than treating every UDP socket as
DDS or claiming packet-level attribution for every ephemeral socket.

The installed estimator SHA256 remains `a24e974b6703eb0cb13380f1c792222d047bbe23c9b73334c85c672bbd146406`.
Clock executable/library are `e5b1a25052e5d112f7e32cfc62109611c5eff1ef151add85ff4a332fe6b604e1`
and `3a43df29b02f7ff8d1991f961d47aabd07d73f7a9db8df11e9e35fcf87217cd5`.
Installed IMU executable/library are `0f086751ca577738a9caf84b5a74c705b690170d165865652f7a018ba3cb99c7`
and `72f201d9166e184781e0388ef9da8461645e578932606953cf4678440086ab1b`.
Actual loaded RMW libraries identify Fast DDS in all attempts; the IMU probe
matches `2a2d21497fb4783b2da35c1afd1aae34f619d6fab720ca1298c4fe70df649283`.
Clock/IMU XML SHA256 values remain `9c3dc31b5de9e9c7a4c63ada8305eccbbaf7a150ab6059cf093d72249cfcded7`
and `6d7aed1796df1e2da03f61a0cb058b4110d9a5bfd4eb7664ec7eef1f49b3b2b0`.
Per-trial manifests and final live process audits retain full identities.

## First failing stage and remaining uncertainty

Loopback 2 receives and forwards **all 7,984 admitted IMUs**, in exact 1 ms stamp
order from 2.003 through 9.986 s, with identical receive/callback sequences.
Maximum receipt gap is 8.659527 ms; maximum callback wall age is 43.477215 ms.
The maximum logged intake occupancy is 45, below its cap. The failing **filter**
IMU buffer reaches 257; this is a different queue. Phase 3 at failure spans only
0.003625 ms, so its phase label does not establish a long computation.

The last estimator scan receive/callback has acquisition **9.728 s**. Integration
last reaches approximately that boundary. IMUs and ROS time then continue, but
no subsequent estimator scan receipt is logged before the **9.986 s** latch:
258 ms of simulation time and 277.215273 ms of steady time since the last scan
receipt. Filter occupancy grows while scan-driven consumption has stopped.
The complete independent ROS cloud recording contains acquisitions 9.819 and
9.910 s. Its manifest lacks steady receipt timestamps, so their presence cannot
prove they arrived at that observer before the latch. LiDAR publication versus
middleware delivery versus estimator subscription remains unlocated. These
data support investigating the missing scan stage; they do not prove its cause.

The original 332–334 ms IMU publication wait does not recur in any attempt,
including the original-policy reversal. The profile therefore cannot yet be
called a cure or the unique explanation. The earlier aid-off processing-age
failure also remains unresolved; no aid-off run was part of this prepared batch.

Large startup observer gaps remain: loopback 2's independent Python ROS IMU/clock
observers pause about 335.931/336.791 ms while native observers advance and
publication calls stay short, before estimator admission. Loopback 1 also has a
339.275054 ms pre-admission estimator receipt gap. These are retained separately
from the later filter-buffer latch. An observer callback gap alone does not
prove a global ROS outage or a particular middleware fault.

At the completed loopback 1 boundary, six newly received IMUs have not yet had
their callbacks; callback stamps are an exact prefix of receipt stamps. This
boundary inventory is preserved, not silently equated with loss or complete
filter integration. See `failure-stage-review.json` for separate intake/filter
counts; the initial analysis's generic `maximum_queue` pools event types.

## Concrete Phase 2 recommendation, awaiting review

Do not select this IMU profile as a qualified repair from this batch. Keep it
as an isolated diagnostic candidate. Recommend a predeclared two-attempt
disarmed diagnostic batch, one aid-off and one aided, with the tested clock/IMU
profiles held fixed. First add read-only LiDAR bridge publication timing and
steady receipt times at the independent ROS cloud observer, correlate existing
estimator scan entry/drain logs, and measure executor/filter progress. Preserve
the installed LiDAR binary, policy, QoS and message contents. No LiDAR transport
policy extension or backend change is proposed at this checkpoint. If native
callback timing is necessary, use a separately identified isolated probe.

That batch should locate the earliest missing stage and test one bounded
hypothesis before choosing a repair. Reproduce the separate aid-off startup/age
failure in the same declared batch; do not rerun until a passing subset appears.
Then implement only the evidence-supported, default-off repair. Any use of the
IMU profile for qualification requires explicit strict-runner support and full
IMU executable/library/XML/procedure identity binding; the current motion guard
must not be bypassed. Fresh full-window aid-off control plus two aided stationary
passes on the exact final configuration remain required. Pause again before
Phase 3; the original first lane has not been validated by Phase 1.

## Reproduction, checks and closeout

Original runtime command, inside the verified container after sourcing Jazzy
and the main workspace, was:

```bash
cd /workspaces/Payload26_27/Rover
python3 artifacts/navigation/d-clock-profile-20261225T184553167611Z/run-proposed-imu-profile.py
```

**Do not rerun it against existing outputs**; its absence assertions intentionally
reject reuse. Each exact child command remains in PROFILE's `*-command.json`.
Offline analysis scripts are `PHASE1/analyze_phase1.py` and
`PHASE1/analyze_failure_stage.py`; they also refuse existing analysis outputs.
Their full results are `phase1-review.json`, three `*-analysis.json` and
`failure-stage-review.json`.

All **11 targeted bridge/profile/scoring tests pass** in 0.21 s after runtime
ended. Two offline audit assumptions were corrected with original error logs
retained: startup/teardown can precede/follow DDS creation, and callbacks at a
completed collection boundary can be a strict receipt prefix. Neither correction
changed runtime, discarded a trial, or converted the failed run to a pass.

All three generated estimator log sets are preserved before restoration of the
original candidate logs. Container processes ended cleanly, the domain-219
daemon was absent, and the container was restored exited, PID 0, exit 0. Final
source/vendor/prior-artifact checks are under PHASE1. Only the declared documents
changed among initial source files; no prior evidence changed. The goal pauses
for user review before Phase 2 and remains incomplete.
