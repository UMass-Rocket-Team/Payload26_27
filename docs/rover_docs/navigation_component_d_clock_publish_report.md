> December 25 continuation: see the [clock profile and IMU report](navigation_component_d_clock_profile_report.md). The prepared clock XML has now run; its results and the remaining IMU failure supersede the pending-review wording below.

# Navigation D: clock publication wait diagnosis

Component D remains **PARTIAL / not accepted**. Continue from the
[updated handoff](navigation_component_d_clock_delivery_handoff.md).
No estimator, production launcher, model, command guard or default changed.
All new runtime attempts were serial and disarmed. No new stationary gate,
lane, turn, full route or E/F/G test was run.

## What is now established

The missing clock updates can occur **inside ROS publication**, after the
native Gazebo callback begins. An isolated bridge built from matching upstream
ros_gz_bridge 1.0.25 records native callback entry, immediately before publication
and immediately after return, preserving the original acquisition stamps.

In `trace-default-2`, publication at simulation stamp 1.982 s spans
**202.451998 ms wall time** and **0.173835 ms thread CPU**. During that span the
independent native observer receives 200 advancing clock updates; its independent
ROS clock observer receives none. This happens before the diagnostic window;
the later complete collection does not erase that startup stall.
`trace-default-3` records another 331.865403 ms publication span.

In `thread-default-3`, a 185.701813 ms publication span contains repeated samples
of the **identified callback thread**, sleeping at `futex_do_wait`. Its CPU,
runqueue-wait and scheduling counters stay unchanged between those samples.
This supports a blocking wait during that span, rather than a runnable thread
starved of CPU. That attempt subsequently fails IMU intake overflow. It does not
establish that this clock wait uniquely caused the IMU burst.

The separately labeled `stack-sync-2` forensic recording captures callback
TID 11304 in this call path:

```text
Gazebo clock subscription callback
  -> rclcpp Clock publisher -> rcl -> rmw_fastrtps __rmw_publish
  -> DataWriterImpl::write_w_timestamp
  -> StatefulWriter::unsent_change_added_to_history
  -> RTPSMessageGroup::send
  -> RTPSWriter::send_nts -> pthread_mutex_lock
```

In the same stopped-process snapshot, discovery thread TID 11295 is inside
`SharedMemTransport::find_port`, reached through discovery reader pairing and
send/flush. The snapshot identifies the waiting publication path and an active
shared-memory discovery path; **the exact lock-owner chain is not proven**.
The debugger was triggered only after a measured sleeping publication span.
Attachment took about 0.874 s and can extend the stall. This recording's
784.400 ms maximum and subsequent raw-scan-age failure are forensic observations,
not undisturbed availability measurements or qualification results.

An IMU ordering failure also occurs in `stack-sync-1` with a maximum clock
publication span of only 3.104 ms and no debugger trigger. Clock publication
blocking is therefore not established as the unique explanation of every input
failure. The independent IMU-delivery issue remains in scope for investigation.

## Evidence and exact identities

All paths below are under:

`Rover/artifacts/navigation/d-clock-delivery-20261224T045251393916Z/`

`all-attempts-summary.json` indexes every collection/setup failure and result.
`*-final-audit.json` contains the current offline audit: original neighboring
observations, longest publication spans, and statistics bounded by the first
availability latch, collection error or declared diagnostic end. Returns after
the cutoff are identified explicitly. Earlier `*-audit.json` files remain
retained; older successful-run audits also include cleanup, so prefer the final
audits for causal comparisons.

| Item | Identity/location |
| --- | --- |
| Bridge upstream | `upstream/ros_gz-1.0.25/ros_gz_bridge`; original archive SHA in `upstream-identity.json` |
| Installed packages | ros_gz_bridge 1.0.25; rmw_fastrtps_cpp 8.4.4; Fast DDS 2.14.7 |
| v1 source / installation | `bridge-v1-source/ros_gz_bridge`, `bridge-install/ros_gz_bridge` |
| v2 source / installation | `bridge-v2-source/ros_gz_bridge`, `bridge-v2-install/ros_gz_bridge` |
| Bridge executable, both versions | SHA-256 `e5b1a25052e5d112f7e32cfc62109611c5eff1ef151add85ff4a332fe6b604e1` |
| v1 bridge library | SHA-256 `af618e4dd7de1a25082819db9989674ae814a446e19c65aaf2680c383f81ab89` |
| v2 bridge library | SHA-256 `3a43df29b02f7ff8d1991f961d47aabd07d73f7a9db8df11e9e35fcf87217cd5` |
| Unchanged estimator | SHA-256 `a24e974b6703eb0cb13380f1c792222d047bbe23c9b73334c85c672bbd146406` |
| Unchanged main baseline | SHA-256 `f640049fcdba84effad590898686e4694a747501b01941f99173c28edc63a695` |

Both bridge executable **and loaded library** matter: the executable hash is
identical across these two library versions. Each runtime trial retains a
manifest and actual `/proc` executable/library audit. Trial-local launch wrappers
change only the clock process and its library path; IMU/LiDAR bridges continue
using the installed package. The upstream rebuild is a diagnostic candidate,
not the original Debian binary with probes attached.

The standard bridge configuration supplies publisher depth 10 and reliable,
volatile QoS. Graph snapshots confirm publisher reliability and best-effort
clock readers; this middleware reports graph history/depth as UNKNOWN/0, so
those graph fields do not independently establish depth. A startup snapshot can
also have unresolved node names. Later ownership and actual-process audits are
retained. The source's default-depth behavior is in
[ros_gz_bridge 1.0.25](https://github.com/gazebosim/ros_gz/blob/1.0.25/ros_gz_bridge/src/bridge_config.cpp).

## Complete comparison record

Maximum publication spans below use current final-audit cutoffs. These are
diagnostics, not scored motion or stationary gates. Startup remains included.

| Attempt | Collection result | Maximum publication | Finding |
| --- | --- | ---: | --- |
| `trace-default-1` | FAIL: collector teardown | 4.360 ms, whole trace | Lost original summary; explicitly forensic failure record retained. |
| `trace-default-2` | COLLECTED | 202.452 ms | 200 advancing native clocks and no ROS clock receipts during longest span. |
| `trace-default-3` | COLLECTED | 331.865 ms | Publication stall before diagnostic window. |
| `trace-best-effort-1` | FAIL: lifecycle reply | 334.107 ms | Best-effort clock reliability does not remove long publication waits. |
| `trace-best-effort-2` | FAIL: lifecycle reply | 3.887 ms | Separate reply-delivery failure retained. |
| `trace-best-effort-3` | COLLECTED | 4.389 ms | Clean attempt does not clear failed comparisons. |
| `thread-default-1/2` | FAIL at setup | No runtime | Cached install prefix; no simulation launched. |
| `thread-default-3` | FAIL: IMU intake overflow | 185.702 ms | Identified callback thread sleeps in futex wait during publication. |
| `thread-default-4` | COLLECTED | 5.779 ms | No long-span thread samples. |
| `thread-async-1` | COLLECTED | 100.257 ms | Sleeping publication wait persists in asynchronous mode. |
| `thread-async-2` | FAIL: IMU ordering | 125.145 ms | Asynchronous mode is insufficient. |
| `thread-sync-reversal-1` | FAIL: IMU processing age | 215.538 ms | Original mode reproduces publication wait. |
| `stack-sync-1` | FAIL: IMU ordering | 3.104 ms | No clock wait reached debugger trigger. |
| `stack-sync-2` | Forensic capture; FAIL | 784.400 ms, perturbed | Captured publication mutex wait; debugger affects timing. |
| `clock-udp-1` | COLLECTED | 39.917 ms | Requested UDP-only transport was not effective; SHM threads remain. |
| `clock-udp-2` | FAIL: intake overflow | 333.908 ms | Same invalid transport intervention; do not call this a UDP-only result. |
| `clock-default-reversal-1` | FAIL: future IMU expiry | 333.615 ms | Default transport fails again. |

These durations include the recorded return of a call that began before the
analysis cutoff. Three longest calls return after that cutoff: `clock-udp-2`
has elapsed 93.053 ms at the latch, `clock-default-reversal-1` has elapsed
150.674 ms, and the debugger-perturbed `stack-sync-2` has elapsed 348.285 ms.
Their later completed spans are not entirely pre-failure timing evidence.

Reliable/best-effort comparisons keep the same bridge executable/library and
change only clock publisher reliability. Asynchronous comparisons keep reliable
depth-10 publication and change only the clock process's publication-mode
environment. The modes are supported by the installed version's
[RMW documentation](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/README.md#change-publication-mode).
Neither candidate is promoted.

## Why the UDP environment comparison was invalid

`clock-udp-{1,2}/clock-process-audit.json` confirms the requested UDP environment
value **and active `dds.shm.*` threads** in the actual clock process.
The matching [RMW 8.4.4 participant source](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/rmw_fastrtps_shared_cpp/src/participant.cpp)
sets `use_builtin_transports=false` for `LOCALHOST` discovery and explicitly adds
shared-memory and UDP transports. Fast DDS reads the built-in-transport
environment selector only when built-in transports are enabled, as shown in
[Fast DDS 2.14.7](https://github.com/eProsima/Fast-DDS/blob/v2.14.7/src/cpp/rtps/participant/RTPSParticipantImpl.cpp).
The environment variable was recognized but did not remove the configured SHM
path. These attempts do not establish that a genuine UDP-only profile succeeds
or fails.

The next review candidate is
`Rover/tests/navigation/fixtures/clock_loopback_udp.xml`: explicit loopback UDP,
unicast discovery/initial peer 127.0.0.1, 32 initial peer slots, no built-in
transports. The clock process must use `SYSTEM_DEFAULT` discovery so RMW does
not add SHM back. Other participants remain unchanged. The writer-QoS-from-XML
override stays off. This changes the clock participant's discovery policy;
the handoff's separate architecture/backend review applies before execution.

The profile **passes the installed Fast DDS XSD**, after repairing a rejected
empty multicast element. `proposed-profile-schema-check.json` retains the schema
and profile hashes and states that no participant was launched. Schema validity
does not prove effective discovery, network isolation, interoperability or
delivery. `proposed-discovery-profile-protocol.json` and
`run-proposed-clock-profile.sh` make the proposed two disarmed attempts and
original-policy reversal concrete. **They have not been executed.**

## Implementation checks and repaired diagnostic failures

`prepare_clock_trace.py` reproducibly prepares a new isolated source tree from
the matching upstream package. Its v1/v2 output matches all 113 non-cache files
of each tested source snapshot. `clock_trace.hpp` uses a preallocated mmap
journal, release commits and no per-event file writes. The Linux sampler uses
acquire loads, a 5 ms polling interval and samples only a known in-flight
callback thread after 20 ms; optional stack capture triggers after 30 ms sleeping.
The debugger flag is off by default and was used only for the two labeled stack
attempts. Actual thread IDs, scheduler counters and timestamps are retained.

300,000 journal records took 71.798320 ms wall time and 71.799791 ms CPU in the
calibration (~239 ns/event). This is measured average journal cost, not a
worst-case total instrumentation bound. In `thread-default-3`, sampler CPU was
46.217058 ms over 8.580724 s (~0.54% of one CPU). Sampling/instrumentation can
affect scheduling; no uninstrumented-equivalence claim follows.

The intended-container sampler smoke passes. A host attempt fails because the
host lacks libatomic; no host package was installed. Offline analyzer checks
cover failure alignment, publication returning during cleanup and corrupt
sequence rejection. Python syntax checks and shell syntax checks pass. Original
estimator tests were not rerun because its source and binary did not change.

The first collector error was fixed by querying endpoints before node teardown
and preserving a summary even when cleanup fails. The cached colcon install
prefix error was fixed with explicit `CMAKE_INSTALL_PREFIX` and forced configure.
Preserved source timestamps initially skipped a needed recompilation; explicitly
forcing that compilation restored the exact prior v1 library hash before v2 was
installed separately. Failed logs and setup records remain retained. Do not
infer source/library identity from colcon's success message alone.

## Preservation and next decision

Initial outer/vendor statuses, diffs, dirty-source snapshots and hashes are in
`initial-source-manifest.json`, `before/` and the Git-state files. Prior navigation
artifacts are inventoried in `initial-navigation-artifacts.json`. Final
preservation and process/container checks are recorded in the closeout files
named by the updated handoff. Per-trial copies retain newly generated estimator
logs; its previous isolated-source logs are restored from
`preserved-candidate-logs/`. Original vendor logs and prior failed recordings are
preserved. No cleanup, reset, commit or production rebuild occurred.

Final verification: all 14,872 pre-existing navigation artifact files match
their original hashes. All 300 initial outer files remain; only the diagnostic
runner and two explicitly updated reports/handoff files differ. All 78 vendor
files and four original vendor text logs are unchanged. The container is
verified `exited`, `Running=false`, `Pid=0`, exit code 0. The immediate process
snapshot after requesting the CLI daemon to stop still showed it shutting down;
the final stopped-container state confirms no container runtime remains.

The next decision is approval of the **clock-process-only explicit discovery
profile diagnostic**. Its runtime has not been authorized by the earlier wheel
implementation approvals. A different middleware backend, project-wide
transport policy, production adoption and motion remain outside this decision.
Keep all existing limits; a surviving repair still needs fresh full disarmed
control/two aided qualification windows before the original lane, then lane PASS
before either turn. Component D remains PARTIAL.
