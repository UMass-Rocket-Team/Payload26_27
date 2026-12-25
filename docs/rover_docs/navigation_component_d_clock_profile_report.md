# Navigation D: clock profile trial and remaining IMU delivery failure

**Update, December 25, 2026:** the separately approved Phase 1 IMU comparison
has now executed. See the [Phase 1 report](navigation_component_d_imu_profile_phase1_report.md)
and latest [handoff](navigation_component_d_clock_delivery_handoff.md). Two
collections complete; the other loopback attempt fails filter IMU buffering
despite short clock/IMU publication calls. Goal remains incomplete and pauses
before Phase 2. The following report retains the preceding checkpoint's evidence;
its prepared-but-unexecuted wording is historical.

December 25, 2026. **Component D remains PARTIAL / not accepted.** The user
approved continuing the prepared clock fix with “continue with a fix.” The
clock-only loopback UDP profile is effective and its two diagnostic windows
complete, but the full stationary prerequisite set fails. No motion ran.

All new evidence is under **PROFILE**:

`Rover/artifacts/navigation/d-clock-profile-20261225T184553167611Z/`

The previous clock and wheel-repair artifacts remain intact. Read
[the current handoff](navigation_component_d_clock_delivery_handoff.md) for
restart authority and the unchanged estimator/command limits.

## What changed

The explicit loopback UDP participant XML now has measured clock-process trials.
`clock_bridge_trial.py` shares the trial-local wrapper between the delivery
collector and original wheel qualification runner. The wheel runner accepts
optional `--clock-bridge-prefix` and `--clock-participant-profile`; production
launchers and defaults are unchanged. No global middleware overlay is sourced.

The scorer records the clock executable, loaded library, participant profile,
RMW, publication choices and setup-source identity. Motion prerequisites reject
a missing or different identity, including a library change with the same
executable. Later helper changes invalidate earlier qualifications. Diagnostics
with an IMU probe/profile cannot qualify the motion runner, which has no IMU
profile option.

No estimator patch, binary, input timestamp, numerical guard, geometry,
command path, global RMW backend or production transport policy changed.
The 150 ms and 256-sample limits remain enforced.

## Clock-only results

| Attempt | Complete result | Maximum clock publish |
| --- | --- | --- |
| `profile-loopback-1` | Full 15-second disarmed collection | 3.577690 ms |
| `profile-loopback-2` | Full 15-second disarmed collection | 4.440313 ms |
| `profile-localhost-reversal-1` | Full original-policy collection | 5.387099 ms |

The profile's actual clock process has no SHM transport threads and DDS UDP
endpoints bind only to 127.0.0.1 (ports 62170/62171). The reversal has SHM threads
and wildcard UDP bindings. This is an effective intervention, unlike the older
`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` attempt under LOCALHOST discovery.

The reversal also completes cleanly. These samples therefore **do not establish
a universal cure or unique cause** for the intermittent clock failure. The
largest callback gaps occur between simulation 2 ms and 3 ms before estimator
admission, with no advancing native acquisitions; they are distinct from the
previous publication stall. See `profile-diagnostic-review.json`,
`callback-gap-audit.json`, and each `*-network-audit.json`.

## Full stationary prerequisites

| Attempt | Original scorer | Evidence |
| --- | --- | --- |
| `static-control-2` (aid off) | FAIL before window | Raw scan processing age in phase 3; IMU receipts pause about 335 ms |
| `static-aided-3` | PASS | 8.952 s; 8,952 native samples; no missing/duplicate samples; maximum receipt age 37.929 ms; 33/33 qualified registrations |
| `static-aided-4` | PASS | 8.905 s; 8,906 native samples; no missing/duplicate samples; maximum receipt age 54.148 ms; 32/32 qualified registrations |

The first aided run includes one receipt at the bounded window boundary; the
scorer reports 8,953 receipts/callbacks and 8,952 native acquisitions with zero
missing or duplicates. This is retained as scored, not silently equalized.
Maximum aided canonical stationary linear speeds are 8.38e-7 and 8.49e-7 m/s.

The failed control prevents lane testing. Neither aided PASS is a complete
prerequisite set, and the later diagnostic setup changes invalidate reuse of
those source identities for motion. Fresh complete aid-off control and two
aided windows on the final exact configuration are still required.

`static-control-1`, `static-aided-1`, and `static-aided-2` failed in setup because
this continuation's extracted helper initially lacked `import os`. Their logs
and explicit forensic summaries are retained; no simulation started for those
attempts. The import was fixed and targeted tests passed before the above
runtime trials.

## Remaining failure located inside IMU publication

A separate read-only `rcl_publish` interposer instruments the installed IMU
bridge without changing its message pointer, allocation, QoS or timestamps. It
forwards each call exactly once. The bounded mmap journal shares the clock
record format; a passive Linux sampler identifies the publishing thread.
No debugger attachment occurs in these recordings.

Both serial disarmed diagnostics fail before their collection windows:

| Attempt | Failure | Max IMU publish | Max clock publish before latch |
| --- | --- | --- | --- |
| `imu-probe-control-1` | IMU processing age, phase 3 | 5.337259 ms | 3.141255 ms |
| `imu-probe-aided-1` | Raw scan processing age, phase 3 | 334.065270 ms | 2.603380 ms |

In the aided attempt, the IMU publication for stamp 1.811 s takes 332.460896 ms
with 0.037 ms thread CPU. During it, native IMU receives 283 advancing samples
and ROS clock receives 243 updates, while the ROS IMU observer receives none.
All 55 passive samples show the identified publisher thread sleeping at
`futex_do_wait`, with unchanged scheduling counters.

The later publication for stamp 7.030 s takes 334.065270 ms with 0.032751 ms
thread CPU; it returns after the original failure latch. During the full span,
native IMU receives 315 advancing samples and ROS clock receives 290 updates;
the ROS IMU observer receives only the current 7.030 s sample, with no newer
acquisitions. All 57 passive thread samples again show the same sleeping
futex wait. The original raw-scan age guard trips while this call is in flight.

This proves a blocking IMU publication stage independent of a simultaneous
clock publication stall. It does **not** identify the mutex owner, prove the
same detailed stack as the earlier clock capture, or explain the separate
control's estimator-receipt/startup delay. The installed IMU bridge still uses
LOCALHOST discovery and has SHM transport threads. Do not infer that its
proposed transport change will fix every input failure.

See `imu-diagnostic-review.json`, each `*-publication-audit.json`, original
`imu-publish-trace.bin`, `imu-publish-thread-samples.jsonl`,
`imu-publish-process-audit.json`, and estimator CSVs. `audit-imu-probe.py`
reproduces the failure-aligned audit. Spans returning after latch are explicitly
marked; original whole recordings and failures remain intact.

The initial probe smoke aborts while creating the global diagnostic journal;
its log and file are retained. Lazy first-IMU initialization passes a new smoke:
six varied full IMU messages arrive semantically equal and in order, with
exact stamps and 18 ordered entry/pre/return records. Allocation at the first
publish is startup-only and excluded from a steady-delivery claim. No native
IMU callback-entry timing is instrumented by this probe.

## Prepared next review candidate

`Rover/tests/navigation/fixtures/imu_loopback_udp.xml` applies the same selected
Fast DDS UDPv4/127.0.0.1/unicast policy to **only the IMU bridge**. The installed
IMU executable remains in use. Clock keeps its tested profile; all other
participants keep their policy. This changes the IMU process's discovery
setting from LOCALHOST to SYSTEM_DEFAULT, with explicit loopback transport.
It does not change the RMW backend, IMU QoS or queue depth.

The XML passes the installed Fast DDS schema. The diagnostic runner supports
`--imu-participant-profile` and records its identity, but **no runtime has used
this IMU XML**. The existing handoff explicitly scoped the reviewed transport
change to the clock process; extending that scope needs user review.

Concrete prepared files in PROFILE:

- `proposed-imu-profile-protocol.json`: two serial 15-second disarmed profile
  attempts and one original-IMU-policy reversal; no automatic qualification or motion.
- `run-proposed-imu-profile.py`: exact commands and source/binary/profile hash
  assertions, per-process thread/socket audits, unique output directories.
- `proposed-imu-profile-schema.json`: XML/schema hashes and validation result.

After approval, run the prepared diagnostic serially in the existing container.
Verify actual IMU and clock XML/environment/library identities, absence of SHM
transport threads for intervened processes, and loopback-only DDS sockets.
Reject an ineffective intervention. Preserve all failures and review the
complete comparison before changing qualification setup or running motion.

## Validation and preservation

The final targeted suite passes **11 tests** covering clock/IMU child environment
isolation, unchanged executable arguments, probe isolation, exact configuration
prerequisites and existing wheel scoring. See `closeout-targeted-tests.log`.
The probe smoke passes six-message semantic equality and exact trace checks.
These checks do not establish estimator, motion or hardware acceptance.

Before work, dirty tracked/untracked source and original vendor state were
copied into PROFILE/before and inventoried. Per-trial generated estimator logs
are captured before restoring the candidate's original log files. Final source,
prior-artifact and stopped-container checks are recorded in PROFILE's
`final-*-preservation.json` and `runtime-closeout.json`. No prior failed recording
is deleted or relabeled. Full route, default adoption and E/F/G remain outside
this continuation.
