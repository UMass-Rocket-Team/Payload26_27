# Navigation D Phase 3 first-lane review

December 25, 2026, Eastern time. **FAIL. The single approved attempt is
exhausted. Stop for review.** The overall goal remains incomplete and
Component D remains PARTIAL. The [E2 stationary results](navigation_component_d_phase2_estimator_report.md)
remain valid for their exact configuration. The lane stopped on a command
authority fault. No retry, spin, later lane, default change or E/F/G work ran.

**P3** is `Rover/artifacts/navigation/d-first-lane-phase3-20261226T002112739702416Z/`.
The sole trial is `first-lane/`. Its collector completed the predefined
recording, including the observation period after cancellation. Both the
original and the qualified scorers returned **FAIL** for the full attempt.

## First failure and stop

Controller and behavior server configuration and activation were acknowledged.
One FollowPath request targeted segment 0 of the original fixture, a straight
2.4 m translation. No lifecycle timeout or estimator freshness latch occurred.
There was an earlier gateway timestamp rejection during disarmed startup.
The first failure during tracking was the selector's command timing check.

| Evidence | Observation |
| --- | --- |
| Last moving command forwarded by the selector | Stamp 15.982 s, 0.15 m/s |
| Rejected track command | Stamp 16.024 s, 0.15 m/s |
| Selector's ROS time at receipt | 16.023 s |
| Signed command age | **−1 ms**, outside the required nonnegative range |
| Tracker state | FAULT at ROS 16.026 s, generation 1, token 1 |
| Requests after the fault | One cancellation and two stop requests, no re-arm |
| First sustained zero at selector output | Stamp 16.023 s, all 177 remaining samples zero |
| First sustained zero downstream | Stamp 16.450 s, all 162 remaining samples zero |
| Tracker confirmed stopped | ROS 17.119 s, still in FAULT |

The selector records its own receipt time in `statuses.json`. Its
[age check](../../Rover/src/rover_navigation/python/authority.py#L186)
rejected the future stamp and revoked authority. The
[ROS callback](../../Rover/src/rover_navigation/python/authority_ros.py#L78)
published zero. The rejected stamp never appeared in the selected stream.
The controller logged successful cancellation and the selector acknowledged
the terminal action. The runner's immediate tracking snapshot had
`stopped=false`. The later `states.json` record verified the stop during
the six-second observation period. That evidence leaves the fault intact.

The 16.024 s clock publication took 0.352 ms. It returned 1.257 ms before
the independent harness observed the command. Clock publish calls were
complete at 1 ms stamp spacing across the window, with maximum span 4.033 ms.
The harness records a cached ROS time, so its observations cannot establish
the selector's local callback order. For example, it also observed a 9.927 s
command with cached time 9.926 s, and the selector forwarded that command.
The decisive evidence at 16.024 s is the selector's own negative age.
No per-process trace establishes when the selector applied that clock tick
relative to command delivery. The underlying scheduling or delivery mechanism
remains unresolved.

## Full-window scoring

The unchanged scoring window spans ROS 7.758–21.318 s. The zero-request marker
was 16.064 s. The predefined late-stop interval spans 17.064–21.318 s.

| Gate | Measurement | Result |
| --- | --- | --- |
| Input fidelity | 13,561 native, received and callback IMUs, no missing, duplicate or future callbacks | PASS |
| Integration | 13,710 intervals, 13.560 s, no gap, overlap or negative interval | PASS |
| Input age and intake | ROS peak 41 ms, steady peak 56.764 ms, queue peak 40 | PASS |
| Tracking and authority | Selector revoked, tracker ended in FAULT | FAIL |
| Physical endpoint | Final x 1.119754 m, y −0.000004 m, error 1.280246 m against 0.10 m | FAIL |
| Heading and cross-track | 0.00000462 rad and 0.00000393 m p95 over the attempted path | Within limits |
| Physical late stop | 4,255 samples, peak linear and angular speeds both zero | Within limits |
| Estimator late stop | 47 samples, peak 0.005243 m/s and 0.000126 rad/s | Within limits |

Both scorer CLIs completed calculation but failed writing JSON because of
a NumPy `int64`. P3 retains both tracebacks. The offline `export-scores.py`
invoked each unchanged `score()` on the entire original recording, converted
only NumPy int64 values to exact Python integers for JSON and checked
round-trip equality. The original scorer SHA-256 is
`82cd1962e2d24148131f5f898c7ffc40bf1f4d73501e85dd72e181d010cb0761`.
`original-score.json` and `qualified-score.json` agree on every numerical
field and status. Only the latter includes the newer configuration audit.
No source, thresholds, stamps or recording contents were adjusted to score.

## Configuration and preservation

P3/`preflight.json` records 59 checked file identities and SHA-256 hashes of
the three reports. Re-scoring E2 control, aided 1 and aided 2 reproduced each
qualified report exactly. The guard accepted the three distinct partitions
and the same Point-LIO executable, procedure, middleware libraries, physics
observer, model, route, drive geometry and four schema-valid XML profiles.
The original runner used the aided-2 command with stage `lane`, a fresh output
path and the three reports. Domain 219, seed 42 and the 1,000 Hz validation
profile were retained. The existing runner limits the fixture to one lane.

All four live identity checks completed more than 7.11 s before validation
started. All four active DDS snapshot ranges bracketed the full window.
The expected XML, executable, loaded library identities and loopback UDP
receiver sockets matched, with no observed SHM threads. The model and
estimator YAML matched after accounting for run-specific controller-file and
log paths. All 53 live controller parameters matched. Only the log directory
differed among 83 estimator parameters. Command publisher ownership was
unchanged. All lifecycle shutdown operations were acknowledged and all
three child processes exited with code 0.

The exact, single-use invocation is in `first-lane-command.json` and the
declared conditions in `protocol.json`. Keep this output immutable.
The executed sequence inside `thirsty_easley` was as follows, with the
offline audit and review also runnable from the checkout. These are records
of completed work. No additional attempt is authorized.

```bash
cd /workspaces/Payload26_27/Rover
source /opt/ros/jazzy/setup.bash
source /workspaces/Payload26_27/Rover/install/local_setup.bash
P3=artifacts/navigation/d-first-lane-phase3-20261226T002112739702416Z
python3 -B "$P3/preflight.py"
python3 -B "$P3/run-once.py"
python3 -B "$P3/audit_lane.py" first-lane
python3 -B "$P3/export-scores.py"
python3 -B "$P3/review-lane.py"
```

See `authority-review.json`, `first-lane-transport-validation.json`,
`live-checks.jsonl`, `parameter-comparison.json` and the complete raw trial.
All 259 cloud files were hash-verified. The generated estimator logs were
preserved and originals restored. The container was returned to its stopped
entry state, PID 0 and exit code 0. See `closeout.json` and
`final-changes.json`.

## Review decision

A bounded next investigation would trace the controller's command publication,
selector clock updates and command callbacks on a common steady timebase in
a disarmed fixture. Keep the original negative-age rejection and all safety
limits. This is a proposal only. Any relevant change requires a fresh
stationary control and two aided passes before another explicitly approved
lane attempt.
