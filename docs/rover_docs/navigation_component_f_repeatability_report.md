# Navigation F · Five disconnected cold starts

December 31, 2026 · [Disconnected chain](navigation_component_f_chain_report.md)

The 40 Hz test profile passed all five continuations with the real 20 Hz C++ gateway. It merits review for disconnected use. D and integrated F remain partial. The fixture integrates limited gateway output into synthetic pose. Physical clearance, braking and sensor-integrated localization require separate evidence.

## Results

Each row is one fresh pytest process and ROS graph. The last state was COMPLETE with an empty reason in every run. The fixture verified the stop before teardown. The selection column gives the longest client issue-to-receipt interval in each run.

| Run | Exit | State | Actions | Rejoin (mm) | Endpoint (mm) | Heading error (°) | Selection (ms) | Stop |
| --- | ---: | --- | ---: | ---: | ---: | ---: | ---: | --- |
| 1 | 0 | COMPLETE | 8 | 10.36 | 11.49 | 0.00293 | 18.13 | Verified |
| 2 | 0 | COMPLETE | 8 | 13.02 | 12.85 | 0.02194 | 18.17 | Verified |
| 3 | 0 | COMPLETE | 8 | 14.24 | 11.84 | 0.01061 | 18.24 | Verified |
| 4 | 0 | COMPLETE | 8 | 13.07 | 13.48 | 0.02501 | 13.70 | Verified |
| 5 | 0 | COMPLETE | 8 | 11.54 | 13.32 | 0.02014 | 16.87 | Verified |

All five runs completed four Spin and Track pairs with unique goal IDs and successful terminal acknowledgments. Each bypassed exactly 0–0.75 m on the first segment and continued to the 2.4 m endpoint. The fixture checked publisher ownership, one downstream subscriber, zero motion and `tracker.stop_verified`. The audit found no gateway rejections and no moving selector output between any terminal reply and the next arm. Both output streams ended at zero.

The seventh action records the stopped position before the final alignment. Rejoin error is its distance from (0.75, 0) m. The executive checked the measured position and heading after that pivot before dispatching the last Track. The seventh target yaw is a request. The table uses the absolute wrapped heading error from the final synthetic pose. Position and heading limits were 50 mm and 5°. Selection had a 250 ms budget.

## Reproduction

The series used the untraced continuation fixture and reference overlays at `0d0d47a244ebfe5ccb19cdc5cb12b8d8fe70160f` with the saved uncommitted timing fixes. Perception ran at 10 Hz, controller, Spin, local costmap updates and the tracking mirror at 40 Hz, and the gateway at 20 Hz. The earlier reference run is outside the denominator.

Evidence is under `Rover/artifacts/navigation/f-repeat-2JbGWhGV`. Each `runN/test_chain_continuation_0` contains the action, authority, feedback, health and process records. The sibling `runN.log` and `runN.exit` files identify the pytest result. The audit checked the saved data after each attempt.

The original five runs used `$select/test_untraced.py::test_chain[continuation]`
with `F_TEST_RATE=40` and `F_TEST_MIRROR=40`. Each ran in a new pytest process
with its own output directory. The archived overlays and planner binding
were loaded in this order from `Rover/` in the Jazzy container.

```bash
source /opt/ros/jazzy/setup.bash
source install/local_setup.bash
base=artifacts/navigation/post-d-XJ12Z5bR
stamp=artifacts/navigation/f-stamp-hqGgAsr7
select=artifacts/navigation/f-select-8ERXH49x
source "$base/install/local_setup.bash"
source "$stamp/both/install/local_setup.bash"
source "$select/v2/install/local_setup.bash"
export PYTHONPATH="$base/build/rover_perception:$PWD/tests/navigation/f:$PYTHONPATH"
```

The container returned to its stopped state. Both saved manifests, the three reference checks and `git diff --check` passed again. The review decision is whether to adopt 40 Hz for disconnected testing.

## Direct fixture check

The [chain test](../../Rover/tests/navigation/f/test_chain.py) now accepts `F_TEST_RATE=40` for the controller, Spin and local costmap mirror. With the variable unset, the test reads the configured 20 Hz rate. The opt-in uses the original build and needs no wrapper. With the reference overlays and Python path loaded as above, run the three cases in fresh processes.

```bash
export ROS_DOMAIN_ID=217 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
out=$(mktemp -d artifacts/navigation/f-profile-XXXXXXXX)
for case in expiry blocked continuation; do
  rc=0
  F_TEST_RATE=40 python3 -B -m pytest -p no:cacheprovider -q --tb=short \
    --basetemp "$out/$case" "tests/navigation/f/test_chain.py::test_chain[$case]" \
    > "$out/$case.log" 2>&1 || rc=$?
  echo "$rc" > "$out/$case.exit"
  if test "$rc" -ne 0; then break; fi
done
```

The direct check passed two of three cases. Each generated action configuration confirmed 40 Hz for all three rates. The evidence is under `Rover/artifacts/navigation/f-profile-GpaiRMgu`.

| Case | Exit | Last state | Actions | Result |
| --- | ---: | --- | ---: | --- |
| Expiry | 0 | TRACK | 1 | Executive callbacks suspended as intended. The selector expired and the gateway stopped. |
| Blocked | 1 | FAULT | 0 | Evidence gap exceeded freshness budget before READY. All 90 downstream samples were zero. |
| Continuation | 0 | COMPLETE | 8 | Verified stop, 14.26 mm rejoin error, 11.11 mm endpoint error, 0.01019° final heading error and 17.18 ms longest selection. |

The blocked case timed out waiting for READY after the executive recorded `evidence gap exceeded freshness budget`. The executive issued no authority requests and the selector published no motion. The executive timer continued with a maximum recorded interval of 17.89 ms. Valid maps arrived before and after the fault. The recording lacks per-tick mirror agreement and matched feedback timing, so the exact trigger remains unknown.

The fixture calls the executive step only with matched feedback and a current map. The executive checks the previous accepted sample against both 300 ms freshness limits. Two traced reproductions (`diagnostic1` and `diagnostic2`) reached BLOCKED and stopped. The first controlled test (`gap`) had its gate overwritten by the trace wrapper. The corrected `gap2` withheld local map agreement for 350 ms at startup. All 36 feedback samples matched. The first step saw a 360 ms ROS gap and a 381.43 ms steady gap, reproduced the same fault and left all 90 downstream samples at zero. The trace recorded zero overflow. This establishes one way to reproduce the failure. The diagnostic cases are outside both scored series.

The 40 Hz profile is available for disconnected checks. The next review should address startup readiness when feedback remains fresh but the map and mirror temporarily disagree. Preserve the freshness checks and require a fresh stationary window before authorization. D and integrated F remain partial.

## Shared gateway regression

With `F_TEST_RATE` unset, the configured controller, Spin and tracking rates were 20 Hz. The separate `test_gateway.py` suite passed three of six cases. Both repeated-stamp cases and Spin passed. The three failed recordings are under `gateway/` in the same evidence directory.

- **Expiry.** The selector faulted on lost ROS clock progress during the initial stream. A renewal took 320.38 ms from issue to observed reply and was refused as expired or future. There was a 404.21 ms gap between selector receipts. The gateway rejected a timestamp and all downstream samples were zero. The test failed before the intended expiry injection.
- **Selector loss.** The controller configured but its lifecycle service logged a response timeout. The fixture timed out waiting for the response before starting the gateway or selector. The subsequent cleanup transition also failed.
- **Manual takeover.** The observer received a 0.15 m/s command 1.58 ms after the manual selection reply. Its ROS stamp was 17.22 s, 30 ms earlier than the request stamp. The next selector output was zero at 33.12 ms after the reply. Downstream speed fell from 0.01506 m/s at 24.71 ms to 0.00012 m/s at 75.39 ms and zero at the next sample. The test failed its post-reply receipt check. The evidence does not establish publisher order across the service and command topic.

Review the takeover boundary before changing the runtime or the test assertion. A test-only trace of selector publication, service return, gateway receipt and observer receipt on the same steady clock can distinguish late delivery from late publication. The container was restored to its stopped state.
