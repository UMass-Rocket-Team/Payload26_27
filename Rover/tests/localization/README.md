# Localization validation probes

Run these opt-in checks serially inside the existing ROS development container,
from repository root, using the normal overlay:

```bash
source /opt/ros/jazzy/setup.bash
source Rover/install/local_setup.bash
python3 -m pytest -q Rover/tests/localization/test_truth_alignment.py \
  Rover/tests/localization/test_localization_scenarios.py
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/my-fresh-run --domain 207 \
  --scenario maneuvers --scene rich --seed 42
```

The output directory must be new. The probe uses tracked fixtures, private
ROS/Gazebo domains, native full 3D truth, and the existing scripted C&C source
and gateway. Python NumPy/SciPy/YAML and ROS/Gazebo bindings come from the current
development image. No ignored historical fixtures are required.

| Motion (`--scenario`) | Requests |
| --- | --- |
| `smoke` (default) | Stationary, forward, positive turn, settling |
| `stationary` | Eight wall seconds at zero command |
| `maneuvers` | Stationary, forward, reverse, both turns, combined translation/turn, settling |
| `square` | Four forward sides and four nominal quarter-turn requests, separated by stops |
| `long_straight` | Initial stop, 900 wall seconds forward, final stop; also requires at least 900 simulated seconds of observation |

| Scene (`--scene`) | Geometry |
| --- | --- |
| `rich` (default) | 66 alternating corridor panels and two side walls, using G1's geometry |
| `sparse` | Four separated static landmarks |
| `featureless` | Flat ground with no landmarks |

All scenes use equal floor extents and preserve the source world, physics,
sensors and production parameters. The shim only changes this run's temporary
sensor-world copy, starts headless rendering and forwards `--seed` to Gazebo.
The actual server command, world, motion, expanded model and fixture fingerprints
are saved with each capture. Fixed seed/configuration does not imply bitwise
repeatability: the existing command durations use steady wall time while physics
uses simulation time.

The short G2 checkpoint uses stationary, maneuvers and square in the rich scene;
maneuvers in sparse and featureless scenes; and one identical-seed rich maneuvers
repeat. This is a selected short matrix, not every motion/scene combination or
the 15-minute resource/map-eviction run.

Motion checks verify the complete observed command sequence and actual movement
signs against native truth. Full 3D errors use one initial pose alignment at a
common timestamp, bounded interpolation, and explicit unsupported coverage.
Square commands do not prove a physically square/closed trajectory: actual path,
turn angles and endpoint separation are recorded without a closure tolerance.
Turn-only commands can translate due to the simulated skid-steer mechanics.
Featureless results are labeled degeneracy characterization, not unconditional
localization passes. No mission accuracy threshold is selected by these tests.

ROS truth delivery is checked independently from native offline truth. Missing
ROS records, startup gaps and raw failed captures remain visible. A successful
functional scenario does not prove complete estimator callback receipts.

To recheck a retained capture without simulation, add `--analyze-only`; its saved
scenario is used and original runtime results remain intact. The separate
`analysis-recheck.json` records raw-input/result/scorer hashes. The inherited
20 ms interpolation bound is configurable with `--max-interpolation-gap-ms`;
`--timeout` sets a monotonic wall deadline and `--truth-hz` configures test truth.

See the current checkpoint in
[localization_validation.md](../../../docs/rover_docs/localization_validation.md).
`verify_wheel_odometry.py` remains the separate historical F reference.

## G3 long baseline and scoring

After the short checkpoint is reviewed, the existing-baseline long run is:

```bash
python3 Rover/tests/localization/verify_localization_truth.py \
  --output Rover/artifacts/localization/my-fresh-long-run --domain 207 \
  --scenario long_straight --scene rich --seed 42 \
  --profile-resources --min-sim-duration 900 --timeout 1500
python3 Rover/tests/localization/score_localization.py \
  Rover/artifacts/localization/my-fresh-long-run \
  --output Rover/artifacts/localization/my-fresh-long-score.json
```

The existing C&C script must finish AND the observer must receive at least 900
simulated seconds after C&C starts. If the simulation is slow, any extra tail
is stationary; the probe reports the actual simulated duration and travel.
`--timeout` remains a monotonic whole-run wall deadline. No sensor/filter/map
default changes or experimental overlays are used.

Profiling reads Linux process counters once per wall second, separately for
Point-LIO, Gazebo and this recorder. CPU normalization is **one logical core =
100%**, so multithreaded processes may exceed 100%. Current/peak RSS and memory
trend are recorded. Clock callbacks still update the observer's latest time,
but at most 100 Hz acquisition-time clock records (and every reset) are retained
to bound recorder memory; observed/retained counts make that policy explicit.
Sensor metadata records headers/receipt times, not point payloads or proven
estimator callback receipts. Recorder overhead is reported separately.

Offline scoring includes existing 3D absolute error, fixed-one-second relative
pose error with unsupported pairs counted, final error/travel, stationary drift,
physical closure coverage, observer age/freshness, gaps and observed real-time
factor. Freshness uses wall receipt ordering, not hindsight from all eventual
estimate stamps. The 0.5 s freshness criterion is inherited from existing health
checks; latest-received-clock age does not isolate network/processing latency.
The clock-observation freshness fraction omits periods without clock callbacks;
it is not continuous wall-time uptime. Wall receipt gaps are reported separately.

Map-point count, confirmed eviction, estimator backlog and complete input loss
are unavailable from the unchanged public runtime interface. RSS and subscriber
counts do not establish them. VM measurements do not establish Pi feasibility
or mission accuracy/resource acceptance.
