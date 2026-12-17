# Perception flags — investigation

December 16, 2026. C remains unstarted; production sensor/TF settings unchanged.

**Updated priority from the lead:** accuracy within **1 m** matters for rover
safety; 5 m is early awareness, with observations refined on approach. Long-range
millimetre accuracy is no longer an acceptance requirement.

Retained scans re-scored within 1 m horizontally from `base_link` show native
floor errors up to **6–8 mm** at stock resolution. The higher-resolution control
reduces that to **1.6–2.2 mm** in its tested near-field cases. Fixed-plane error
still reaches **22 mm at 1° tilt** near the rover. These are one retained scan per
case, exclude sensor ranges below 0.3 m, and do not prove small-obstacle coverage.

| Flag | Finding / experiment |
| --- | --- |
| Flat-floor height errors | **GPU pixel sampling is the main cause.** Stock settings use a 128×128 range image per cube face. A pixel model reproduces the native errors closely, before ROS/perception. |
| Higher rendering resolution | Test-only 1,440 horizontal samples produce 512×512 images: level maximum error **5.9 → 1.6 mm**; changed-mount maximum **67.6 → 18.4 mm**. Still exceeds C's proposed 5 mm tolerance; outputs increase eightfold. |
| Ground coverage | The stock 11 vertical beams are 9° apart. Level-floor returns in the retained fixture reached only **about 0.95 m** from the body. The horizontal-resolution experiment does not establish 5 m pebble visibility. |
| Missing transforms | Live parameter inspection confirms wheel TF defaults to **20 Hz**. Fresh TF often arrived **51–66 ms** after a scan, beyond the 50 ms wall-time wait. In a temporary **100 Hz** trial, post-startup TF rejects fell **15 → 0**; a second trial also had none after startup. |
| Missing scan results | Original counters show four stock-run and three changed-mount scans inside the capture interval never entered the callback. These were real processing gaps, beyond observer loss. Latest-only input cannot preserve every scan during delays. |
| Timing / clock flags | The old timer excluded diagnostic publication. Added optional phase/full-through-publication timing. The **384 ms** event did not recur; new recorded callback maxima reached **165 ms**. Some scans still failed clock-age checks, including a clock lag of 328 ms. These remain open. |

The expected **tilt error remains**: about 9 mm at 1 m for 0.5° tilt and 17 mm
for 1° tilt, even with an ideal sensor. Higher resolution does not fix it.

**Next decisions:** the tested 100 Hz wheel-TF setting is a concrete candidate.
Validate known small obstacles at 0.25, 0.5 and 1 m, including tilt, approach,
near-body blind spots and processing cost. Use that evidence to revisit B/C;
the full-range errors in the historical table above are not near-field blockers.

Validation: perception package **47 reported tests, zero failures**; five live
diagnostic runs completed functional checks and clean shutdown. This does not
establish lossless throughput, Pi performance or obstacle-detection accuracy.
Evidence: `Rover/artifacts/perception/investigation/` (ignored).

Source checks: [Gazebo 8.3.0 cube-image sizing/sampling](https://github.com/gazebosim/gz-rendering/blob/gz-rendering8_8.3.0/ogre2/src/Ogre2GpuRays.cc#L684),
[ROS Jazzy wheel-TF throttle](https://github.com/ros/robot_state_publisher/blob/jazzy/src/robot_state_publisher.cpp#L109).
