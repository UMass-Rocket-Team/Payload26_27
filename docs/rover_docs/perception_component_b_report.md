# Component B — ground reference

December 16, 2026. Implemented; ready for review. C has not started.

Follow-up: [flag investigation and tested options](perception_component_b_investigation.md).

**Current priority:** accurate perception within **1 m**; 5 m is early awareness.
The follow-up separates near-field findings from the original full-range flags.

- Plane: **52.5 mm below `base_link`**, derived from roller collisions and model
  transforms. Invalid support geometry fails startup. Each valid scan carries
  the plane, acquisition context and signed-height interface.
- Gazebo stationary/straight/turn: support-height disagreement **below 0.05 mm**;
  **624 valid scans** verified. Mount changes preserve the offset; a test-only
  3 mm contact-radius increase produces the expected 55.5 mm support height.
- Validation: **4 packages built; 113 colcon-reported tests, zero failures**.
  Separate Python regression: **131 passed, 11 expected GUI skips**.

**Flags before C**

- Fixed-plane tilt error at 5 m: **43.6 mm at 0.5°; 87.3 mm at 1°**.
  A valid nominal reference does not establish that the rover is level.
- Isolated level-floor returns: **4.6 mm p95 / 5.9 mm max** signed-height error.
  Tilted/changed-mount fixtures show world-floor residuals up to **73 mm**.
  Follow-up identifies coarse GPU sampling as the main cause. Tested higher
  resolution still exceeds C's proposed **5 mm tolerance** in some cases.
- Live runs retain **11 TF rejects, 2 timestamp/age rejects**, observer gaps and
  a **384 ms callback outlier**. Existing A/localization limitations remain.

No runtime truth input, orientation compensation, classification, GUI or Pi
acceptance was added. Full evidence and failed probes are retained under
`Rover/artifacts/perception/component-b/` (ignored); see the
[shared handoff](terrain_perception_handoff.md) for restart commands.
