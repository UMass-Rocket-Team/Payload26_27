# Rock approach experiment

December 16, 2026. **The block is eventually detected and stays detected. First detection is late.**

- Two complete drives at **0.1 m/s**, from **1.5 m to approximately 0.5 m**.
  Distances are chassis-front to block-near-face. Target: **80 mm cube**, level ground.
- First target returns above the floor ambiguity band: **0.774 / 0.778 m**.
- First confirmed obstacle: **0.710 / 0.714 m**. Initial returns hit low on the
  block and are classified as traversable until their height exceeds 15 mm.
- Inside 1 m, both runs had **31 consecutive unconfirmed scans (~2.8 s)** before
  acquisition. **Zero subsequent misses** through the final stop.
- All **226 approach scans** had raw and obstacle outputs observed and valid
  processing. The final measured clearances were **0.502 / 0.495 m**.

The main issue is late first detection. Continuous detection after acquisition
is encouraging for this block; whether 0.71 m is early enough depends on the
required stopping margin. Other sizes, bearings, slopes and speeds remain untested.
No safety acceptance or sensor/classifier tuning is implied.

The repeatable fixture times this experiment with the simulation clock through
a test-only command-source wrapper. Production controls and perception settings
are unchanged. Earlier short drives and a run with a late debug-observer gap
are retained as unsuccessful harness attempts, not counted as full passes.

Validation: offline replay of both complete recordings; continuity/clock controls;
23 geometry/ground tests passed. Evidence (ignored):
`Rover/artifacts/perception/component-c/approach/`. Reproduction and caveats:
[shared handoff](terrain_perception_handoff.md).
