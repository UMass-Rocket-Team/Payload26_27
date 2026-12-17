# Component D — rolling obstacle map

**Conservative prototype implemented; clearing acceptance remains open.**

- Adds an opt-in 12 × 12 m Nav2 map at 2 cm resolution, full model-derived
  footprint, obstacle marking and 20 cm inflation. Occupied cells survive missed
  detections; unobserved space stays unknown.
- Gazebo approach: **92/92 checked marking cells matched**, rolling window
  followed ~1 m of travel, and the rock stayed detected after acquisition at 0.716 m.
- Four packages built; **144 reported tests passed**, zero failures. A minimal lifecycle host
  fixes the installed standalone costmap's reproduced shutdown crash.

**Flags:**

- Stock 2D clearing erased a short obstacle when a ray passed above it.
  **Clearing is disabled:** removed objects remain marked until window eviction;
  the map currently claims no free space. This is an unresolved clearing gate.
- Measured updates: **~10 Hz**; publication: **~3.3 Hz**, below configured 5 Hz.
- Late initial detection and stopping margin remain unresolved. Continuous
  freshness/health and clock-reset handling belong to E; no safety acceptance.

Launch: `ros2 launch launch/perception/terrain_sim.launch.py` from Rover in the
sourced container. [Shared handoff](terrain_perception_handoff.md) has reproduction
and evidence details. Stop for review before E.
