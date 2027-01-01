# Terrain perception and local mapping

The rover uses raw LiDAR to identify obstacles near the chassis. Perception
supplies the navigation stack with a rolling map and health information.
The [tracked model](tracked_model.md) defines the sensor mounts and footprint.
The [navigation plan](navigation_plan.md) defines how the rover uses the map.

## From a scan to obstacle candidates

The perception node reads `/lidar/points` directly. Point-LIO consumes the
same raw stream independently. The simulator supplies 180 × 11 samples at
11 Hz. The node rejects malformed data, filters nonfinite and out-of-range
returns, and uses the transform at acquisition time to remove returns from
the rover itself. The configured processing range ends at 10 m.

The model's support geometry defines a nominal ground plane relative to
`base_link`. It follows the rover rather than fitting a new surface to each
scan. This flat-ground model leaves pitch, roll and uneven terrain as open
validation questions.

| Height above the nominal plane | Classification |
| --- | --- |
| Within 5 mm of the plane | Ground |
| Above 5 mm through 15 mm | Small protrusion |
| Above 15 mm | Obstacle candidate |

A candidate needs another distinct point within 40 mm in the same scan
to qualify for marking. The thresholds are simulation settings. Actual
clearance and climbing capability require hardware measurements.

## Rolling map and health

The guarded Nav2 host marks confirmed obstacles in a 12 × 12 m grid in
`odom`. Cells are 20 mm wide. The grid uses the padded model footprint,
10 mm of padding and a 200 mm inflation radius. The configured update
rate is 10 Hz and the display grid publishes at 5 Hz.

Both ray clearing and footprint clearing are disabled. A projected ray
passing above a short obstacle previously erased its mark. Occupied cells
can leave the rolling window as the rover moves. The YAML baseline marks
unobserved space unknown. The [navigation prototype](navigation_component_e0_report.md)
uses a launch override that treats unmarked cells as free, including
occluded areas. This assumption leaves missed obstacles possible.

The controller and planner use guarded `/perception/map_snapshot` generations.
Each snapshot carries the raw grid, footprint, frames and observation times.
The display grid can repeat older data. The `perception/pipeline` and
`perception/costmap` diagnostics report freshness and validity. The warning
and unavailable thresholds are 300 ms and 500 ms. Invalid observations
cannot refresh the map. A clock rewind requires a full restart.

## Limits and future work

The intended 2–5 m detection envelope remains unqualified. Small obstacles
can fall between beams or produce only one candidate. The [sampling study](perception_detection_diagnosis.md)
documents those misses and the experimental 360 × 41 profile.

Future work includes physical scan timing and mount calibration, ground
orientation, clearing with height-aware evidence, near-field stopping
distance, and CPU and memory measurements on the target computer. Global
mapping, terrain semantics and mission coverage remain separate work.

[Perception settings](../../Rover/config/perception/perception.yaml) ·
[Costmap settings](../../Rover/config/perception/costmap.yaml) ·
[Simulation and validation](../../Rover/tests/perception/README.md)
