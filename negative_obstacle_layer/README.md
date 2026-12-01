# negative_obstacle_layer (package)

The ROS 2 package with the detector core, the Nav2 layer `NegativeObstacleLayer` and the standalone `negative_obstacle_node`. What the layer is for and how it works is in the [repository README](../README.md); this file is the reference: interfaces, parameters, configuration and the code structure.

## Plugins

### NegativeObstacleLayer

Type: `negative_obstacle_layer::NegativeObstacleLayer`, derived from `nav2_costmap_2d::Layer`. The point cloud callback runs the detection and fuses it into its own drop grid, which has the size and position of the costmap and rolls with it. The costmap update writes LETHAL into every drop cell and every cell within `drop_margin` of it, and leaves all other cells as they are, so a free STVL cell never erases a drop and the layer never frees anything. `isClearable()` returns `false`: the clear-costmap recovery does not remove edges.

When no point cloud arrives within `expected_update_rate`, the layer sets `current_ = false`. The Nav2 controller then stops computing commands and aborts the task after `costmap_update_timeout`. The layer has no stop mechanism of its own.

#### Subscribers

- `<pointcloud_topic>` [*sensor_msgs/PointCloud2*]: Lidar point cloud without points on the robot itself. The layer does not filter the robot out: run `pointcloud_crop_box` before it, as HONP already does. The cloud must keep the per-point time field (`timestamp` from the Livox driver) through that filter; without it motion correction is not possible.
- `<imu_topic>` [*sensor_msgs/Imu*]: Orientation used to align each point with gravity. HONP localization is planar and has no roll or pitch, so TF alone is not enough.

It also needs TF from the cloud frame to `robot_base_frame`, from `robot_base_frame` to `footprint_frame` (the ground under the robot, where the dead zone lies) and from `robot_base_frame` to the costmap `global_frame` (`odom`).

#### Publishers

Published only when `publish_debug` is `true`. Names start with the costmap namespace and the layer name, e.g. `/panther/local_costmap/negative_obstacle_layer/evidence`.

- `~/<layer_name>/ground` [*sensor_msgs/PointCloud2*]: Points classified as ground in the latest point cloud.
- `~/<layer_name>/evidence` [*sensor_msgs/PointCloud2*]: Drop evidence in the latest point cloud: the part of each ray that went below the passability floor.
- `~/<layer_name>/drop_score` [*nav_msgs/OccupancyGrid*] *(planned)*: The drop score of every cell scaled to 0–100; cells that have fallen out of memory or were never seen are `-1`.
- `~/<layer_name>/coverage` [*nav_msgs/OccupancyGrid*] *(planned)*: Ground hits per cell over the last `coverage_window` point clouds in the stop zone; a cell with no hits where hits were expected is marked `100`.
- `diagnostics` [*diagnostic_msgs/DiagnosticArray*] *(planned)*: Point cloud processing time (mean and 95th percentile) and the time since the last point cloud.

The costmap result itself goes out on the usual Nav2 topic (`local_costmap/costmap`).

#### Parameters

All parameters are prefixed with the layer name from the costmap `plugins` list, e.g. `negative_obstacle_layer.max_step_down`. Algorithm parameters are shared with the node: see [Shared Parameters](#shared-parameters). Own parameters of the layer:

- `enabled` [*bool*, default: **true**]: Whether the layer writes to the costmap.
- `drop_margin` [*float*, default: **0.30**]: Radius in **[m]** around every drop cell that also becomes LETHAL. Read once at start.
- `clear_footprint` [*bool*, default: **true**]: Cells under the robot footprint are passable, because the robot stands on them. The layer marks them so in its grid and never writes LETHAL there, also not from the margin of a drop next to the robot. Close to an edge the drops start at the edge of the lidar dead zone, which moves with the robot; without this the margin and the inflation reached under the robot and the controller saw the robot itself in collision. Read once at start.

The grid size, resolution, `global_frame` and `robot_base_frame` come from the costmap.

## ROS Nodes

### negative_obstacle_node

Standalone instance of the same core for development and tests: rosbag in, grid and debug topics out. It does not need Nav2 running. During development it runs next to a recording played in a loop (`just bag`) and RViz (`just rviz`).

A launch file for it is in [`negative_obstacle_layer_tools`](../negative_obstacle_layer_tools/README.md).

#### Subscribers

- `<pointcloud_topic>` [*sensor_msgs/PointCloud2*]: As in the layer.
- `<imu_topic>` [*sensor_msgs/Imu*]: As in the layer.

#### Publishers

- `~/costmap` [*nav_msgs/OccupancyGrid*]: Result in `global_frame`: `100` drop or drop margin, `0` ground, `-1` unknown. With `unknown_stop_zone_lethal` set, cells without ground hits in the stop zone are `100`.
- `~/ground`, `~/evidence`, `~/drop_score`, `~/coverage`, `diagnostics`: The same debug topics as the layer, when `publish_debug` is `true`.

#### Parameters

Algorithm parameters: see [Shared Parameters](#shared-parameters), without a prefix. Own parameters of the node, which the layer gets from the costmap:

- `global_frame` [*string*, default: **odom**]: Frame of the grid.
- `robot_base_frame` [*string*, default: **base_link**]: Robot frame.
- `grid_size` [*float*, default: **6.0**]: Side in **[m]** of the square grid centred on the robot.
- `resolution` [*float*, default: **0.05**]: Cell size in **[m]**.
- `publish_rate` [*float*, default: **5.0**]: Rate in **[Hz]** of `~/costmap`, the same as the local costmap update rate in HONP.

## Shared Parameters

Used by both the layer and the node. They are generated by `generate_parameter_library` from [`src/negative_obstacle_layer_parameters.yaml`](./src/negative_obstacle_layer_parameters.yaml), with the same names, defaults and slider ranges. Parameters already in the YAML: `pointcloud_topic`, `imu_topic`, `footprint_frame`, `expected_update_rate`, `max_step_down`, `max_slope`, `range_noise`, `noise_margin`, `column_width`, `lidar_min_vertical_angle`, `lidar_max_vertical_angle`, `max_range`, `min_evidence_length`, `min_evidence_depth`, `drop_score_evidence`, `drop_score_ground`, `drop_score_threshold`, `drop_score_max`, `drop_score_min`, `memory_distance`. The rest is added together with its code. Parameters with a `slider` range can be changed at runtime and take effect from the next point cloud (see [Tuning with Sliders](#tuning-with-sliders)).

Inputs:

- `pointcloud_topic` [*string*, default: **lidar/livox/points**]: Input point cloud topic.
- `imu_topic` [*string*, default: **imu/data**]: Input IMU topic.
- `footprint_frame` [*string*, default: **base_footprint**]: Frame on the ground under the robot. The dead zone around the robot, where each column starts, lies on its plane.
- `expected_update_rate` [*float*, default: **0.2**]: Maximum time in **[s]** between point clouds. Beyond it the layer reports itself as not current and the node publishes an empty grid.

What the robot can drive (from the robot's design with payload, not tuned on data):

- `max_step_down` [*float*, default: **0.10**]: Highest step down in **[m]** the robot drives over. A curb or beam lower than this is passable on its far side.
- `max_slope` [*float*, default: **20.0**]: Steepest slope in **[deg]** the robot drives down, measured from the horizontal.

Sensor model:

- `lidar_min_vertical_angle` [*float*, default: **-7.0**]: Lower edge in **[deg]** of the vertical field of view of the lidar, in its own frame. Sets the dead zone around the robot, where each column starts. From the lidar datasheet (Livox MID-360: -7), not tuned on data.
- `range_noise` [*float*, default: **0.02**, slider: **0.005–0.10**]: Standard deviation of the lidar range in **[m]**. Take it from the datasheet or from a recording of flat ground.
- `noise_margin` [*float*, default: **3.0**, slider: **1.0–6.0**]: How many standard deviations of noise the depth of a ray end below the passability floor must exceed to count as evidence. The depth is the difference of two measured heights, the ground point and the ray end, so its noise is `range_noise · sqrt(sin²θ_ground + sin²θ_end)`, with θ the angle of each ray below the horizontal.
- `column_width` [*float*, default: **1.0**, slider: **0.5–2.0**]: Width in **[deg]** of an azimuth column. Points are tested in order of distance inside each column.
- `lidar_max_vertical_angle` [*float*, default: **52.0**]: Upper edge in **[deg]** of the vertical field of view of the lidar, in its own frame. On a lidar mounted upside down, as on the Panther, this edge looks down and sets the dead zone. From the lidar datasheet (Livox MID-360: 52), not tuned on data.
- `max_range` [*float*, default: **15.0**, slider: **2.0–40.0**]: Points farther than this in **[m]** from the lidar, along x or y, are dropped. Larger than the costmap, so the far wall of a wide ditch still confirms its edge.
- `min_evidence_length` [*float*, default: **0.10**, slider: **0.0–0.5**]: Shortest horizontal length in **[m]** of a ray segment below the passability floor. Works far from the robot, where rays are shallow.
- `min_evidence_depth` [*float*, default: **0.03**, slider: **0.0–0.3**]: Smallest depth in **[m]** of the ray end below the passability floor. Works close to the robot, where rays are steep. Evidence must pass the length **or** the depth threshold.

Fusion over time. Every cell has a drop score: the log-odds that it is a drop, 0 when nothing is known. Starting values for tuning on recordings:

- `drop_score_evidence` [*float*, default: **1.95**, slider: **0.5–4.0**]: Added for a point cloud with evidence in the cell (ln 7).
- `drop_score_ground` [*float*, default: **1.10**, slider: **0.2–4.0**]: Taken away for a point cloud with ground hits and no evidence (ln 3).
- `drop_score_threshold` [*float*, default: **2.20**, slider: **0.5–6.0**]: The cell is a drop above this score (ln 9). With the defaults, two point clouds with evidence make a drop.
- `drop_score_max` [*float*, default: **3.90**, slider: **1.0–8.0**]: Highest score. Together with `drop_score_ground` it sets how many ground point clouds clear a drop.
- `drop_score_min` [*float*, default: **-2.0**, slider: **-6.0–0.0**]: Lowest score.
- `memory_distance` [*float*, default: **1.0**, slider: **0.0–5.0**]: Distance driven in **[m]** after which a cell that is no longer observed returns to unknown. Odometry drifts on slopes, so an old drop would land in the wrong place.

Coverage and unknown cells *(planned)*:

- `coverage_window` [*int*, default: **5**, slider: **1–20**]: Number of recent point clouds used to check whether a cell in the stop zone got the ground hits it should.
- `stop_zone_length` [*float*, default: **1.44**, slider: **0.5–3.0**]: Length in **[m]** from the lidar of the zone checked for missing ground hits; the stopping distance at full speed.
- `unknown_stop_zone_lethal` [*bool*, default: **false**]: Whether a cell in the stop zone with no ground hits is written as LETHAL. If `false`, it is written as unknown. Open decision: to be tested on the `bez_odbic` recording.

Output:

- `publish_debug` [*bool*, default: **true**]: Publish the debug topics.

## Configuration Files

A Nav2 configuration of the layer is in the [repository README](../README.md#using-it-with-nav2). Configurations of the node are in [`negative_obstacle_layer_tools`](../negative_obstacle_layer_tools/README.md).

## Tuning with Sliders

Tunable parameters are declared with ranges, so `rqt_reconfigure` shows them as sliders. A new value applies to the next point cloud, without rebuilding or restarting. During development the recording keeps playing in a loop and the effect shows up in RViz right away:

```bash
just bag <path_to_rosbag>                              # recording in a loop, with its own clock
ros2 launch negative_obstacle_layer_tools negative_obstacle_node.launch.yaml namespace:=panther  # the detector
just rviz                                              # package view in RViz
just sliders                                           # rqt_reconfigure; pick negative_obstacle_node on the left
```

Without the `just` recipes, run `ros2 run rqt_reconfigure rqt_reconfigure` directly. A value can also be set from the terminal:

```bash
ros2 param set /panther/negative_obstacle_node min_evidence_depth 0.05
```

Tuned values are saved with `ros2 param dump /panther/negative_obstacle_node > tuned.yaml` and moved to the configuration file by hand. In Nav2 the same parameters carry the layer prefix, e.g. `negative_obstacle_layer.min_evidence_depth` on `/local_costmap/local_costmap`. `max_step_down` and `max_slope` have no sliders on purpose: they describe the robot, not the data.

## Development Tools

- [`justfile`](../justfile): `just build` builds the package in the surrounding colcon workspace and links `compile_commands.json` for clangd, `just test` runs the tests, `just bag <path> [rate]` plays a rosbag in a loop with its own clock, `just rviz` opens the package view, `just sliders` opens `rqt_reconfigure`.
- [`negative_obstacle_layer_tools`](../negative_obstacle_layer_tools/README.md): launch file, configurations and RViz view for the node.


## Architecture

All logic lives in plain C++ structures without ROS. The Nav2 layer and a standalone node are two thin wrappers around the same structures, so a rosbag played into the node gives the same result as the layer inside Nav2.

```mermaid
%%{init: {"theme": "base", "themeVariables": {
  "fontFamily": "Poppins, Barlow, sans-serif",
  "primaryColor": "#FFFFFF", "primaryTextColor": "#201F24",
  "primaryBorderColor": "#D0112B", "lineColor": "#2F303B",
  "secondaryColor": "#EFEFEF", "tertiaryColor": "#EFEFEF"
}}}%%
flowchart TB
    subgraph entry["Entry points (thin wrappers)"]
        layer["NegativeObstacleLayer<br/>Nav2 costmap plugin"]
        node["negative_obstacle_node<br/>standalone node for development and tests"]
    end

    subgraph adapter["ROS adapter (shared helper functions)"]
        conv["Message conversion:<br/>PointCloud2, Imu, TF → core types"]
        params["Parameters from generate_parameter_library:<br/>names, defaults, slider ranges, validation;<br/>conversion to core settings"]
        debug["Debug publishers:<br/>ground, evidence, drop score, coverage"]
    end

    subgraph core["Core library, no ROS"]
        detector["DropDetector, once per point cloud:<br/>GravityAligner, ColumnSplitter, DeadZone,<br/>ColumnClassifier with PassableGround,<br/>DropEvidenceFinder and PassabilityFloor"]
        grid["DropGrid<br/>drop score over point clouds, memory by distance driven"]
        planned["Planned: motion correction, coverage of the stop zone"]
        detector --> grid --> planned
    end

    layer --> adapter
    node --> adapter
    adapter --> core
```

| Part | Contains | Must not contain |
|---|---|---|
| Core library | Every decision about terrain: the ray test, evidence thresholds, drop scores over point clouds, memory, coverage, which cells are drops, unknown or no drop. Settings come in as plain structs, e.g. `DropEvidenceFinderParams`. | `rclcpp`, messages, TF, threads, logging to ROS, generated parameter code. Inputs are plain structs: points with time, IMU samples, robot poses. |
| ROS adapter | Functions shared by both entry points: message to core type conversion, TF lookups, parameters generated by `generate_parameter_library` from `src/negative_obstacle_layer_parameters.yaml` (names, defaults, ranges for sliders, validation) and their conversion to core settings, passing changed values to `DropDetector` and `DropGrid`, debug publishers. | Any `if` about terrain. A condition on points or cells belongs to the core. |
| `NegativeObstacleLayer` | Nav2 plumbing: subscriptions, `updateBounds` moving the `DropGrid` with the rolling window, `updateCosts` writing LETHAL for drop cells and the `drop_margin` around them, `current_` flag, `isClearable() = false`. | Algorithm code. |
| `negative_obstacle_node` | The same subscriptions, a timer publishing the grid as `nav_msgs/OccupancyGrid`. No Nav2 at runtime. | Algorithm code. |

What this gives:

- **Development without Nav2.** After a rebuild only the node restarts. The recording keeps playing, RViz stays open, Nav2 is not involved.
- **One source of truth.** Both entry points call the same `DropDetector` and `DropGrid`, and parameter names, defaults and ranges come from one YAML file. A test that plays one recording through the node and through the layer and compares the grids cell by cell is planned.
- **Fast tests.** The core is tested with gtest on synthetic columns in milliseconds, without ROS or simulation. The same core can later run in an offline tool that scores recordings.

Rule for review: if a wrapper grows logic, it moves to the core.
