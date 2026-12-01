# negative_obstacle_layer

A Nav2 costmap layer that marks holes, ditches and drop-offs (negative obstacles) seen by a single 3D lidar. It writes them into the local costmap, so the controller stops before the edge instead of driving over it. The same detector also runs as a standalone node, which is used for development and tests on recordings.

> [!NOTE]
> Work in progress. The core library without ROS is written and tested: gravity alignment, azimuth columns, the start lip at the edge of the dead zone, the ray test and the drop grid with memory. The ROS adapter, the standalone node and the Nav2 layer are not written yet, so the topics and the parameters not yet in the YAML below describe the planned interface. Requirements: `zalozenia.md` (version 0.4). Method and math: `metoda.pdf` (version 0.3). Both live in `specs/2026-11-21-negatywne-przeszkody-lidar/` of the agent-space repository.

The package was designed for the Husarion Panther with a Livox MID-360. The layer itself is not tied to a robot: the robot and sensor enter only through parameters and TF.

## How It Works

For a lidar, a hole is something missing: there are no points in it, or the points are too low. The layer therefore checks every ray against a model, not the points against a threshold. Behind the last ground point before a drop (the *lip*), it assumes the *passability floor*: the lowest terrain the robot can still drive, a step down of `max_step_down` followed by a slope of `max_slope`. If a ray reaches further than it could over that terrain, it went below it. That ray is *evidence* of a drop. Evidence is accumulated over consecutive point clouds: every cell of a grid keeps a drop score (log-odds). A cell becomes LETHAL after two point clouds with evidence and is cleared only when the lidar sees ground there again.

Two words are used in one sense only: a *point cloud* is one turn of the lidar, one `PointCloud2` message, and a *frame* is always a coordinate frame, such as `odom` or the lidar frame.

```mermaid
%%{init: {"theme": "base", "themeVariables": {
  "fontFamily": "Poppins, Barlow, sans-serif",
  "primaryColor": "#FFFFFF", "primaryTextColor": "#201F24",
  "primaryBorderColor": "#D0112B", "lineColor": "#2F303B",
  "secondaryColor": "#EFEFEF", "tertiaryColor": "#EFEFEF"
}}}%%
flowchart TB
    lidar["Livox MID-360<br/>PointCloud2, 10 Hz"] --> cloud
    imu["IMU<br/>sensor_msgs/Imu"] --> cloud
    tf["TF<br/>odom → base_link → lidar"] --> cloud

    subgraph layer["NegativeObstacleLayer"]
        cloud["Cloud thread, once per point cloud:<br/>motion correction, gravity alignment,<br/>crop to the costmap, azimuth columns, ray test"]
        grid["updateBounds:<br/>drop score grid in odom,<br/>memory limited by distance driven"]
        costs["updateCosts:<br/>LETHAL drops + 0.3 m margin,<br/>maximum with other layers"]
        cloud -- "evidence, ground hits, coverage" --> grid --> costs
    end

    cloud -. debug topics .-> rviz["RViz:<br/>ground, evidence, drop score"]
    costs --> costmap["Local costmap:<br/>STVL → this layer → inflation"]
    costmap --> mppi["MPPI controller"]
```

The heavy work runs in the point cloud callback. The costmap update loop only merges the queued results into the grid and writes costs, so it stays short.

Points farther than `max_range` (15 m) from the lidar are dropped, so the cost of a point cloud does not grow with the full lidar range. The crop is wider than the costmap on purpose: the evidence of a wide ditch ends on its far wall, often a few metres beyond the edge, and only the part of it inside the costmap goes into the grid. Missing points give no evidence, because each ray is tested against the terrain model, not against the gaps between points.

What the layer does not do: it cannot tell a drop from a passable slope beyond `D_max` (2.36 m on the Panther, flat ground). It also does not see a ditch hidden in tall grass and does not tell a puddle or wet asphalt from a hole. Cells without returns stay *unknown*, never *free*. Positive obstacles stay with STVL, and the global costmap does not use this layer.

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
        detector["DropDetector, once per point cloud:<br/>GravityAligner, ColumnSplitter, DeadZone,<br/>ColumnClassifier with DropEvidenceFinder and PassabilityFloor"]
        grid["DropGrid<br/>drop score over point clouds, memory by distance driven"]
        planned["Planned: motion correction, coverage of the stop zone, drop margin"]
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
| `NegativeObstacleLayer` | Nav2 plumbing: subscriptions, `updateBounds` and `updateCosts` copying `DropGrid` cell states to costs, `current_` flag, `isClearable() = false`. | Algorithm code. |
| `negative_obstacle_node` | The same subscriptions, a timer publishing the grid as `nav_msgs/OccupancyGrid`. No Nav2 at runtime. | Algorithm code. |

What this gives:

- **Development without Nav2.** After a rebuild only the node restarts. The recording keeps playing, RViz stays open, Nav2 is not involved.
- **One source of truth.** Both entry points call the same `DropDetector` and `DropGrid`, and parameter names, defaults and ranges come from one YAML file. A test plays one recording through the node and through the layer and checks that the grids match cell by cell.
- **Fast tests.** The core is tested with gtest on synthetic columns in milliseconds, without ROS or simulation. The same core can later run in an offline tool that scores recordings.

Rule for review: if a wrapper grows logic, it moves to the core.

## Plugins

### NegativeObstacleLayer

Type: `negative_obstacle_layer::NegativeObstacleLayer`, derived from `nav2_costmap_2d::CostmapLayer`. It has its own grid and merges into the costmap with the maximum cost, so a free STVL cell never erases a drop. `isClearable()` returns `false`: the clear-costmap recovery does not remove edges.

When no point cloud arrives within `expected_update_rate`, the layer sets `current_ = false`. The Nav2 controller then stops computing commands and aborts the task after `costmap_update_timeout`. The layer has no stop mechanism of its own.

#### Subscribers

- `<pointcloud_topic>` [*sensor_msgs/PointCloud2*]: Lidar point cloud without points on the robot itself. The layer does not filter the robot out: run `pointcloud_crop_box` before it, as HONP already does. The cloud must keep the per-point time field (`timestamp` from the Livox driver) through that filter; without it motion correction is not possible.
- `<imu_topic>` [*sensor_msgs/Imu*]: Orientation used to align each point with gravity. HONP localization is planar and has no roll or pitch, so TF alone is not enough.

It also needs TF from the cloud frame to `robot_base_frame`, from `robot_base_frame` to `footprint_frame` (the ground under the robot, where the dead zone lies) and from `robot_base_frame` to the costmap `global_frame` (`odom`).

#### Publishers

Published only when `publish_debug` is `true`. Names are relative to the costmap node, e.g. `/panther/local_costmap/local_costmap/negative_obstacle_layer/evidence`.

- `~/<layer_name>/ground` [*sensor_msgs/PointCloud2*]: Points classified as ground in the latest point cloud.
- `~/<layer_name>/evidence` [*sensor_msgs/PointCloud2*]: Drop evidence in the latest point cloud: the part of each ray that went below the passability floor.
- `~/<layer_name>/drop_score` [*nav_msgs/OccupancyGrid*]: The drop score of every cell scaled to 0–100; cells that have fallen out of memory or were never seen are `-1`.
- `~/<layer_name>/coverage` [*nav_msgs/OccupancyGrid*]: Ground hits per cell over the last `coverage_window` point clouds in the stop zone; a cell with no hits where hits were expected is marked `100`.
- `diagnostics` [*diagnostic_msgs/DiagnosticArray*]: Point cloud processing time (mean and 95th percentile) and the time since the last point cloud.

The costmap result itself goes out on the usual Nav2 topic (`local_costmap/costmap`).

#### Parameters

All parameters are prefixed with the layer name from the costmap `plugins` list, e.g. `negative_obstacle_layer.max_step_down`. Algorithm parameters are shared with the node: see [Shared Parameters](#shared-parameters). Own parameters of the layer:

- `enabled` [*bool*, default: **true**]: Whether the layer writes to the costmap.
- `combination_method` [*int*, default: **1**]: How the layer merges into the costmap, as in other Nav2 layers: `0` overwrite, `1` maximum. Keep `1`.

The grid size, resolution, `global_frame` and `robot_base_frame` come from the costmap.

## ROS Nodes

### negative_obstacle_node

Standalone instance of the same core for development and tests: rosbag in, grid and debug topics out. It does not need Nav2 running. During development it runs next to a recording played in a loop (`just bag`) and RViz (`just rviz`).

[`launch/negative_obstacle_node.launch.yaml`](./negative_obstacle_layer/launch/negative_obstacle_node.launch.yaml) starts it with `pointcloud_crop_box` in front, as in HONP. The `namespace` argument (default: `ROBOT_NAMESPACE`) works as in HONP launch files: both nodes run in the namespace, topics in the configuration files are relative to it, and the frames get it as a prefix (`panther/base_link`). For the Panther recordings:

```bash
ros2 launch negative_obstacle_layer negative_obstacle_node.launch.yaml namespace:=panther
```

The result is then on `/panther/negative_obstacle_node/costmap`.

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

Used by both the layer and the node. They are generated by `generate_parameter_library` from [`src/negative_obstacle_layer_parameters.yaml`](./negative_obstacle_layer/src/negative_obstacle_layer_parameters.yaml), with the same names, defaults and slider ranges. Parameters already in the YAML: `pointcloud_topic`, `imu_topic`, `footprint_frame`, `expected_update_rate`, `max_step_down`, `max_slope`, `range_noise`, `noise_margin`, `column_width`, `lidar_min_vertical_angle`, `lidar_max_vertical_angle`, `max_range`, `min_evidence_length`, `min_evidence_depth`, `drop_score_evidence`, `drop_score_ground`, `drop_score_threshold`, `drop_score_max`, `drop_score_min`, `memory_distance`. The rest is added together with its code. Parameters with a `slider` range can be changed at runtime and take effect from the next point cloud (see [Tuning with Sliders](#tuning-with-sliders)).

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
- `noise_margin` [*float*, default: **3.0**, slider: **1.0–6.0**]: How many standard deviations a ray must exceed the expected range to count as evidence.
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

Coverage and unknown cells:

- `coverage_window` [*int*, default: **5**, slider: **1–20**]: Number of recent point clouds used to check whether a cell in the stop zone got the ground hits it should.
- `stop_zone_length` [*float*, default: **1.44**, slider: **0.5–3.0**]: Length in **[m]** from the lidar of the zone checked for missing ground hits; the stopping distance at full speed.
- `unknown_stop_zone_lethal` [*bool*, default: **false**]: Whether a cell in the stop zone with no ground hits is written as LETHAL. If `false`, it is written as unknown. Open decision: to be tested on the `bez_odbic` recording.

Output:

- `drop_margin` [*float*, default: **0.30**, slider: **0.0–0.6**]: Margin in **[m]** added as LETHAL on the robot's side of a drop. It is here and not in the inflation layer, because it applies only to drops.
- `publish_debug` [*bool*, default: **true**]: Publish the debug topics.

## Configuration Files

- [`config/negative_obstacle_layer.yaml`](./config/negative_obstacle_layer.yaml): Example local costmap configuration for the Panther with a MID-360.

The layer goes after STVL and before inflation in the local costmap:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: ["stvl_layer", "negative_obstacle_layer", "inflation_layer"]
      negative_obstacle_layer:
        plugin: "negative_obstacle_layer::NegativeObstacleLayer"
        pointcloud_topic: lidar/livox/points
        imu_topic: imu/data
        max_step_down: 0.10
        max_slope: 20.0
        range_noise: 0.02
        drop_margin: 0.30
        memory_distance: 1.0
```

## Tuning with Sliders

Tunable parameters are declared with ranges, so `rqt_reconfigure` shows them as sliders. A new value applies to the next point cloud, without rebuilding or restarting. During development the recording keeps playing in a loop and the effect shows up in RViz right away:

```bash
just bag <path_to_rosbag>                              # recording in a loop, with its own clock
ros2 launch negative_obstacle_layer negative_obstacle_node.launch.yaml namespace:=panther  # the detector
just rviz                                              # package view in RViz
just sliders                                           # rqt_reconfigure; pick negative_obstacle_node on the left
```

Without the `just` recipes, run `ros2 run rqt_reconfigure rqt_reconfigure` directly. A value can also be set from the terminal:

```bash
ros2 param set /panther/negative_obstacle_node min_evidence_depth 0.05
```

Tuned values are saved with `ros2 param dump /panther/negative_obstacle_node > tuned.yaml` and moved to the configuration file by hand. In Nav2 the same parameters carry the layer prefix, e.g. `negative_obstacle_layer.min_evidence_depth` on `/local_costmap/local_costmap`. `max_step_down` and `max_slope` have no sliders on purpose: they describe the robot, not the data.

## Development Tools

- [`justfile`](./justfile): `just build` builds the package in the surrounding colcon workspace and links `compile_commands.json` for clangd, `just test` runs the tests, `just bag <path> [rate]` plays a rosbag in a loop with its own clock, `just rviz` opens the package view, `just sliders` opens `rqt_reconfigure`.
- [`rviz/negative_obstacle.rviz`](./rviz/negative_obstacle.rviz): RViz view with the lidar cloud coloured by height, robot model, odometry and local costmap. Frames and topics are set for the Panther (`panther/odom`, `/panther/lidar/livox/points`); change them for another robot.

## Build from Source

### Create Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
git clone <repository URL> src/negative_obstacle_layer
rosdep install --from-paths src -y -i
```

### Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select negative_obstacle_layer --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### Test

```bash
colcon test --packages-select negative_obstacle_layer && colcon test-result --verbose
```

The core library has no ROS dependency and is tested on synthetic columns (steps of 0.2 and 1 m, slopes of 15° and 25°, ditches, a puddle with no returns). Test names follow the requirement they cover, e.g. `Requirement04PassableSlopeGivesNoEvidence` for point 4 of the requirements. An integration test plays a short recording through `negative_obstacle_node` and through the layer and compares the grids.
