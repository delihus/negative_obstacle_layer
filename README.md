# negative_obstacle_layer

A Nav2 costmap layer that marks holes, ditches and drop-offs (negative obstacles) seen by a single 3D lidar. It writes them into the local costmap, so the controller stops before the edge instead of driving over it.

> [!NOTE]
> Design stage. This README describes the planned interface: there is no code yet. Requirements: `zalozenia.md` (version 0.4). Method and math: `metoda.pdf` (version 0.3). Both live in `specs/2026-11-21-negatywne-przeszkody-lidar/` of the agent-space repository. Parameter names and default values may still change during the architecture review.

The package was designed for the Husarion Panther with a Livox MID-360. The layer itself is not tied to a robot: the robot and sensor enter only through parameters and TF.

## How It Works

For a lidar, a hole is something missing: there are no points in it, or the points are too low. The layer therefore checks every ray against a model, not the points against a threshold. Behind the last ground point before a drop (the *lip*), it assumes the worst terrain the robot can still drive: a step down of `max_step_down`, then a slope of `max_slope`. If a ray reaches further than it could over that terrain, it went below it. That ray is *evidence* of a drop. Evidence is accumulated over consecutive frames in a log-odds grid. A cell becomes LETHAL after two frames with evidence and is cleared only when the lidar sees ground there again.

```mermaid
%%{init: {"theme": "base", "themeVariables": {
  "fontFamily": "Poppins, Barlow, sans-serif",
  "primaryColor": "#FFFFFF", "primaryTextColor": "#201F24",
  "primaryBorderColor": "#D0112B", "lineColor": "#2F303B",
  "secondaryColor": "#EFEFEF", "tertiaryColor": "#EFEFEF"
}}}%%
flowchart TB
    lidar["Livox MID-360<br/>PointCloud2, 10 Hz"] --> frame
    imu["IMU<br/>sensor_msgs/Imu"] --> frame
    tf["TF<br/>odom → base_link → lidar"] --> frame

    subgraph layer["NegativeObstacleLayer"]
        frame["Cloud thread, once per frame:<br/>motion correction, gravity alignment,<br/>azimuth columns, ray test"]
        grid["updateBounds:<br/>log-odds grid in odom,<br/>memory limited by distance driven"]
        costs["updateCosts:<br/>LETHAL edge + 0.3 m margin,<br/>maximum with other layers"]
        frame -- "evidence, ground hits, coverage" --> grid --> costs
    end

    frame -. debug topics .-> rviz["RViz:<br/>ground, evidence, log-odds"]
    costs --> costmap["Local costmap:<br/>STVL → this layer → inflation"]
    costmap --> mppi["MPPI controller"]
```

The heavy work runs in the point cloud callback. The costmap update loop only merges the queued results into the grid and writes costs, so it stays short.

What the layer does not do: it cannot tell a drop from a passable slope beyond `D_max` (2.36 m on the Panther, flat ground). It also does not see a ditch hidden in tall grass and does not tell a puddle or wet asphalt from a hole. Cells without returns stay *unknown*, never *free*. Positive obstacles stay with STVL, and the global costmap does not use this layer.

## Plugins

### NegativeObstacleLayer

Type: `negative_obstacle_layer::NegativeObstacleLayer`, derived from `nav2_costmap_2d::CostmapLayer`. It has its own grid and merges into the costmap with the maximum cost, so a free STVL cell never erases an edge. `isClearable()` returns `false`: the clear-costmap recovery does not remove edges.

When no point cloud arrives within `expected_update_rate`, the layer sets `current_ = false`. The Nav2 controller then stops computing commands and aborts the task after `costmap_update_timeout`. The layer has no stop mechanism of its own.

#### Subscribers

- `<pointcloud_topic>` [*sensor_msgs/PointCloud2*]: Lidar point cloud. Must contain a per-point time field (`timestamp` from the Livox driver); without it motion correction is not possible.
- `<imu_topic>` [*sensor_msgs/Imu*]: Orientation used to align each point with gravity. HONP localization is planar and has no roll or pitch, so TF alone is not enough.

It also needs TF from the cloud frame to `robot_base_frame` and from `robot_base_frame` to the costmap `global_frame` (`odom`).

#### Publishers

Published only when `publish_debug` is `true`. Names are relative to the costmap node, e.g. `/panther/local_costmap/local_costmap/negative_obstacle_layer/evidence`.

- `~/<layer_name>/ground` [*sensor_msgs/PointCloud2*]: Points classified as ground in the latest frame.
- `~/<layer_name>/evidence` [*sensor_msgs/PointCloud2*]: Drop evidence in the latest frame: the part of each ray that went below the worst passable terrain.
- `~/<layer_name>/log_odds` [*nav_msgs/OccupancyGrid*]: The layer's log-odds grid scaled to 0–100; cells that have fallen out of memory or were never seen are `-1`.
- `~/<layer_name>/coverage` [*nav_msgs/OccupancyGrid*]: Ground hits per cell over the last `coverage_window` frames in the stop zone; a cell with no hits where hits were expected is marked `100`.
- `diagnostics` [*diagnostic_msgs/DiagnosticArray*]: Frame processing time (mean and 95th percentile) and the time since the last point cloud.

The costmap result itself goes out on the usual Nav2 topic (`local_costmap/costmap`).

#### Parameters

All parameters are prefixed with the layer name from the costmap `plugins` list, e.g. `negative_obstacle_layer.max_step_down`. Parameters with a `slider` range can be changed at runtime and take effect from the next frame (see [Tuning with Sliders](#tuning-with-sliders)).

Inputs:

- `enabled` [*bool*, default: **true**]: Whether the layer writes to the costmap.
- `pointcloud_topic` [*string*, default: **lidar/livox/points**]: Input point cloud topic.
- `imu_topic` [*string*, default: **imu/data**]: Input IMU topic.
- `expected_update_rate` [*float*, default: **0.2**]: Maximum time in **[s]** between point clouds. Beyond it the layer reports itself as not current.
- `self_filter_padding` [*float*, default: **0.05**]: Margin in **[m]** around the robot footprint; points inside are dropped as hits on the robot itself.

What the robot can drive (from the robot's design with payload, not tuned on data):

- `max_step_down` [*float*, default: **0.10**]: Highest step down in **[m]** the robot drives over. A curb or beam lower than this is passable on its far side.
- `max_slope` [*float*, default: **20.0**]: Steepest slope in **[deg]** the robot drives down, measured from the horizontal.

Sensor model:

- `range_noise` [*float*, default: **0.02**, slider: **0.005–0.10**]: Standard deviation of the lidar range in **[m]**. Take it from the datasheet or from a recording of flat ground.
- `noise_margin` [*float*, default: **3.0**, slider: **1.0–6.0**]: How many standard deviations a ray must exceed the expected range to count as evidence.
- `column_width` [*float*, default: **1.0**, slider: **0.25–3.0**]: Width in **[deg]** of an azimuth column. Points are tested in order of distance inside each column.
- `min_evidence_length` [*float*, default: **0.10**, slider: **0.0–0.5**]: Shortest horizontal length in **[m]** of a ray segment below the worst passable terrain. Works far from the robot, where rays are shallow.
- `min_evidence_depth` [*float*, default: **0.03**, slider: **0.0–0.3**]: Smallest depth in **[m]** of the ray end below the worst passable terrain. Works close to the robot, where rays are steep. Evidence must pass the length **or** the depth threshold.

Fusion over time (log-odds, starting values for tuning on recordings):

- `log_odds_hit` [*float*, default: **1.95**, slider: **0.5–4.0**]: Added for a frame with evidence in the cell (ln 7).
- `log_odds_ground` [*float*, default: **1.10**, slider: **0.2–4.0**]: Subtracted for a frame with ground hits and no evidence (ln 3).
- `log_odds_threshold` [*float*, default: **2.20**, slider: **0.5–6.0**]: The cell is an edge above this value (ln 9). With the defaults, two frames with evidence confirm an edge.
- `log_odds_max` [*float*, default: **3.90**, slider: **1.0–8.0**]: Upper limit. Together with `log_odds_ground` it sets how many ground frames clear a confirmed edge.
- `log_odds_min` [*float*, default: **-2.0**, slider: **-6.0–0.0**]: Lower limit.
- `memory_distance` [*float*, default: **1.0**, slider: **0.0–5.0**]: Distance driven in **[m]** after which a cell that is no longer observed returns to unknown. Odometry drifts on slopes, so an old edge would land in the wrong place.

Coverage and unknown cells:

- `coverage_window` [*int*, default: **5**, slider: **1–20**]: Number of recent frames used to check whether a cell in the stop zone got the ground hits it should.
- `stop_zone_length` [*float*, default: **1.44**, slider: **0.5–3.0**]: Length in **[m]** from the lidar of the zone checked for missing ground hits; the stopping distance at full speed.
- `unknown_stop_zone_lethal` [*bool*, default: **false**]: Whether a cell in the stop zone with no ground hits is written as LETHAL. If `false`, it is written as unknown. Open decision: to be tested on the `bez_odbic` recording.

Output:

- `edge_margin` [*float*, default: **0.30**, slider: **0.0–0.6**]: Margin in **[m]** added as LETHAL on the robot's side of an edge. It is here and not in the inflation layer, because it applies only to drops.
- `combination_method` [*int*, default: **1**]: How the layer merges into the costmap, as in other Nav2 layers: `0` overwrite, `1` maximum. Keep `1`.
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
        edge_margin: 0.30
        memory_distance: 1.0
```

## Tuning with Sliders

Tunable parameters are declared with ranges, so `rqt_reconfigure` shows them as sliders. A new value applies to the next frame, without rebuilding or restarting. During development the recording keeps playing in a loop and the effect shows up in RViz right away:

```bash
just nego-bag wal_korona   # recording from the depot world in a loop
just nego-dev              # costmap node with this layer + RViz (planned)
just nego-suwaki           # rqt_reconfigure; pick the costmap node in the list on the left
```

Without the `just` recipes, run `ros2 run rqt_reconfigure rqt_reconfigure` directly. A value can also be set from the terminal:

```bash
ros2 param set /local_costmap/local_costmap negative_obstacle_layer.min_evidence_depth 0.05
```

Tuned values are saved with `ros2 param dump /local_costmap/local_costmap > tuned.yaml` and moved to the configuration file by hand. `max_step_down` and `max_slope` have no sliders on purpose: they describe the robot, not the data.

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

The core algorithm has no ROS dependency and is tested on synthetic columns (steps of 0.2 and 1 m, slopes of 15° and 25°, ditches, a puddle with no returns). Test names follow the requirement they cover, e.g. `Zalozenie07_KrawedzZnikaTylkoPoGruncie`.
