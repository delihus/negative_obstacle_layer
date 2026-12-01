# negative_obstacle_layer

A Nav2 costmap layer that finds holes, ditches and drop-offs (negative obstacles) in the point cloud of a 3D lidar and marks them as LETHAL in the local costmap, so an outdoor robot stops before the edge instead of driving over it. It was built for the Husarion Panther with a Livox MID-360 in Husarion Outdoor Navigation (HONP), but the robot and the sensor enter only through parameters and TF.

![The standalone node on a recording: the Panther stands about 1 m before a ditch 3 m deep. Magenta cells are drops, blue lines are the drop evidence of the latest point cloud, green points are the lidar cloud.](docs/rviz_ditch.png)

*The standalone node on the recording `row_zachod` from the HONP depot simulation: the robot stands about 1 m before a ditch 3 m deep. Magenta cells are drops in the grid, blue lines the drop evidence of the latest point cloud.*

![The same place in Gazebo, seen from the side: the Panther (red box) stands on the bank of the ditch west of the depot, which runs to the left into the distance.](docs/gazebo_ditch.png)

*The same place in the Gazebo world, seen from the side: the Panther (red box) stands on the bank of the ditch, which runs to the left. From above the lidar this is the magenta band in front of the robot.*

> [!NOTE]
> Work in progress. Written and tested: the detector, the standalone node for recordings and a first Nav2 layer. Not yet: motion correction, coverage of the stop zone and a few debug topics, marked *(planned)* in the [package reference](negative_obstacle_layer/README.md).

## Why

Nav2 obstacle layers such as STVL mark what sticks out of the ground. A hole sticks out of nothing: the lidar sees either no points where it is, or points that are too low. A height threshold does not help, because a ditch 3 m deep and a gentle slope down both give low points. HONP robots drive on grass, dirt roads and embankments next to ditches, so the local costmap needs a layer that knows the difference.

## How It Works

The layer looks at the lidar cloud as rays, not as points. It splits the cloud into thin azimuth columns around the robot and walks every column from the robot outwards.

1. **Passability floor.** The robot can drive down a step of `max_step_down` and a slope of `max_slope`. From every ground point seen so far in the column the layer draws the lowest terrain the robot could still reach from there: one step down, then the slope. The highest of these lines is the passability floor. A steep wall sampled in many small steps therefore cannot pass as stairs: the step is used once.
2. **Ray test.** A point above the floor is ground. A ray that ends below the floor by more than the range noise went over terrain that is lower than the robot can drive: that is evidence of a drop. It starts at the *lip*, the last ground point before it, because the terrain between the lip and the ray end lies in the shadow of the edge. A point below the floor but within the noise is neither ground nor evidence.
3. **Over time.** Every cell of a grid keeps a drop score (log-odds). Evidence raises it and ground lowers it. A cell becomes a drop after two point clouds with evidence, and only ground seen there again clears it. A cell the lidar no longer sees is forgotten after the robot has driven `memory_distance`.
4. **Costmap.** The layer writes LETHAL into every drop cell and into a margin of `drop_margin` around it, and leaves every other cell to the other layers. Cells under the robot footprint are never LETHAL (`clear_footprint`): the robot stands on them, and close to an edge it must still be able to back away.

![One azimuth column from the side, at the real scale: on the left the bank of the ditch west of the depot, on the right a step of 0.15 m. Green points are ground, the red dashed line is the passability floor, the blue bar is the evidence from the lip to the ray end.](docs/column_test.png)

*One column from the side, classified by the real code. Left: the ditch bank steepens slowly; hits stay ground while the robot could still drive down, and the evidence starts at the last of them. Right: behind a step of 0.15 m the rays end 5 cm below the floor of a robot that drives down 0.10 m, so the edge is a drop.*

The math, the requirements and the numbers for the Panther are in `metoda.md` and `zalozenia.md` in `specs/2026-11-21-negatywne-przeszkody-lidar/` of the agent-space repository.

## What It Cannot See

- **Edges further than `H / tan(max_slope)` from the lidar.** A ray shallower than the steepest passable slope never goes below the floor, so it cannot prove a drop. With the lidar `H` = 0.86 m above the ground and 20°, evidence ends about 2.4 m from the lidar. The slopes of an embankment 3 m to the side and a ditch on a flat meadow further than that stay unseen. A higher lidar sees further (1.2 m gives about 3.3 m), and the robot speed has to fit the distance it sees.
- **What hides the ground.** A ditch under tall grass, a puddle or wet asphalt with no returns, reflections in water.
- **Motion during one point cloud.** Every point uses the robot pose at the stamp of its point cloud. At 0.8 m/s the robot moves 8 cm during one turn of the lidar.

Positive obstacles stay with STVL, and the global costmap does not use this layer.

## Using It with Nav2

The layer needs:

- a point cloud in the lidar frame without points on the robot itself; in HONP `pointcloud_crop_box` gives `points/filtered`,
- an IMU with orientation, because a planar localization has no roll or pitch,
- TF from the lidar and the IMU to `robot_base_frame`, from `robot_base_frame` to `footprint_frame` and from `robot_base_frame` to the costmap `global_frame`.

Put it between STVL and the inflation layer of the local costmap. For the Panther in the `panther` namespace:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      plugins: [stvl_layer, negative_obstacle_layer, inflation_layer]
      negative_obstacle_layer:
        plugin: negative_obstacle_layer::NegativeObstacleLayer
        pointcloud_topic: /panther/points/filtered
        imu_topic: /panther/imu/data
        footprint_frame: panther/base_footprint
        max_step_down: 0.10        # highest step the robot drives down [m]
        max_slope: 20.0            # steepest slope it drives down [deg]
        drop_margin: 0.30          # LETHAL margin around every drop [m]
        clear_footprint: true      # never LETHAL under the robot, so it can back away
        expected_update_rate: 1.0  # not current without a point cloud for this long [s]
        publish_debug: true        # ground and evidence of the latest point cloud
```

The grid size, resolution and frames come from the costmap. With `publish_debug` the layer publishes `ground` and `evidence` under the costmap namespace and the layer name, e.g. `/panther/local_costmap/negative_obstacle_layer/evidence`, for RViz. All parameters, with defaults and slider ranges for tuning at runtime, are in the [package reference](negative_obstacle_layer/README.md#shared-parameters).

## Packages

- [`negative_obstacle_layer`](negative_obstacle_layer/README.md): the detector core without ROS, the Nav2 layer and the standalone node `negative_obstacle_node`, which runs the same detector on recordings.
- [`negative_obstacle_layer_tools`](negative_obstacle_layer_tools/README.md): a launch file with `pointcloud_crop_box`, configurations and an RViz view for running the node on recordings.

## Background

Testing rays against a model of the terrain, instead of points against a height threshold, builds on several earlier works.

- Shang et al. [4] look for gaps along the scan lines of a 64-beam lidar and fuse them over scans with Bayes' rule. Larson, Trivedi and Bruch [10] treat a long gap as a possible hole, slow down far from it and avoid it near. Sinha and Papadakis [9] find empty cells in a polar image around a rescue robot. With the irregular scan pattern of a Livox, gaps in one point cloud are random, so this layer tests each ray instead.
- Heckman et al. [8] label occluded space as possible holes, and Hines et al. [2] put a virtual surface where nothing was measured. The evidence from the lip and the planned coverage of the stop zone follow the same thought.
- Goodin et al. [3] give an analytic model of the distance at which a lidar sees a hole; the 2.4 m limit above follows the same geometry. Xie et al. [11] detect ditches in orchards with a tilted Livox MID-70.
- Bracci [5] and Sifferman et al. [6] compare measurements with a flat floor, which works indoors but not on slopes.
- The grid is an occupancy grid after Moravec and Elfes [12] in the log-odds form of Thrun, Burgard and Fox [13], inside the Nav2 costmap [1] next to STVL [7].

### References

1. S. Macenski, F. Martín, R. White, J. Ginés Clavero, "The Marathon 2: A navigation system," IROS 2020, pp. 2718–2725, doi:10.1109/IROS45743.2020.9341207.
2. T. Hines et al., "Virtual surfaces and attitude aware planning and behaviours for negative obstacle navigation," IEEE RA-L, vol. 6, no. 2, pp. 4048–4055, 2021, doi:10.1109/LRA.2021.3065302.
3. C. Goodin, J. Carrillo, J. G. Monroe, D. W. Carruth, C. R. Hudson, "An analytic model for negative obstacle detection with lidar and numerical validation using physics-based simulation," Sensors, vol. 21, no. 9, 3211, 2021, doi:10.3390/s21093211.
4. E. Shang, X. An, T. Wu, T. Hu, Q. Yuan, H. He, "LiDAR based negative obstacle detection for field autonomous land vehicles," J. Field Robotics, vol. 33, no. 5, pp. 591–617, 2016, doi:10.1002/rob.21609.
5. J. T. Bracci, "Autonomous obstacle avoidance and control using voxel segmentation of 3D lidar data," master's thesis, Naval Postgraduate School, 2021, https://hdl.handle.net/10945/68300.
6. C. Sifferman, W. Sun, M. Gupta, M. Gleicher, "Using a distance sensor to detect deviations in a planar surface," arXiv:2408.03838, 2024.
7. S. Macenski, D. Tsai, M. Feinberg, "Spatio-temporal voxel layer: A view on robot perception for the dynamic world," IJARS, vol. 17, no. 2, 2020, doi:10.1177/1729881420910530.
8. N. Heckman, J.-F. Lalonde, N. Vandapel, M. Hebert, "Potential negative obstacle detection by occlusion labeling," IROS 2007, pp. 2168–2173, doi:10.1109/IROS.2007.4398970.
9. A. Sinha, P. Papadakis, "Mind the gap: Detection and traversability analysis of terrain gaps using LIDAR for safe robot navigation," Robotica, vol. 31, no. 7, pp. 1085–1101, 2013, doi:10.1017/S0263574713000349.
10. J. Larson, M. Trivedi, M. Bruch, "Off-road terrain traversability analysis and hazard avoidance for UGVs," report, UC San Diego and SPAWAR Systems Center Pacific, 2011.
11. P. Xie et al., "LiDAR-based negative obstacle detection for unmanned ground vehicles in orchards," Sensors, vol. 24, no. 24, 7929, 2024, doi:10.3390/s24247929.
12. H. Moravec, A. Elfes, "High resolution maps from wide angle sonar," ICRA 1985, pp. 116–121, doi:10.1109/ROBOT.1985.1087316.
13. S. Thrun, W. Burgard, D. Fox, *Probabilistic Robotics*, MIT Press, 2005.

## Build and Test

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws
git clone <repository URL> src/negative_obstacle_layer
rosdep install --from-paths src -y -i
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select negative_obstacle_layer negative_obstacle_layer_tools
colcon test --packages-select negative_obstacle_layer && colcon test-result --verbose
```

The core is tested with gtest on synthetic columns, most of them on a made-up robot with round numbers (lidar 4 m above the ground, step 1 m, slope 1 in 2), so every expected value can be checked by hand; the cases are drawn in figures next to the tests in `negative_obstacle_layer/test/`. Inside the repository `just build`, `just test`, `just bag`, `just rviz` and `just sliders` do the same and more; see the [package reference](negative_obstacle_layer/README.md#development-tools).
