# negative_obstacle_layer_tools

Launch file, Panther configurations and RViz view for running `negative_obstacle_node` from [`negative_obstacle_layer`](../README.md) on recordings. Kept apart from the layer, so the layer does not depend on `pointcloud_crop_box` and RViz.

## Launch Files

- [`negative_obstacle_node.launch.yaml`](./launch/negative_obstacle_node.launch.yaml): Starts `negative_obstacle_node` with `pointcloud_crop_box` in front, as in HONP.

The `namespace` argument (default: `ROBOT_NAMESPACE`) works as in HONP launch files: both nodes run in the namespace, topics in the configuration files are relative to it, and the frames get it as a prefix (`panther/base_link`). For the Panther recordings:

```bash
ros2 launch negative_obstacle_layer_tools negative_obstacle_node.launch.yaml namespace:=panther
```

The result is then on `/panther/negative_obstacle_node/costmap`.

Arguments:

- `namespace` [*string*, default: **ROBOT_NAMESPACE** or empty]: Namespace of the robot.
- `params_file` [*string*, default: **config/negative_obstacle_node.yaml**]: Parameters of the node.
- `crop_box_params_file` [*string*, default: **config/pointcloud_crop_box_panther.yaml**]: Boxes of the robot body for `pointcloud_crop_box`.
- `use_crop_box` [*bool*, default: **true**]: Run `pointcloud_crop_box` in front of the node. Set `false` when the input already comes filtered.
- `use_sim_time` [*bool*, default: **true**]: Use the clock of a recording or a simulation.

## Configuration Files

- [`negative_obstacle_node.yaml`](./config/negative_obstacle_node.yaml): Topics of the node, relative to the robot namespace.
- [`pointcloud_crop_box_panther.yaml`](./config/pointcloud_crop_box_panther.yaml): Boxes of the Panther body for `pointcloud_crop_box`, the same as in HONP.

## RViz

- [`negative_obstacle.rviz`](./rviz/negative_obstacle.rviz): Lidar cloud coloured by height, robot model, odometry, local costmap and the node output. Frames and topics are set for the Panther (`panther/odom`, `/panther/lidar/livox/points`); change them for another robot. `just rviz` in the repository root opens it.
