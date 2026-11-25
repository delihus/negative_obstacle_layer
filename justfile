# Development recipes for negative_obstacle_layer. Run `just` to list them.
# They need a sourced ROS 2 workspace and a display for the GUI tools.

ros_setup := "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"

default:
    @just --list

# Play a rosbag in a loop with its own clock, e.g. `just bag ~/bags/ditch 0.5`
bag path rate="1.0":
    #!/usr/bin/env bash
    source {{ros_setup}}
    ros2 bag play "{{path}}" --loop --clock --rate {{rate}}

# RViz with the package view: lidar cloud, robot model, odometry, local costmap
rviz:
    #!/usr/bin/env bash
    source {{ros_setup}}
    rviz2 -d "{{justfile_directory()}}/rviz/negative_obstacle.rviz" --ros-args -p use_sim_time:=true

# Parameter sliders (rqt_reconfigure); pick the node in the list on the left
sliders:
    #!/usr/bin/env bash
    source {{ros_setup}}
    ros2 run rqt_reconfigure rqt_reconfigure --force-discover
