# Development recipes for negative_obstacle_layer. Run `just` to list them.
# They need a sourced ROS 2 workspace and a display for the GUI tools.

ros_setup := "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
workspace := justfile_directory() / ".." / ".."

default:
    @just --list

# Build the package in the colcon workspace around this repo and link compile_commands.json for clangd
build:
    #!/usr/bin/env bash
    set -e
    source {{ros_setup}}
    cd "{{workspace}}"
    colcon build --packages-select negative_obstacle_layer negative_obstacle_layer_tools \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    ln -sfn ../../build/negative_obstacle_layer/compile_commands.json \
        "{{justfile_directory()}}/compile_commands.json"

# Run the package tests after building it
test: build
    #!/usr/bin/env bash
    source {{ros_setup}}
    cd "{{workspace}}"
    colcon test --packages-select negative_obstacle_layer --event-handlers console_direct+
    colcon test-result --test-result-base build/negative_obstacle_layer --verbose

# Play a rosbag in a loop with its own clock, e.g. `just bag ~/bags/ditch 0.5`
bag path rate="1.0":
    #!/usr/bin/env bash
    source {{ros_setup}}
    ros2 bag play "{{path}}" --loop --clock --rate {{rate}}

# RViz with the package view: lidar cloud, robot model, odometry, local costmap
rviz:
    #!/usr/bin/env bash
    source {{ros_setup}}
    rviz2 -d "{{justfile_directory()}}/negative_obstacle_layer_tools/rviz/negative_obstacle.rviz" --ros-args -p use_sim_time:=true

# Parameter sliders (rqt_reconfigure); pick the node in the list on the left
sliders:
    #!/usr/bin/env bash
    source {{ros_setup}}
    ros2 run rqt_reconfigure rqt_reconfigure --force-discover
