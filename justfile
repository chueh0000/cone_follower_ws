set shell := ["bash", "-c"]

# Variable for sourcing the ROS 2 workspace
ros_env := "source install/setup.bash && "

# --- Default ---

# List available commands
default:
    @just --list

# --- Setup & Build ---

# Install ROS dependencies and Python packages
deps:
    sudo apt-get update
    rosdep update
    rosdep install --from-paths src --ignore-src -r -y
    # Install Python dependencies in the direnv virtual environment
    pip install --upgrade pip
    pip install -r requirements.txt

# Setup the workspace and FSDS simulator
setup: deps
    # Clone FSDS with submodules, skipping heavy LFS assets
    if [ ! -d "src/fsds_simulator" ]; then \
        GIT_LFS_SKIP_SMUDGE=1 git clone --depth 1 --recurse-submodules https://github.com/FS-Driverless/Formula-Student-Driverless-Simulator.git src/fsds_simulator; \
    fi
    # Ignore non-ROS/heavy directories to speed up colcon build
    touch src/fsds_simulator/ros/COLCON_IGNORE
    touch src/fsds_simulator/AirSim/COLCON_IGNORE
    touch src/fsds_simulator/python/COLCON_IGNORE
    touch src/fsds_simulator/simulator/COLCON_IGNORE
    touch src/fsds_simulator/UE4Project/COLCON_IGNORE
    # Setup Eigen dependency for AirLib
    mkdir -p src/fsds_simulator/AirSim/AirLib/deps
    ln -sfn /usr/include/eigen3 src/fsds_simulator/AirSim/AirLib/deps/eigen3
    # Patch FSDS bridge depth camera to bypass buggy float roundUp in noisify_depthimage() (+1..+9m depth bias)
    sed -i 's/noisify_depthimage(manual_decode_depth(img_response))/manual_decode_depth(img_response)/g' \
        src/fsds_simulator/ros2/src/fsds_ros2_bridge/src/fsds_ros2_bridge_camera.cpp
    # Link settings.json to both locations expected by the simulator and the bridge
    mkdir -p ~/Documents/AirSim
    mkdir -p ~/Formula-Student-Driverless-Simulator
    ln -sfn {{justfile_directory()}}/tools/FSDS/settings.json ~/Documents/AirSim/settings.json
    ln -sfn {{justfile_directory()}}/tools/FSDS/settings.json ~/Formula-Student-Driverless-Simulator/settings.json

# Download FSDS binaries
download-fsds:
    mkdir -p tools
    wget https://github.com/FS-Driverless/Formula-Student-Driverless-Simulator/releases/download/v2.2.0/fsds-v2.2.0-linux.zip -O tools/FSDS_Linux.zip
    unzip -n tools/FSDS_Linux.zip -d tools/FSDS
    rm tools/FSDS_Linux.zip

# Build the workspace
build:
    python3 $(which colcon) build --symlink-install
    @touch .envrc # Forces direnv to reload the new install space

# Clean the workspace
clean:
    rm -rf build/ install/ log/

# Run tests
test:
    colcon test

# Print source command
source:
    @echo "Run 'source install/setup.bash' to source the local workspace."

# --- Simulation & Tools ---

# Run the FSDS simulator
run-fsds map="":
    cd tools/FSDS && ./FSDS.sh {{map}} -windowed -ResX=1280 -ResY=720

# --- Individual ROS Nodes ---

# Run mock track publisher
run-simulation:
    {{ros_env}} ros2 run cone_follower_simulation mock_track_publisher

# Run FSDS ROS bridge
run-ros-bridge:
    {{ros_env}} ros2 launch fsds_ros2_bridge fsds_ros2_bridge.launch.py

# Run FSDS track bridge
run-track-bridge:
    {{ros_env}} ros2 run cone_follower_simulation fsds_track_bridge

# Run centerline generator planning node
run-planning:
    {{ros_env}} ros2 run cone_follower_planning centerline_generator_node

# Run pure pursuit control node
run-control:
    {{ros_env}} ros2 run cone_follower_control pure_pursuit_node

# Run visualization nodes (TF, Markers, and RViz)
run-viz:
    {{ros_env}} { \
        ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0 --yaw 0 --pitch 0 --roll 0 --frame-id world --child-frame-id fsds/map & \
        TF_PID=$!; \
        ros2 run cone_follower_simulation cone_visualization_node --ros-args -p publish_odom_tf:=true & \
        VIZ_PID=$!; \
        trap 'kill $TF_PID $VIZ_PID 2>/dev/null || true' EXIT INT TERM; \
        rviz2 -d src/cone_follower_simulation/rviz/fsds_config.rviz; \
    }

# Run camera-focused RViz
run-viz-cameras:
    {{ros_env}} rviz2 -d src/cone_follower_simulation/rviz/cameras.rviz

# --- Launchers ---

# Launch mock track evaluation stack (centerline only)
launch-mock viz="true":
    {{ros_env}} ros2 launch cone_follower_simulation mock_track.launch.py use_rviz:={{viz}}

# Launch simulation stack
launch-sim viz="true":
    {{ros_env}} ros2 launch cone_follower_simulation fsds_simulation.launch.py use_camera_viz:={{viz}}

# Validate virtual camera perception in shadow mode while driving on ground truth cones
validate-perception:
    {{ros_env}} ros2 launch cone_follower_simulation fsds_simulation.launch.py use_camera_viz:=false shadow_perception:=true

# Variables for real-world launch (override via 'just var=value launch-real-world')
real_viz := "true"
real_odom := "/zed/zed_node/odom"
real_perception := "true"
real_dry_run := "false"

# Launch ZED perception node
launch-zed:
    {{ros_env}} ros2 launch cone_follower_perception zed_perception.launch.py

# Launch real-world vehicle stack
launch-real-world:
    {{ros_env}} ros2 launch cone_follower_vehicle_interface real_world.launch.py \
        use_rviz:={{real_viz}} \
        odom_topic:={{real_odom}} \
        use_perception:={{real_perception}} \
        dry_run:={{real_dry_run}}
