# FS150 SITL

Run a simulated FS150 with PX4 1.12, Gazebo Classic 11 and ROS Noetic on
Ubuntu 20.04. The package provides an Iris-based model, a simulation
parameter overlay, PX4 and MAVROS launchers, and a rotor visual plugin.
These settings apply only to simulation.

## Start a simulation

Install from the configured XGroundControl package archive. Use a separate,
isolated ROS graph for simulation.

```bash
sudo apt install ros-noetic-xgc-gazebo-sim-fs150-sitl
source /opt/ros/noetic/setup.bash
roslaunch gazebo_sim_fs150_sitl fs150.launch gui:=false
```

The default instance is 3, with MAVLink system ID 4 and namespace
`/uav1`. Each additional vehicle needs a unique instance, namespace, model
name and SITL node name. In a second shell using the same ROS and Gazebo
masters, attach another model to the running server.

```bash
source /opt/ros/noetic/setup.bash
roslaunch --wait gazebo_sim_fs150_sitl fs150.launch \
  ID:=4 model_name:=fs150_4 ns:=uav2 sitl_node_name:=sitl_fs150_4 \
  x:=2 start_gazebo:=false
```

MAVROS binds UDP port `15000 + ID` and sends to `15300 + ID`. The SDK
destination follows the local MAVROS port. Changing `fcu_url` alone does
not reconfigure PX4. The process definitions support instance IDs 0–243.

## Model and observations

The indoor profile uses external vision for position, yaw and height. Provide
the matching pose stream when testing closed-loop control. The renderer
removes GPS and carries its mass on the base link. The contact geometry is
an approximation. The visual meshes do not change mass, motor coefficients
or joint positions.

Camera and simple lidar are disabled by default. Pass `enable_camera:=true`
for the simulated camera or `enable_simple_lidar:=true` for the ideal
Gazebo sensor. The lidar defaults to GPU rays, 360 × 16 samples, a 20 m range,
and a requested 10 Hz. Use `simple_lidar_acceleration:=cpu` for CPU rays.
The topic is `/<namespace>/simple_lidar/points`. Receive timing depends on
simulation speed and processing load.

The standalone renderer accepts a frozen robot row with
`--frozen-robot-stdin` and returns JSON containing `format` and `content`.
For a local file, use a writable directory.

```bash
rosrun gazebo_sim_fs150_sitl render_fs150_indoor_sdf.py --output "$PWD/indoor.sdf"
```

The optional lidar xacro cache is under
`$XDG_CACHE_HOME/xgc2/fs150-sitl/simple-lidar` or `~/.cache` by default.
Set `XGC2_FS150_RENDER_CACHE_DIR` to an empty string to disable caching.

## Verify the source

```bash
python3 test/test_launch_ports.py
python3 scripts/test_generate_native_flight_model.py
bash .xgc2/scripts/build_debs_in_docker.sh
```

The package build compares regenerated settings with the included overlay,
builds the plugin and checks the installed resources. The full model tests
use the installed FS150 description, shared lidar and PX4 runtime.
See [NOTICE](NOTICE) for Iris asset attribution and [LICENSE](LICENSE)
for the terms covering original wrapper code.
