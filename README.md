# rov_survey

Lawnmower survey with a BlueROV2 Heavy in Gazebo Harmonic (ROS 2 Humble).
The vehicle navigates with an IMU + DVL + depth EKF, maps obstacles with a forward-looking
sonar, and plans a local A* detour around anything that blocks a survey line.

## Requirements

- ROS 2 Humble, Gazebo Harmonic (`gz sim`)
- `ros_gz_bridge`, `tf2_ros`, `rviz2`
- `bluerov2_gz` and `ardupilot_gazebo` (vehicle model and plugins)
- Python: `numpy`, `scipy`

## Build

```bash
cd ~/colcon_ws
colcon build --packages-select rov_survey
source install/setup.bash
```

## Run

Start the simulation in one terminal and the survey stack in a second one:

```bash
# terminal 1: Gazebo, ROS-Gazebo bridge, static TFs, sensor helper nodes
ros2 launch rov_survey gazebo_world.launch.py

# terminal 2: EKF, mapping, planning, control, RViz
ros2 launch rov_survey survey.launch.py
```

### World options

`gazebo_world.launch.py` places the obstacles at random on each launch, in a temporary world
file that is deleted when the launch stops.

| Argument | Default | Meaning |
|---|---|---|
| `world` | `survey.world` | base world in `worlds/` |
| `random_obstacles` | `true` | `false` keeps the obstacles of the base world |
| `n_obstacles` | `4` | number of random obstacles |
| `obstacle_seed` | *(empty)* | set a number to get the same layout every time |

```bash
ros2 launch rov_survey gazebo_world.launch.py n_obstacles:=6 obstacle_seed:=42
```

### Water current

```bash
ros2 topic pub --once /ocean_current geometry_msgs/msg/Vector3 "{x: 0.2, y: 0.0, z: 0.0}"
```

## Nodes

| Node | Role |
|---|---|
| `imu_covariance.py` | relays `/imu` to `/imu/data` and fills in the noise covariances |
| `odom_to_depth.py` | makes a noisy depth sensor (`/depth/pose`) from the simulator odometry |
| `odom_tf.py` | broadcasts the vehicle TF |
| `ekf.py` | IMU-driven EKF corrected by DVL and depth, publishes `/imu_dvl_ekf/odometry` |
| `object_detection.py` | builds the occupancy grid `/map` from the sonar |
| `a_star.py` | A* service `/plan` (nav_msgs/GetPlan) on the inflated map |
| `planer.py` | lawnmower mission, detours around blocked lines, publishes `/mission/setpoint` and `/mission/path` |
| `path_follower.py` | turns the setpoint into surge, sway and yaw commands |
| `depth_hold.py` | depth PID, gives the heave command |
| `controller.py` | combines the axis commands into `/cmd_vel` |
| `thruster_allocation.py` | maps `/cmd_vel` to the 8 thruster commands |
| `random_obstacles.py` | writes a world file with random obstacles (called by the launch file) |

The DVL is a Gazebo system plugin (`src/DVLBridge.cc`) that publishes `/dvl/velocity` directly to ROS.

## Main topics

| Topic | Type | Content |
|---|---|---|
| `/odometry` | nav_msgs/Odometry | simulator ground truth |
| `/imu_dvl_ekf/odometry` | nav_msgs/Odometry | EKF estimate, used by the controllers and the mapper |
| `/imu/data` | sensor_msgs/Imu | IMU with covariances |
| `/dvl/velocity` | geometry_msgs/TwistWithCovarianceStamped | DVL velocity |
| `/depth/pose` | geometry_msgs/PoseWithCovarianceStamped | depth |
| `/sonar` | sensor_msgs/LaserScan | forward sonar |
| `/map` | nav_msgs/OccupancyGrid | obstacle map |
| `/mission/path`, `/astar/path` | nav_msgs/Path | planned survey path and latest A* path |
| `/ocean_current` | geometry_msgs/Vector3 | water current sent to Gazebo |

Node parameters (survey size and spacing, speeds, clearances, noise values) are declared at
the top of each script and can be overridden in `launch/survey.launch.py`.

## Recording and evaluating a run

```bash
ros2 bag record /odometry /imu_dvl_ekf/odometry
python3 ~/plot_odometry_error.py <bag_folder>       # error table and report figures
```
