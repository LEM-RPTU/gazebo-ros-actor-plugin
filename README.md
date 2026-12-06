# Gazebo ROS2 Actor Plugin (Fortress)

## About

The `gazebo_ros_actor_plugin` package contains a plugin for **Gazebo Fortress** and **ROS2 Humble** that enables dynamic control of actors in simulation. Every actor has its own ROS node and can always be controlled in two ways: with velocity commands (`cmd_vel` topic) or by asking it to walk a path (`follow_path` action). It also publishes its pose.

The ROS2 port of this plugin has been generously sponsored by [Eric Schöneberg](https://github.com/Scoeerg)

## System Requirements

Before using this package, make sure that you meet the following requirements:

- **ROS 2 Humble** 
- **Gazebo Fortress** (gz-sim6)
- **ros_gz** packages (`ros_gz_sim` to spawn actors, `ros_gz_bridge` for `/clock`)
- **nav2_msgs** (`ros-humble-nav2-msgs`, for the `FollowPath` action)
- **Ubuntu 22.04** (recommended)

## Installation

### Prerequisites

```bash
# Install ROS2 Humble (Ubuntu 22.04)
# Follow official instructions at: https://docs.ros.org/en/humble/Installation.html


# Install Gazebo and ROS-Gazebo bridge packages
sudo apt-get install ros-humble-ros-gz ros-humble-ros-gz-bridge ros-humble-ros-gz-sim
```

### Build from Source

```bash
# Create a ROS2 workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Clone this repository
git clone https://github.com/blackcoffeerobotics/gazebo-ros-actor-plugin.git -b humble-fortress

# Install dependencies
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y

# Build the package
colcon build --packages-select gazebo_ros_actor_plugin

# Source the workspace
source ~/ros2_ws/install/setup.bash
```

### Docker Installation (Alternative)

If you prefer using Docker:

```bash
# Build the Docker image
docker build -t bcr_ros2-humble_gz-fortress:latest .

# Launch the container
cd docker_scripts
./launch_container.sh

# Enter the container shell
./bashing_container.sh

# Inside the container, build the workspace
cd /root/ros2_ws
colcon build --packages-select gazebo_ros_actor_plugin
source install/setup.bash

# To stop the container
./stop_container.sh
```

## Usage

Source your workspace first:
```bash
source ~/ros2_ws/install/setup.bash
```

### Example: walk a path

```bash
ros2 launch gazebo_ros_actor_plugin follow_path_example.launch.py
```

Starts Gazebo, spawns a doctor at (2, 0) and runs `follow_path_client.py`, which asks the doctor to
walk a circle (radius 2 m) around the world origin. The waypoints are in
`config/follow_path_example.yaml`; use your own with `path_file:=<your.yaml>`. The walking speed is
1 m/s; change it with `max_velocity:=<m/s>`.

![Path control](res/actor_path.gif)

### Example: drive with velocity commands

```bash
ros2 launch gazebo_ros_actor_plugin sim.launch.py   # Gazebo + an actor named DoctorFemaleWalk

sudo apt-get install ros-humble-teleop-twist-keyboard
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/DoctorFemaleWalk/cmd_vel
```

Use `i/j/k/l/,` keys to control movement.

![Velocity control](res/actor_vel.gif)

### Spawning actors

Each skin has a spawn launch file (`spawn.DoctorFemaleWalk.launch.py`, `spawn.GreenShirtGuy.launch.py`,
`spawn.GreenShirtGuyRunning.launch.py`, `spawn.BrownShirtGuyMoonwalk.launch.py`). Gazebo must already
be running (e.g. `gazebo.launch.py`).

```bash
ros2 launch gazebo_ros_actor_plugin spawn.DoctorFemaleWalk.launch.py model_name:=Doctor1 x_pose:=1.0 y_pose:=-1.0 yaw_pose:=1.57
```

| Argument | Default | Description |
|----------|---------|-------------|
| `model_name` | skin name | Name of the actor in Gazebo, also the name of its ROS node |
| `actor_namespace` | `""` | ROS namespace of the actor |
| `x_pose`, `y_pose`, `z_pose`, `roll_pose`, `pitch_pose`, `yaw_pose` | `0.0` | Spawn pose in the Gazebo world (m, rad) |
| `max_velocity` | `1.0` | Walking speed on a path (m/s) |
| `animation_factor` | skin's value (`2.0`, running skin `1.0`) | Seconds of walking animation per metre walked: smaller = slower steps |
| `publish_pose` | `true` | Publish the actor's pose |
| `pose_publish_rate` | `30.0` | Rate of the pose and of the action feedback (Hz) |

**Several actors:** spawn the same skin several times with different `model_name`s (e.g. `Doctor1`,
`Doctor2`); each one gets its own node and its own topics and action. Gazebo refuses to spawn an actor
whose name is already taken, so re-running a launch file does not add a duplicate: the existing actor
keeps running and gets the new commands.

## ROS2 API

Each actor has a ROS node named after the actor, in the namespace `actor_namespace`. All names are
relative to that node: `/<actor_namespace>/<model_name>/...`, e.g. `/Doctor1/cmd_vel`.

| Name | Type | Description |
|------|------|-------------|
| `~/cmd_vel` (subscribed) | `geometry_msgs/msg/Twist` | Walk with `linear.x` (m/s) and turn with `angular.z` (rad/s). The last command is kept until the next one. |
| `~/follow_path` (action server) | `nav2_msgs/action/FollowPath` | Walk straight from waypoint to waypoint of `path`, at `max_velocity`. |
| `~/pose` (published) | `geometry_msgs/msg/PoseStamped` | Pose of the actor in frame `world` (the Gazebo world), stamped with the simulation time. Only with `publish_pose:=true`. No tf is published: how `world` relates to the robot's `map` is unknown, since the robot can spawn anywhere in the world. |

**The newest command wins:**
- a new `follow_path` goal aborts the running one,
- any `cmd_vel` message, also a zero one, aborts the running goal (so do not publish `cmd_vel` to an actor that should walk a path),
- canceling the goal stops the actor where it is,
- after a goal the actor stands still until the next command.

**The `follow_path` goal:**
- `path.header.frame_id` must be `""` or `"world"` (the Gazebo world frame, the same as `~/pose`); other frames are rejected, the plugin has no tf.
- Only x and y of the waypoints are used; z and the orientation are ignored. `controller_id` and `goal_checker_id` are ignored.
- The goal succeeds when the actor is within `linear_tolerance` (0.1 m) of the last waypoint.
- Feedback: `distance_to_goal` is the remaining length along the path, `speed` the walking speed.

From the command line:
```bash
ros2 action send_goal --feedback /DoctorFemaleWalk/follow_path nav2_msgs/action/FollowPath \
  "{path: {header: {frame_id: world}, poses: [{pose: {position: {x: 4.0, y: 0.0}}}, {pose: {position: {x: 4.0, y: 3.0}}}]}}"
```

From a script or launch file: `scripts/follow_path_client.py` sends the waypoints of its parameter
`waypoints` (flat list `[x0, y0, yaw0, x1, y1, yaw1, ...]`, world frame) to the action `follow_path`
relative to its namespace, so run it in the actor's namespace (see `launch/follow_path_example.launch.py`).
It waits for the actor's action server, so it can be started before the actor is spawned, and exits when
the goal has ended.

## Plugin Parameters (SDF)

Set in the `<plugin>` element of the actor, see `config/skins/*/model.sdf.xacro` (the spawn launch
files fill them in).

| Parameter | Default | Description |
|-----------|---------|-------------|
| `ros_namespace` | `""` | ROS namespace of the actor's node |
| `linear_velocity` | `1.0` | Walking speed on a path (m/s) |
| `linear_tolerance` | `0.1` | Distance at which a waypoint counts as reached (m) |
| `animation_factor` | `2.0` | Seconds of walking animation per metre walked (the running skin uses 1.0, see the spawn argument) |
| `publish_pose` | `true` | Publish `~/pose` |
| `pose_publish_rate` | `30.0` | Rate of `~/pose` and of the action feedback (Hz) |
| `pose_offset_x/_y/_z/_roll/_pitch/_yaw` | `0.0` | Spawn pose of the actor in the world; needed to convert between the world frame and the actor's own trajectory frame (the spawn launch files set it to the spawn pose) |
| `angular_velocity`, `angular_tolerance`, `default_rotation` | | Read, but currently not used |

The former elements `follow_mode`, `vel_topic`, `path_topic` and `pose_topic` are obsolete and ignored
(the plugin warns about them).

## Resources

- [Gazebo Harmonic Actors Docs](https://gazebosim.org/docs/harmonic/actors/)
- [Demo Videos](https://youtube.com/playlist?list=PL_jbb--NzdcAPhl06Fey7m6UO2aNw8a8d)
- [Detailed Article](https://blackcoffeerobotics.com/blog/ros-plugin-to-control-actors-in-gazebo-simulation)

