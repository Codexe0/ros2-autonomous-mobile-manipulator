# STET302 · Autonomous mobile manipulator using ROS 2

**IoT & Robotics | Vijaybhoomi School of Science and Technology**

This project simulates an indoor parcel courier in Gazebo Harmonic. A four-wheel robot finds a red cube, picks it up with a two-finger gripper, takes it to a second table and returns home. One launch command runs the entire mission.

A fixed arm can only handle objects within its reach. A mobile base extends that reach across the room. The main design challenge is getting the base close enough for the arm to work while keeping the wheels clear of the table.

## 1. Set up Ubuntu and ROS 2

Use **Ubuntu 24.04 Desktop**, **ROS 2 Jazzy**, **Gazebo Harmonic**, **Nav2** and **MoveIt 2**. The commands below use Bash.

On a new machine, follow the [ROS 2 Jazzy Ubuntu installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) through the Desktop installation. This configures the ROS package repository. If Jazzy is already installed, open a fresh terminal and continue here.

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install -y ros-dev-tools ros-jazzy-ros-gz ros-jazzy-gz-ros2-control \
  ros-jazzy-ros2-controllers ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-regulated-pure-pursuit-controller ros-jazzy-robot-localization \
  ros-jazzy-moveit ros-jazzy-xacro ros-jazzy-cv-bridge python3-psutil
```

## 2. Open the repository and install package dependencies

Clone the repository or extract the ZIP. The folder containing this README and `src/` is already a ROS 2 workspace. Open a terminal in that folder. For example, if you extracted it in Downloads, run the following command.

```bash
cd ~/Downloads/STET302-Mobile-Manipulator
```

Use the same folder for the remaining commands. Source only Jazzy in a fresh terminal so that another workspace's copy of `stet_bot` does not take precedence.

```bash
source /opt/ros/jazzy/setup.bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
```

## 3. Build the robot package

```bash
chmod +x src/stet_bot/scripts/*.py
colcon build --symlink-install --packages-select stet_bot
source install/setup.bash
ros2 pkg prefix stet_bot
```

The last command should print the path to `install/stet_bot` inside this repository. Rebuild and source the workspace again after editing the package.

### Demonstrate mapping and delivery in RViz

Use one terminal in the repository root. After building, choose one of the commands below. In a new terminal, source `/opt/ros/jazzy/setup.bash` and then `install/setup.bash` first.

**Live LiDAR mapping**

```bash
ros2 launch stet_bot demo.launch.py mode:=slam
```

Gazebo starts the robot. Once sensors, odometry and controllers are ready, the supervisor configures and activates SLAM Toolbox using `online_async_launch.py` and simulation time. It waits for a map and the transform from map to robot before starting Nav2 and RViz. SLAM Toolbox owns the map and the transform from map to odom. The mapping scan excludes returns from the camera mast. Collision monitoring and Nav2 still receive the original LiDAR scan.

Watch the robot drive one metre along the open aisle. The map updates as new scans arrive. The robot then stops and the map stays live. This short run demonstrates mapping without exploring the whole room or replacing the saved map. Low tables can fall below the laser plane. Keep the automatic route for the classroom demonstration.

Press **Ctrl+C once** and wait for the terminal prompt before switching modes.

**Saved-map parcel delivery**

```bash
ros2 launch stet_bot demo.launch.py mode:=navigation
```

The map server loads `config/room.yaml` and AMCL provides the transform from map to odom. The Nav2 planner and controller start only after that transform is available. The launcher waits for Nav2, collision monitoring and RViz before starting the original delivery mission. The robot detects, picks up and delivers the parcel, verifies placement and returns home. The launcher shuts down automatically when the mission ends.

If the Gazebo clock stays at zero for 45 seconds, the launcher stops the simulator and retries once. Let the same terminal finish starting up. Pressing Ctrl+C during a MoveIt arm trajectory requests cancellation before the simulator stops.

In both modes, RViz shows the robot on the occupancy map. Red points are LiDAR returns, orange is the Nav2 plan and blue is the actual path estimated from TF. The paths can overlap. Keep both windows open during the run. Add `gui:=false` to either command to hide the Gazebo window while keeping RViz visible.

## 4. Start the autonomous mission

Make sure no earlier Gazebo, Nav2, mission or keyboard-control process is running. Start the combined launcher once.

```bash
ros2 launch stet_bot mission.launch.py
```

For a later run in a new terminal, open the repository root and run these three lines.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch stet_bot mission.launch.py
```

For a run without the Gazebo window, use `ros2 launch stet_bot mission.launch.py gui:=false` instead of the last command. The simulation still needs graphics support for its camera and laser.

### What the launcher does

```mermaid
flowchart TD
    A[Start Gazebo and spawn the robot] --> B[Wait for sensors, controllers and odometry]
    B --> C[Start Nav2 and localise on the room map]
    C --> D[Check map transforms and collision monitoring]
    D --> E[Detect the red cube and approach the pickup table]
    E --> F[Grip the cube and verify the lift]
    F --> G[Carry it to the delivery table]
    G --> H[Release the cube and verify placement]
    H --> I[Return home and recheck the cube]
    I --> J[Stop the mission, Nav2 and Gazebo in order]
```

The supervisor checks readiness before starting each stage. There is no need to start the individual launch files, publish an initial pose or drive the robot manually.

## 5. Robot design

![Top and side views of the two-level courier chassis with deck, wheel and sensor dimensions](docs/chassis-design.png)

The drawing omits the moving arm links and fingers to show the mounts. The front of the robot faces right.

| Assembly | Design and purpose |
| --- | --- |
| Chassis | Twin rails connect a 440 × 310 mm upper deck to a lower tray. A crossmember supports the turret. The rear battery enclosure represents the mass behind the front arm. |
| Drive | Four 85 mm radius wheels use differential drive. The robot turns by varying the left and right speeds. The wheelbase is 310 mm and the track is 356 mm. |
| Arm | A rotating flange and two upright plates support the shoulder. Four revolute joints control the turret, shoulder, elbow and wrist. The two main links measure 200 and 180 mm. |
| Gripper | Two sliding fingers grip the 50 mm cube through simulated contact and friction. |
| Sensors | A rear bridge carries the 2D LiDAR at 260 mm. A front mast holds the RGB-D camera at 310 mm. The IMU sits on a fixed pad near the centre. |

The design adapts the STET302 courier reference model. The chassis and mounts use custom Xacro geometry. The wheels, arm kinematics and gripper retain the reference interfaces. Development included AI assistance with the redesign, code and simulation debugging.

## 6. How the mission works

1. **Spawn and initialise.** Gazebo loads the room, two tables, a pillar and the parcel. The launcher spawns the robot at the origin. The ROS–Gazebo bridge carries sensor data into ROS 2 and forwards velocity commands to the simulated wheels.
2. **Find the robot on the map.** An extended Kalman filter combines wheel velocities, IMU heading and turn rate with a position estimate from the room walls. This helps correct tyre slip. AMCL matches laser scans to the existing occupancy map. Nav2 plans the base route and monitors obstacles. The static map includes both tables because their tops are below the laser scan plane.
3. **Detect and approach.** The RGB-D camera supplies synchronised colour and depth frames. The detector selects red pixels, rejects invalid depths and estimates the cube centre using camera calibration and half the cube depth. It looks from home, moves to an observation point and measures again before the final approach to the pickup table at (2, 0) m.
4. **Pick up the cube.** Inverse kinematics converts the target position into joint angles. MoveIt 2 plans the arm trajectory. The hand controller closes the fingers. The mission checks finger separation and verifies that the cube centre rises to at least 320 mm above the floor.
5. **Carry and place.** The arm folds for travel. The robot backs away before turning and approaches the delivery table at (2, 2) m. The mission adds the table to the MoveIt planning scene, checks alignment, lowers the cube and opens the gripper.
6. **Verify and return.** The mission checks that the cube rests on the tabletop, clears its edges and sits within 25 mm of its centre. It repeats the check after backing away and on returning home. The base must finish within 150 mm of the origin.

**Simulation scope.** The camera supplies the pickup target. The mission also uses Gazebo model poses to check lift height, correct delivery alignment and verify placement and return. The wall estimator assumes a square room with 5.80 m between opposite inner walls. A physical robot or a different room would require new measurements and calibration.

## 7. Finish, stop or restart

Watch the terminal for `RGB-D target`, `Lift check`, `After withdrawal`, `After retreat` and `At home`. The line `Mission complete` appears after the final checks pass. The supervisor then shuts down automatically.

To interrupt a run, press **Ctrl+C once** in the launch terminal. Wait for the mission to stop first, then Nav2, then Gazebo. Allow shutdown to finish before launching a fresh world. Keep collision monitoring enabled.

## 8. Troubleshooting

| Symptom | What to check |
| --- | --- |
| ROS cannot find the package | Build from the repository root and source `install/setup.bash` in the same terminal. Check `ros2 pkg prefix stet_bot`. |
| Existing stack detected | Close the previous launcher and any teleoperation process. Wait for shutdown before restarting. |
| Robot waits at startup | Check that simulation time advances and the sensors publish. A paused world or missing controller can block startup. |
| No camera image or finite laser ranges | The launcher defaults to software rendering for VMware. Check graphics support and ensure an environment override has not turned software rendering off. |
| Grasp or placement stops | Read the first mission error. Check the target, finger separation and table alignment before restarting from a fresh world. |

For read-only checks during a run, open another terminal at the repository root.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 control list_controllers
ros2 topic echo /scan --once --field ranges
ros2 topic echo /rgbd/camera_info --once --field width
ros2 lifecycle get /collision_monitor
ros2 run tf2_ros tf2_echo map base_footprint
```

The last command streams the robot pose. Press Ctrl+C in the inspection terminal to stop that command.

## Source guide

| File or folder | Role |
| --- | --- |
| [Robot Xacro](src/stet_bot/urdf/courier.urdf.xacro) | Chassis, mounts, sensors, joints, contact properties and drive plugins |
| [Gazebo world](src/stet_bot/worlds/room.sdf) | Room geometry, tables, pillar, lighting and parcel |
| [Configuration](src/stet_bot/config/) | Occupancy map, topic bridge, joint controllers, MoveIt groups and limits |
| [Mission launcher](src/stet_bot/launch/mission.launch.py) and [supervisor](src/stet_bot/scripts/supervise.py) | One-command startup, readiness checks and ordered shutdown |
| [Simulation launcher](src/stet_bot/launch/lab.launch.py) | Gazebo, robot description, controller activation, sensor fusion and MoveIt |
| [Navigation launcher](src/stet_bot/launch/navigation.launch.py) | AMCL, path following, costmaps and collision monitoring |
| [Wall estimator](src/stet_bot/scripts/wall_pose.py) | Position correction using laser scans and IMU heading |
| [Mission program](src/stet_bot/scripts/mission.py) | Detection, navigation goals, arm movements, gripper control and completion checks |

## Team Members and Responsibilities

### Prasad – Project Overview and Mechanical Design

- Project overview and objectives
- Mechanical design and two-level chassis
- Chassis dimensions and components
- Differential-drive mechanism
- ROS 2, Gazebo, URDF, Xacro and SDF fundamentals

### Dhruv – ROS 2 Architecture and Autonomous Navigation

- ROS 2 nodes, topics, services and actions
- TF coordinate frames
- SLAM, AMCL and EKF
- Sensor fusion and LiDAR
- Nav2 and collision monitoring
- Navigation problems and solutions

### Piyush – Camera, Object Detection and Robotic Arm

- RGB-D camera operation
- Red parcel detection
- Depth estimation and 3D coordinates
- Arm degrees of freedom
- Inverse kinematics
- MoveIt 2 and ros2_control

### Anwar – Gripper, Testing and Results

- Gripper operation and pickup verification
- Parcel placement verification
- Placement accuracy calculation
- Testing results and reliability
- Real-world hardware limitations
- IoT integration and OctoMap warning
