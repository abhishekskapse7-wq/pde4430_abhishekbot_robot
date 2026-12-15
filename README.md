# AbhishekBot | PDE4430 Mobile Robotics

I built a differential-drive robot to find objects in the assessment arena, pick them up with two sliding jaws and carry them into the loading bay. The wheels, jaws and lift are driven through ros2_control. **The course checker confirmed 2 of 3 objects inside the bay** in the fixed layout.

| Object | Result | Evidence |
| --- | --- | --- |
| Small red sphere | Picked up and delivered first | [Bay checker output](results/bay_status_ros2_control.txt) |
| Green cylinder | Picked up and delivered second | [Bay checker output](results/bay_status_ros2_control.txt) |
| Large blue sphere | Found and approached in a separate trial | [Search log](results/large_sphere_search.txt) |

The jaws open to 0.26 m. Both smaller objects are 0.20 m across. The blue sphere is 0.60 m across, so I stopped the robot in front of it and verified the detection. Picking it up would require a different gripper.

## Run the two deliveries

I used Ubuntu in VirtualBox with ROS 2 Jazzy and Gazebo Harmonic. The commands below assume ROS, colcon, Git and rosdep are installed and rosdep is initialised. The [arena launch](launch/teleop_demo.launch.py) resolves files relative to its own checkout.

For a **new workspace**, clone the robot and both course repositories once. Skip the clone commands for repositories you already have.

```bash
mkdir -p ~/pde4430_ws/src
cd ~/pde4430_ws/src
git clone https://github.com/abhishekskapse7-wq/pde4430_abhishekbot_robot.git
git clone https://github.com/sameerkishore/ros2_assessment_world.git
git clone https://github.com/sameerkishore/pde4430-pushbot.git
```

Install dependencies and build from the workspace root.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/pde4430_ws
sudo apt install ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro
sudo apt install ros-jazzy-ros-gz ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to assessment_bay pushbot_navigation abhishekbot_teleop abhishekbot_navigation abhishekbot_perception
```

In each new terminal, load the workspace and enter the project.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pde4430_ws/install/setup.bash
cd ~/pde4430_ws/src/pde4430_abhishekbot_robot
```

### Check the controllers first

With Gazebo closed, run this once on the empty start pad.

```bash
ros2 launch "$PWD/launch/teleop_demo.launch.py" check:=true
```

I use `gz_ros2_control` for the simulated joints. The [controllers](config/controllers.yaml) start together. The joint state broadcaster publishes `/joint_states`. The drive watchdog passes fresh TwistStamped commands to the differential drive controller, which uses wheel feedback for `/odom` and the transform from odom to base_footprint. Only the clock and LiDAR scans need Gazebo bridges.

The gripper_targets node converts my two Float64 commands into JointTrajectory messages for the jaw and lift controllers. Both use effort control so an object can resist closure. The lift trajectory compensates for the empty gripper's weight. The controllers only act on robot joints.

The empty check closes the jaws partway, lifts 15 mm, lowers, opens and drives roughly 8 cm before stopping. Watch the motion in Gazebo and look for `CONTROL CHECK PASSED`. This checks feedback without a payload. Close that run with Ctrl+C before starting a fresh delivery test.

**Start the full trial with one command.** Close any earlier simulation and keyboard controller first. This launch starts Gazebo, spawns the robot and three objects, starts the bridges and Nav2, and runs the pickup sequence.

```bash
ros2 launch "$PWD/launch/pick_place.launch.py" deliver:=true sequence:=true
```

Watch for `BAY DETECTED`, then `FOUND small_sphere`, `LIFT CHECK` and `DELIVERY`. After releasing the sphere the robot backs out, checks the placement with LiDAR and searches for the cylinder. A successful navigation goal only confirms arrival. I check the object positions separately after release.

### Check the score

Leave Gazebo running and unpaused. In a second terminal start the professor's checker. It uses Gazebo ground truth **only for assessment**. No robot node reads the score or the simulator's object poses.

```bash
ros2 launch assessment_bay bay_checker.launch.py
```

Once the checker says it is running, use a third terminal.

```bash
timeout 30s ros2 topic echo /assessment/bay_status std_msgs/msg/String --once
```

My [recorded result](results/bay_status_ros2_control.txt) was `2/3 in bay | large_sphere: out, small_sphere: IN, cylinder: IN`. The entire footprint of each object must clear the inner edge of the yellow strip. If the command times out, check that the simulation is playing and that `ros2 topic info /assessment/bay_status` shows a publisher.

## How the robot makes decisions

1. **Map and localise.** I drove the empty arena with SLAM Toolbox and saved the [map](maps/assessment_bay.yaml) at 5 cm per cell. Mapping before spawning objects keeps movable targets out of the permanent obstacle map. AMCL uses the map, wheel odometry and the upper LiDAR to localise the robot.
2. **Find the bay.** The [bay detector](abhishekbot_perception/abhishekbot_perception/bay.py) looks for two side walls, a back wall and a clear opening. It estimates the entrance midpoint and inward direction from the map. I checked the arrow in RViz. The yellow strip is visual only, so I use the wall ends as the reference for placing each load.
3. **Find an object.** The lower LiDAR scans at 4 cm and the upper one at 26 cm. The small sphere appears only in the lower scan. An upright cylinder gives a similar radius at both heights. I compare these returns with the empty map to reject fixed posts. The colour names describe the arena objects. The detector uses geometry. If the view is unclear, the robot turns or chooses another clear viewpoint from the costmap.
4. **Approach and grasp.** Nav2 plans a route with NavFn and follows it with Regulated Pure Pursuit. Near the object, the [pickup node](abhishekbot_perception/abhishekbot_perception/pick_place.py) centres the jaws using fresh scans, closes them and checks both finger positions before lifting. If the jaws close empty on the cylinder, it checks the scans before one retry.
5. **Carry and release.** I use the detected bay direction to place the sphere further in, leaving room for the cylinder near the entrance. The robot lowers the load, opens the jaws, reverses and scans again. Targets come from live scans and the mapped walls. The separate two-goal navigation exercise uses predefined test points and is never called during delivery.

## Software architecture

Every robot joint runs through ros2_control. Gazebo provides only the simulated joints, the two LiDARs and the clock. My nodes make decisions from the scans, the saved map, odometry and joint feedback. No node reads object positions from the simulator.

```mermaid
flowchart TB
  subgraph sim[Gazebo Harmonic]
    upper[Upper LiDAR at 26 cm]
    lower[Lower LiDAR at 4 cm]
    hw[gz_ros2_control joints]
  end
  upper -- /scan --> bridge[sensor_bridge]
  lower -- /object_scan --> bridge
  bridge -- /scan and /object_scan --> payload[payload_scan]
  bridge -- /scan and /object_scan --> mission[pick_place]
  payload -- /carry/scan and /carry/object_scan --> nav2[Nav2 with AMCL]
  mapsrv[map_server] -- /map --> nav2
  mapsrv -- /map --> mission
  mission -- NavigateToPose and BackUp actions --> nav2
  nav2 -- /cmd_vel --> watchdog[drive_watchdog]
  mission -- /cmd_vel for final centring --> watchdog
  teleop[teleop_with_flaps] -- /cmd_vel --> watchdog
  watchdog -- /drive/guarded_cmd_vel --> ddc[diff_drive_controller]
  mission -- /gripper/position_cmd and /gripper/lift_cmd --> grip[gripper_targets]
  teleop -- /gripper/position_cmd --> grip
  grip -- JointTrajectory --> jl[jaw_controller and lift_controller]
  ddc --> hw
  jl --> hw
  hw --> jsb[joint_state_broadcaster]
  jsb -- /joint_states --> mission
  jsb -- /joint_states --> payload
  jsb -- /joint_states --> rsp[robot_state_publisher]
  ddc -- /odom and odom to base_footprint TF --> nav2
```

### Nodes I wrote

| Node | Package | Subscribes | Publishes or calls | Purpose |
| --- | --- | --- | --- | --- |
| `pick_place` | abhishekbot_perception | `/scan`, `/object_scan` (LaserScan), `/odom` (Odometry), `/map`, `/global_costmap/costmap` (OccupancyGrid), `/joint_states` (JointState), TF | `/cmd_vel` (TwistStamped), `/gripper/position_cmd`, `/gripper/lift_cmd` (Float64), Nav2 `navigate_to_pose` and `backup` actions, `/bt_navigator/get_state` service, `/controller_server` parameters | Mission: find the bay, search, dock, grasp, carry, release and confirm placement |
| `payload_scan` | abhishekbot_perception | `/scan`, `/object_scan`, `/joint_states` | `/carry/scan`, `/carry/object_scan` (LaserScan) | Hides a confirmed load from the navigation scans so Nav2 does not treat it as an obstacle |
| `wait_for_map` | abhishekbot_perception | TF `map` to `base_footprint` | Exit code only | Starts Nav2 navigation only after AMCL publishes a live pose |
| `bay_detector` | abhishekbot_perception | `/map` (OccupancyGrid) | `/loading_bay/entrance` (PoseStamped) | Shows the detected bay entrance in RViz |
| `large_sphere_detector` | abhishekbot_perception | `/scan`, `/object_scan` | `/large_sphere/candidate` (PointStamped) | Stationary large sphere detection |
| `sphere_search` | abhishekbot_perception | Same inputs as `pick_place` | `/large_sphere/map_candidate` (PointStamped), Nav2 goals | Searches the arena for the large sphere and can approach it |
| `drive_watchdog` | abhishekbot_teleop | `/cmd_vel` (TwistStamped) | `/drive/guarded_cmd_vel` (TwistStamped) | Forwards only fresh, finite commands and sends zero when they stop |
| `gripper_targets` | abhishekbot_teleop | `/gripper/position_cmd`, `/gripper/lift_cmd` (Float64) | `/jaw_controller/joint_trajectory`, `/lift_controller/joint_trajectory` (JointTrajectory) | Turns a target in metres into a timed trajectory with lift weight compensation |
| `teleop_with_flaps` | abhishekbot_teleop | Keyboard | `/cmd_vel`, `/gripper/position_cmd` | Manual driving and jaw control |
| `check_control` | abhishekbot_teleop | `/joint_states`, `/odom`, `/scan`, `/object_scan` | `/cmd_vel`, gripper topics | Optional start-up test of the jaws, lift and wheels (`check:=true`) |
| `two_goals` | abhishekbot_navigation | Nav2 feedback | Nav2 goals | Waypoint navigation exercise with Nav2 Simple Commander |

All topics use standard ROS 2 message types. I did not need custom messages.

### Nodes I configured

| Node | Role in this project |
| --- | --- |
| `controller_manager` with `gz_ros2_control` | Loads [config/controllers.yaml](config/controllers.yaml) and runs four controllers at 200 Hz |
| `diff_drive_controller` | Reads `/drive/guarded_cmd_vel`, drives both wheels and publishes `/odom` and the `odom` to `base_footprint` transform from wheel feedback |
| `jaw_controller`, `lift_controller` | Joint trajectory controllers with effort output, so an object can resist the jaws and the grip check measures real contact |
| `joint_state_broadcaster` | Publishes `/joint_states` for the wheels, jaws and lift |
| `robot_state_publisher` | Publishes the link transforms from the expanded Xacro model |
| `sensor_bridge` (ros_gz_bridge) | Brings `/clock`, `/scan` and `/object_scan` from Gazebo into ROS |
| Nav2: `map_server`, `amcl`, `planner_server`, `controller_server`, `velocity_smoother`, `collision_monitor`, `behavior_server`, `bt_navigator` | Localisation, planning, path following, collision checks and the BackUp behaviour. Settings are in [config/nav2_params.yaml](config/nav2_params.yaml) |

### Start-up order

[pick_place.launch.py](launch/pick_place.launch.py) starts the system in stages so no node acts on missing data.

1. Gazebo loads the arena, then the robot is spawned from the Xacro model.
2. The spawner activates all four controllers together. `gripper_targets` starts only after they are active.
3. Once the three objects are spawned, `payload_scan`, `map_server` and AMCL start.
4. `wait_for_map` waits for a live `map` to `base_footprint` transform.
5. Nav2 navigation and `pick_place` start. `pick_place` waits for fresh scans, odometry, the costmap and joint feedback before it moves.

### Safety checks

- `drive_watchdog` sends zero velocity when commands are older than 0.35 s of simulated time or stop for 3 s of wall time. `diff_drive_controller` has its own 0.35 s timeout.
- `pick_place` stops if any scan, odometry, costmap or TF input goes stale, or if the simulation clock resets.
- The jaws must report contact on both sides before the lift rises. During the carry the grip is rechecked continuously, and a slip stops the robot.
- During delivery, the costmaps use a larger footprint that includes the held object. Nav2's collision monitor stays on.
- Every failure leaves the base stopped. If an object is held, it stays held rather than being dropped in an unknown place.

To see the live graph, run `ros2 run rqt_graph rqt_graph` while a delivery is running.

## Why I chose these tools

| Tool | What it gives me | Why it fits |
| --- | --- | --- |
| ros2_control (`gz_ros2_control`, `diff_drive_controller`, `joint_trajectory_controller`, `joint_state_broadcaster`) | Standard controllers for the wheels, jaws and lift, odometry from wheel feedback, and joint states | The same controllers would run on a real robot by changing only the hardware plugin. Effort control on the jaws lets the grip check detect real contact. |
| Xacro | One robot description expanded at launch | Gazebo and `robot_state_publisher` receive exactly the same model, and the controller file path is passed in rather than hard-coded. |
| Two 2D LiDARs instead of a camera | Direct range measurements at 4 cm and 26 cm | The three objects differ in shape and size. The small sphere appears only in the low scan, the cylinder appears in both, and the large sphere has a different radius at each height. LiDAR needs no lighting, colour or depth estimation, and the same scans feed AMCL and the costmaps. |
| SLAM Toolbox | A 5 cm occupancy grid of the empty arena | I mapped the arena once by teleop before the objects were spawned, so movable objects never become permanent obstacles. |
| AMCL | Map-frame localisation from the upper LiDAR and wheel odometry | It corrects wheel drift, which matters when placing objects in a 1 m wide bay. |
| Nav2 (NavFn, Regulated Pure Pursuit, collision monitor, BackUp) | Planning around the posts, path following, collision checks and safe reversing | Regulated Pure Pursuit slows on tight turns and near the goal, checks for collisions ahead and tracks the path closely, which suits a differential-drive robot carrying a load. BackUp lets the robot leave the bay with collision checks. |
| Nav2 Simple Commander | A Python API for goals, feedback and cancelling | My mission code sends goals and checks their results without writing action clients by hand. |
| ros_gz_bridge | Clock and LiDAR scans in ROS | Only sensor data crosses the bridge. All joint control goes through ros2_control. |
| Course `bay_checker` | Pass or fail for each object | Used only to score a finished run. No robot node reads it. |

## What changed during testing

The robot once stopped just after picking up the red sphere. At a 22 mm lift the slider housings reached 264 mm, across the 260 mm LiDAR plane. Lowering the lift to **15 mm** let the robot continue. That observation is consistent with the gripper obstructing the scan. I kept collision monitoring enabled. The [payload filter](abhishekbot_perception/abhishekbot_perception/payload_scan.py) excludes returns close to a confirmed load from the navigation scans while retaining the raw scans for detection.

| Motion | Commanded limit |
| --- | ---: |
| Open-floor cruise | 0.50 m/s |
| Pickup approach limit | 0.120 m/s |
| Bay entry | 0.22 m/s |
| Reverse after release | 0.160 m/s |

These are commanded limits. I keep the final slowdown near the jaws so the grip stays precise. I have not measured a time saving or established a success rate across random layouts.

## Other experiments

Run one simulation launch at a time. Two Gazebo servers caused competing clock readings during my tests. If TF reports repeated time jumps, check `ros2 topic info /clock` and `ps -eo pid,etime,args | grep '[g]z sim server'` for duplicates.

### Autonomous search trial

```bash
ros2 launch "$PWD/launch/search_sphere.launch.py" approach:=true
```

In the [search trial](results/large_sphere_search.txt) the robot moved once before both scans agreed on the large sphere at 2.80 m. In the approach trial, it stopped 1.07 m from the estimated centre at a bearing of -3.9 degrees, with lower LiDAR agreement in five out of five observations. The approach node left the gripper unchanged. [Detector details](abhishekbot_perception/README.md)

### Mapping, navigation and manual control

| Task | Command |
| --- | --- |
| Start an empty arena | `ros2 launch "$PWD/launch/teleop_demo.launch.py"` |
| Start the arena with the robot and all three objects | `ros2 launch "$PWD/launch/assessment_demo.launch.py"` |
| Drive and test the jaws in a second terminal | `ros2 run abhishekbot_teleop teleop_with_flaps --ros-args -p use_sim_time:=true` |
| Map while driving | `ros2 launch pushbot_navigation slam.launch.py` |
| Save a separate map while SLAM runs | `ros2 run nav2_map_server map_saver_cli -f maps/assessment_trial --fmt png` |
| Start Nav2 after stopping SLAM and keyboard control | `ros2 launch "$PWD/launch/navigation.launch.py"` |
| Run my two-goal navigation exercise with Nav2 active | `ros2 run abhishekbot_navigation two_goals --ros-args -p use_sim_time:=true` |
| Inspect the bay in RViz with other map servers stopped | `ros2 launch "$PWD/launch/detect_bay.launch.py"` |

Hold `i` or `,` to drive, `j` or `l` to turn and `k` to stop. Use `o` to open, `c` to close and `q` to quit. For manual navigation, open the course view with `rviz2 -d "$(ros2 pkg prefix --share pushbot_navigation)/rviz/nav.rviz" --ros-args -p use_sim_time:=true`. Check the scan against the walls before setting a Nav2 goal.

To see both LiDAR scans together while the arena runs, use `rviz2 -d "$PWD/rviz/dual_lidar.rviz" --ros-args -p use_sim_time:=true`.

### Repeat with a different layout

```bash
ros2 launch "$PWD/launch/pick_place.launch.py" deliver:=true sequence:=true layout:=random seed:=42
```

The seed makes this proposed test repeatable. Occlusion, a blocked approach or a tipped cylinder can prevent a reliable grasp. I would record the seed, checker result and the stage where each failed attempt stopped.

## Credits

I used the [course assessment world and checker](https://github.com/sameerkishore/ros2_assessment_world) and adapted the [PushBot navigation configuration](https://github.com/sameerkishore/pde4430-pushbot) for my [robot](urdf/pde4430_mobile_robot.urdf.xacro). The [Nav2 settings](config/nav2_params.yaml), maps, control nodes and launch files for these trials are included here.
