# AbhishekBot | PDE4430 Mobile Robotics

I built a differential-drive robot with sliding jaws and a lift. It uses two LiDAR scans to identify objects and a saved map to find the loading bay. My delivery sequence handles the small red sphere first and the green cylinder second.

**The course checker counted 2/3 objects in both runs.** I used the same pickup sequence for each layout. The [mission](abhishekbot_perception/abhishekbot_perception/pick_place.py) finds the objects from live scans.

| Layout and checker output | Red sphere | Green cylinder | Blue sphere |
| --- | --- | --- | --- |
| [Fixed](results/bay_status_ros2_control.txt) | In | In | Out |
| [Random, seed 42](results/random_seed_42.txt) | In | In | Out |

The checker reports which objects are inside the bay. I took the layout and seed from the launch arguments. One random layout is too little evidence to estimate a success rate.

My [robot model](urdf/pde4430_mobile_robot.urdf.xacro) measures **0.485 × 0.386 m** in plan view at its initial joint positions. This fits the 0.5 × 0.5 m spawn limit. The open jaws have a 0.26 m gap. Both smaller objects are 0.20 m across. I detected and approached the 0.60 m blue sphere in separate trials. The retractable forks lifted it from below in a separate test. I still need to verify delivery.

## Three-object trial on the fork branch

After the build below, run this from the repository root with Gazebo closed.

```bash
ros2 launch "$PWD/launch/all_three.launch.py"
```

For a quicker test on my VM I can add `headless:=true` to skip the Gazebo window. For a repeatable random layout I can add `layout:=random seed:=42`. These arguments control the course spawner. The detector receives no object positions from it.

I put the small sphere and cylinder in separate rear slots calculated from the detected bay walls. After each release the robot backs out and looks again. If both checks pass, it searches for the large sphere, extends the forks and tries to place it near the entrance. The entire sphere needs to clear the inner edge of the strip. Nav2 takes the cylinder to the entrance. A bounded turn aligns the gripper with the opening before entry. I use the detected bay axis to steer the last straight section through the velocity smoother and collision monitor. Both scans must confirm the load and a clear path before the robot advances. If the lane is blocked, the robot can lower green only when its position leaves a clear slot for blue. On a green-only restart it rechecks red after backing out. It checks the estimated cylinder centre against the strip and walls before release, then checks the remaining space for blue after reversing. I use both observed placements to adjust the blue drop sideways. An uncertain grip or placement stops the sequence. The two earlier 2/3 scores apply to the original gripper run only. The combined cycle still needs a checker result.

On my VM a missed collision monitor heartbeat cancelled the first carry. I increased the navigation heartbeat timeout from 10 to 30 seconds for subsequent launches. This can delay detection of a failed node. The drive watchdog and collision checks remain enabled. For a restart of the mission node alone, I only resume with the first sphere still lifted and both rear slots empty.

## Run the two deliveries

I used Ubuntu in VirtualBox with ROS 2 Jazzy and Gazebo Harmonic. These commands assume ROS, colcon, Git and an initialised rosdep installation. The launch files resolve the map, configuration and model relative to the source checkout. The assessment world supplies the arena, object spawner and checker. I used PushBot for the mapping launch and RViz view.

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

### Optional controller check

With Gazebo closed, run this test on an empty start pad.

```bash
ros2 launch "$PWD/launch/teleop_demo.launch.py" check:=true
```

The test commands 40 mm of inward travel per jaw and a 15 mm lift, then lowers and opens the gripper. It requests a stop after at least 75 mm of forward odometry. I recorded [86 mm in the empty test](results/controller_check.txt). Look for `CONTROL CHECK PASSED` and stop the test with Ctrl+C before starting a fresh simulation.

### Start the mission

Close earlier simulations and keyboard control, then run one command.

```bash
ros2 launch "$PWD/launch/pick_place.launch.py" deliver:=true sequence:=true
```

Watch for `BAY DETECTED`, `FOUND small_sphere`, `GRIP CHECK`, `LIFT CHECK` and `DELIVERY`. After each release the robot backs out and looks for the object again. `Both release positions observed` means the robot recognised both placements with LiDAR. The checker below scores the final state independently.

### Check the score

Leave Gazebo running and unpaused. In a second terminal start the professor's checker. It uses Gazebo ground truth **only for assessment**. No robot node reads the score or the simulator's object poses.

```bash
ros2 launch assessment_bay bay_checker.launch.py
```

Once the checker says it is running, use a third terminal.

```bash
timeout 30s ros2 topic echo /assessment/bay_status std_msgs/msg/String --once
```

The checker counts an object when its entire footprint clears the inner edge of the yellow strip and lies between the walls. If the command times out, check that Gazebo is playing and that `ros2 topic info /assessment/bay_status` shows a publisher.

## How the robot makes decisions

1. **Map and localise.** I drove the empty arena with SLAM Toolbox and saved the [map](maps/assessment_bay.yaml) at 5 cm per cell. Mapping before spawning objects keeps movable targets out of the permanent obstacle map. AMCL uses the map, wheel odometry and the upper LiDAR to localise the robot.
2. **Find the bay.** The [bay detector](abhishekbot_perception/abhishekbot_perception/bay.py) looks for two side walls, a back wall and a clear opening. It estimates the entrance midpoint and inward direction from the map. I checked the arrow in RViz. The yellow strip is visual only, so I use the wall ends as the reference for placing each load.
3. **Find an object.** The lower LiDAR scans at 4 cm and the upper one at 26 cm. The small sphere appears only in the lower scan. An upright cylinder gives a similar radius at both heights. I compare these returns with the empty map to reject fixed posts. The colour names describe the arena objects. The detector uses geometry. If the view is unclear, the robot turns or chooses another clear viewpoint from the costmap.
4. **Approach and grasp.** Nav2 plans a route with NavFn and follows it with Regulated Pure Pursuit. Near the object, the [pickup node](abhishekbot_perception/abhishekbot_perception/pick_place.py) centres the jaws using fresh scans, closes them and checks both finger positions before lifting. If the jaws close empty on the cylinder, it checks the scans before one retry.
5. **Carry and release.** I use the detected bay direction to place the sphere further in, leaving room for the cylinder near the entrance. The robot lowers the load, opens the jaws, reverses and scans again. Targets come from live scans and the mapped walls. The separate two-goal navigation exercise uses predefined test points and is never called during delivery.

## Software architecture

I use `gz_ros2_control` to drive the two wheels, both jaws and the lift. The caster joints are passive. The robot has no subscription to simulator object poses or checker results. The only Gazebo data the sensor bridge passes to ROS are the clock and the two scans.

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
  payload -- /carry/scan and /carry/object_scan --> nav2[Nav2]
  payload -- /carry/scan --> amcl[AMCL]
  mapsrv[map_server] -- /map --> amcl
  amcl -- map to odom TF --> nav2
  mapsrv -- /map --> nav2
  mapsrv -- /map --> mission
  mission -- NavigateToPose and BackUp actions --> nav2
  nav2 -- /cmd_vel --> watchdog[drive_watchdog]
  mission -- /cmd_vel for final centring --> watchdog
  teleop[teleop_with_flaps] -- /cmd_vel --> watchdog
  watchdog -- /wheel_controller/commands --> wheels[wheel_controller]
  mission -- /gripper/position_cmd and /gripper/lift_cmd --> grip[gripper_targets]
  teleop -- /gripper/position_cmd --> grip
  grip -- JointTrajectory --> jl[jaw_controller and lift_controller]
  wheels --> hw
  jl --> hw
  hw --> jsb[joint_state_broadcaster]
  jsb -- /joint_states --> mission
  jsb -- /joint_states --> payload
  jsb -- /joint_states --> rsp[robot_state_publisher]
  jsb -- /joint_states --> watchdog
  watchdog -- /odom and odom to base_footprint TF --> nav2
  watchdog -- /odom --> mission
  nav2 -- /global_costmap/costmap --> mission
```

### Executables I wrote

`pick_place` and `search_sphere` reuse the same Nav2 Simple Commander class. Both log under `sphere_search`. Run them separately. The first six executables below belong to `abhishekbot_perception`, the next four to `abhishekbot_teleop`, and `two_goals` to `abhishekbot_navigation`.

| Executable | Main inputs | Outputs and purpose |
| --- | --- | --- |
| `pick_place` | Both scans, `/odom`, `/amcl_pose`, TF, `/map`, `/global_costmap/costmap`, `/joint_states` | Calls NavigateToPose and BackUp, sets cruise speed, publishes `/cmd_vel` for final alignment and sends jaw and lift targets |
| `payload_scan` | Both raw scans and joint states | Filters nearby returns from the estimated load on `/carry/scan` and `/carry/object_scan` |
| `wait_for_map` | TF from `map` to `base_footprint` | Exits successfully once the transform is fresh and advancing |
| `detect_bay` | `/map` | Publishes `/loading_bay/entrance` (PoseStamped) for the RViz test. Delivery calls the same wall detection function directly |
| `large_sphere` | Both scans | Publishes `/large_sphere/candidate` (PointStamped) relative to the robot while stationary |
| `search_sphere` | Both scans, `/odom`, `/amcl_pose`, TF and global costmap | Sends Nav2 goals and publishes `/large_sphere/map_candidate` (PointStamped) in the map frame |
| `drive_watchdog` | `/cmd_vel`, `/joint_states` | Sends wheel speeds to `/wheel_controller/commands`, publishes `/odom` and TF, and stops on stale input |
| `gripper_targets` | `/gripper/position_cmd`, `/gripper/lift_cmd` (Float64, metres) | Sends JointTrajectory messages to `/jaw_controller/joint_trajectory` and `/lift_controller/joint_trajectory` |
| `teleop_with_flaps` | Keyboard | Publishes velocity and jaw commands for manual tests |
| `check_control` | Scans, odometry and joint states | Tests motion and feedback on the empty start pad |
| `two_goals` | AMCL pose and Nav2 feedback | Sends two test goals in sequence |

The scans use LaserScan, the map and costmap use OccupancyGrid, wheel odometry uses Odometry and joint feedback uses JointState. The navigation clients check `/bt_navigator/get_state` before starting the search or delivery.

### Controllers and navigation

- **[ros2_control](config/controllers.yaml)** sets the controller manager update rate to 200 Hz. The joint state broadcaster is configured for 50 Hz. `wheel_controller` commands both wheel joints. `drive_watchdog` uses wheel feedback to publish odometry and the `odom` to `base_footprint` transform. `robot_state_publisher` uses the same Xacro model as Gazebo to publish the robot link transforms.
- **Jaw and lift trajectory controllers** command effort. This lets the jaws stop short if an object resists closure. I infer a grip from both finger positions and check the lift height while carrying. The robot has no contact force sensor. A jam could produce similar readings, so I check placement again after release.
- **[Nav2](config/nav2_params.yaml)** uses NavFn to plan around obstacles and Regulated Pure Pursuit to slow on bends and near the goal. I use Simple Commander to send goals, monitor progress and cancel failed actions. The velocity smoother and collision monitor process Nav2 commands. BackUp reverses the robot out of the bay.
- **SLAM Toolbox and AMCL** let me reuse a map of the empty arena. The map server publishes the saved grid. AMCL uses the upper scan and odometry transforms to correct drift. Both scans feed the costmaps. During delivery I filter the estimated load from these scans while retaining the raw readings for detection.

### Start-up and failure handling

The [delivery launch](launch/pick_place.launch.py) starts the [arena](launch/assessment_demo.launch.py). Controller activation starts after the robot spawns. In parallel the arena waits for the first scan and checks whether the Gazebo view is ready before adding objects. The course spawner's `All three objects spawned.` message starts the scan filter and localisation. A change to that message would require updating the launch files.

Once `wait_for_map` reports a live transform, Nav2 navigation and the mission start. The robot waits for active navigation, scans, odometry, the costmap and gripper feedback before moving.

- The watchdog stops the wheels when commands exceed 0.35 s or wheel feedback exceeds 0.25 s in simulation time. It also stops them if the simulation clock stalls for 30 real seconds.
- During delivery, both costmaps include extra space in front for the load. The collision monitor uses the filtered upper scan. Final alignment sends commands directly to the watchdog and checks both raw scans for unexpected obstacles near the jaws. Manual control also goes directly to the watchdog. I keep teleop off during autonomous tests.
- The mission checks for stale inputs, timeouts and loss of grip. On a handled failure it requests a stop and cancels any outstanding navigation action. I inspect the payload before restarting.

To inspect the live graph while the robot is running, use `ros2 run rqt_graph rqt_graph` if installed.

## What changed during testing

The robot once stopped after lifting the red sphere. In the model, the slider housings reach 242 mm above the floor before lifting. At the earlier 22 mm setting they would reach 264 mm, crossing the 260 mm LiDAR plane. I reduced the lift target to **15 mm**, leaving 3 mm of nominal clearance. The robot then completed the delivery. This supports my suspicion that the gripper affected the scan. I kept collision monitoring enabled.

| Motion | Command setting |
| --- | ---: |
| Search and open-floor delivery | 0.50 m/s |
| Original two-object launch initial speed and near-pickup setting | 0.18 m/s |
| Final alignment with the jaws | 0.12 m/s |
| Bay entry | 0.22 m/s |
| Reverse after release | 0.16 m/s |

The [mission](abhishekbot_perception/abhishekbot_perception/pick_place.py) changes Nav2's cruise setting between stages. For the final alignment, it caps its own forward command at 0.12 m/s and slows as the target gets closer. The [keyboard](abhishekbot_teleop/abhishekbot_teleop/teleop_with_flaps.py) commands 0.40 m/s forward and 0.30 m/s in reverse. Actual speed varies with the path. A low simulation rate also makes the robot appear slower in real time.

## Other experiments

Run one simulation launch at a time. Two Gazebo servers caused competing clock readings during my tests. If TF reports repeated time jumps, check `ros2 topic info /clock` and `ps -eo pid,etime,args | grep '[g]z sim server'` for duplicates.

### Empty fork test on the blue sphere branch

I tested retractable forks on the empty start pad before attempting a lift with the large sphere. With other simulations closed, run this from the project folder after building and sourcing the workspace.

```bash
ros2 launch "$PWD/launch/blue_forks.launch.py"
```

The [test](abhishekbot_teleop/abhishekbot_teleop/check_forks.py) commands each of the three slides per side to extend 114 mm (342 mm total per fork), moves each jaw 55 mm inward and requests a 15 mm lift. It then lowers, opens and retracts. The [joint feedback check passed](results/empty_fork_check.txt). This tests unloaded motion only. I then tested the lift with the sphere on the forks. The regular delivery launch keeps the original gripper.

### Autonomous search trial

```bash
ros2 launch "$PWD/launch/search_sphere.launch.py" approach:=true
```

In the [search trial](results/large_sphere_search.txt) the robot moved once and detected the centre at 2.80 m and −50.5°. In a [separate approach test](results/large_sphere_approach.txt) it stopped at 1.07 m and −3.9°, within the [accepted range](abhishekbot_perception/abhishekbot_perception/approach.py) of 0.75–1.15 m. The gripper stayed unchanged. Both observations had lower LiDAR agreement in five out of five samples. These earlier tests predate the ros2_control migration. [Detector details](abhishekbot_perception/README.md)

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

This is the command I used for the [second checker result](results/random_seed_42.txt). Seed 42 controls the course spawner. The robot never uses it to locate the objects. A blocked view, a narrow approach or a tipped cylinder can still prevent a grasp.

### Run the offline tests

From the repository root after sourcing the workspace, run the perception and controller tests without starting Gazebo.

```bash
(cd abhishekbot_perception && python3 -m unittest discover -s test)
(cd abhishekbot_teleop && python3 -m unittest discover -s test -p test_control.py)
```

These check the detection geometry, placement logic, expanded model and controller settings. A live run is still needed to check physical contact and delivery.

## Credits

I used the [course assessment world and checker](https://github.com/sameerkishore/ros2_assessment_world) and adapted the [PushBot navigation configuration](https://github.com/sameerkishore/pde4430-pushbot) for my [robot](urdf/pde4430_mobile_robot.urdf.xacro). The [Nav2 settings](config/nav2_params.yaml), maps, control nodes and launch files for these trials are included here.

### Blue sphere delivery trial

The [stationary pickup](results/blue_pickup.txt) showed 9.9 mm of joint travel and an estimated 7.4 mm rise from the scans. A separate Gazebo check measured 7.9 mm of floor clearance. This confirms the lift only.

From the repository root in a sourced workspace, start a fresh trial with

```bash
ros2 launch "$PWD/launch/blue_delivery.launch.py"
```

The robot looks for the large sphere using both lidars and finds the bay from its walls on the saved map. Once the forks lift the sphere, the navigation footprint expands to cover the load. I set the open-floor limit to 0.50 m/s and bay entry to 0.22 m/s. Alignment stays capped at 0.12 m/s and Nav2 retreat at 0.16 m/s. Nav2 can slow down for turns and obstacles. The robot checks alignment before lowering the forks, opening the supports and retracting them. It then backs away for another scan. I use the course checker separately to score placement.
