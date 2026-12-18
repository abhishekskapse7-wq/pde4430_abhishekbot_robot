# AbhishekBot | PDE4430 Mobile Robotics

I built AbhishekBot to carry three objects through one narrow opening. The order matters. I put the small red sphere and the upright green cylinder at the back of the bay so there is room to lower the large blue sphere just inside the entrance.

**3/3 on the fixed layout** (commit `7cd9c5a`). After backing away, the robot measured the centre of the blue sphere 0.45 m inside the entrance and 0.08 m off the centreline. The course checker reported all three objects inside.

```text
3/3 in bay | large_sphere: IN, small_sphere: IN, cylinder: IN
```

## Set up the workspace

The project runs on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. These commands assume Git, colcon and an initialised rosdep installation. If you already have this branch and the assessment world, skip the clones.

```bash
mkdir -p ~/pde4430_ws/src
cd ~/pde4430_ws/src
git clone -b main https://github.com/abhishekskapse7-wq/pde4430_abhishekbot_robot.git
git clone https://github.com/sameerkishore/ros2_assessment_world.git
```

The [empty arena map](maps/assessment_bay.yaml) is included. Install the dependencies once. On Jazzy I skip the `ament_python` rosdep key because colcon already supports this build type.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/pde4430_ws
sudo apt update
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-velocity-controllers ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-xacro
rosdep update
rosdep install --from-paths src --ignore-src --skip-keys ament_python -y
```

## Run all three deliveries

Stop any previous simulation and keyboard control. Build from the workspace root. I run the launch files from the repository so they can find the model, map and controller settings.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/pde4430_ws
colcon build --symlink-install --packages-up-to assessment_bay \
  abhishekbot_teleop abhishekbot_navigation abhishekbot_perception
source install/setup.bash
cd src/pde4430_abhishekbot_robot
```

### Main launch command

Once the workspace is built, I use this command to open Gazebo and run the full sequence from a fresh terminal. The robot delivers the red sphere first, followed by the green cylinder and finally the blue sphere.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pde4430_ws/install/setup.bash
cd ~/pde4430_ws/src/pde4430_abhishekbot_robot
ros2 launch "$PWD/launch/all_three.launch.py"
```

### Run the full mission with the course checker

For a scored run, use the block below instead of the command above. Start in the repository root with the workspace sourced and any previous simulation closed. This launches Gazebo headless, runs all three deliveries and saves the checker output alongside the mission log.

```bash
run=$(mktemp -d "$HOME/abhishekbot-run-XXXXXX")
echo "Saving the log to $run/trial.log"

cat > "$run/run.launch.xml" <<XML
<launch>
  <include file="$PWD/launch/all_three.launch.py">
    <arg name="headless" value="true"/>
  </include>
  <include file="$(ros2 pkg prefix --share assessment_bay)/launch/bay_checker.launch.py"/>
  <executable cmd="ros2 topic echo /assessment/bay_status std_msgs/msg/String --field data" output="screen"/>
</launch>
XML

ros2 launch "$run/run.launch.xml" 2>&1 | tee "$run/trial.log"
```

To watch the headless run, open a second terminal. On a slow VM you can close this viewer and leave the first terminal running.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pde4430_ws/install/setup.bash
gz sim -g --render-engine ogre
```

An object counts when its whole footprint clears the inner edge of the yellow strip and fits between the walls. The checker can count blue while the robot is still holding it. Wait for `BLUE PLACEMENT OBSERVED` after the robot reverses, then check the latest score. In the launch terminal, press Ctrl+C to finish and inspect the saved log.

```bash
grep -E 'PLACEMENT OBSERVED|BLUE RELEASED|Blue measured' "$run/trial.log"
grep '/3 in bay' "$run/trial.log" | tail -3
```

## Individual trials

Run one command at a time from the repository root. In a new terminal, load the workspace first.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pde4430_ws/install/setup.bash
cd ~/pde4430_ws/src/pde4430_abhishekbot_robot
```

| What to test | Command |
| --- | --- |
| Wheels, jaws and lift on the empty pad | `ros2 launch "$PWD/launch/teleop_demo.launch.py" check:=true` |
| Six fork slides with no load | `ros2 launch "$PWD/launch/blue_forks.launch.py"` |
| Red sphere only | `ros2 launch "$PWD/launch/pick_place.launch.py" deliver:=true sequence:=false` |
| Green cylinder only | `ros2 launch "$PWD/launch/pick_place.launch.py" target:=cylinder deliver:=true sequence:=false` |
| Red followed by green | `ros2 launch "$PWD/launch/pick_place.launch.py" deliver:=true sequence:=true` |
| Lift blue and hold it | `ros2 launch "$PWD/launch/blue_pick.launch.py"` |
| Pick up blue, deliver it and reverse | `ros2 launch "$PWD/launch/blue_delivery.launch.py" headless:=true` |
| Try a different layout | `ros2 launch "$PWD/launch/all_three.launch.py" layout:=random seed:=42` |

If you launched a trial without the checker, start `ros2 launch assessment_bay bay_checker.launch.py` in another sourced terminal. Read the score with `ros2 topic echo /assessment/bay_status std_msgs/msg/String --field data --once` in a third. A successful blue-only delivery reads `1/3` with `large_sphere: IN`.

The [fixed](results/bay_status_ros2_control.txt) and [seed 42](results/random_seed_42.txt) logs record earlier two-object trials. The 3/3 result above applies to the fixed layout.

## Robot design

The [robot](urdf/pde4430_mobile_robot.urdf.xacro) starts with its forks retracted. Its 0.485 m × 0.386 m footprint fits the 0.5 m square start pad.

I use the known start pad pose to initialise AMCL. The mission finds the bay in the saved map and the objects in live scans. Only the independent checker reads Gazebo object poses. The jaws and forks move each object by physical contact.

### The extended gripper for the blue sphere

**Why the original jaws struggled.** The jaws open to 0.26 m, which gave me enough room to pick up the red sphere and the green cylinder. Both are 0.20 m across. The blue sphere is 0.60 m across, so the jaws could not close around its widest point.

**How I picked it up.** I added a retractable fork to each jaw so the gripper could support the sphere from underneath. Each fork has three sliding sections. I extend each section by 114 mm, giving 342 mm of extra reach per side. I then close the supports and command a 15 mm lift. A 2 kg counterweight inside the rear chassis helps keep the drive wheels loaded during turns.

**Why the robot circled the bay.** Once pickup worked, the robot sometimes kept turning near the entrance while Nav2 tried to reach the exact approach pose. I changed the handover so Nav2 brings the robot close to the entrance and the robot then uses live LiDAR scans to line up with the opening.

**How I checked the release.** Before lowering the sphere, the robot checks both bay walls and the space left by the first two objects. It lowers the forks, checks that the sphere is on the floor, opens the supports and retracts the forks. After reversing, it scans again. In the fixed-layout run, the centre of the blue sphere was 0.45 m inside the entrance and the independent checker confirmed **3/3 in the bay**.

## How the robot makes decisions

1. **Map and localise.** I drove the empty arena with SLAM Toolbox and saved the [map](maps/assessment_bay.yaml) at 5 cm per cell. Mapping before spawning objects keeps movable targets out of the permanent obstacle map. AMCL uses the map, wheel odometry and the upper LiDAR to localise the robot.
2. **Find the bay.** The [bay detector](abhishekbot_perception/abhishekbot_perception/bay.py) looks for two side walls, a back wall and a clear opening. It estimates the entrance midpoint and inward direction from the map. I checked the arrow in RViz. The yellow strip is visual only, so I use the wall ends as the reference for placing each load.
3. **Find an object.** The lower LiDAR scans at 4 cm and the upper one at 26 cm. The small sphere appears only in the lower scan. An upright cylinder gives a similar radius at both heights. I compare these returns with the empty map to reject fixed posts. The colour names describe the arena objects. The detector uses geometry. If the view is unclear, the robot turns or chooses another clear viewpoint from the costmap.
4. **Approach and grasp.** Nav2 plans a route with NavFn and follows it with Regulated Pure Pursuit. Near the object, the [pickup node](abhishekbot_perception/abhishekbot_perception/pick_place.py) centres the jaws using fresh scans, closes them and checks both finger positions before lifting. If the jaws close empty on the cylinder, it checks the scans before one retry.
5. **Leave room for blue.** The robot lines up outside the bay and drives each smaller load into its own lane. After lowering and releasing each one, it reverses and measures where the object is resting.
6. **Lower blue inside the entrance.** The [fork routine](abhishekbot_perception/abhishekbot_perception/blue_pick.py) checks the lift with both scans. The [delivery routine](abhishekbot_perception/abhishekbot_perception/blue_delivery.py) widens the navigation footprint and uses the two earlier measurements to pick a clear spot. Before lowering, it checks both wall ends in the live scan. It opens the supports only after confirming floor contact, then retracts the forks and backs away.

## Software architecture

I use `gz_ros2_control` to drive the two wheels, both jaws, the lift and the six fork slides. The caster joints are passive. The robot has no subscription to simulator object poses or checker results. The only Gazebo data the sensor bridge passes to ROS are the clock and the two scans.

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
  mission -- /cmd_vel_nav for red and green entry --> nav2
  mission -- /cmd_vel for final centring --> watchdog
  teleop[teleop_with_flaps] -- /cmd_vel --> watchdog
  watchdog -- /wheel_controller/commands --> wheels[wheel_controller]
  mission -- /gripper/position_cmd and /gripper/lift_cmd --> grip[gripper_targets]
  teleop -- /gripper/position_cmd --> grip
  grip -- JointTrajectory --> jl[jaw_controller and lift_controller]
  mission -- FollowJointTrajectory --> forks[fork_controller]
  forks --> hw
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

### Nodes and topics

The three-object launch runs `pick_place`. It calls the blue pickup and delivery routines in the same process. The blue-only launches run `blue_pick` separately. Both use the `sphere_search` logger.

| Executable | Main inputs | Outputs and purpose |
| --- | --- | --- |
| `pick_place` | Both scans, `/odom`, `/amcl_pose`, TF, `/map`, `/global_costmap/costmap`, `/joint_states` | Calls NavigateToPose and BackUp, sets cruise speed, commands the jaws and lift. Uses `/cmd_vel_nav` for entry with red and green and `/cmd_vel` for fine alignment |
| `payload_scan` | Both raw scans and joint states | Filters nearby returns from the estimated load on `/carry/scan` and `/carry/object_scan` |
| `wait_for_map` | TF from `map` to `base_footprint` | Exits successfully once the transform is fresh and advancing |
| `detect_bay` | `/map` | Publishes `/loading_bay/entrance` (PoseStamped) for the RViz test. Delivery calls the same wall detection function directly |
| `large_sphere` | Both scans | Publishes `/large_sphere/candidate` (PointStamped) relative to the robot while stationary |
| `search_sphere` | Both scans, `/odom`, `/amcl_pose`, TF and global costmap | Sends Nav2 goals and publishes `/large_sphere/map_candidate` (PointStamped) in the map frame |
| `blue_pick` | Both scans, joint states, map and TF | Commands six slides through `/fork_controller/follow_joint_trajectory` or publishes `JointTrajectory` on `/fork_controller/joint_trajectory` |
| `drive_watchdog` | `/cmd_vel`, `/joint_states` | Sends wheel speeds to `/wheel_controller/commands`, publishes `/odom` and TF, and stops on stale input |
| `gripper_targets` | `/gripper/position_cmd`, `/gripper/lift_cmd` (Float64, metres) | Sends JointTrajectory messages to `/jaw_controller/joint_trajectory` and `/lift_controller/joint_trajectory` |
| `teleop_with_flaps` | Keyboard | Publishes velocity and jaw commands for manual tests |
| `check_control` | Scans, odometry and joint states | Tests motion and feedback on the empty start pad |
| `check_forks` | Joint states | Checks extension, closure, lift and retraction on the empty pad |
| `two_goals` | AMCL pose and Nav2 feedback | Sends two test goals in sequence |

The scans use LaserScan, the map and costmap use OccupancyGrid, wheel odometry uses Odometry and joint feedback uses JointState. The navigation clients check `/bt_navigator/get_state` before starting the search or delivery.

### Controllers and navigation

- **[ros2_control](config/controllers.yaml)** sets the controller manager update rate to 200 Hz. The joint state broadcaster is configured for 50 Hz. `wheel_controller` uses `velocity_controllers/JointGroupVelocityController`. The watchdog converts `TwistStamped` commands into a `Float64MultiArray` of left and right wheel speeds in rad/s. `drive_watchdog` uses wheel feedback to publish odometry and the `odom` to `base_footprint` transform. `robot_state_publisher` uses the same Xacro model as Gazebo to publish the robot link transforms.
- **Jaw, lift and fork trajectory controllers** command effort. This lets the jaws stop short if an object resists closure. I infer a grip from both finger positions and check the lift height while carrying. The robot has no contact force sensor. A jam could produce similar readings, so I check placement again after release.
- **[Nav2](config/nav2_params.yaml)** uses NavFn to plan around obstacles and Regulated Pure Pursuit to slow on bends and near the goal. I use Simple Commander to send goals, monitor progress and cancel failed actions. The velocity smoother and collision monitor process Nav2 commands. BackUp reverses the robot out of the bay.
- **SLAM Toolbox and AMCL** let me reuse a map of the empty arena. The map server publishes the saved grid. AMCL uses the upper scan and odometry transforms to correct drift. Both scans feed the costmaps. During delivery I filter the estimated load from these scans while retaining the raw readings for detection.

### Start-up and failure handling

The [delivery launch](launch/pick_place.launch.py) starts the [arena](launch/assessment_demo.launch.py). Controller activation starts after the robot spawns. In parallel the arena waits for the first scan and optionally checks the Gazebo view before adding objects. The course spawner's `All three objects spawned.` message starts the scan filter and localisation. A change to that message would require updating the launch files.

The [navigation heartbeat timeout](config/navigation_heartbeat.yaml) is 30 seconds on my VM. This allows for slower updates but can delay detection of a failed node.

Once `wait_for_map` reports a live transform, Nav2 navigation and the mission start. The robot waits for active navigation, scans, odometry, the costmap and gripper feedback before moving.

- The watchdog stops the wheels when commands are over 0.35 s old or wheel feedback is over 0.25 s old in simulation time. It also stops them if the simulation clock stalls for 30 real seconds.
- During delivery, both costmaps include extra space in front for the load. The collision monitor uses the filtered upper scan. Final alignment sends commands directly to the watchdog and checks both raw scans for unexpected obstacles near the jaws. Manual control also goes directly to the watchdog. I keep teleop off during autonomous tests.
- The mission checks for stale inputs, timeouts and loss of grip. On a handled failure it requests a stop and cancels any outstanding navigation action. I inspect the payload before restarting.

To inspect the live graph while the robot is running, use `ros2 run rqt_graph rqt_graph` if installed.

## What changed during testing

The robot once stopped after lifting the red sphere. In the model, the slider housings reach 242 mm above the floor before lifting. At the earlier 22 mm setting they would reach 264 mm, crossing the 260 mm LiDAR plane. I reduced the lift target to **15 mm**, leaving 3 mm of nominal clearance. The robot then completed the delivery. This supports my suspicion that the gripper affected the scan. I kept collision monitoring enabled.

| Motion | Command setting |
| --- | ---: |
| Search and open-floor delivery | 0.50 m/s |
| Nav2 corrections near the smaller objects | 0.18 m/s |
| Final alignment with the jaws | 0.12 m/s |
| Entry with red or green | Up to 0.22 m/s |
| Final approach into the bay with blue | Up to 0.12 m/s |
| Initial withdrawal after releasing blue | 0.07 m/s |
| Nav2 reverse after release | 0.16 m/s |

The [mission](abhishekbot_perception/abhishekbot_perception/pick_place.py) changes Nav2's cruise setting between stages. For the final alignment, it caps its own forward command at 0.12 m/s and slows as the target gets closer. The [keyboard](abhishekbot_teleop/abhishekbot_teleop/teleop_with_flaps.py) commands 0.40 m/s forward and 0.30 m/s in reverse. Actual speed varies with the path. A low simulation rate also makes the robot appear slower in real time.

## Other experiments

Run one simulation launch at a time. Two Gazebo servers caused competing clock readings during my tests. If TF reports repeated time jumps, check `ros2 topic info /clock` and `ps -eo pid,etime,args | grep '[g]z sim server'` for duplicates.

The [drive check](results/controller_check.txt), [empty fork check](results/empty_fork_check.txt) and [stationary blue lift](results/blue_pickup.txt) helped me test each mechanism before combining them.

### Autonomous search trial

```bash
ros2 launch "$PWD/launch/search_sphere.launch.py" approach:=true
```

In the [search trial](results/large_sphere_search.txt) the robot moved once and detected the centre at 2.80 m and −50.5°. In a [separate approach test](results/large_sphere_approach.txt) it stopped at 1.07 m and −3.9°, within the [accepted range](abhishekbot_perception/abhishekbot_perception/approach.py) of 0.75–1.15 m. The gripper stayed unchanged. Both observations had lower LiDAR agreement in five out of five samples. These earlier tests predate the ros2_control migration. [Detector details](abhishekbot_perception/README.md)

### Mapping, navigation and manual control

The delivery run uses the saved map. For the optional mapping exercise and course RViz view, install SLAM Toolbox and build PushBot once in the same workspace. Skip the clone if you already have it.

```bash
sudo apt install ros-jazzy-slam-toolbox ros-jazzy-rviz2
cd ~/pde4430_ws/src
git clone https://github.com/sameerkishore/pde4430-pushbot.git
cd ~/pde4430_ws
rosdep install --from-paths src --ignore-src --skip-keys ament_python -y
colcon build --symlink-install --packages-up-to pushbot_navigation
source install/setup.bash
cd src/pde4430_abhishekbot_robot
```

Start one arena. Run each additional command in a separate sourced terminal. Stop SLAM before starting Nav2 so only one node publishes the map transform.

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

## Functional tests

With the workspace sourced, run the perception and controller checks without Gazebo. These cover the scan geometry, bay clearance, fork positions, model and wheel commands. This command selects the functional tests and excludes the two style checks.

```bash
cd ~/pde4430_ws
colcon test --packages-select abhishekbot_perception abhishekbot_teleop \
  --python-testing pytest --pytest-args -k 'not flake8 and not pep257'
colcon test-result --test-result-base build/abhishekbot_perception
colcon test-result --test-result-base build/abhishekbot_teleop
```

On `7cd9c5a`, 52 perception checks and five controller checks passed. The full Gazebo run also tests contact, load stability and where each object comes to rest.

## Credits

I used the [course assessment world and checker](https://github.com/sameerkishore/ros2_assessment_world) and adapted the [PushBot navigation configuration](https://github.com/sameerkishore/pde4430-pushbot) for AbhishekBot.
