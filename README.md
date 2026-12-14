# AbhishekBot | PDE4430 Mobile Robotics

**Controller trial.** The results below are from the original Gazebo drive on main. This branch needs a fresh motion check and two verified deliveries before I switch.

I built a differential-drive robot to find objects in the assessment arena, pick them up with two sliding jaws and carry them into the loading bay. **The course checker confirmed 2 of 3 objects inside the bay** in the fixed layout.

| Object | Result | Evidence |
| --- | --- | --- |
| Small red sphere | Picked up and delivered first | [Bay checker output](results/bay_status.txt) |
| Green cylinder | Picked up and delivered second | [Bay checker output](results/bay_status.txt) |
| Large blue sphere | Found and approached in a separate trial | [Search log](results/large_sphere_search.txt) |

The jaws open to 0.26 m. Both smaller objects are 0.20 m across. The blue sphere is 0.60 m across, so I stopped the robot in front of it and verified the detection. Picking it up would require a different gripper.

## Run the two deliveries

I used Ubuntu in VirtualBox with ROS 2 Jazzy and Gazebo Harmonic. The commands below assume ROS, colcon, Git and rosdep are installed and rosdep is initialised. The [trial launch](launch/teleop_demo.launch.py) resolves files relative to its own checkout.

For a **new workspace**, use the local trial bundle and both course repositories. Skip the clone commands for repositories you already have.

```bash
mkdir -p ~/pde4430_ws/src
cd ~/pde4430_ws/src
git clone -b trial/ros2-control /media/sf_RobotUpdate/control.bundle pde4430_abhishekbot_robot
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

### Check the new controllers first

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

My [recorded result](results/bay_status.txt) was `2/3 in bay | large_sphere: out, small_sphere: IN, cylinder: IN`. The entire footprint of each object must clear the inner edge of the yellow strip. If the command times out, check that the simulation is playing and that `ros2 topic info /assessment/bay_status` shows a publisher.

## How the robot makes decisions

1. **Map and localise.** I drove the empty arena with SLAM Toolbox and saved the [map](maps/assessment_bay.yaml) at 5 cm per cell. Mapping before spawning objects keeps movable targets out of the permanent obstacle map. AMCL uses the map, wheel odometry and the upper LiDAR to localise the robot.
2. **Find the bay.** The [bay detector](abhishekbot_perception/abhishekbot_perception/bay.py) looks for two side walls, a back wall and a clear opening. It estimates the entrance midpoint and inward direction from the map. I checked the arrow in RViz. The yellow strip is visual only, so I use the wall ends as the reference for placing each load.
3. **Find an object.** The lower LiDAR scans at 4 cm and the upper one at 26 cm. The small sphere appears only in the lower scan. An upright cylinder gives a similar radius at both heights. I compare these returns with the empty map to reject fixed posts. The colour names describe the arena objects. The detector uses geometry. If the view is unclear, the robot turns or chooses another clear viewpoint from the costmap.
4. **Approach and grasp.** Nav2 plans a route with NavFn and follows it with Regulated Pure Pursuit. Near the object, the [pickup node](abhishekbot_perception/abhishekbot_perception/pick_place.py) centres the jaws using fresh scans, closes them and checks both finger positions before lifting. If the jaws close empty on the cylinder, it checks the scans before one retry.
5. **Carry and release.** I use the detected bay direction to place the sphere further in, leaving room for the cylinder near the entrance. The robot lowers the load, opens the jaws, reverses and scans again. Targets come from live scans and the mapped walls. The separate two-goal navigation exercise uses predefined test points and is never called during delivery.

## What changed during testing

The robot once stopped just after picking up the red sphere. At a 22 mm lift the slider housings reached 264 mm, across the 260 mm LiDAR plane. Lowering the lift to **15 mm** let the robot continue. That observation is consistent with the gripper obstructing the scan. I kept collision monitoring enabled. The [payload filter](abhishekbot_perception/abhishekbot_perception/payload_scan.py) excludes returns close to a confirmed load from the navigation scans while retaining the raw scans for detection.

| Motion | First trial | Faster trial |
| --- | ---: | ---: |
| Open-floor cruise | 0.50 m/s | 0.50 m/s |
| Pickup approach limit | 0.072 m/s | 0.120 m/s |
| Bay entry | 0.16 m/s | 0.22 m/s |
| Reverse after release | 0.105 m/s | 0.160 m/s |

These are commanded limits. I kept the final slowdown near the jaws and observed both deliveries again in Gazebo with the faster settings. The saved checker output above is from the first trial. I have not measured a time saving or established a success rate across random layouts.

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
