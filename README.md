# PDE4430 Mobile Robotics — AbhishekBot

AbhishekBot is my differential-drive robot for the PDE4430 assessment arena. I tested driving and the two front gripper flaps from the keyboard, mapped the arena with lidar, and used Nav2 to drive towards a goal selected in RViz. In the navigation trial I observed the robot follow a planned route around obstacles with keyboard teleop closed.

## Setup

I used Ubuntu in VirtualBox, ROS 2 Jazzy and Gazebo Harmonic. This project uses the professor's [assessment world](https://github.com/sameerkishore/ros2_assessment_world) for the arena and [PushBot navigation package](https://github.com/sameerkishore/pde4430-pushbot/tree/main/pushbot_navigation) for SLAM parameters, the original Nav2 settings and the RViz view. The robot, keyboard controls, launch files and saved assessment map are in this repository.

Place all three repositories in `~/pde4430_ws/src`. The arena launch expects this checkout at `~/pde4430_ws/src/pde4430_abhishekbot_robot`. With the course dependencies installed (including `slam_toolbox`, `nav2_map_server` and `nav2_bringup`), build from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/pde4430_ws
colcon build --symlink-install --packages-up-to assessment_bay pushbot_navigation abhishekbot_teleop abhishekbot_navigation abhishekbot_perception
```

In each terminal used below, load the workspace and enter the robot repository:

```bash
source /opt/ros/jazzy/setup.bash
source ~/pde4430_ws/install/setup.bash
cd ~/pde4430_ws/src/pde4430_abhishekbot_robot
```

## Start the arena and test the flaps

In terminal 1, start the simulation and leave it running:

```bash
ros2 launch "$PWD/launch/teleop_demo.launch.py"
```

In terminal 2, run `gz model --list` and look for `abhishekbot`. During one trial the arena opened with only its static models. The ROS bridge accepted flap commands, but Gazebo showed no subscriber on `/gripper/position_cmd`. Once I spawned the robot in the running world, both flaps responded. If the arena is running and the robot is missing, use:

```bash
ros2 run ros_gz_sim create -world assessment_bay -name abhishekbot \
  -file "$PWD/urdf/pde4430_mobile_robot.urdf" -x 0 -y -2.6 -z 0.05 -Y 1.5708
```

Start the keyboard node in terminal 2:

```bash
ros2 run abhishekbot_teleop teleop_with_flaps --ros-args -p use_sim_time:=true
```

| Keys | What I tested |
| --- | --- |
| Hold `i` or `,` | Drive forward or reverse |
| Hold `j` or `l` | Turn left or right |
| `k` | Stop the wheels |
| `c` and `o` | Close and open both front flaps |
| `q` | Stop and exit keyboard control |

## Map the arena with lidar

I mapped the walls, nine fixed obstacles and goal bay before spawning movable objects so the saved map can be reused across object layouts. To repeat the mapping trial, run the following in terminal 3 while driving from terminal 2:

```bash
ros2 launch pushbot_navigation slam.launch.py
```

I used the `map` fixed frame in RViz with Map, TF and LaserScan displays. When finished driving, press `q` in terminal 2 and save the map there while SLAM is still running. Use a new output name to preserve the submitted map:

```bash
ros2 run nav2_map_server map_saver_cli -t /map -f maps/assessment_trial --fmt png --ros-args -p save_map_timeout:=30.0
```

The navigation launch uses the committed [map YAML](maps/assessment_bay.yaml) and [occupancy image](maps/assessment_bay.png), with a resolution of 0.05 m per pixel.

## Navigate on the saved map

Keep Gazebo running. Exit teleop and stop SLAM before starting navigation. To reproduce the navigation trial, use the saved map directly and launch Nav2 in terminal 2:

```bash
ros2 launch "$PWD/launch/navigation.launch.py"
```

In terminal 3, verify that the navigator is active and `/navigate_to_pose` has one action server. Then open RViz:

```bash
ros2 lifecycle get /bt_navigator
ros2 action info /navigate_to_pose
rviz2 -d "$(ros2 pkg prefix --share pushbot_navigation)/rviz/nav.rviz" --ros-args -p use_sim_time:=true
```

Use **2D Pose Estimate** to mark the robot's current position and heading. Check that the live lidar points align with the mapped walls. Use **Nav2 Goal** to select clear floor beyond an obstacle and drag the arrow to set the final heading. If the tool is missing, use the toolbar **+** to add **nav2_rviz_plugins → GoalTool**.

During my first trial, the Nav2 container exited with code `-6`. RViz stayed open, but `/navigate_to_pose` showed zero action servers. I relaunched with `use_composition:=False` so the servers ran in separate processes. I verified that `/bt_navigator` was active and observed autonomous motion and obstacle avoidance. The cause of the original crash is still open.


## Navigation speed

I copied the course Nav2 settings into [my configuration](config/nav2_params.yaml) so I could tune the robot without changing the course package. I set the desired forward speed and the Gazebo drive limit to 0.50 m/s. I checked the loaded setting with `ros2 param get /controller_server FollowPath.desired_linear_vel`. It returned `0.5`. I used this check to confirm that Nav2 loaded my configuration.

## Autonomous waypoint navigation using Nav2 Simple Commander

After successfully testing navigation through RViz, I developed a
Python node that allows my robot to navigate through multiple
waypoints automatically.

I used Nav2 Simple Commander because it provides a Python interface
to the existing navigation system and allows me to monitor whether
each navigation goal succeeds before proceeding to the next one.

### Running the waypoint node

```bash
ros2 run abhishekbot_navigation two_goals --ros-args -p use_sim_time:=true
```

Gazebo and Nav2 must be running, with the robot correctly localised.

### Test results

| Waypoint | X (m) | Y (m) | Result |
|----------|-------|-------|--------|
| 1 | 0.8 | 0.0 | Succeeded |
| 2 | 1.8 | 0.2 | Succeeded |

The robot successfully navigated to both destinations in sequence.
The second goal was sent only after the first goal succeeded.

### Current limitations

The waypoint coordinates are predefined for testing autonomous
navigation. The next stage is to obtain target coordinates through
sensor-based object detection so that the robot can respond to
objects placed at random locations.

## Dual LiDAR integration and visualisation

I added two LiDAR sensors at different heights to improve my robot's ability to observe its surroundings and detect objects of different sizes.

| Parameter | Main LiDAR | Object LiDAR |
|---|---|---|
| Topic | /scan | /object_scan |
| Height | 0.26 m | 0.04 m |
| Field of view | 360 degrees | 120 degrees |
| Maximum range | 12 m | 3 m |
| Update frequency | 15 Hz | 15 Hz |
| RViz colour | Red | Green |

### Why I used two LiDAR sensors

The main LiDAR is mounted high enough to detect the arena walls and obstacles. However, the small sphere is only 0.20 m tall, meaning the main LiDAR scans above it.

I therefore positioned a second LiDAR closer to the ground to detect smaller objects in front of the gripper. This also provides a second set of measurements that I can use for object detection.

### Running the visualisation

I added both sensor topics to the assessment launch file and created a dedicated RViz configuration to make the setup repeatable.

Start the simulation with the assessment objects:

```bash
ros2 launch "$PWD/launch/assessment_demo.launch.py"
```

Open the dual LiDAR visualisation in another terminal from the repository directory:

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 run rviz2 rviz2 -d "$PWD/rviz/dual_lidar.rviz" --ros-args -p use_sim_time:=true
```

### Testing and observations

I confirmed that both sensors were publishing LaserScan messages and visualised their readings simultaneously in RViz. I used different colours to distinguish the measurements and selected base_footprint as the fixed frame to observe the readings relative to the robot.

### Current limitations

Both sensors provide distance measurements. They cannot directly identify object colours or distinguish movable objects from permanent obstacles.

My next step is to process these measurements alongside the saved map to identify potential objects and estimate their positions without relying on predefined coordinates or Gazebo ground-truth data.

## Launching the complete assessment environment

I created a dedicated launch file to start my robot, the assessment arena, both LiDAR sensors, the gripper controls and all three coursework objects using a single command.

### Running the assessment arena

```bash
ros2 launch "$PWD/launch/assessment_demo.launch.py"
```

### Random object placement

```bash
ros2 launch "$PWD/launch/assessment_demo.launch.py" layout:=random
```

### Problem encountered and solution

During testing in VirtualBox, I noticed that Gazebo listed all three objects at their correct positions, but they were not visible in the simulation window.

Spawning the objects manually after Gazebo had fully loaded made them visible. This suggested a possible startup timing issue.

To address this, I created a launch file that waits for the robot's LiDAR readings and checks whether the Gazebo camera is publishing before starting the coursework object spawner.

I retained the original assessment world without modifying its files.

### Test results

| Test | Result |
|---|---|
| Robot spawned automatically | Successful |
| Assessment arena loaded | Successful |
| Large blue sphere visible | Successful |
| Small red sphere visible | Successful |
| Green cylinder visible | Successful |
| Single-command startup | Successful |

I verified these results after closing the previous simulation and starting a fresh session.

### Current limitations

The fixed object layout has been tested successfully. Randomised object placement and autonomous object delivery still require further testing.

## Large sphere detection using dual LiDAR

I developed a ROS 2 perception package called abhishekbot_perception to estimate the position of the large sphere using measurements from both LiDAR sensors.

### Detection approach

I used the known dimensions of the large sphere to identify potential circular surfaces within the laser scan readings.

The detection algorithm performs the following steps.

1. Converts LiDAR measurements into Cartesian coordinates.
2. Groups neighbouring measurements into clusters.
3. Fits circles to potential object surfaces.
4. Rejects unsuitable shapes and smaller obstacles.
5. Checks the estimated position against the lower LiDAR measurements when available.
6. Calculates the distance and bearing relative to the robot.

The detection algorithm does not use predefined object coordinates or Gazebo ground-truth positions.

### Running the detector

```bash
ros2 run abhishekbot_perception large_sphere --ros-args -p use_sim_time:=true
```

### Experimental observations

Initially, the detector reported zero matching arcs from the starting position. An obstacle appeared to obstruct the sensor's view of the large sphere.

I manually moved the robot forward to obtain a clearer viewing position. Both LiDAR sensors then supported the same sphere candidate.

| Measurement | Observed result |
|---|---|
| Relative X position | 1.57 m |
| Relative Y position | -2.20 m |
| Estimated distance | 2.70 m |
| Bearing | -54.5 degrees |
| Sensor agreement | Both LiDAR sensors |

The readings remained consistent across repeated measurements while the robot was stationary.

### Limitations and further development

The current implementation identifies the large sphere through its geometric characteristics. It cannot identify colour directly, and obstacles can obstruct its view.

I repositioned the robot manually in this first trial. In the next trial, my search node chose a viewpoint and Nav2 drove the robot there.

## Autonomous search trial

A pillar can hide the large sphere from the start pad. Turning in place gives the upper 360-degree LiDAR almost the same view. I use Nav2 to move to a new viewpoint, then check the scans while stationary.

From the repository root after setup, close any earlier Gazebo, teleop and Nav2 sessions. This command starts a **moving simulation** from the start pad. It uses the saved map and the configured AMCL initial pose. Keep the simulation playing.

```bash
ros2 launch "$PWD/launch/search_sphere.launch.py"
```

The launch waits for the course spawner to report that all three objects were created. If that message changes or an object fails to spawn, the search stays off. For a random layout, add `layout:=random seed:=42`. The seed controls the spawner only.

The search node checks its starting view before sending a goal. It scores short moves on the live global costmap using heading, clearance and distance from visited positions. Both costmaps include the gripper footprint and lower scan. Nav2 plans and drives to each viewpoint. The node reuses the circle detector directly, so leave the standalone detector closed.

I require five consistent main scans and supporting lower returns when the whole arc should be visible to the lower sensor. The node reports the candidate centre in the map frame on `/large_sphere/map_candidate` and stops searching. A main-only result is provisional. Search ends after at most eight moves or earlier if navigation fails or no clear new viewpoint exists. Stop the demo with Ctrl+C.

### Fixed-layout search result

I started Gazebo and Nav2 in separate terminals. With all three objects visible and teleop closed, I ran the following command in a third terminal.

```bash
ros2 run abhishekbot_perception search_sphere --ros-args -p use_sim_time:=true -p max_moves:=1
```

The robot found no stable arc on the start pad. My search node chose a viewpoint about 1 m ahead. Nav2 drove the robot there and it stopped to scan again. The lower LiDAR supported the upper LiDAR candidate in all five checks. I copied the [terminal output](results/large_sphere_search.txt) from this run. The coordinates below are the estimates printed by the detector.

| Measurement | Result |
|---|---|
| Estimated centre in the map frame | x = 2.58 m, y = -2.22 m |
| Range from the robot | 2.80 m |
| Bearing from the robot | 50.5 degrees right |
| Autonomous moves | 1 |

Earlier, Nav2 reset after missed heartbeats and the robot continued moving after its goal was cancelled. I increased the navigation heartbeat timeout from 4 to 10 seconds and added a watchdog to send zero velocity when commands go stale.

This trial demonstrated autonomous search in one fixed layout. The robot stopped when it detected a candidate 2.80 m away. The LiDAR measurements describe shape and distance, so they cannot confirm colour. I still need to test the combined launch, command loss, random layouts, approach and delivery.

## Autonomous approach to the large sphere

I kept the original search as the default so I can test detection separately.
To run the approach from the repository root with the workspace built and
sourced, close any previous simulation, Nav2 and teleop sessions first.

```bash
ros2 launch "$PWD/launch/search_sphere.launch.py" approach:=true
```

For a random object layout, add `layout:=random`. Only the course spawner
receives the layout and seed. My search node uses the same scan processing for
both layouts. With the arena and navigation already running separately, I can
instead run just the search node in a third terminal.

```bash
ros2 run abhishekbot_perception search_sphere --ros-args -p use_sim_time:=true -p approach:=true
```

### How the robot decides where to stop

1. I fit arcs to the upper LiDAR returns on `/scan` and check for a smaller
   cross-section on `/object_scan`. Both topics carry `sensor_msgs/msg/LaserScan`.
   The approach requires five consistent upper scans and at least three lower
   confirmations. LiDAR identifies the large sphere by geometry. It cannot
   verify its blue colour.
2. Only after detection, I use the robot transform at the scan time to express
   the measured centre in the map frame. The node publishes a
   `geometry_msgs/msg/PointStamped` on `/large_sphere/map_candidate` for RViz.
   It never reads Gazebo object poses, saved results or a list of target points.
3. The node samples poses facing the sphere and screens possible corridors on
   `/global_costmap/costmap` (`nav_msgs/msg/OccupancyGrid`). A pillar can block a
   direct approach, so the check includes curved corridors. Nav2 plans and
   executes the route using the `NavigateToPose` action. The approach adds
   at most one navigation goal after the search.
4. I chose 0.95 m from the base origin to the estimated centre. Subtracting
   the 0.30 m sphere radius and 0.25 m front footprint leaves a nominal
   0.40 m gap for this non-contact trial. After stopping I repeat the scan
   check. I accept a range of 0.75 to 1.15 m, a bearing within 25 degrees
   of forward and a centre shift of at most 0.20 m. These are test tolerances.
   The gripper stays unchanged.

### Trial status

Offline tests use synthetic laser returns and simulated navigation responses.
The first Gazebo approach trial was successful. Look for `APPROACH VERIFIED` and
record the final range, bearing, scan agreement and any contact observed.
If the view is ambiguous, the checks can stop the trial without a verified
approach. Press Ctrl+C to release the displayed detection after the trial.

### Autonomous approach experimental results

After completing the autonomous search, I extended the system
to approach the detected large sphere using Nav2.

The robot calculated its approach goal from live LiDAR readings
without using predefined object coordinates or Gazebo ground-truth
positions.

| Measurement | Observed result |
|---|---|
| Navigation goal | Successful |
| Final distance from sphere centre | 1.07 m |
| Final bearing | -3.9 degrees |
| Estimated map position variation | 0.01 m |
| Lower LiDAR confirmation | 5/5 |

The robot stopped facing the sphere and performed another
sensor check to confirm its position.

I deliberately maintained clearance during this experiment
to evaluate navigation and detection independently before
introducing physical interaction.

This experiment demonstrated autonomous approach in the fixed
layout. Further testing is required with random object layouts
to evaluate reliability.

The next stage is to identify the loading bay and develop
a controlled pushing strategy using physical contact.

### Autonomous approach experimental results

After completing the autonomous search, I extended the system
to approach the detected large sphere using Nav2.

The robot calculated its approach goal from live LiDAR readings
without using predefined object coordinates or Gazebo ground-truth
positions.

| Measurement | Observed result |
|---|---|
| Navigation goal | Successful |
| Final distance from sphere centre | 1.07 m |
| Final bearing | -3.9 degrees |
| Estimated map position variation | 0.01 m |
| Lower LiDAR confirmation | 5/5 |

The robot stopped facing the sphere and performed another
sensor check to confirm its position.

I deliberately maintained clearance during this experiment
to evaluate navigation and detection independently before
introducing physical interaction.

This experiment demonstrated autonomous approach in the fixed
layout. Further testing is required with random object layouts
to evaluate reliability.

The next stage is to identify the loading bay and develop
a controlled pushing strategy using physical contact.
