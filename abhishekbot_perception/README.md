# Large sphere detection trial

The first trial keeps the robot stationary. The detector publishes a candidate in the robot frame. It sends no motion commands and uses no object locations or colours.

## Run

From the Ubuntu workspace, build the package once.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/pde4430_ws
colcon build --symlink-install --packages-select abhishekbot_perception
source install/setup.bash
ros2 run abhishekbot_perception large_sphere --ros-args -p use_sim_time:=true
```

Keep the arena running with objects and both scan bridges. For a fresh session, launch the repository's teleop_demo.launch.py with spawn_objects:=true. Leave keyboard teleop and Nav2 goals off during the trial.

## Approach

The [course arena](https://github.com/sameerkishore/ros2_assessment_world) has a 0.60 m diameter large sphere. The scan at 0.26 m cuts through it near the centre. The scan at 0.04 m cuts a smaller circle. For a sphere of radius R resting on the floor, the radius at height h is sqrt(2Rh - h²). That predicts roughly 0.297 m and 0.150 m. The main scan covers the full circle around the robot. The lower scanner covers only the forward 120 degrees and has a 3 m range.

The node separates adjacent returns at gaps of 12 cm. It fits circles to sufficiently wide segments and rejects fits outside the main slice radius tolerance of 23 mm or with radial standard deviation above 9 mm. This tolerance separates the expected slice from the 0.25 m radius of the largest arena pillar in ideal data. If exactly one arc matches, a lower scan within 120 ms can provide supporting evidence by matching a shorter arc at the predicted radius. These thresholds are initial engineering choices for this URDF. The lower scan cannot independently confirm colour or mobility.

The scan offsets and heights come from the fixed URDF joints. The method assumes level ground and parallel sensor axes. The input topics are /scan and /object_scan (sensor_msgs/msg/LaserScan). The output /large_sphere/candidate (geometry_msgs/msg/PointStamped) uses base_footprint, with positive x forward and positive y left. Its z value assumes the sphere rests on the floor. The reported range is the horizontal distance to the estimated centre. A future approach controller must account for standoff, transform the point into the map at the measurement time and reject stale candidates. Never use the centre as a driving goal.

## What to check in Gazebo

1. Start with a clear view of the large sphere. Look for a consistent range and bearing over several scans. A single matching arc produces a provisional candidate even if the lower scanner cannot see it.
2. In RViz with the dual LiDAR view, add a PointStamped display on /large_sphere/candidate. Look for the estimated centre behind the visible arc. The node stops publishing when the view is ambiguous. A previously displayed point can remain on screen.
3. Compare the response with the sphere in front within 3 m and outside the lower scanner's view. Record whether both scans agree. If a pillar hides the sphere, reposition manually and stop before observing again.
4. Repeat with a random layout and record the seed. Check for missed detections and incorrect matches. A curved surface of similar size could match. The saved map is not yet used to filter fixed obstacles.

## Test status

Six offline synthetic scan tests passed. The tests cover the two sensor heights, a target beyond the low scanner's range, the rear scan boundary, walls and smaller posts, an occluded sphere with invalid readings, and two competing matches. I built the ROS 2 package and ran the detector in Gazebo. After I drove forward and stopped, both sensors supported a candidate 2.70 m away at about −54.5 degrees. See the [autonomous search trial](../README.md#autonomous-search-trial) for the Gazebo results.
