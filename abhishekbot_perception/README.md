# Large sphere detection trial

The first trial keeps the robot stationary. The detector estimates a candidate in the robot frame from scan geometry alone. It sends no motion commands.

## Run

From the Ubuntu workspace, build the package once.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/pde4430_ws
colcon build --symlink-install --packages-select abhishekbot_perception
source install/setup.bash
ros2 run abhishekbot_perception large_sphere --ros-args -p use_sim_time:=true
```

Keep the arena running with objects and both scan topics on the sensor bridge. For a fresh session, launch the repository's `assessment_demo.launch.py`. Leave keyboard teleop and Nav2 goals off during the trial.

## Approach

The [course arena](https://github.com/sameerkishore/ros2_assessment_world) has a 0.60 m diameter large sphere. The scan at 0.26 m cuts through it near the centre. The scan at 0.04 m cuts a smaller circle. For a sphere of radius R resting on the floor, the radius at height h is `sqrt(2Rh - h^2)`. That predicts roughly 0.297 m and 0.150 m. The main scan covers the full circle around the robot. The lower scanner covers only the forward 120 degrees and has a range of 0.025–3 m.

The node separates adjacent returns at gaps of 12 cm. It fits circles to sufficiently wide segments and rejects fits outside the main slice radius tolerance of 23 mm or with radial standard deviation above 9 mm. This tolerance separates the expected slice from the 0.25 m radius of the largest arena pillar in ideal data. If exactly one arc matches, a lower scan within 120 ms can support it. I require at least four consecutive points within 24 mm of the predicted radius, spanning at least 90 mm. These thresholds are initial engineering choices for this URDF. The lower scan cannot independently confirm colour or mobility.

The scan offsets and heights come from the fixed URDF joints. The method assumes level ground and parallel sensor axes. The input topics are /scan and /object_scan (sensor_msgs/msg/LaserScan). The output /large_sphere/candidate (geometry_msgs/msg/PointStamped) uses base_footprint, with positive x forward and positive y left. Its z value assumes the sphere rests on the floor. The reported range is the horizontal distance to the estimated centre. The search node uses stationary scans to estimate the centre in the map frame. The optional approach step selects a clear goal short of the centre and checks the detection again after stopping.

## Test the detector

I used synthetic scans to check the effect of occlusion, competing arcs and invalid returns. To run the perception tests from the repository root with NumPy installed, use the following command.

```bash
(cd abhishekbot_perception && python3 -m unittest discover -s test)
```

See the [search trial](../README.md#autonomous-search-trial) for the measured range and the [pickup trial](../README.md#run-the-two-deliveries) for the two smaller objects.
