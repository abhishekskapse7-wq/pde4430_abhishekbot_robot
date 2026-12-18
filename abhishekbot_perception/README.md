# Detecting the large sphere with two LiDAR scans

This is a stationary test. I use it to check whether the two scans agree on the same sphere before asking the robot to move.

## Run

Follow the [workspace setup](../README.md#set-up-the-workspace) and [build instructions](../README.md#run-all-three-deliveries) first. In one terminal, start the arena with the course objects.

```bash
source /opt/ros/jazzy/setup.bash
cd ~/pde4430_ws
source install/setup.bash
ros2 launch "$PWD/src/pde4430_abhishekbot_robot/launch/assessment_demo.launch.py"
```

In a second terminal, start the detector. Leave keyboard control and Nav2 off.

```bash
source /opt/ros/jazzy/setup.bash
source ~/pde4430_ws/install/setup.bash
ros2 run abhishekbot_perception large_sphere --ros-args -p use_sim_time:=true
```

In a third sourced terminal, run `ros2 topic echo /large_sphere/candidate --once`. The point is relative to the robot. The detector publishes the estimated centre when it finds one matching arc in the upper scan. Check its log for `both scans agree` or `main only`.

## Approach

The [course arena](https://github.com/sameerkishore/ros2_assessment_world) has a 0.60 m diameter large sphere. The scan at 0.26 m cuts through it near the centre. The scan at 0.04 m cuts a smaller circle. For a sphere of radius R resting on the floor, the radius at height h is `sqrt(2Rh - h^2)`. That predicts roughly 0.297 m and 0.150 m. The main scan covers the full circle around the robot. The lower scanner covers only the forward 120 degrees and has a range of 0.025–3 m.

The node separates adjacent returns at gaps of 12 cm. It fits circles to sufficiently wide segments and rejects fits outside the main slice radius tolerance of 23 mm or with radial standard deviation above 9 mm. This tolerance separates the expected slice from the 0.25 m radius of the largest arena pillar in ideal data. If exactly one arc matches, a lower scan within 120 ms can support it. I require at least four consecutive points within 24 mm of the predicted radius, spanning at least 90 mm. These thresholds are initial engineering choices for this URDF. The lower scan cannot independently confirm colour or mobility.

The scan offsets and heights come from the fixed URDF joints. The method assumes level ground and parallel sensor axes. The input topics are /scan and /object_scan (sensor_msgs/msg/LaserScan). The output /large_sphere/candidate (geometry_msgs/msg/PointStamped) uses base_footprint, with positive x forward and positive y left. Its z value assumes the sphere rests on the floor. The reported range is the horizontal distance to the estimated centre. The search node uses stationary scans to estimate the centre in the map frame. The optional approach step selects a clear goal short of the centre and checks the detection again after stopping.

## Test the detector

I used synthetic scans to check occlusion, competing arcs and invalid returns. See [functional tests](../README.md#functional-tests) for the test commands and [individual trials](../README.md#individual-trials) for the pickup and delivery launches.
