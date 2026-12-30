# Drawing and recognising patterns with the Panda and UR5

The Franka Panda traces a shape above a shared table. Once the arm finishes, Gazebo displays the path in red. The UR5 then moves its wrist camera over the table so OpenCV can identify the shape and estimate its centre.

The project targets ROS 2 Humble and Gazebo Fortress. By default, the coordinator requests 20 drawings, choosing from circles, squares, triangles, stars and zigzags.

## How a round works

1. The coordinator sends the Panda a shape, size, centre and rotation on `/pattern_request`.
2. The Panda reports the outcome on `/draw_status`. If the drawing succeeds, the coordinator asks the UR5 to inspect it.
3. The UR5 signals that the camera is in position. The recogniser publishes the label, confidence and centre on `/pattern_detected`.
4. The coordinator compares the labels and records the position error. The UR5 returns to its parked pose.

The coordinator normally waits for `/ur5/parked` after a detection. If that message does not arrive within 30 seconds, it logs a warning and continues. A parking timeout does not confirm that the arm has cleared the table.

## Packages

| Package | Language | Purpose |
|---|---|---|
| `dual_arm_description` | xacro/yaml | Panda and UR5 models, wrist camera, ros2_control configs |
| `dual_arm_bringup` | launch | Gazebo world, RViz config, the single `bringup.launch.py` |
| `pattern_interfaces` | msg | `PatternRequest`, `PatternDetection`, `DrawStatus` |
| `panda_drawer` | C++ | Pattern geometry, MoveIt 2 Cartesian drawing, Gazebo trace, MoveIt config |
| `ur5_pattern_vision` | Python | UR5 IK, OpenCV classifier, recognizer node, observation mover |
| `pattern_coordinator` | Python | Round state machine and result logging |

For implementation details, look for a companion `*.README.md` beside the relevant file.

## Dependencies (Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress)

```bash
sudo apt install ros-humble-desktop ros-humble-moveit ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ur-description \
  ros-humble-moveit-resources-panda-description ros-humble-xacro ros-humble-cv-bridge ros-humble-tf2-ros-py \
  libignition-transport11-dev libignition-msgs8-dev python3-opencv python3-numpy python3-pytest
```

## Build

Step-by-step VM commands (copying the code, install, build, run, troubleshooting, GitHub): `docs/VM_COMMANDS.md`.

```bash
cd ~/dual_arm_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch dual_arm_bringup bringup.launch.py                        # 20 rounds, Gazebo GUI + RViz
ros2 launch dual_arm_bringup bringup.launch.py rounds:=1              # one round, quick check
ros2 launch dual_arm_bringup bringup.launch.py gui:=false             # headless Gazebo (saves CPU in the VM)
ros2 launch dual_arm_bringup bringup.launch.py start_coordinator:=false
```

The launch file defaults to `render_engine:=ogre` to help with white or flickering windows in VirtualBox. You can also try `render_engine:=ogre2`. To run without either graphical window, set both `gui:=false` and `use_rviz:=false`.

### Try one triangle manually

Launch with `start_coordinator:=false`. In a second terminal, source the workspace and start listening for the result before you send the request.

```bash
ros2 topic echo /pattern_detected
```

In another sourced terminal, request a triangle with 12 cm sides. Its centre is 2 cm along X and 3 cm along negative Y from the drawing area's centre.

```bash
ros2 topic pub --once /pattern_request pattern_interfaces/msg/PatternRequest \
  "{round_id: 1, label: 'TRIANGLE', size: 0.12, center_x: 0.02, center_y: -0.03, rotation_deg: 30.0}"
```

Wait for the Panda to finish successfully and return to its ready pose. Then ask the UR5 to inspect the drawing using the same round ID.

```bash
ros2 topic pub --once /observe_request std_msgs/msg/UInt32 "{data: 1}"
```

### Reading the results

In automatic mode, a round might produce a log entry like this one.

```text
Round 7: requested=TRIANGLE detected=TRIANGLE conf=0.94 center=(0.02, -0.03) m -> MATCH (centre error 3.1 mm)
```

`MATCH` means the labels agree. The centre can still be a few millimetres off. The coordinator reports that error separately and prints a results table after the last round.

## Topics

| Topic | Type | Direction |
|---|---|---|
| `/pattern_request` | `pattern_interfaces/PatternRequest` | coordinator -> Panda |
| `/draw_status` | `pattern_interfaces/DrawStatus` | Panda -> coordinator |
| `/observe_request` | `std_msgs/UInt32` (round id) | coordinator -> UR5 mover |
| `/ur5/observation_ready`, `/ur5/parked` | `std_msgs/UInt32` | UR5 mover -> recognizer / coordinator |
| `/pattern_detected` | `pattern_interfaces/PatternDetection` | recognizer -> coordinator |
| `/ur5/camera/image_raw`, `/ur5/camera/camera_info` | sensor_msgs | Gazebo camera (via ros_gz_bridge) |
| `/ur5/camera/debug_image` | `sensor_msgs/Image` | annotated contour, label, confidence, centre |
| `/panda/drawing_path_marker`, `/ur5/vision_markers` | visualization_msgs | RViz: path, frustum, detection |

## How the simulation works

### Table and robot frames

The drawing area is centred at `(0.40, 0, 0.40)` metres in the world frame. This point is the origin of the `table` frame. The Panda sits at Y = −0.35 m and the UR5 at Y = +0.35 m. Both TF trees share the `world` frame.

The UR5 model comes from `ur_description`. The Panda uses meshes from `moveit_resources_panda_description` and approximate link inertias. MoveIt tracks `panda_pen_tip` at the end of the 150 mm pen.

### Drawing the outline

MoveIt uses OMPL for the approach and lift. The Panda follows a Cartesian path with a 5 mm interpolation step and a target height of 12 mm above the table. The table is included in the planning scene as a collision object.

After the motion finishes, the drawer calls `/world/dual_arm_world/create` to place a single model along the planned path. Red discs, each 5 mm in radius and 1 mm thick, form the visible line. The next request removes the previous trace through `/world/dual_arm_world/remove`.

### Recognising the shape

Once the camera settles, the recogniser takes a vote across three fresh frames. OpenCV isolates red pixels in HSV, closes small gaps and removes speckles. A hole inside the contour helps distinguish closed shapes from the open zigzag. The classifier scores each shape using features such as circularity, solidity and vertex count. The highest score becomes the reported confidence.

The recogniser projects the detected centre onto the table using the camera intrinsics and the transform from `ur5_camera_optical_frame` to `table`.

## Add a new pattern (for example HEXAGON)

1. `panda_drawer/src/pattern_generator.cpp`: add the name to `supportedPatterns()` and a branch in `generateOutline()`.
2. `ur5_pattern_vision/pattern_synth.py`: add the same shape to `outline()` (used by the tests).
3. `ur5_pattern_vision/pattern_classifier.py`: add a rule to `score_patterns()` and the name to `LABELS`.
4. Add the name to `patterns` in `pattern_coordinator/config/coordinator.yaml`.
5. Run both test suites below from the workspace root.

## Tests

Run each command from the workspace root. The 95% threshold applies to synthetic images. Measure performance in Gazebo separately.

* The supplied headless run log (seed 42) reports 20/20 matched, mean centre error 2.3 mm
  (`docs/results/container_run_20_rounds.log`). `docs/CODE_GUIDE.md` explains how each part of the code works.
* `cd src/ur5_pattern_vision && python3 -m pytest test`: classifier accuracy on randomised, noisy synthetic images
  (>= 95 % required), UR5 IK and camera projection checks.
* `colcon test --packages-select panda_drawer && colcon test-result --verbose`: gtest for the pattern generator.

## Troubleshooting

* Controllers: `ros2 control list_controllers -c /panda/controller_manager` (and `/ur5/controller_manager`).
* Camera: `ros2 topic hz /ur5/camera/image_raw`. If there are no images, check that Gazebo prints no OGRE errors.
* Panda planning fails near the edges: reduce `size_max` / `center_jitter` in `coordinator.yaml`.

## Demo files

* Screenshots in `docs/images/`, run logs in `docs/results/`.
* Demo video link: _add here_.
