# Code guide: how the system works

Follow one request from the coordinator to the Panda and back through the UR5 camera. The sections below explain the calculations behind each step.

## One round, start to finish

1. `coordinator_node.py` picks a pattern, size, centre and rotation and publishes `/pattern_request`.
2. `pattern_drawer_node.cpp` turns the request into waypoints (`pattern_generator.cpp`), moves the pen above the first
   point (OMPL), draws with `computeCartesianPath`, lifts, spawns the red trace in Gazebo, returns to `ready` and
   publishes `/draw_status`.
3. The coordinator publishes `/observe_request`. `observation_mover_node.py` solves the IK so the camera is 0.55 m
   above the table centre looking down, moves the UR5 there and publishes `/ur5/observation_ready`.
4. `pattern_recognizer_node.py` waits 1 s, classifies 3 fresh camera frames (`pattern_classifier.py`), takes the
   majority label, projects the centre onto the table (`geometry.py`) and publishes `/pattern_detected`.
5. The coordinator compares label and centre with the request and prints the result line. The mover parks the UR5 and
   publishes `/ur5/parked`. After 30 seconds without a parking acknowledgement, the coordinator warns and continues.

## pattern_generator.cpp (shapes)

* `generateOutline(name, size, rotation)` returns the corner points of the shape, centred on (0, 0):
  * CIRCLE: 91 points on a circle of radius `size/2` (the first point is repeated at the end to close it).
  * SQUARE: 4 corners at `±size/2`, plus the first again.
  * TRIANGLE: equilateral, circumradius `size/√3`, corners at 90°, 210°, 330°.
  * STAR: 10 points alternating between outer radius `size/2` and inner radius `0.382 × size/2`, 36° apart.
  * ZIGZAG: 7 points going left to right, alternating up and down by `size/6`. It is the only open shape.
  * Every point is then rotated by `rotation` with the 2D rotation matrix `x' = cx − sy, y' = sx + cy`.
* `resample(polyline, spacing)` walks along the polyline and emits a point every `spacing` (8 mm). This gives evenly
  spaced waypoints (smooth motion) and evenly spaced trace discs (a continuous line in the image).
* No ROS code here, so `test_pattern_generator.cpp` can test it on its own.

## pattern_drawer_node.cpp (Panda, MoveIt, trace)

* `initialize()`: waits for the TF `panda_link0 <- table`, creates `MoveGroupInterface` in the `/panda` namespace,
  adds the table as a collision box and moves to the named pose `ready` (from `panda.srdf`).
* `draw(req)`:
  1. Checks the label, clamps the size and rejects centres outside `max_center_offset`.
  2. Looks up where the `table` frame is, relative to the robot base and to the world.
  3. Turns every 2D point into a 3D pose: table position + pattern point, at `z = table + draw_height` (12 mm). The
     orientation is the quaternion (1, 0, 0, 0), a 180° turn about x, so the pen points straight down. Same z and same
     orientation for every waypoint means constant pen height.
  4. `moveToPose(hover_start)`: OMPL plans a free-space move to 80 mm above the first point.
  5. `computeCartesianPath(waypoints, eef_step = 5 mm)`: MoveIt interpolates straight lines between waypoints and
     solves IK every 5 mm. It returns the fraction it could follow; below 95 % the attempt is retried.
  6. `retime()`: the Cartesian path has no usable timing, so iterative parabolic time parameterization assigns
     velocities within the joint limits.
  7. `execute()` sends the trajectory to `/panda/panda_arm_controller/follow_joint_trajectory`.
  8. `spawnTrace()` builds an SDF model with one red disc (5 mm radius, 1 mm thick) per path point and sends it to the
     Gazebo service `/world/dual_arm_world/create`. `clearTrace()` removes the previous one with `/remove`.
* A failed step goes back to `ready` and retries, up to `attempts` (3) times. The result goes out on `/draw_status`.
* `main()` spins the node in a second thread, because `MoveGroupInterface` needs callbacks while `draw()` blocks.

## pattern_classifier.py (OpenCV pipeline)

1. `red_mask()`: Gaussian blur, convert to HSV, keep red pixels (hue 0–10 or 170–180, saturation ≥ 120,
   value ≥ 60). Morphological close joins the separate discs into one line; open removes single-pixel noise.
2. `findContours(RETR_CCOMP)` returns outer contours and their holes. The largest outer contour is the drawing. If it
   has a hole bigger than 2 % of its area, the shape is closed; the zigzag has no hole.
3. `shape_features()` measures the outer contour:
   * circularity = 4π·area / perimeter² (1.0 for a circle, lower for corners and spikes)
   * solidity = area / convex hull area (low for the star's notches and the thin zigzag)
   * extent = area / minimum rotated rectangle area (about 1.0 square, 0.79 circle, 0.5 triangle)
   * tri_fill = area / minimum enclosing triangle area (about 1.0 for a triangle)
   * vertices = corners of the polygon approximation of the convex hull
   * defects = deep convexity defects (5 for a star)
4. `score_patterns()`: one rule per shape. Each condition gives 1.0 inside its range and falls linearly to 0 outside
   (`soft_range`). A shape's score is the minimum of its conditions. For example
   `TRIANGLE = min(closed, solidity ≥ 0.94, tri_fill ≥ 0.72, extent 0.44–0.60, vertices = 3)`.
5. The highest score is the label and also the confidence. Below 0.35 the answer is UNKNOWN.
6. The centre pixel is the contour centroid (image moments) for closed shapes, and the bounding-box centre for the
   zigzag.

## geometry.py (pixel to table position)

* `pixel_to_plane(u, v, K, T)`: the pixel becomes a ray in the camera frame, `((u − cx)/fx, (v − cy)/fy, 1)`. The ray is
  rotated and moved into the table frame with `T` (from TF `table <- ur5_camera_optical_frame`) and intersected with
  the plane z = 0. The intersection is the pattern centre in metres.
* `K` (fx, fy, cx, cy) comes from `/ur5/camera/camera_info`.

## ur5_kinematics.py (UR5 inverse kinematics)

* `SerialChain.from_urdf()` reads the joints from `ur5_base_link` to `ur5_camera_optical_frame` out of the robot
  description, so the IK uses exactly the model Gazebo uses.
* `forward(q)`: multiplies the fixed joint transforms and the joint rotations to get the camera pose.
* `solve_ik()`: damped least squares. Error = target − current pose; Jacobian by finite differences;
  `dq = Jᵀ(JJᵀ + λ²I)⁻¹ · error`, step limited to 0.3 rad; repeat until the error is below 0.1 mm / 0.001 rad.
* `solve_look_down()`: tries several camera yaw angles and random start points, keeps solutions inside the joint
  limits and returns the one closest to the current joints (the smallest motion).

## coordinator_node.py (rounds)

* A timer calls `tick()` every 0.2 s. States: `WAIT_READY` (until the drawer, mover and recognizer are subscribed),
  `WAIT_DRAW`, `WAIT_DETECT`, `WAIT_PARK`, `IDLE`, `FINISHED`.
* Labels come from a shuffled list of all patterns, so each appears equally often. A fixed `seed` makes runs repeatable.
* Messages carry `round_id`, so a late message from an older round is ignored.
* Drawing and detection timeouts count as misses. Parking timeouts leave the recorded result unchanged.
* After the last round `summary()` prints the table, the accuracy and the confusion counts per pattern.

## Launch and configuration

* `bringup.launch.py` starts Gazebo, the bridge (clock and camera), both `robot_state_publisher`s, the `table` frame,
  spawns both robots, then the controllers one at a time (`OnProcessExit` chains), then `move_group`, the drawer, the
  vision nodes and the coordinator.
* Both robots run their own controller manager (`/panda/controller_manager`, `/ur5/controller_manager`) inside Gazebo,
  so their topics and actions do not clash. All links carry a `panda_` or `ur5_` prefix, so their TF frames don't clash either.

## Questions a reviewer may ask

* **How do you keep the pen height constant?** Every Cartesian waypoint has the same z (table + 12 mm) and the same
  downward orientation, and `computeCartesianPath` follows straight lines between them.
* **How is the trace made?** Red disc visuals spawned as one static Gazebo model along the requested outline; removed at
  the next request. RViz markers alone would not be visible to the camera.
* **Why is the classifier independent?** It only sees the camera image. It never reads the requested label.
* **How do you tell a square from a circle?** Extent (0.79 vs 1.0), circularity and the hull vertex count.
* **Star vs zigzag?** Both have low solidity, but the star is closed (has a hole) and has 5 deep convexity defects.
* **How is the position computed?** Ray from the camera through the centroid pixel, intersected with the table plane
  using the intrinsics and the TF.
* **Why does the zigzag have a larger centre error?** Its bounding-box centre shifts slightly with rotation, because
  the shape is not symmetric about its middle.
* **What happens if planning fails?** The drawer goes back to `ready` and retries up to 3 times, then reports failure;
  the coordinator logs it and counts a miss.

## Result from the supplied log

The supplied log records a headless run on Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress 6.18 (Docker), seed 42: 20/20 rounds matched, mean
centre error 2.3 mm (zigzag up to 14 mm, other shapes under 1 mm). Log: `docs/results/container_run_20_rounds.log`.
