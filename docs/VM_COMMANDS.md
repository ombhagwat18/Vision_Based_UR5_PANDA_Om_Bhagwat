# Commands for the Ubuntu 22.04 VM

Run these in order in a terminal on the VM. Lines starting with `#` are comments.
The workspace is assumed to be at `~/dual_arm_ws`.

## 1. Copy the code from Windows to the VM

Pick one option.

**Option A: VirtualBox shared folder** (share `F:\dual_arm_ws` as `dual_arm_ws` with auto-mount in VirtualBox settings)

```bash
sudo usermod -aG vboxsf $USER          # once; then log out and back in
mkdir -p ~/dual_arm_ws
rsync -av --exclude build --exclude install --exclude log --exclude context \
  /media/sf_dual_arm_ws/ ~/dual_arm_ws/
```

**Option B: GitHub** (after step 8 has been done from Windows)

```bash
cd ~
git clone https://github.com/<your-user>/<your-private-repo>.git dual_arm_ws
```

## 2. Install the dependencies (once)

```bash
sudo apt update
sudo apt install -y ros-humble-desktop ros-humble-moveit ros-humble-ros-gz ros-humble-gz-ros2-control \
  ros-humble-ros2-control ros-humble-ros2-controllers ros-humble-ur-description \
  ros-humble-moveit-resources-panda-description ros-humble-xacro ros-humble-cv-bridge ros-humble-tf2-ros-py \
  libignition-transport11-dev libignition-msgs8-dev python3-opencv python3-numpy python3-pytest \
  python3-colcon-common-extensions python3-rosdep

# rosdep, once per machine (skip the init line if it says "already initialized")
sudo rosdep init
rosdep update
```

## 3. Build

```bash
cd ~/dual_arm_ws
source /opt/ros/humble/setup.bash
 # Use a fresh workspace if you need a clean build.
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Optional, so every new terminal is ready:

```bash
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc
echo "source ~/dual_arm_ws/install/setup.bash" >> ~/.bashrc
```

## 4. Run the unit tests

```bash
cd ~/dual_arm_ws
colcon test --packages-select panda_drawer
colcon test-result --verbose             # expect: 6 tests, 0 errors, 0 failures
cd src/ur5_pattern_vision && python3 -m pytest test -q && cd ~/dual_arm_ws   # expect: 10 passed
```

## 5. Run the system

```bash
cd ~/dual_arm_ws
source install/setup.bash

# first a quick check: one round
ros2 launch dual_arm_bringup bringup.launch.py rounds:=1

# the full evaluation, log saved for the submission
mkdir -p docs/results
ros2 launch dual_arm_bringup bringup.launch.py 2>&1 | tee docs/results/vm_run_20_rounds.log
```

If the VM is slow, start Gazebo without its window (RViz still shows everything):

```bash
ros2 launch dual_arm_bringup bringup.launch.py gui:=false
```

Stop everything with `Ctrl+C`. If processes are left over before the next run:

```bash
pkill -f "ign gazebo"; pkill -f ros2; pkill -f rviz2
```

## 6. Check while it runs (second terminal)

```bash
source ~/dual_arm_ws/install/setup.bash
ros2 control list_controllers -c /panda/controller_manager   # joint_state_broadcaster + panda_arm_controller active
ros2 control list_controllers -c /ur5/controller_manager     # joint_state_broadcaster + ur5_arm_controller active
ros2 topic hz /ur5/camera/image_raw                          # about 15 Hz (less in a slow VM is fine)
ros2 topic echo /pattern_detected                            # label, confidence, pose
ros2 run rqt_image_view rqt_image_view /ur5/camera/debug_image   # annotated camera image
```

Draw one pattern by hand (start with `start_coordinator:=false`):

```bash
ros2 launch dual_arm_bringup bringup.launch.py start_coordinator:=false
# second terminal:
ros2 topic pub --once /pattern_request pattern_interfaces/msg/PatternRequest \
  "{round_id: 1, label: 'STAR', size: 0.14, center_x: 0.02, center_y: -0.02, rotation_deg: 30.0}"
# when the log says "drawn":
ros2 topic pub --once /observe_request std_msgs/msg/UInt32 "{data: 1}"
```

## 7. Troubleshooting

| Symptom | Command / fix |
|---|---|
| `package '...' not found` at launch | `source ~/dual_arm_ws/install/setup.bash` in that terminal |
| Build error about `ignition-transport11` | `sudo apt install libignition-transport11-dev libignition-msgs8-dev` |
| Gazebo window white or flickering | it already uses OGRE 1; try `gui:=false` and watch RViz |
| Camera image black or missing | `ros2 topic hz /ur5/camera/image_raw`; try `export LIBGL_ALWAYS_SOFTWARE=1` before launching |
| Controllers not active | run the two `list_controllers` commands above and send the launch log |
| Panda planning fails often | lower `size_max` and `center_jitter` in `src/pattern_coordinator/config/coordinator.yaml`, rebuild |
| Out of memory / very slow | close other apps, use `gui:=false`, check `free -h` |

For any other problem, save the log (`... 2>&1 | tee run.log`) and look for the first `ERROR` line.

## 8. Screenshots, video and GitHub

Screenshots (Gazebo, RViz, debug image, terminal summary) go into `docs/images/`.
Screen recording on Ubuntu: `Ctrl+Shift+Alt+R` starts and stops a recording (saved in `~/Videos`).

```bash
cd ~/dual_arm_ws
git init                                   # skip if the folder is already a git repo
git add .
git status                                 # check that context/, build/, install/, log/ are NOT listed
git commit -m "Dual-arm pattern drawing and recognition (ROS 2 Humble, Gazebo Fortress)"
git branch -M main
git remote add origin https://github.com/<your-user>/<your-private-repo>.git
git push -u origin main
```

Create the repository as **private** on GitHub first, then add the reviewer under
Settings -> Collaborators. GitHub asks for a personal access token instead of a password when you push.
