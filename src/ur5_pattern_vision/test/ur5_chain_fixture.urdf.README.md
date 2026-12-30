# ur5_chain_fixture.urdf

The joints and links of the expanded UR5 model (no meshes, no inertia), saved as a plain URDF.

`test_ur5_kinematics.py` needs a UR5 description without ROS or xacro installed. The joint origins
are copied from `xacro ur5.urdf.xacro` output, so the test checks the same chain the robot uses.

If `ur5.urdf.xacro` or the `ur_description` version changes, regenerate it from the xacro output.
