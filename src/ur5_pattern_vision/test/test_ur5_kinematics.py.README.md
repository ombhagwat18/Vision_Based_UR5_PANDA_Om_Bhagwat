# test_ur5_kinematics.py

Tests the URDF chain parser and the UR5 inverse kinematics on `ur5_chain_fixture.urdf`.

Confirms the six UR5 joints are found, the park pose looks down and the observation pose is reachable.

The fixture is a kinematics-only copy of the expanded `ur5.urdf.xacro`.
