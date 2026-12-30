# ur5_kinematics.py

The solver reads a serial chain from the URDF and computes the camera pose from its joint angles. To aim the camera down, it tries several yaw angles and initial guesses using damped least squares. It keeps the valid solution closest to the starting joint angles.
