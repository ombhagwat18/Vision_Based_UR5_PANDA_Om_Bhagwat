# panda_controllers.yaml

ros2_control settings for the Panda: a joint state broadcaster and a joint trajectory controller.

MoveIt sends trajectories to the `panda_arm_controller` action server, and the broadcaster publishes `/panda/joint_states` for TF and MoveIt.

Keys start with `/panda/` because the controller manager lives in the /panda namespace. Both Gazebo plugins load this file and `ur5_controllers.yaml`: they share one ROS context, and the plugin that loads last decides which parameter files every controller sees. `goal_time: 1.0` makes a goal that never arrives fail instead of waiting forever.
