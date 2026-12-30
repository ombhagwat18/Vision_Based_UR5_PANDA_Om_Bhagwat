# CMakeLists.txt (pattern_interfaces)

Runs `rosidl_generate_interfaces` for the three messages so both C++ (`panda_drawer`) and Python
(`ur5_pattern_vision`, `pattern_coordinator`) can import them. It depends on `geometry_msgs` because
`PatternDetection` contains a `PoseStamped`.
