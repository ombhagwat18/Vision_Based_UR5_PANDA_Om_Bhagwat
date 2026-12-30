# pattern_drawer_node.cpp

The drawer converts a request into pen poses, plans the approach and follows the outline at a fixed height. It retries failed attempts from the ready pose.

After execution, it creates the red trace from the requested points through `/world/dual_arm_world/create`. The next request removes that model through `/world/dual_arm_world/remove`. RViz receives a separate path marker. The trace shows the intended outline and cannot measure actual pen tracking error.
