# Published by the UR5 recognizer on /pattern_detected.
uint32 round_id
string label                         # CIRCLE | SQUARE | TRIANGLE | STAR | ZIGZAG | UNKNOWN
float32 confidence                   # 0..1
geometry_msgs/PoseStamped pose       # pattern centre on the table plane (frame = "table")