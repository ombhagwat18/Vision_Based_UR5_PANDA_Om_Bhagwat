# Sent by the coordinator to the Panda drawer on /pattern_request.
# All lengths are metres and are expressed in the "table" frame
# (origin = centre of the drawing area, z up).
uint32 round_id
string label          # CIRCLE | SQUARE | TRIANGLE | STAR | ZIGZAG
float32 size          # characteristic size of the pattern (see panda_drawer README)
float32 center_x
float32 center_y
float32 rotation_deg  # counter-clockwise rotation about the table z axis