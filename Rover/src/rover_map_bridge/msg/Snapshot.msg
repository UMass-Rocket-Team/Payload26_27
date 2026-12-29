# One complete update. Invalid messages revoke a previous generation.
uint64 epoch
uint64 generation
bool valid
builtin_interfaces/Time update_stamp
builtin_interfaces/Time observation_stamp
geometry_msgs/PoseStamped pose
string base_frame
geometry_msgs/Point[] padded_footprint
uint32 width
uint32 height
float64 resolution
float64 origin_x
float64 origin_y
uint8[] cells
