# The executing Nav2 goal. Zero means unbound and is ineligible for F.
uint8[16] goal_id
uint64 epoch
uint64 generation
geometry_msgs/PoseStamped pose
geometry_msgs/TwistStamped command
