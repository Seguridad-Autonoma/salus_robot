uint8 REQUESTED=1
uint8 FINISHED=2
uint8 ADOPTED=3
builtin_interfaces/Time stamp
builtin_interfaces/Time request_stamp
std_msgs/Header path_header
uint8 phase
bool succeeded
geometry_msgs/PoseStamped[] goals
# An explicit starting pose is supplied by route entry previews.
bool use_start
geometry_msgs/PoseStamped start
