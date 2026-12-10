# Controller evidence for the terminal of the adopted plan, in map.
uint8 PLAN_ADOPTED=1
uint8 ARRIVAL_CONFIRMED=2

std_msgs/Header header
uint8 kind
builtin_interfaces/Time plan_stamp
geometry_msgs/Point waypoint
geometry_msgs/Point position
