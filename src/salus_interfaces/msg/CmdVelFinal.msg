uint8 SOURCE_UNKNOWN=0
uint8 SOURCE_AUTO=1
uint8 SOURCE_MANUAL=2
uint8 SOURCE_SAFETY=3
# Only for a clearance replan. Zero Twist and 100 percent brake are mandatory.
uint8 SOURCE_PATH_BRAKE=4
geometry_msgs/Twist twist
uint8 brake_pct
uint8 source
