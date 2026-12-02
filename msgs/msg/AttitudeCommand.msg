std_msgs/Header header
geometry_msgs/Quaternion orientation
geometry_msgs/Vector3 torque
float64 thrust
float64[4] arm_joint
float64 gripper
uint8 mode

uint8 MODE_NORMALIZED_THRUST = 0
uint8 MODE_NEWTON_THRUST = 1
uint8 MODE_EMERGENCY = 2
uint8 MODE_DIRECT_TORQUE = 3
