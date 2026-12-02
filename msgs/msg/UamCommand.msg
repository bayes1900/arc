std_msgs/Header header
geometry_msgs/Vector3 force
geometry_msgs/Vector3 torque
float64[4] arm_joint
float64 gripper
uint8 mode

uint8 MODE_SIM_WRENCH = 0
uint8 MODE_PX4_ATTITUDE = 1
uint8 MODE_EMERGENCY = 2
