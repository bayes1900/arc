#pragma once

namespace arc {

namespace mpc_layout {

constexpr int EE_POS_REF = 0;
constexpr int EE_QUAT_REF = 3;
constexpr int EE_VEL_REF = 7;
constexpr int JOINT_REF = 10;
constexpr int BASE_POS_REF = 14;
constexpr int BASE_VEL_REF = 17;
constexpr int BASE_QUAT_REF = 20;
constexpr int BASE_OMEGA_REF = 24;
constexpr int MASS = 27;
constexpr int COM = 28;
constexpr int INERTIA = 31;
constexpr int GRAVITY = 40;
constexpr int JOINT_KP = 43;
constexpr int JOINT_KD = 47;
constexpr int FDP_W = 51;
constexpr int TAU_DP_B = 54;
constexpr int ARM_TORQUE_EXT = 57;
constexpr int ACTUATOR_TIME_CONSTANT = 60;
constexpr int COM_JACOBIAN = 61;
constexpr int U_PREV = 73;

constexpr int UNDERACT_NX = 31;
constexpr int UNDERACT_NU = 8;
constexpr int UNDERACT_NP = 81;
constexpr int FULLYACT_NX = 33;
constexpr int FULLYACT_NU = 10;
constexpr int FULLYACT_NP = 83;

constexpr int STATE_POS = 0;
constexpr int STATE_VEL = 3;
constexpr int STATE_QUAT = 6;
constexpr int STATE_OMEGA = 10;
constexpr int STATE_JOINT = 13;
constexpr int STATE_JOINT_VEL = 17;
constexpr int STATE_FDS = 21;
constexpr int STATE_TDS = 24;
constexpr int STATE_ACTUATOR = 27;

} // namespace mpc_layout

} // arc
