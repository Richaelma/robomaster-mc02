#pragma once
// Synthetic protocol vectors only. These are not parameters for the physical robot.
#define MC02_YAW_CAN_ID 7u
#define MC02_PITCH_CAN_ID 8u
#define MC02_YAW_MASTER_ID 0x123u
#define MC02_PITCH_MASTER_ID 0x124u
#define DM_TEST_POSITION_LIMIT_RAD 12.0f
#define DM_TEST_VELOCITY_LIMIT_RAD_S 24.0f
#define DM_TEST_TORQUE_SCALE_NM 8.0f
#define DM_TEST_TORQUE_LIMIT_NM 2.0f
#define DM_TEST_FEEDBACK_TIMEOUT_MS 20u
#define DM_TEST_COMMAND_TIMEOUT_MS 30u
#define DM_TEST_CONTROL_PERIOD_MS 2u
