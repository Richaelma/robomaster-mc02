#ifndef REFEREE_TASK_H
#define REFEREE_TASK_H

#include "gimbal.h"
#include "referee_protocol.h"
#include "shoot.h"

// 跃鹿旧赛季 UI 的数据模型，默认不构建。2027 数据不得直接拷入这些结构。
#pragma pack(push, 1)
typedef struct
{
    uint8_t Robot_Color;
    uint16_t Robot_ID;
    uint16_t Cilent_ID;
    uint16_t Receiver_Robot_ID;
} referee_id_t;

typedef struct
{
    referee_id_t referee_id;
    xFrameHeader FrameHeader;
    uint16_t CmdID;
    ext_game_state_t GameState;
    ext_game_result_t GameResult;
    ext_game_robot_HP_t GameRobotHP;
    ext_event_data_t EventData;
    ext_supply_projectile_action_t SupplyProjectileAction;
    ext_game_robot_state_t GameRobotState;
    ext_power_heat_data_t PowerHeatData;
    ext_game_robot_pos_t GameRobotPos;
    ext_buff_musk_t BuffMusk;
    aerial_robot_energy_t AerialRobotEnergy;
    ext_robot_hurt_t RobotHurt;
    ext_shoot_data_t ShootData;
    Communicate_ReceiveData_t ReceiveData;
    uint8_t init_flag;
} referee_info_t;

typedef enum
{
    LEGACY_CHASSIS_ZERO_FORCE = 0,
    LEGACY_CHASSIS_ROTATE,
    LEGACY_CHASSIS_NO_FOLLOW,
    LEGACY_CHASSIS_FOLLOW_GIMBAL_YAW,
} LegacyChassisMode;

typedef struct
{
    uint32_t chassis_flag : 1;
    uint32_t gimbal_flag : 1;
    uint32_t shoot_flag : 1;
    uint32_t lid_flag : 1;
    uint32_t friction_flag : 1;
    uint32_t Power_flag : 1;
} Referee_Interactive_Flag_t;

typedef struct
{
    float chassis_power_mx;
} Chassis_Power_Data_s;

typedef struct
{
    Referee_Interactive_Flag_t Referee_Interactive_Flag;
    LegacyChassisMode chassis_mode;
    gimbal_mode_e gimbal_mode;
    shoot_mode_e shoot_mode;
    friction_mode_e friction_mode;
    lid_mode_e lid_mode;
    Chassis_Power_Data_s Chassis_Power_Data;
    LegacyChassisMode chassis_last_mode;
    gimbal_mode_e gimbal_last_mode;
    shoot_mode_e shoot_last_mode;
    friction_mode_e friction_last_mode;
    lid_mode_e lid_last_mode;
    Chassis_Power_Data_s Chassis_last_Power_Data;
} Referee_Interactive_info_t;
#pragma pack(pop)

// 旧 UI 仅接受适配后的数据和发送函数，由引用方负责协议、发送缓存与节流。
typedef void (*LegacyRefereeSend)(const uint8_t *frame, uint16_t length);
extern uint8_t UI_Seq;

void UITaskInit(referee_info_t *referee_info, Referee_Interactive_info_t *ui_data,
                LegacyRefereeSend send);
void RefereeLegacySend(const uint8_t *frame, uint16_t length);
void MyUIInit(void);
void UITask(void);

#endif // REFEREE_TASK_H
