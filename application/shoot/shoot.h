#ifndef SHOOT_H
#define SHOOT_H

#include <stdint.h>

// 发射模块禁用骨架。当前只提供隔离和设备监听状态。
typedef enum { SHOOT_OFF = 0, SHOOT_ON } shoot_mode_e;
typedef enum { FRICTION_OFF = 0, FRICTION_ON } friction_mode_e;
typedef enum { LID_OPEN = 0, LID_CLOSE } lid_mode_e;
typedef enum
{
    LOAD_STOP = 0,
    LOAD_REVERSE,
    LOAD_1_BULLET,
    LOAD_3_BULLET,
    LOAD_BURSTFIRE,
} loader_mode_e;

typedef enum
{
    BULLET_SPEED_NONE = 0,
    BIG_AMU_10 = 10,
    SMALL_AMU_15 = 15,
    BIG_AMU_16 = 16,
    SMALL_AMU_18 = 18,
    SMALL_AMU_30 = 30,
} Bullet_Speed_e;

#pragma pack(push, 1)
typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed;
    uint8_t rest_heat;
    float shoot_rate;
} Shoot_Ctrl_Cmd_s;

typedef struct
{
    uint8_t isolated;
    uint8_t motors_online_mask;
} Shoot_Upload_Data_s;
#pragma pack(pop)

void ShootInit(void);
void ShootTask(void);
const Shoot_Upload_Data_s *ShootReadFeedback(void);

#endif // SHOOT_H
