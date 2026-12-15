/**
 * @file dji_motor.h
 * @author neozng
 * @brief DJI/P630实例、转子反馈与速度控制接口。
 * @version 0.2
 * @date 2022-11-01
 *
 * @note 当前速度/电流平滑沿用已有系数，实物增益和限制集中在config/。
 *       初始化保持停止，不执行自动校零或参考车参数复制。

 * @copyright Copyright (c) 2022 HNU YueLu EC all rights reserved
 *
 * @details
 * 当前主动使用M3508/P630；SetRef速度单位是转子deg/s，Shoot的RPM在应用层乘6。
 * 实例初始化保持停止，零位/实物参数不能从参考机器复制，不会自动执行机械校准。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */

#ifndef DJI_MOTOR_H
#define DJI_MOTOR_H

#include "bsp_can.h"    //	CAN 通信底层封装
#include "controller.h"    //PID 等控制器定义
#include "motor_def.h"  //电机类型、闭环类型、反馈类型等定义
#include "stdint.h"     //标准整数类型定义
#include "daemon.h"     //设备在线状态监测

#define DJI_MOTOR_CNT 12
#define DJI_M3508_MAX_CURRENT_COMMAND 16384U

/* 滤波系数设置为1的时候即关闭滤波 */
#define SPEED_SMOOTH_COEF 0.85f      // 速度反馈平滑系数，最好大于0.85
#define CURRENT_SMOOTH_COEF 0.9f     // 电流反馈平滑系数，必须大于0.9
#define ECD_ANGLE_COEF_DJI 0.043945f // (360/8192),将编码器值转化为角度制

/* DJI电机CAN反馈信息*/
typedef struct
{
    uint16_t last_ecd;        // 上一次读取的编码器值
    uint16_t ecd;             // 当前编码器读数，0-8191,刻度总共有8192格
    float angle_single_round; // 单圈角度
    float speed_aps;          // 角速度,单位为:度/秒
    int16_t real_current;     // 实际电流
    int16_t temperature;      // 摄氏温度；P630 为电机和电调温度中的较高者，可为负值

    float total_angle;   // 总角度,注意方向
    int32_t total_round; // 总圈数,注意方向
} DJI_Motor_Measure_s;

/**
 * @brief DJI intelligent motor typedef
 *
 */
typedef struct
{
    DJI_Motor_Measure_s measure;            // 电机测量值（位置、速度、电流、温度）
    Motor_Control_Setting_s motor_settings; // 电机设置（方向、反馈来源、闭环类型）
    Motor_Controller_s motor_controller;    // 电机控制器（PID 控制器及相关运行状态）

    CANInstance *motor_can_instance; // 电机CAN实例，关联底层通信对象
    // 分组发送设置
    uint8_t sender_group;
    uint8_t message_num;

    Motor_Type_e motor_type;        // 电机类型
    Motor_Working_Type_e stop_flag; // 启停标志

    DaemonInstance* daemon;
    uint32_t feed_cnt;
    float dt;

    uint16_t current_command_limit;     //电流指令上限
    uint32_t feedback_timeout_ms;      //反馈数据期限
    uint32_t command_timeout_ms;        //指令数据期限
    volatile uint32_t last_feedback_ms;
    uint32_t last_command_ms;
    volatile uint8_t feedback_seen;
    volatile uint8_t drive_fault;
    volatile uint8_t speed_pid_restart;
    uint8_t p630_feedback;
    uint8_t group_interlock; // 四轮底盘同组停止，其余速度电机逐槽保护。
    volatile uint8_t esc_fault_code;
    uint32_t bus_off_epoch;
} DJIMotorInstance;

/**
 * @brief 调用此函数注册一个DJI智能电机,需要传递较多的初始化参数,请在application初始化的时候调用此函数
 *        推荐传参时像标准库一样构造initStructure然后传入此函数.
 *        recommend: type xxxinitStructure = {.member1=xx,
 *                                            .member2=xx,
 *                                             ....};
 *        请注意不要在一条总线上挂载过多的电机(超过6个),若一定要这么做,请降低每个电机的反馈频率(设为500Hz),
 *        并减小DJIMotorControl()任务的运行频率.
 *
 * @attention M3508和M2006的反馈报文都是0x200+id,而GM6020的反馈是0x204+id,请注意前两者和后者的id不要冲突.
 *            如果产生冲突,在初始化电机的时候会进入IDcrash_Handler(),可以通过debug来判断是否出现冲突.
 *
 * @param config 电机初始化结构体,包含了电机控制设置,电机PID参数设置,电机类型以及电机挂载的CAN设置
 *
 * @return DJIMotorInstance*
 */
DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config);

/* 建立受保护速度轮实例，初态停止；含反馈/命令期限与电流计数限幅。 */
DJIMotorInstance *DJIMotorInitWheel(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms);
/* P630协议在兼容字段之外提供D7电调故障码，须走对应反馈适配。 */
DJIMotorInstance *DJIMotorInitP630Wheel(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms);
/* P630独立速度实例，ID1..8；SetRef用转子deg/s，同组按槽独立停止。 */
DJIMotorInstance *DJIMotorInitP630Speed(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms);
/* 只登记P630接收过滤器，不加入控制任务或电流发送组。 */
DJIMotorInstance *DJIMotorInitP630Feedback(CAN_Init_Config_s config, uint32_t timeout_ms);
/* 反馈在线要求新鲜有效，P630还要求电调故障为零；不代表应用已使能。 */
uint8_t DJIMotorFeedbackOnline(const DJIMotorInstance *motor);

/* 读取并消费驱动故障事件；调用方屏蔽中断后由应用保存锁存，不能自动恢复运动。 */
uint8_t DJIMotorTakeDriveFault(DJIMotorInstance *motor);

/**
 * @brief 被application层的应用调用,给电机设定参考值.
 *        对于应用,可以将电机视为传递函数为1的设备,不需要关心底层的闭环
 *
 * @param motor 要设置的电机
 * @param ref 设定参考值
 */
void DJIMotorSetRef(DJIMotorInstance *motor, float ref);

/**
 * @brief 切换反馈的目标来源,如将角速度和角度的来源换为IMU(小陀螺模式常用)
 *
 * @param motor 要切换反馈数据来源的电机
 * @param loop  要切换反馈数据来源的控制闭环
 * @param type  目标反馈模式
 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type);

/**
 * @brief 该函数被motor_task调用运行在rtos上,motor_stask内通过osDelay()确定控制频率
 */
void DJIMotorControl();
void DJIMotorEmergencyStop(void);

/**
 * @brief 停止电机,注意不是将设定值设为零,而是直接给电机发送的电流值置零
 *
 */
void DJIMotorStop(DJIMotorInstance *motor);

/**
 * @brief 启动电机,此时电机会响应设定值
 *        初始化时不需要此函数,因为stop_flag的默认值为0
 *
 */
void DJIMotorEnable(DJIMotorInstance *motor);

/**
 * @brief 修改电机闭环目标(外层闭环)
 *
 * @param motor  要修改的电机实例指针
 * @param outer_loop 外层闭环类型
 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop);

#endif // !DJI_MOTOR_H
