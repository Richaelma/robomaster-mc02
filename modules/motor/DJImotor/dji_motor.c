/**
 * @file dji_motor.c
 * @brief 保留跃鹿DJI接口，适配P630反馈与受保护速度控制。
 * @details
 * 底盘四轮同组联锁，摩擦轮逐槽独立启停；控制实例和只收实例均为静态存储。
 * P630依据NJUPT 630固定提交9178e8f的app_custom_can_dji.c研究协议，未移植GPL实现。
 * 反馈转子RPM转换deg/s，MCU速度PID输出电流计数；CAN字段和许可记录见.Doc/UPSTREAM_REFERENCES.md。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#include "dji_motor.h"
#include "general_def.h"
#include "bsp_dwt.h"
#include "bsp_log.h"
#include <math.h>
#include "motor_manager.h"
#include "safety.h"
#include "../../../config/motor_config.h"

static uint8_t idx = 0; // register idx,是该文件的全局电机索引,在注册时使用
/* 主动和只收实例分别保存在静态池，登记后地址稳定，运行期不分配内存。 */

/*静态内存分配*/
static DJIMotorInstance motor_storage[DJI_MOTOR_CNT]; //主动电机实例存储区
static DJIMotorInstance feedback_storage[DJI_MOTOR_CNT]; //独立反馈实例存储区
static uint8_t feedback_count; //反馈实例计数
static DJIMotorInstance *dji_motor_instance[DJI_MOTOR_CNT] = {NULL}; // 会在control任务中遍历该指针数组进行pid计算


#ifdef FDCAN
static CANInstance sender_assignment[9] = {
    [0] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [1] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [2] = {.can_handle = &hfdcan1, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [3] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [4] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [5] = {.can_handle = &hfdcan2, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [6] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x1ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [7] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x200, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
    [8] = {.can_handle = &hfdcan3, .txconf.Identifier = 0x2ff, .txconf.IdType = FDCAN_STANDARD_ID, .txconf.TxFrameType = FDCAN_DATA_FRAME, .txconf.DataLength = FDCAN_DLC_BYTES_8, .txconf.FDFormat = FDCAN_CLASSIC_CAN,.txconf.BitRateSwitch = FDCAN_BRS_OFF, .tx_buff = {0}},
};

#else

/**
 * @brief 由于DJI电机发送以四个一组的形式进行,故对其进行特殊处理,用6个(2can*3group)can_instance专门负责发送
 *        该变量将在 DJIMotorControl() 中使用,分组在 MotorSenderGrouping()中进行
 *
 * @note  因为只用于发送,所以不需要在bsp_can中注册
 *
 * C610(m2006)/C620(m3508):0x1ff,0x200;
 * GM6020:0x1ff,0x2ff
 * 反馈(rx_id): GM6020: 0x204+id ; C610/C620: 0x200+id
 * can1: [0]:0x1FF,[1]:0x200,[2]:0x2FF
 * can2: [3]:0x1FF,[4]:0x200,[5]:0x2FF
 */
static CANInstance sender_assignment[6] = {
    [0] = {.can_handle = &hcan1, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [1] = {.can_handle = &hcan1, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [2] = {.can_handle = &hcan1, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [3] = {.can_handle = &hcan2, .txconf.StdId = 0x1ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [4] = {.can_handle = &hcan2, .txconf.StdId = 0x200, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
    [5] = {.can_handle = &hcan2, .txconf.StdId = 0x2ff, .txconf.IDE = CAN_ID_STD, .txconf.RTR = CAN_RTR_DATA, .txconf.DLC = 0x08, .tx_buff = {0}},
};

#endif




/**
 * @brief 与发送组一一对应的启用标志，确认是否有主动电机登记,防止发送空帧,此变量将在DJIMotorControl()使用
 *        flag的初始化在 MotorSenderGrouping()中进行
 */
static uint8_t sender_enable_flag[9] = {0};

/**
 * @brief 按总线、类型和节点ID计算反馈ID及四槽电流发送组。
 *        并对电机进行分组以便处理多电机控制命令
 * @note P630/M3508 ID1..4→0x200，5..8→0x1FF，RX=0x200+ID；组内槽为(ID-1)%4。
 */
static bool MotorSenderGrouping(DJIMotorInstance *motor, CAN_Init_Config_s *config)
{
    if (config->tx_id < 1 || config->tx_id > 8 ||
        (motor->motor_type != M3508 && motor->motor_type != M2006 && motor->motor_type != GM6020) ||
        (motor->motor_type == GM6020 && config->tx_id > 7))
        return false;
    const uint8_t id = config->tx_id - 1;
    const uint8_t bus_offset = config->can_handle == &hcan1 ? 0 :
                               config->can_handle == &hcan2 ? 3 : 6;
    config->rx_id = (motor->motor_type == GM6020 ? 0x204u : 0x200u) + config->tx_id;
    motor->message_num = id % 4;
    motor->sender_group = bus_offset + (motor->motor_type == GM6020 ? (id < 4 ? 0 : 2) : (id < 4 ? 1 : 0));
    for (uint8_t i = 0; i < idx; ++i)
        if (dji_motor_instance[i]->motor_can_instance->can_handle == config->can_handle &&
            dji_motor_instance[i]->motor_can_instance->rx_id == config->rx_id)
            return false;
    return true;
}

/**
 * @todo  是否可以简化多圈角度的计算？
 * @brief 在CAN中断解析P630/M3508反馈，滤波并发布MotorManager。
 *
 * @param _instance 收到数据的instance,通过遍历与所有电机进行对比以选择正确的实例
 * @note P630依据9178e8f：D0..1 U16角度8192格，D2..3 S16机械RPM，D4..5 S16电流计数，均大端；
 * D6 S8为电机/电调较高温度°C，D7故障码。电流20/16384 A每计数，位置有效还需编码器确认。
 */
/**
 * @brief CAN 中断解析电机反馈数据
 *
 *        ┌────────────────────────────┐
 *        │      CAN 接收电调反馈      │
 *        └─────────────┬──────────────┘
 *                      ↓
 *        ┌────────────────────────────┐
 *        │    DecodeDJIMotor 回调     │
 *        └─────────────┬──────────────┘
 *                      ↓
 *        ┌────────────────────────────┐
 *        │      查找对应电机实例      │
 *        └─────────────┬──────────────┘
 *                      ↓
 *        ┌────────────────────────────┐
 *        │      解析并更新测量值      │
 *        └─────────────┬──────────────┘
 *                      ↓
 *        ┌────────────────────────────┐
 *        │      速度与电流滤波        │
 *        └─────────────┬──────────────┘
 *                      ↓
 *        ┌────────────────────────────┐
 *        │      更新在线及故障状态    │
 *        └─────────────┬──────────────┘
 *                      ↓
 *        ┌────────────────────────────┐
 *        │   向 MotorManager 发布反馈 │
 *        └────────────────────────────┘
 */

static void DecodeDJIMotor(CANInstance *_instance)
{
    // 这里对can instance的id进行了强制转换,从而获得电机的instance实例地址
    // _instance指针指向的id是对应电机instance的地址,通过强制转换为电机instance的指针,再通过->运算符访问电机的成员motor_measure,最后取地址获得指针
    uint8_t *rxbuff = _instance->rx_buff;
    DJIMotorInstance *motor = (DJIMotorInstance *)_instance->id;
    DJI_Motor_Measure_s *measure = &motor->measure; // measure要多次使用,保存指针减小访存开销

    if (motor->feedback_timeout_ms != 0 && (_instance->rx_len != 8 || rxbuff[0] >= 32U))
        return;

    if (motor->daemon != NULL)
        DaemonReload(motor->daemon);
    motor->dt = DWT_GetDeltaT(&motor->feed_cnt);

    // 解析数据并对电流和速度进行滤波,电机的反馈报文具体格式见电机说明手册
    measure->last_ecd = measure->ecd;
    measure->ecd = ((uint16_t)rxbuff[0]) << 8 | rxbuff[1];
    if (!motor->feedback_seen)
        measure->last_ecd = measure->ecd;
    measure->angle_single_round = ECD_ANGLE_COEF_DJI * (float)measure->ecd;
    measure->speed_aps = (1.0f - SPEED_SMOOTH_COEF) * measure->speed_aps +
                         RPM_2_ANGLE_PER_SEC * SPEED_SMOOTH_COEF * (float)((int16_t)(rxbuff[2] << 8 | rxbuff[3]));
    measure->real_current = (1.0f - CURRENT_SMOOTH_COEF) * measure->real_current +
                            CURRENT_SMOOTH_COEF * (float)((int16_t)(rxbuff[4] << 8 | rxbuff[5]));
    measure->temperature = rxbuff[6];
    if (motor->p630_feedback && measure->temperature >= 128)
        measure->temperature -= 256;

    // 多圈角度计算,前提是假设两次采样间电机转过的角度小于180°,自己画个图就清楚计算过程了
    if (measure->ecd - measure->last_ecd > 4096)
        measure->total_round--;
    else if (measure->ecd - measure->last_ecd < -4096)
        measure->total_round++;
    measure->total_angle = measure->total_round * 360 + measure->angle_single_round;
    if (motor->feedback_timeout_ms != 0)
    {
        const uint32_t now = HAL_GetTick();
        if (motor->feedback_seen && (uint32_t)(now - motor->last_feedback_ms) >= motor->feedback_timeout_ms)
            motor->drive_fault = 1U;
        if (motor->p630_feedback)
        {
            motor->esc_fault_code = rxbuff[7];
            if (motor->esc_fault_code != 0)
                motor->drive_fault = 1U;
        }
        motor->last_feedback_ms = now;
        motor->feedback_seen = 1U;
    }
    motor->last_feedback_ms = HAL_GetTick();
    motor->feedback_seen = 1U;
    if (motor->p630_feedback)
    {
        MotorFeedback feedback = {
            .timestamp_ms = motor->last_feedback_ms,
            .valid = MOTOR_VALID_VELOCITY | MOTOR_VALID_CURRENT | MOTOR_VALID_TEMPERATURE | MOTOR_VALID_FAULT,
            .velocity_rad_s = measure->speed_aps * 0.01745329252f,
            .current_a = measure->real_current * (20.0f / 16384.0f),
            .current_kind = MOTOR_CURRENT_TORQUE,
            .temperature_c = measure->temperature,
            .fault_code = motor->esc_fault_code,
        };
#if MC02_P630_ENCODER_CONFIRMED
        feedback.position_rad = measure->total_angle * 0.01745329252f;
        feedback.valid |= MOTOR_VALID_POSITION;
#endif
        memcpy(feedback.raw, rxbuff, sizeof(feedback.raw));
        const uint8_t bus = _instance->can_handle == &hcan1 ? 1 : _instance->can_handle == &hcan2 ? 2 : 3;
        MotorManagerPublish(bus, _instance->rx_id, &feedback);
    }
}

static void DJIMotorLostCallback(void *motor_ptr)
{
    DJIMotorInstance *motor = (DJIMotorInstance *)motor_ptr;
    LOGWARNING("[dji_motor] Motor lost, can bus [%d] , id [%d]",
               motor->motor_can_instance->can_handle == &hcan1 ? 1 : 2,
               motor->motor_can_instance->tx_id);
    (void)motor;
}





// 电机初始化,返回一个电机实例
/**
 * @brief 从静态池登记DJI主动实例与接收回调，初态停止。
 * @note 启动期调用；CANInstance.id关联该电机，发送组只用于TX无需额外注册RX。
 */
static DJIMotorInstance *InitMotor(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms, uint8_t p630_feedback, uint8_t group_interlock)
{
    if (idx >= DJI_MOTOR_CNT)
        return NULL;
    DJIMotorInstance *instance = &motor_storage[idx];
    memset(instance, 0, sizeof(DJIMotorInstance));

    // motor basic setting 电机基本设置
    instance->motor_type = config->motor_type;                         // 6020 or 2006 or 3508
    instance->motor_settings = config->controller_setting_init_config; // 正反转,闭环类型等
    instance->current_command_limit = current_limit;
    instance->feedback_timeout_ms = feedback_timeout_ms;
    instance->command_timeout_ms = command_timeout_ms;
    instance->p630_feedback = p630_feedback;
    instance->group_interlock = group_interlock;

    // motor controller init 电机控制器初始化
    PIDInit(&instance->motor_controller.current_PID, &config->controller_param_init_config.current_PID);
    PIDInit(&instance->motor_controller.speed_PID, &config->controller_param_init_config.speed_PID);
    PIDInit(&instance->motor_controller.angle_PID, &config->controller_param_init_config.angle_PID);
    instance->motor_controller.other_angle_feedback_ptr = config->controller_param_init_config.other_angle_feedback_ptr;
    instance->motor_controller.other_speed_feedback_ptr = config->controller_param_init_config.other_speed_feedback_ptr;
    instance->motor_controller.current_feedforward_ptr = config->controller_param_init_config.current_feedforward_ptr;
    instance->motor_controller.speed_feedforward_ptr = config->controller_param_init_config.speed_feedforward_ptr;
    // 后续增加电机前馈控制器(速度和电流)

    // 电机分组,因为至多4个电机可以共用一帧CAN控制报文
    if (!MotorSenderGrouping(instance, &config->can_init_config))
        return NULL;

    // 注册电机到CAN总线
    config->can_init_config.can_module_callback = DecodeDJIMotor; // set callback
    config->can_init_config.id = instance;                        // set id,eq to address(it is identity)
    instance->motor_can_instance = CANRegister(&config->can_init_config);
    if (instance->motor_can_instance == NULL)
        return NULL;
    sender_enable_flag[instance->sender_group] = 1U;

    // 注册守护线程
    Daemon_Init_Config_s daemon_config = {
        .callback = DJIMotorLostCallback,
        .owner_id = instance,
        .reload_count = 2, // 20ms未收到数据则丢失
    };
    instance->daemon = DaemonRegister(&daemon_config);

    DJIMotorStop(instance);
    dji_motor_instance[idx++] = instance;
    return instance;
}

DJIMotorInstance *DJIMotorInit(Motor_Init_Config_s *config)
{
    return InitMotor(config, 0, 0, 0, 0, 0);
}

/**
 * @brief 建立带反馈/命令期限与电流上限的M3508速度实例。
 * @note 底盘group_interlock=1，摩擦轮=0；PID输入deg/s，输出有符号电流原始计数。
 */
static DJIMotorInstance *InitProtectedSpeedMotor(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms, uint8_t p630_feedback, uint8_t group_interlock)
{
    if (idx >= DJI_MOTOR_CNT || config->motor_type != M3508 ||
        config->can_init_config.tx_id < 1 ||
        config->can_init_config.tx_id > (group_interlock ? 4U : 8U) || current_limit == 0 ||
        current_limit > DJI_M3508_MAX_CURRENT_COMMAND || feedback_timeout_ms == 0 || command_timeout_ms == 0)
        return NULL;
    return InitMotor(config, current_limit, feedback_timeout_ms, command_timeout_ms,
                     p630_feedback, group_interlock);
}

DJIMotorInstance *DJIMotorInitWheel(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms)
{
    return InitProtectedSpeedMotor(config, current_limit, feedback_timeout_ms, command_timeout_ms, 0, 1);
}

/**
 * @brief 登记P630底盘轮，保留四轮同组联锁。
 * @note ChassisInit一次调用，实物参数已由应用校验；反馈故障字节按P630解释。
 */
DJIMotorInstance *DJIMotorInitP630Wheel(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms)
{
    return InitProtectedSpeedMotor(config, current_limit, feedback_timeout_ms, command_timeout_ms, 1, 1);
}

/**
 * @brief 登记P630独立速度实例，停止只清自身槽位。
 * @note ShootInit调用；允许ID1..8，不把单路摩擦轮停止扩大为整组停止。
 */
DJIMotorInstance *DJIMotorInitP630Speed(
    Motor_Init_Config_s *config, uint16_t current_limit, uint32_t feedback_timeout_ms,
    uint32_t command_timeout_ms)
{
    return InitProtectedSpeedMotor(config, current_limit, feedback_timeout_ms, command_timeout_ms, 1, 0);
}

/**
 * @brief 只登记P630接收实例，不加入控制或电流发送表。
 * @note 只收构建启动期调用；适用于逐ID核对，不能视为主动控制已配置。
 */
DJIMotorInstance *DJIMotorInitP630Feedback(CAN_Init_Config_s config, uint32_t timeout_ms)
{
    if (feedback_count >= DJI_MOTOR_CNT || timeout_ms == 0)
        return NULL;
    DJIMotorInstance *motor = &feedback_storage[feedback_count];

    motor->motor_type = M3508;
    motor->feedback_timeout_ms = timeout_ms;
    motor->p630_feedback = 1U;
    motor->stop_flag = MOTOR_STOP;
    config.can_module_callback = DecodeDJIMotor;
    config.id = motor;
    // 只登记反馈过滤器，不登记 DJIMotorControl 的电机和发送组。
    motor->motor_can_instance = CANRegister(&config);
    if (motor->motor_can_instance == NULL)
        return NULL;
    ++feedback_count;
    return motor;
}

uint8_t DJIMotorFeedbackOnline(const DJIMotorInstance *motor)
{
    if (!motor->feedback_seen || motor->esc_fault_code != 0)
        return 0;
    const uint32_t last_feedback_ms = motor->last_feedback_ms;
    return (uint32_t)(HAL_GetTick() - last_feedback_ms) < motor->feedback_timeout_ms;
}

static void ObserveBusFault(DJIMotorInstance *motor)
{
#ifdef FDCAN
    const unsigned bus = motor->motor_can_instance->can_handle == &hcan1 ? 0 :
                          motor->motor_can_instance->can_handle == &hcan2 ? 1 : 2;
    const uint32_t epoch = mc02_can_diagnostics[bus].bus_off_events;
    if (epoch != motor->bus_off_epoch || mc02_can_diagnostics[bus].bus_off)
        motor->drive_fault = 1;
    motor->bus_off_epoch = epoch;
#else
    (void)motor;
#endif
}

uint8_t DJIMotorTakeDriveFault(DJIMotorInstance *motor)
{
    ObserveBusFault(motor);
    const uint8_t fault = motor->drive_fault;
    motor->drive_fault = 0;
    return fault;
}

/* 电流只能通过电机自带传感器监测,后续考虑加入力矩传感器应变片等 */
void DJIMotorChangeFeed(DJIMotorInstance *motor, Closeloop_Type_e loop, Feedback_Source_e type)
{
    if (loop == ANGLE_LOOP)
        motor->motor_settings.angle_feedback_source = type;
    else if (loop == SPEED_LOOP)
        motor->motor_settings.speed_feedback_source = type;
    else
        LOGERROR("[dji_motor] loop type error, check memory access and func param"); // 检查是否传入了正确的LOOP类型,或发生了指针越界
}

void DJIMotorStop(DJIMotorInstance *motor)
{
    motor->stop_flag = MOTOR_STOP;
}

void DJIMotorEnable(DJIMotorInstance *motor)
{
    // 由电机任务清理速度环，应用层只标记重新使能事件。
    if (motor->feedback_timeout_ms != 0 && motor->stop_flag == MOTOR_STOP)
        motor->speed_pid_restart = 1U;
    motor->stop_flag = MOTOR_ENALBED;
}

/* 修改电机的实际闭环对象 */
void DJIMotorOuterLoop(DJIMotorInstance *motor, Closeloop_Type_e outer_loop)
{
    motor->motor_settings.outer_loop_type = outer_loop;
}

// 设置参考值
void DJIMotorSetRef(DJIMotorInstance *motor, float ref)
{
    motor->motor_controller.pid_ref = ref;
    if (motor->command_timeout_ms != 0)
        motor->last_command_ms = HAL_GetTick();
}

static uint8_t WheelIsInhibited(DJIMotorInstance *motor)
{
    ObserveBusFault(motor);
    if (motor->stop_flag == MOTOR_STOP || !SafetySystemReady())
        return 1U;
    const uint32_t last_command_ms = motor->last_command_ms;
    if (!DJIMotorFeedbackOnline(motor) ||
        (uint32_t)(HAL_GetTick() - last_command_ms) >= motor->command_timeout_ms)
        motor->drive_fault = 1U;
    return motor->drive_fault;
}

/**
 * @brief 入队前复核停止、反馈、命令、总线和重新使能状态。
 * @note Motor任务；校验到CANTransmit(timeout0)保持短临界区，四轮归零整组、摩擦轮按槽清零。
 */
static void QueueWheelGroup(uint8_t group)
{
    CANInstance *sender = &sender_assignment[group];
    uint8_t inhibited = 0U;
    uint16_t stopped_motors = 0;
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();

    // A task can stop the wheels, or feedback can expire, while the frame is being prepared.
    for (size_t i = 0; i < idx; ++i)
    {
        DJIMotorInstance *motor = dji_motor_instance[i];
        if (motor->sender_group == group && motor->feedback_timeout_ms != 0 &&
            (WheelIsInhibited(motor) || motor->speed_pid_restart))
        {
            if (motor->group_interlock)
            {
                memset(sender->tx_buff, 0, sizeof(sender->tx_buff));
                inhibited = 1U;
                break;
            }
            memset(sender->tx_buff + 2 * motor->message_num, 0, sizeof(uint16_t));
            stopped_motors |= 1U << i;
        }
    }

    const uint8_t queued = CANTransmit(sender, 0.0f);
    if (!queued)
    {
        for (size_t i = 0; i < idx; ++i)
        {
            DJIMotorInstance *motor = dji_motor_instance[i];
            if (motor->sender_group == group && motor->feedback_timeout_ms != 0)
                motor->drive_fault = 1U;
        }
    }
    __set_PRIMASK(interrupt_mask);

    // 组帧期间发生停机或发送失败时，清掉对应速度环已积累的状态。
    if (inhibited || !queued || stopped_motors)
    {
        for (size_t i = 0; i < idx; ++i)
        {
            DJIMotorInstance *motor = dji_motor_instance[i];
            if (motor->sender_group == group && motor->feedback_timeout_ms != 0 &&
                (inhibited || !queued || (stopped_motors & (1U << i))) &&
                motor->motor_controller.speed_PID.HasHistory)
                PIDReset(&motor->motor_controller.speed_PID);
        }
    }
}

// 为所有电机实例计算三环PID,发送控制报文
/**
 * @brief 执行当前实例闭环并打包各启用组的电流帧。
 * @note Motor任务目标1 ms；每槽两个字节S16大端，应用方向先作用于参考；P630在电调内闭电流环。
 */
void DJIMotorControl()
{
    // 直接保存一次指针引用从而减小访存的开销,同样可以提高可读性
    uint8_t group, num; // 电机组号和组内编号
    int16_t set;        // 电机控制CAN发送设定值
    DJIMotorInstance *motor;
    Motor_Control_Setting_s *motor_setting; // 电机控制参数
    Motor_Controller_s *motor_controller;   // 电机控制器
    DJI_Motor_Measure_s *measure;           // 电机测量值
    float pid_measure, pid_ref;             // 电机PID测量值和设定值

    // Inhibit every protected wheel in the same CAN frame if one wheel is unavailable.
    uint16_t wheel_groups = 0;
    uint16_t inhibited_groups = 0;
    for (size_t i = 0; i < idx; ++i)
    {
        motor = dji_motor_instance[i];
        if (motor->feedback_timeout_ms == 0)
            continue;
        wheel_groups |= 1U << motor->sender_group;
        if (motor->group_interlock && WheelIsInhibited(motor))
            inhibited_groups |= 1U << motor->sender_group;
    }

    // 遍历所有电机实例,进行串级PID的计算并设置发送报文的值
    for (size_t i = 0; i < idx; ++i)
    { // 减小访存开销,先保存指针引用
        motor = dji_motor_instance[i];
        group = motor->sender_group;
        num = motor->message_num;
        if (motor->feedback_timeout_ms != 0 &&
            ((inhibited_groups & (1U << group)) ||
             (!motor->group_interlock && WheelIsInhibited(motor))))
        {
            memset(sender_assignment[group].tx_buff + 2 * num, 0, sizeof(uint16_t));
            if (!motor->group_interlock && motor->motor_controller.speed_PID.HasHistory)
                PIDReset(&motor->motor_controller.speed_PID);
            continue;
        }
        if (motor->speed_pid_restart)
        {
            motor->speed_pid_restart = 0U;
            PIDReset(&motor->motor_controller.speed_PID);
        }
        motor_setting = &motor->motor_settings;
        motor_controller = &motor->motor_controller;
        measure = &motor->measure;
        pid_ref = motor_controller->pid_ref; // 保存设定值,防止motor_controller->pid_ref在计算过程中被修改
        if (motor_setting->motor_reverse_flag == MOTOR_DIRECTION_REVERSE)
            pid_ref *= -1; // 设置反转

        // pid_ref会顺次通过被启用的闭环充当数据的载体
        // 计算位置环,只有启用位置环且外层闭环为位置时会计算速度环输出
        if ((motor_setting->close_loop_type & ANGLE_LOOP) && motor_setting->outer_loop_type == ANGLE_LOOP)
        {
            if (motor_setting->angle_feedback_source == OTHER_FEED)
                pid_measure = *motor_controller->other_angle_feedback_ptr;
            else
                pid_measure = measure->total_angle; // MOTOR_FEED,对total angle闭环,防止在边界处出现突跃
            // 更新pid_ref进入下一个环
            pid_ref = PIDCalculate(&motor_controller->angle_PID, pid_measure, pid_ref);
        }

        // 计算速度环,(外层闭环为速度或位置)且(启用速度环)时会计算速度环
        if ((motor_setting->close_loop_type & SPEED_LOOP) && (motor_setting->outer_loop_type & (ANGLE_LOOP | SPEED_LOOP)))
        {
            if (motor_setting->feedforward_flag & SPEED_FEEDFORWARD)
                pid_ref += *motor_controller->speed_feedforward_ptr;

            if (motor_setting->speed_feedback_source == OTHER_FEED)
                pid_measure = *motor_controller->other_speed_feedback_ptr;
            else // MOTOR_FEED
                pid_measure = measure->speed_aps;
            // 更新pid_ref进入下一个环
            pid_ref = PIDCalculate(&motor_controller->speed_PID, pid_measure, pid_ref);
        }

        // 计算电流环,目前只要启用了电流环就计算,不管外层闭环是什么,并且电流只有电机自身传感器的反馈
        if (motor_setting->feedforward_flag & CURRENT_FEEDFORWARD)
            pid_ref += *motor_controller->current_feedforward_ptr;
        if (motor_setting->close_loop_type & CURRENT_LOOP)
        {
            pid_ref = PIDCalculate(&motor_controller->current_PID, measure->real_current, pid_ref);
        }

        if (motor_setting->feedback_reverse_flag == FEEDBACK_DIRECTION_REVERSE)
            pid_ref *= -1;

        if (motor->current_command_limit != 0)
        {
            const float limit = motor->current_command_limit;
            pid_ref = isfinite(pid_ref) ? fminf(fmaxf(pid_ref, -limit), limit) : 0.0f;
        }

        // 获取最终输出
        set = (int16_t)pid_ref;

        // 分组填入发送数据
        sender_assignment[group].tx_buff[2 * num] = (uint8_t)(set >> 8);         // 高八位
        sender_assignment[group].tx_buff[2 * num + 1] = (uint8_t)(set & 0x00ff); // 低八位

        // 若该电机处于停止状态,直接将buff置零
        if (motor->stop_flag == MOTOR_STOP)
            memset(sender_assignment[group].tx_buff + 2 * num, 0, sizeof(uint16_t));
    }

    // 遍历flag,检查是否要发送这一帧报文
#ifdef FDCAN
    for (size_t i = 0; i < 9; ++i)
#else
    for (size_t i = 0; i < 6; ++i)
#endif
    {
        if (sender_enable_flag[i])
        {
            if (wheel_groups & (1U << i))
                QueueWheelGroup(i);
            else
                CANTransmit(&sender_assignment[i], 1);
        }
    }
}

/**
 * @brief 停止全部已登记主动实例并立即尝试发送零电流组帧。
 * @note 系统急停路径调用；不等待总线发送完成，不保证机械即时停止。
 */
void DJIMotorEmergencyStop(void)
{
    for (unsigned i = 0; i < idx; ++i)
        DJIMotorStop(dji_motor_instance[i]);
    for (unsigned i = 0; i < sizeof(sender_assignment) / sizeof(sender_assignment[0]); ++i)
        if (sender_enable_flag[i])
        {
            memset(sender_assignment[i].tx_buff, 0, sizeof(sender_assignment[i].tx_buff));
            CANTransmit(&sender_assignment[i], 0.0f);
        }
}
