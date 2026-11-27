#include "remote_control.h"
#include "robot_def.h"
#include "string.h"
#include "bsp_usart.h"
#include "memory.h"
#include "stdlib.h"
#include "daemon.h"
#include "bsp_log.h"

#define REMOTE_CONTROL_FRAME_SIZE 18u // 遥控器接收的buffer大小

// 遥控器数据
static RC_ctrl_t rc_ctrl[2];     //[0]:当前数据TEMP,[1]:上一次的数据LAST.用于按键持续按下和切换的判断
static uint8_t rc_init_flag = 0; // 遥控器初始化标志位
static uint8_t rc_has_frame;
static uint32_t rc_last_frame_ms;
static uint32_t rc_epoch;

// 遥控器拥有的串口实例,因为遥控器是单例,所以这里只有一个,就不封装了
static USARTInstance *rc_usart_instance;
static DaemonInstance *rc_daemon_instance;

static uint8_t RCFrameFresh(uint32_t now)
{
    return rc_init_flag && rc_has_frame && DaemonIsOnline(rc_daemon_instance) &&
           (uint32_t)(now - rc_last_frame_ms) < MC02_OPERATOR_TIMEOUT_MS;
}

static void RCInvalidate(void)
{
    if (rc_has_frame)
    {
        rc_has_frame = 0;
        ++rc_epoch;
        memset(rc_ctrl, 0, sizeof(rc_ctrl));
    }
}

/**
 * @brief 遥控器数据解析
 *
 * @param sbus_buf 接收buffer
 */
static uint8_t sbus_to_rc(const uint8_t *sbus_buf)
{
    const uint16_t channels[] = {
        (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff,
        ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff,
        ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) | (sbus_buf[4] << 10)) & 0x07ff,
        ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff,
    };
    // Keep the existing assignment, which matches DJI's DBUS decoder example.
    const uint8_t left = (sbus_buf[5] >> 6) & 0x03;
    const uint8_t right = (sbus_buf[5] >> 4) & 0x03;
    if (!left || !right || sbus_buf[12] > 1 || sbus_buf[13] > 1)
        return 0;
    for (uint8_t i = 0; i < 4; ++i)
        if (channels[i] < RC_CH_VALUE_MIN || channels[i] > RC_CH_VALUE_MAX)
            return 0;

    rc_ctrl[TEMP].rc.rocker_r_ = (int16_t)(channels[0] - RC_CH_VALUE_OFFSET);
    rc_ctrl[TEMP].rc.rocker_r1 = (int16_t)(channels[1] - RC_CH_VALUE_OFFSET);
    rc_ctrl[TEMP].rc.rocker_l_ = (int16_t)(channels[2] - RC_CH_VALUE_OFFSET);
    rc_ctrl[TEMP].rc.rocker_l1 = (int16_t)(channels[3] - RC_CH_VALUE_OFFSET);
    // The official DBUS frame reserves these bytes. Keep the legacy dial extension
    // available to older callers, with no role in the MVP's arming or stopping.
    const uint16_t dial = (sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07ff;
    rc_ctrl[TEMP].rc.dial = dial >= RC_CH_VALUE_MIN && dial <= RC_CH_VALUE_MAX
                              ? (int16_t)(dial - RC_CH_VALUE_OFFSET) : 0;
    rc_ctrl[TEMP].rc.switch_left = left;
    rc_ctrl[TEMP].rc.switch_right = right;

    // 鼠标解析
    rc_ctrl[TEMP].mouse.x = (sbus_buf[6] | (sbus_buf[7] << 8)); //!< Mouse X axis
    rc_ctrl[TEMP].mouse.y = (sbus_buf[8] | (sbus_buf[9] << 8)); //!< Mouse Y axis
    rc_ctrl[TEMP].mouse.press_l = sbus_buf[12];                 //!< Mouse Left Is Press ?
    rc_ctrl[TEMP].mouse.press_r = sbus_buf[13];                 //!< Mouse Right Is Press ?

    //  位域的按键值解算,直接memcpy即可,注意小端低字节在前,即lsb在第一位,msb在最后
    rc_ctrl[TEMP].key[KEY_PRESS].keys = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_ctrl[TEMP].key[KEY_PRESS].ctrl) // ctrl键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_ctrl[TEMP].key[KEY_PRESS].shift) // shift键按下
        rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_ctrl[TEMP].key[KEY_PRESS];
    else
        memset(&rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_ctrl[TEMP].key[KEY_PRESS].keys,                   // 当前按键是否按下
        key_last = rc_ctrl[LAST].key[KEY_PRESS].keys,                       // 上一次按键是否按下
        key_with_ctrl = rc_ctrl[TEMP].key[KEY_PRESS_WITH_CTRL].keys,        // 当前ctrl组合键是否按下
        key_with_shift = rc_ctrl[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,      //  当前shift组合键是否按下
        key_last_with_ctrl = rc_ctrl[LAST].key[KEY_PRESS_WITH_CTRL].keys,   // 上一次ctrl组合键是否按下
        key_last_with_shift = rc_ctrl[LAST].key[KEY_PRESS_WITH_SHIFT].keys; // 上一次shift组合键是否按下

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5) // 4,5位为ctrl和shift,直接跳过
            continue;
        // 如果当前按键按下,上一次按键没有按下,且ctrl和shift组合键没有按下,则按键按下计数加1(检测到上升沿)
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS][i]++;
        // 当前ctrl组合键按下,上一次ctrl组合键没有按下,则ctrl组合键按下计数加1(检测到上升沿)
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        // 当前shift组合键按下,上一次shift组合键没有按下,则shift组合键按下计数加1(检测到上升沿)
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_ctrl[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t)); // 保存上一次的数据,用于按键持续按下和切换的判断
    return 1;
}

/**
 * @brief 对sbus_to_rc的简单封装,用于注册到bsp_usart的回调函数中
 *
 */
static void RemoteControlRxCallback()
{
    if (!rc_init_flag)
        return;
    const uint32_t now = HAL_GetTick();
    if (rc_has_frame && !RCFrameFresh(now))
        RCInvalidate();
    if (rc_usart_instance->recv_size != REMOTE_CONTROL_FRAME_SIZE ||
        !sbus_to_rc(rc_usart_instance->recv_buff))
    {
        RCInvalidate();
        return;
    }
    rc_last_frame_ms = now;
    rc_has_frame = 1;
    DaemonReload(rc_daemon_instance);
}

/**
 * @brief 遥控器离线的回调函数,注册到守护进程中,串口掉线时调用
 *
 */
static void RCLostCallback(void *id)
{
    (void)id;
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    uint8_t lost = 0;
    if (!DaemonIsOnline(rc_daemon_instance))
    {
        lost = rc_has_frame;
        RCInvalidate();
        USARTServiceInit(rc_usart_instance);
    }
    __set_PRIMASK(irq_state);
    if (lost)
    {
        LOGWARNING("[rc] remote control lost");
    }
}

RC_ctrl_t *RemoteControlInit(UART_HandleTypeDef *rc_usart_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = RemoteControlRxCallback;
    conf.usart_handle = rc_usart_handle;
    // Leave room for one extra byte so an overlong DMA burst cannot appear to
    // be an exact frame just because the receive buffer filled.
    conf.recv_buff_size = REMOTE_CONTROL_FRAME_SIZE + 1u;
    rc_usart_instance = USARTRegister(&conf);

    // 进行守护进程的注册,用于定时检查遥控器是否正常工作
    Daemon_Init_Config_s daemon_conf = {
        .reload_count = (MC02_OPERATOR_TIMEOUT_MS + MC02_DAEMON_TASK_DELAY_MS - 1) /
                        MC02_DAEMON_TASK_DELAY_MS,
        .callback = RCLostCallback,
        .owner_id = NULL, // 只有1个遥控器,不需要owner_id
    };
    rc_daemon_instance = DaemonRegister(&daemon_conf);

    rc_init_flag = 1;
    return rc_ctrl;
}

uint8_t RemoteControlIsOnline()
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint8_t online = RCFrameFresh(HAL_GetTick());
    __set_PRIMASK(irq_state);
    return online;
}

uint8_t RemoteControlRead(RC_ctrl_t *sample, uint32_t *epoch)
{
    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint8_t online = RCFrameFresh(HAL_GetTick());
    if (online)
        *sample = rc_ctrl[TEMP];
    *epoch = rc_epoch;
    __set_PRIMASK(irq_state);
    return online;
}
