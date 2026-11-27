/**
 * @file master_process.c
 * @author neozng
 * @brief  module for recv&send vision data
 * @version beta
 * @date 2022-11-03
 * @todo 增加对串口调试助手协议的支持,包括vofa和serial debug
 * @copyright Copyright (c) 2022
 *
 */
#include "master_process.h"
#include "robot_def.h"

#ifdef VISION_USE_UART
#include "daemon.h"
#include "bsp_log.h"
#else
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "usbd_cdc_if.h"

extern USBD_HandleTypeDef hUsbDeviceHS;
static bool attitude_pending;
#endif

static Vision_Recv_s recv_data;
static Vision_Send_s send_data;

void VisionSetFlag(Enemy_Color_e enemy_color, Work_Mode_e work_mode, Bullet_Speed_e bullet_speed)
{
    send_data.enemy_color = enemy_color;
    send_data.work_mode = work_mode;
    send_data.bullet_speed = bullet_speed;
}

void VisionSetAltitude(float yaw, float pitch, float roll)
{
#ifndef VISION_USE_UART
    attitude_pending = isfinite(yaw) && isfinite(pitch) && isfinite(roll);
    if (!attitude_pending)
        return;
#endif
    send_data.yaw = yaw;
    send_data.pitch = pitch;
    send_data.roll = roll;
}

static void PackAttitude(uint8_t *packet, uint16_t *length)
{
    float attitude[] = {send_data.yaw, send_data.pitch, send_data.roll};
    const uint16_t flags = (30U << 8) | 1U;
    get_protocol_send_data(0x02, flags, attitude, 3, packet, length);
}

#ifdef VISION_USE_UART

static USARTInstance *vision_usart_instance;
static DaemonInstance *vision_daemon_instance;

/**
 * @brief 离线回调函数,将在daemon.c中被daemon task调用
 * @attention 由于HAL库的设计问题,串口开启DMA接收之后同时发送有概率出现__HAL_LOCK()导致的死锁,使得无法
 *            进入接收中断.通过daemon判断数据更新,重新调用服务启动函数以解决此问题.
 *
 * @param id vision_usart_instance的地址,此处没用.
 */
static void VisionOfflineCallback(void *id)
{
    USARTServiceInit(vision_usart_instance);
    LOGWARNING("[vision] vision offline, restart communication.");
}

/**
 * @brief 接收解包回调函数,将在bsp_usart.c中被usart rx callback调用
 * @todo  1.提高可读性,将get_protocol_info的第四个参数增加一个float类型buffer
 *        2.添加标志位解码
 */
static void DecodeVision()
{
    uint16_t flag_register;
    DaemonReload(vision_daemon_instance); // 喂狗
    get_protocol_info(vision_usart_instance->recv_buff, &flag_register, (uint8_t *)&recv_data.pitch);
    // TODO: code to resolve flag_register;
}

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    USART_Init_Config_s conf;
    conf.module_callback = DecodeVision;
    conf.recv_buff_size = VISION_RECV_SIZE;
    conf.usart_handle = _handle;
    vision_usart_instance = USARTRegister(&conf);

    // 为master process注册daemon,用于判断视觉通信是否离线
    Daemon_Init_Config_s daemon_conf = {
        .callback = VisionOfflineCallback, // 离线时调用的回调函数,会重启串口接收
        .owner_id = vision_usart_instance,
        .reload_count = 10,
    };
    vision_daemon_instance = DaemonRegister(&daemon_conf);

    return &recv_data;
}

void VisionSend(void)
{
    // 上次 DMA 发送结束前保留缓冲区内容。
    static uint8_t send_buff[VISION_SEND_SIZE];
    uint16_t tx_len;
    if (vision_usart_instance == NULL || vision_usart_instance->usart_handle->gState != HAL_UART_STATE_READY)
        return;
    PackAttitude(send_buff, &tx_len);
    USARTSend(vision_usart_instance, send_buff, tx_len, USART_TRANSFER_DMA);
}

#else // VISION_USE_VCP

Vision_Recv_s *VisionInit(UART_HandleTypeDef *_handle)
{
    UNUSED(_handle);
    // Type-C 负责发送姿态，控制任务继续使用默认的无目标接收状态。
    return &recv_data;
}

void VisionSend(void)
{
    static TickType_t previous_tx;
    // INS 任务每轮先提交样本再尝试发送。跳过的样本不留到下一轮重发。
    if (!attitude_pending)
        return;
    attitude_pending = false;

    const TickType_t now = xTaskGetTickCount();
    if ((TickType_t)(now - previous_tx) < pdMS_TO_TICKS(MC02_VISION_USB_INTERVAL_MS))
        return;
    previous_tx = now;

    uint8_t packet[VISION_SEND_SIZE];
    uint16_t tx_len;
    PackAttitude(packet, &tx_len);

    // USB 中断可能结束传输或断开设备。检查状态、复制和提交必须连续完成。
    static uint8_t send_buff[VISION_SEND_SIZE];
    const uint32_t interrupt_mask = __get_PRIMASK();
    __disable_irq();
    const USBD_CDC_HandleTypeDef *cdc = hUsbDeviceHS.pClassData;
    if (hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED && cdc != NULL && cdc->TxState == 0U)
    {
        memcpy(send_buff, packet, tx_len);
        CDC_Transmit_HS(send_buff, tx_len);
    }
    __set_PRIMASK(interrupt_mask);
}

#endif
