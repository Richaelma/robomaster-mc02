/**
 * @file bsp_usart.c
 * @author neozng
 * @brief  串口bsp层的实现
 * @version beta
 * @date 2022-11-01
 *
 * @copyright Copyright (c) 2022
 *
 */
#include "bsp_usart.h"
#include "bsp_log.h"
#include "stdlib.h"
#include "memory.h"

/* usart service instance, modules' info would be recoreded here using USARTRegister() */
/* usart服务实例,所有注册了usart的模块信息会被保存在这里 */
static uint8_t idx;
static USARTInstance *usart_instance[DEVICE_USART_CNT] = {NULL};
static USARTInstance instance_pool[DEVICE_USART_CNT];
volatile uint32_t mc02_usart_registration_errors;

/**
 * @brief 启动串口服务,会在每个实例注册之后自动启用接收,当前实现为DMA接收,后续可能添加IT和BLOCKING接收
 *
 * @todo 串口服务会在每个实例注册之后自动启用接收,当前实现为DMA接收,后续可能添加IT和BLOCKING接收
 *       可能还要将此函数修改为extern,使得module可以控制串口的启停
 *
 * @param _instance instance owned by module,模块拥有的串口实例
 */
void USARTServiceInit(USARTInstance *_instance)
{
    _instance->recv_size = 0;
    if (HAL_UARTEx_ReceiveToIdle_DMA(_instance->usart_handle, _instance->recv_buff, _instance->recv_buff_size) != HAL_OK)
        ++_instance->rx_start_errors;
    // 关闭dma half transfer中断防止两次进入HAL_UARTEx_RxEventCallback()
    // 这是HAL库的一个设计失误,发生DMA传输完成/半完成以及串口IDLE中断都会触发HAL_UARTEx_RxEventCallback()
    // 我们只希望处理第一种和第三种情况,因此直接关闭DMA半传输中断
    __HAL_DMA_DISABLE_IT(_instance->usart_handle->hdmarx, DMA_IT_HT);
}

USARTInstance *USARTRegister(USART_Init_Config_s *init_config)
{
    if (idx >= DEVICE_USART_CNT || init_config->recv_buff_size == 0 ||
        init_config->recv_buff_size > USART_RXBUFF_LIMIT || !init_config->usart_handle->hdmarx)
    {
        ++mc02_usart_registration_errors;
        return NULL;
    }
    for (uint8_t i = 0; i < idx; ++i)
        if (usart_instance[i]->usart_handle == init_config->usart_handle)
        {
            ++mc02_usart_registration_errors;
            return NULL;
        }
    USARTInstance *instance = &instance_pool[idx];
    instance->usart_handle = init_config->usart_handle;
    instance->recv_buff_size = init_config->recv_buff_size;
    instance->module_callback = init_config->module_callback;

    usart_instance[idx++] = instance;
    USARTServiceInit(instance);
    return instance;
}

/* @todo 当前仅进行了形式上的封装,后续要进一步考虑是否将module的行为与bsp完全分离 */
void USARTSend(USARTInstance *_instance, uint8_t *send_buf, uint16_t send_size, USART_TRANSFER_MODE mode)
{
    HAL_StatusTypeDef status;
    switch (mode)
    {
    case USART_TRANSFER_BLOCKING:
        status = HAL_UART_Transmit(_instance->usart_handle, send_buf, send_size, 100);
        break;
    case USART_TRANSFER_IT:
        status = HAL_UART_Transmit_IT(_instance->usart_handle, send_buf, send_size);
        break;
    case USART_TRANSFER_DMA:
        status = HAL_UART_Transmit_DMA(_instance->usart_handle, send_buf, send_size);
        break;
    default:
        status = HAL_ERROR;
        break;
    }
    if (status != HAL_OK)
        ++_instance->tx_errors;
}

USART_RS485_TX_RESULT USARTTryRS485Send(USARTInstance *instance, const uint8_t *send_buf, uint16_t send_size)
{
    if (instance == NULL || send_buf == NULL || send_size == 0u)
        return USART_RS485_TX_ERROR;

    UART_HandleTypeDef *uart = instance->usart_handle;
    if (uart == NULL || uart->Instance == NULL || (uart->Instance->CR3 & USART_CR3_DEM) == 0u ||
        uart->hdmatx == NULL || uart->hdmatx->Init.Mode != DMA_NORMAL ||
        uart->hdmatx->Init.MemDataAlignment != DMA_MDATAALIGN_BYTE ||
        uart->hdmatx->Init.PeriphDataAlignment != DMA_PDATAALIGN_BYTE)
        return USART_RS485_TX_ERROR;

    // HAL 的发送状态检查和 DMA 提交一起保护。收发器方向由硬件 DE 控制。
    const uint32_t irq_mask = __get_PRIMASK();
    __disable_irq();
    const HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(uart, send_buf, send_size);
    __set_PRIMASK(irq_mask);
    if (status == HAL_OK)
        return USART_RS485_TX_ACCEPTED;
    return status == HAL_BUSY ? USART_RS485_TX_BUSY : USART_RS485_TX_ERROR;
}

uint8_t USARTIsReady(USARTInstance *_instance)
{
    return _instance != NULL && _instance->usart_handle != NULL &&
           _instance->usart_handle->gState == HAL_UART_STATE_READY;
}

/**
 * @brief 每次dma/idle中断发生时，都会调用此函数.对于每个uart实例会调用对应的回调进行进一步的处理
 *        例如:视觉协议解析/遥控器解析/裁判系统解析
 *
 * @note  通过__HAL_DMA_DISABLE_IT(huart->hdmarx,DMA_IT_HT)关闭dma half transfer中断防止两次进入HAL_UARTEx_RxEventCallback()
 *        这是HAL库的一个设计失误,发生DMA传输完成/半完成以及串口IDLE中断都会触发HAL_UARTEx_RxEventCallback()
 *        我们只希望处理，因此直接关闭DMA半传输中断第一种和第三种情况
 *
 * @param huart 发生中断的串口
 * @param Size 此次接收到的字节数
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    for (uint8_t i = 0; i < idx; ++i)
    { // find the instance which is being handled
        if (huart == usart_instance[i]->usart_handle)
        { // call the callback function if it is not NULL
            usart_instance[i]->recv_size = Size <= usart_instance[i]->recv_buff_size ? Size : 0;
            if (usart_instance[i]->module_callback != NULL)
            {
                usart_instance[i]->module_callback();
                memset(usart_instance[i]->recv_buff, 0, usart_instance[i]->recv_size);
            }
            USARTServiceInit(usart_instance[i]);
            return; // break the loop
        }
    }
}

/**
 * @brief 当串口发送/接收出现错误时,会调用此函数,此时这个函数要做的就是重新启动接收
 *
 * @note  最常见的错误:奇偶校验/溢出/帧错误
 *
 * @param huart 发生错误的串口
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    for (uint8_t i = 0; i < idx; ++i)
    {
        if (huart == usart_instance[i]->usart_handle)
        {
            USARTInstance *instance = usart_instance[i];
            instance->last_error = huart->ErrorCode;
            ++instance->error_count;
            HAL_UART_AbortReceive(huart);
            USARTServiceInit(instance);
            LOGWARNING("[bsp_usart] USART error callback triggered, instance idx [%d]", i);
            return;
        }
    }
}

uint32_t USARTReadErrorCount(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint32_t count = mc02_usart_registration_errors;
    for (unsigned i = 0; i < idx; ++i)
        count += usart_instance[i]->error_count + usart_instance[i]->rx_start_errors + usart_instance[i]->tx_errors;
    __set_PRIMASK(mask);
    return count;
}
