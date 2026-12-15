/**
 * @file bsp_can.h
 * @brief CAN实例、登记配置及总线诊断接口。
 * @details
 * 当前H723使用FDCAN外设发送经典标准帧；tx/rx_buff是8字节，回调在接收ISR执行。
 * RX FIFO采用阻塞模式，满时硬件丢新帧，HAL_FDCAN_RxFifo0/1Callback记录MESSAGE_LOST通知。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-15
 */
#ifndef BSP_CAN_H
#define BSP_CAN_H

//在此选择CAN类型，两者只能选择一个！！！
#define FDCAN //G系列和H7系列使用FDCAN
//#define BXCAN //F系列使用BxCAN

//CAN类型宏定义检查，有错误停止编译
#if !defined(FDCAN) && !defined(BXCAN)
    #error "Neither FDCAN nor BXCAN is defined. Please define one of them."
#elif defined(FDCAN) && defined(BXCAN)
    #error "Both FDCAN and BXCAN are defined. Please define only one."
#endif


#include <stdint.h>
#ifdef FDCAN
#include "fdcan.h"
#define hcan1  hfdcan1
#define hcan2  hfdcan2
#define hcan3  hfdcan3

#define CAN_MX_REGISTER_CNT 16     // 这个数量取决于CAN总线的负载
#define MX_CAN_FILTER_CNT (3 * 14) // 最多可以使用的CAN过滤器数量,目前远不会用到这么多
#define DEVICE_CAN_CNT 3           //H723VG有3个FDCAN

#endif
#ifdef BXCAN
#include "can.h"
// 最多能够支持的CAN设备数
#define CAN_MX_REGISTER_CNT 16     // 这个数量取决于CAN总线的负载
#define MX_CAN_FILTER_CNT (2 * 14) // 最多可以使用的CAN过滤器数量,目前远不会用到这么多
#define DEVICE_CAN_CNT 2           // 根据板子设定,F407IG有CAN1,CAN2,因此为2;F334只有一个,则设为1
// 如果只有1个CAN,还需要把bsp_can.c中所有的hcan2变量改为hcan1(别担心,主要是总线和FIFO的负载均衡,不影响功能)
#endif

// 定义查找表
static const uint32_t DLC_LookUp_Table[9] = {
    FDCAN_DLC_BYTES_0,
    FDCAN_DLC_BYTES_1,  
    FDCAN_DLC_BYTES_2,  
    FDCAN_DLC_BYTES_3,
    FDCAN_DLC_BYTES_4,
    FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6,
    FDCAN_DLC_BYTES_7,
    FDCAN_DLC_BYTES_8
};



/* can instance typedef, every module registered to CAN should have this variable */
typedef struct _
{
#ifdef FDCAN
    FDCAN_HandleTypeDef  *can_handle; // can句柄
    FDCAN_TxHeaderTypeDef txconf;    // CAN报文发送配置
#else
    CAN_HandleTypeDef *can_handle; // can句柄
    CAN_TxHeaderTypeDef txconf;    // CAN报文发送配置
#endif
    uint32_t tx_id;                // 发送id
    uint32_t tx_mailbox;           // CAN消息填入的邮箱号
    uint8_t tx_buff[8];            // 发送缓存,发送消息长度可以通过CANSetDLC()设定,最大为8
    uint8_t rx_buff[8];            // 接收缓存,最大消息长度为8
    uint32_t rx_id;                // 接收id
    uint8_t rx_len;                // 接收长度,可能为0-8
    // 接收的回调函数,用于解析接收到的数据
    void (*can_module_callback)(struct _ *); // callback needs an instance to tell among registered ones
    void *id;                                // 使用can外设的模块指针(即id指向的模块拥有此can实例,是父子关系)
} CANInstance;

/* CAN实例初始化结构体,将此结构体指针传入注册函数 */
typedef struct
{
#ifdef FDCAN
    FDCAN_HandleTypeDef  *can_handle;           // can句柄
#else
    CAN_HandleTypeDef *can_handle;              // can句柄
#endif
    uint32_t tx_id;                             // 发送id
    uint32_t rx_id;                             // 接收id
    void (*can_module_callback)(CANInstance *); // 处理接收数据的回调函数
    void *id;                                   // 拥有can实例的模块地址,用于区分不同的模块(如果有需要的话),如果不需要可以不传入
} CAN_Init_Config_s;

/**
 * @brief Register a module to CAN service,remember to call this before using a CAN device
 *        注册(初始化)一个can实例,需要传入初始化配置的指针.
 * @param config init config
 * @return CANInstance* can instance owned by module
 */
CANInstance *CANRegister(CAN_Init_Config_s *config);

/* One row per CAN1/2/3. Counters remain available in Ozone. */
/* 统计口径：均为各总线独立累计/快照，溢出按uint32_t自然回绕；无效句柄或NULL调用不归属具体总线。 */
typedef struct
{
    uint32_t registration_errors; // CANRegister失败累计：实例池/过滤器容量不足、ID超范围、同总线重复rx_id、HAL过滤器配置失败；总线未启动返回NULL不计入
    uint32_t init_errors;         // CANServiceInit单路失败累计：FIFO/全局过滤配置、HAL启动或通知使能失败；后续重试失败继续累加
    uint32_t tx_errors;           // 发送拒绝/失败累计：bus-off或恢复中拦截、TX FIFO无空位且超时、HAL入队失败、CANSetDLC长度>8
    uint32_t rx_errors;           // HAL_FDCAN_GetRxMessage读取失败次数 + HAL_FDCAN_ErrorCallback回调次数；后者包含HAL报告的总线/协议错误，不限于接收
    uint32_t rx_frames;           // 通过格式检查的接收帧累计（标准数据帧且DLC 0..8）；在匹配登记实例前递增，包含未匹配RX ID的帧
    uint32_t rx_lost;             // FIFO MESSAGE_LOST中断通知次数；多帧丢失可能合并为一次通知，不能当作精确丢帧数
    uint32_t invalid_frames;      // HAL成功读出但IdType非标准、为远程帧或DLC>8的帧累计
    uint32_t bus_off_events;      // 观测到bus-off进入（上升沿）的累计次数；ISR或Safety轮询先观测均只计一次，恢复后再次进入重新计数
    uint32_t recovery_attempts;   // 处于待恢复状态时CANServiceTask执行恢复分支的周期次数（含Stop/Start重试等待），非Stop/Start调用次数或成功次数
    uint32_t last_hal_error;      // 最近一次HAL_FDCAN_ErrorCallback看到的hfdcan->ErrorCode快照
    uint32_t tx_error_count;      // 最近一次CANServiceTask从HAL读取的硬件发送错误计数TEC快照
    uint32_t rx_error_count;      // 最近一次CANServiceTask从HAL读取的硬件接收错误计数REC快照
    uint8_t started;              // 该路完成配置、启动和通知使能后为1；失败保持0，待后续CANServiceInit重试
    uint8_t bus_off;              // 最近一次ISR/Safety轮询观测到的硬件bus-off状态
} CANBusDiagnostics;

extern volatile CANBusDiagnostics mc02_can_diagnostics[DEVICE_CAN_CNT];
void CANServiceInit(void);
/* Safety每10 ms调用，恢复总线不会清除应用运动故障锁存。 */
void CANServiceTask(void);

/**
 * @brief 修改CAN发送报文的数据帧长度;注意最大长度为8,在没有进行修改的时候,默认长度为8
 *
 * @param _instance 要修改长度的can实例
 * @param length    设定长度
 */
void CANSetDLC(CANInstance *_instance, uint8_t length);

/**
 * @brief transmit mesg through CAN device,通过can实例发送消息
 *        发送前需要向CAN实例的tx_buff写入发送数据
 * 
 * @attention 超时时间不应该超过调用此函数的任务的周期,否则会导致任务阻塞
 * 
 * @param timeout 等待上限ms；0仅尝试一次，不能解释为us
 * @param _instance* can instance owned by module
 */
// timeout 单位 ms。传 0 仅尝试一次入队，不等待。
uint8_t CANTransmit(CANInstance *_instance,float timeout);

#endif
