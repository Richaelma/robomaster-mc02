#ifndef __SEASKY_PROTOCOL_H
#define __SEASKY_PROTOCOL_H

#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>

#define PROTOCOL_CMD_ID 0XA5
#define OFFSET_BYTE 8 // 出数据段外，其他部分所占字节数
#define SEASKY_MIN_FRAME_SIZE (OFFSET_BYTE + 2u) // 含 2 字节标志位

typedef struct
{
	struct
	{
		uint8_t sof;
		uint16_t data_length;
		uint8_t crc_check; // 帧头CRC校验
	} header;			   // 数据帧头
	uint16_t cmd_id;	   // 数据ID
	uint16_t frame_tail;   // 帧尾CRC校验
} protocol_rm_struct;

typedef struct
{
	uint16_t command;
	uint16_t flags;
	const uint8_t *data; // 引用输入帧中的 float32 小端字节。
	uint16_t data_size;
} SeaSkyFrame;

/* tx_buf 至少为 SEASKY_MIN_FRAME_SIZE + 4 * float_length 字节。 */
void get_protocol_send_data(uint16_t send_id,		 // 信号id
							uint16_t flags_register, // 16位寄存器
							const float *tx_data,	 // 待发送的float数据
							uint8_t float_length,	 // float的数据长度
							uint8_t *tx_buf,		 // 待发送的数据帧
							uint16_t *tx_buf_len);	 // 待发送的数据帧长度

// 校验一整帧。返回的 data 在输入缓冲区有效期间可读。
bool SeaSkyDecodeFrame(const uint8_t *buffer, uint16_t size, SeaSkyFrame *frame);

#endif
