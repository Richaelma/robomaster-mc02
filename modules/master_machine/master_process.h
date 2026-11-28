#ifndef MASTER_PROCESS_H
#define MASTER_PROCESS_H

#include "seasky_protocol.h"

#define VISION_SEND_SIZE 36u

// INS 欧拉角，单位为度；样本仅供下一次 VisionSend 使用。
void VisionSetAltitude(float yaw, float pitch, float roll);
void VisionSend(void);

#endif // MASTER_PROCESS_H
