#pragma once
#include <stdint.h>

// 台架专用。INS 更新后调用，20 Hz 快照分三拍发送，不等待邮箱。
void YawCalibTxInit(void);
void YawCalibTxStep(uint8_t valid);
