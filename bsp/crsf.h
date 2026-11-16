#ifndef __CRSF_H
#define __CRSF_H

#include <stdint.h>

#define CRSF_FRAME_MAX 64
#define RX_BUF_SIZE    256   // 环形缓冲区大小，应大于最大帧长

// CRSF 帧类型
#define CRSF_FRAMETYPE_RC_CHANNELS 0x16

// 初始化 CRSF 解析器（应在外设初始化后调用）
void CRSF_Init(void);

// 处理从 DMA 接收到的数据（在主循环或中断中定期调用）
void CRSF_Process(void);

// 获取当前遥控器通道值（0~2047）
uint16_t CRSF_GetChannel(uint8_t ch);  // ch 0-15

// 获取当前状态（可直接在主循环中读取全局变量）
extern volatile uint8_t crsf_state;     // 0,2,3,4 映射到你的状态

#endif
