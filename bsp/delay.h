#ifndef __DELAY_H 
#define __DELAY_H

#include "stm32f1xx_hal.h"

#define SYS_CLK 		72 // 100次计数/us  100MHZ(改)
#define OS_SUPPORT 	0       // 是否可以使用操作系统相关的功能

void delay_us(uint32_t nus);
void delay_ms(uint32_t nms);		


#endif
