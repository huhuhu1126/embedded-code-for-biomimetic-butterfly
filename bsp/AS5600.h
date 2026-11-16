#ifndef __AS5600_H
#define __AS5600_H

#include <stdint.h>

uint16_t AS5600_ReadAngle(uint8_t i2c_id); // i2c_id: 1 »ò 2
uint8_t AS5600_ReadStatus(uint8_t i2c_id);
uint8_t AS5600_ReadAGC(uint8_t i2c_id);
float AS5600_Angle2Deg(uint16_t raw_angle);

#endif
