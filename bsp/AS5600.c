#include "as5600.h"
#include "i2c_driver.h"

#define AS5600_ADDR 0x36

uint16_t AS5600_ReadAngle(uint8_t i2c_id) {
    uint8_t reg = 0x0C;
    uint8_t data[2];
    if (i2c_id == 1) {
        I2C1_Start();
        I2C1_SendByte((AS5600_ADDR << 1) | 0);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0xFFFF; }
        I2C1_SendByte(reg);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0xFFFF; }
        I2C1_Start();
        I2C1_SendByte((AS5600_ADDR << 1) | 1);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0xFFFF; }
        data[0] = I2C1_ReadByte();
        I2C1_Ack();
        data[1] = I2C1_ReadByte();
        I2C1_NAck();
        I2C1_Stop();
    } else {
        I2C2_Start();
        I2C2_SendByte((AS5600_ADDR << 1) | 0);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0xFFFF; }
        I2C2_SendByte(reg);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0xFFFF; }
        I2C2_Start();
        I2C2_SendByte((AS5600_ADDR << 1) | 1);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0xFFFF; }
        data[0] = I2C2_ReadByte();
        I2C2_Ack();
        data[1] = I2C2_ReadByte();
        I2C2_NAck();
        I2C2_Stop();
    }
    return ((data[0] << 8) | data[1]) & 0x0FFF;
}

uint8_t AS5600_ReadStatus(uint8_t i2c_id) {
    uint8_t reg = 0x0B;
    uint8_t data = 0;
    if (i2c_id == 1) {
        I2C1_Start();
        I2C1_SendByte((AS5600_ADDR << 1) | 0);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0; }
        I2C1_SendByte(reg);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0; }
        I2C1_Start();
        I2C1_SendByte((AS5600_ADDR << 1) | 1);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0; }
        data = I2C1_ReadByte();
        I2C1_NAck();
        I2C1_Stop();
    } else {
        I2C2_Start();
        I2C2_SendByte((AS5600_ADDR << 1) | 0);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0; }
        I2C2_SendByte(reg);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0; }
        I2C2_Start();
        I2C2_SendByte((AS5600_ADDR << 1) | 1);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0; }
        data = I2C2_ReadByte();
        I2C2_NAck();
        I2C2_Stop();
    }
    return data;
}

uint8_t AS5600_ReadAGC(uint8_t i2c_id) {
    uint8_t reg = 0x1A;
    uint8_t data = 0;
    if (i2c_id == 1) {
        I2C1_Start();
        I2C1_SendByte((AS5600_ADDR << 1) | 0);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0; }
        I2C1_SendByte(reg);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0; }
        I2C1_Start();
        I2C1_SendByte((AS5600_ADDR << 1) | 1);
        if (I2C1_WaitAck()) { I2C1_Stop(); return 0; }
        data = I2C1_ReadByte();
        I2C1_NAck();
        I2C1_Stop();
    } else {
        I2C2_Start();
        I2C2_SendByte((AS5600_ADDR << 1) | 0);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0; }
        I2C2_SendByte(reg);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0; }
        I2C2_Start();
        I2C2_SendByte((AS5600_ADDR << 1) | 1);
        if (I2C2_WaitAck()) { I2C2_Stop(); return 0; }
        data = I2C2_ReadByte();
        I2C2_NAck();
        I2C2_Stop();
    }
    return data;
}

float AS5600_Angle2Deg(uint16_t raw_angle) {
    return (float)raw_angle * 360.0f / 4096.0f;

}
