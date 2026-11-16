#include "i2c_driver.h"

uint16_t timeout = 200;

/* I2C1 初始化 */
void I2C1_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(I2C1_SCL_PORT, I2C1_SCL_GPIO, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(I2C1_SDA_PORT, I2C1_SDA_GPIO, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = I2C1_SCL_GPIO | I2C1_SDA_GPIO;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(I2C1_SCL_PORT, &GPIO_InitStruct);
}

/* I2C2 初始化 */
void I2C2_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(I2C2_SCL_PORT, I2C2_SCL_GPIO, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(I2C2_SDA_PORT, I2C2_SDA_GPIO, GPIO_PIN_RESET);
    GPIO_InitStruct.Pin = I2C2_SCL_GPIO | I2C2_SDA_GPIO;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(I2C2_SCL_PORT, &GPIO_InitStruct);
}

/* I2C1 基本操作（与之前相同，仅修改宏名称） */
void I2C1_Start(void)
{
    I2C1_SDA_H;
    I2C1_SCL_H;
    delay_us(DELYATIME);
    I2C1_SDA_L;
    delay_us(DELYATIME);
}

void I2C1_Stop(void)
{
    I2C1_SCL_L;
    I2C1_SDA_L;
    delay_us(DELYATIME);
    I2C1_SCL_H;
    delay_us(DELYATIME);
    I2C1_SDA_H;
    delay_us(DELYATIME);
    I2C1_SCL_L;
    I2C1_SDA_L;
}

void I2C1_SendByte(uint8_t byte)
{
    uint8_t i;
    for(i=0;i<8;i++)
    {
        I2C1_SCL_L;
        delay_us(DELYATIME);
        if( (byte>>(7-i)) & 0x01)
            I2C1_SDA_H;
        else
            I2C1_SDA_L;
        delay_us(DELYATIME);
        I2C1_SCL_H;
        delay_us(DELYATIME);
    }
    I2C1_SCL_L;
    I2C1_SDA_H;
}

uint8_t I2C1_WaitAck(void)
{
    timeout = 200;
    do
    {
        timeout--;
        delay_us(DELYATIME);
    } while(timeout && I2C1_SDA_READ);
    if(timeout == 0)
        return 1; // 异常
    I2C1_SCL_H;
    delay_us(DELYATIME);
    if(I2C1_SDA_READ != 0)
        return 2; // 异常
    I2C1_SCL_L;
    delay_us(DELYATIME);
    return 0;
}

uint8_t I2C1_ReadByte(void)
{
    uint8_t rxdata = 0;
    uint8_t i;
    for(i=0;i<8;i++)
    {
        I2C1_SCL_L;
        delay_us(DELYATIME);
        I2C1_SCL_H;
        if(I2C1_SDA_READ)
            rxdata |= (0x01<<(7-i));
        delay_us(DELYATIME);
    }
    return rxdata;
}

void I2C1_Ack(void)
{
    I2C1_SCL_L;
    delay_us(DELYATIME);
    I2C1_SDA_L;
    I2C1_SCL_H;
    delay_us(DELYATIME);
    I2C1_SCL_L;
    delay_us(DELYATIME);
}

void I2C1_NAck(void)
{
    I2C1_SCL_L;
    delay_us(DELYATIME);
    I2C1_SDA_H;
    I2C1_SCL_H;
    delay_us(DELYATIME);
    I2C1_SCL_L;
    I2C1_SDA_L;
    delay_us(DELYATIME);
}

/* I2C2 基本操作（复制 I2C1 的代码，将宏替换为 I2C2_ 版本） */
void I2C2_Start(void)
{
    I2C2_SDA_H;
    I2C2_SCL_H;
    delay_us(DELYATIME);
    I2C2_SDA_L;
    delay_us(DELYATIME);
}

void I2C2_Stop(void)
{
    I2C2_SCL_L;
    I2C2_SDA_L;
    delay_us(DELYATIME);
    I2C2_SCL_H;
    delay_us(DELYATIME);
    I2C2_SDA_H;
    delay_us(DELYATIME);
    I2C2_SCL_L;
    I2C2_SDA_L;
}

void I2C2_SendByte(uint8_t byte)
{
    uint8_t i;
    for(i=0;i<8;i++)
    {
        I2C2_SCL_L;
        delay_us(DELYATIME);
        if( (byte>>(7-i)) & 0x01)
            I2C2_SDA_H;
        else
            I2C2_SDA_L;
        delay_us(DELYATIME);
        I2C2_SCL_H;
        delay_us(DELYATIME);
    }
    I2C2_SCL_L;
    I2C2_SDA_H;
}

uint8_t I2C2_WaitAck(void)
{
    timeout = 200;
    do
    {
        timeout--;
        delay_us(DELYATIME);
    } while(timeout && I2C2_SDA_READ);
    if(timeout == 0)
        return 1;
    I2C2_SCL_H;
    delay_us(DELYATIME);
    if(I2C2_SDA_READ != 0)
        return 2;
    I2C2_SCL_L;
    delay_us(DELYATIME);
    return 0;
}

uint8_t I2C2_ReadByte(void)
{
    uint8_t rxdata = 0;
    uint8_t i;
    for(i=0;i<8;i++)
    {
        I2C2_SCL_L;
        delay_us(DELYATIME);
        I2C2_SCL_H;
        if(I2C2_SDA_READ)
            rxdata |= (0x01<<(7-i));
        delay_us(DELYATIME);
    }
    return rxdata;
}

void I2C2_Ack(void)
{
    I2C2_SCL_L;
    delay_us(DELYATIME);
    I2C2_SDA_L;
    I2C2_SCL_H;
    delay_us(DELYATIME);
    I2C2_SCL_L;
    delay_us(DELYATIME);
}

void I2C2_NAck(void)
{
    I2C2_SCL_L;
    delay_us(DELYATIME);
    I2C2_SDA_H;
    I2C2_SCL_H;
    delay_us(DELYATIME);
    I2C2_SCL_L;
    I2C2_SDA_L;
    delay_us(DELYATIME);
}
