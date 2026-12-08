# 仿生蝴蝶嵌入式代码（STM32F103C8T6）

基于 **STM32F103C8T6** 的仿生蝴蝶机器人嵌入式代码（扑翼机构姿态控制），使用 AS5600 磁编码器做角度反馈、CRSF 协议接收遥控指令。

## 硬件平台

- 主控：**STM32F103C8T6**（ARM Cortex-M3）
- 传感器：**AS5600** 磁编码器（角度检测，I2C 接口）
- 通信：**CRSF** 协议（遥控 / 遥测）

## 功能模块（`bsp/`）

| 模块 | 功能 |
| --- | --- |
| `AS5600` | 磁编码器角度读取 |
| `i2c_driver` | I2C 底层驱动 |
| `crsf` | CRSF 遥控协议解析 |
| `delay` | 精确延时 |

## 控制逻辑

主程序（`Core/Src/main.c`）实现 **PID 闭环控制**（`PID_TypeDef`：Kp / Ki / Kd、积分、误差、输出限幅），结合 AS5600 角度反馈实现姿态/角度稳定控制。

## 目录结构

- `Core/` — STM32CubeMX 生成的初始化代码（`main.c`、`gpio`、`tim`、`usart`）
- `bsp/` — 自定义板级驱动（编码器、I2C、CRSF、延时）
- `Drivers/` — STM32 HAL 库与 CMSIS
- `MDK-ARM/` — Keil MDK 工程（`butterfly.uvprojx`）
- `butterfly.ioc` — STM32CubeMX 工程配置
- `.mxproject` — CubeMX 工程元数据

## 开发环境

- **STM32CubeMX** 生成初始化代码 + **Keil MDK** 编译

## 说明

仓库仅包含源码。`MDK-ARM/butterfly/`（编译输出）、`MDK-ARM/build/`、`MDK-ARM/RTE/`、以及 CMSIS 预编译库/示例已通过 `.gitignore` 排除。
