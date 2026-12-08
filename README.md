# 仿生蝴蝶嵌入式代码（STM32F103C8T6）

## 项目概述

基于 STM32F103C8T6 的仿生蝴蝶机器人嵌入式代码（扑翼机构姿态控制）。系统通过 AS5600 磁编码器获取角度反馈，使用 CRSF 协议接收遥控/遥测数据，并以 PID 闭环控制多路 PWM 舵机/电机。

- 芯片目标：**STM32F103C8T6**（ARM Cortex-M3）
- 开发方式：**STM32CubeMX** 生成初始化 + **Keil MDK** 编译
- 传感器：**AS5600** 磁编码器（I2C 角度反馈，两路 I2C 总线）
- 通信：**CRSF** 协议（遥控 / 遥测）
- 控制方式：PID 闭环 + 多路 PWM 输出

## 系统架构

```mermaid
flowchart LR
    MAIN["main.c<br/>初始化 + 主循环"]
    CRSF["crsf<br/>遥控协议"]
    I2C["i2c_driver<br/>I2C 驱动"]
    AS["AS5600<br/>磁编码器"]
    PID["PID 闭环"]
    PWM["TIM1 / TIM2 / TIM3<br/>PWM 输出"]
    MAIN --> CRSF
    MAIN --> I2C
    I2C --> AS
    AS --> PID
    PID --> PWM
```

## 目录结构

```mermaid
mindmap
  root((仿生蝴蝶))
    Core
      main_c 主程序
      gpio tim usart 外设
    bsp
      AS5600 磁编码器
      i2c_driver I2C
      crsf 遥控协议
      delay 延时
    Drivers
      HAL 库
      CMSIS
    MDK-ARM
      Keil 工程
      butterfly_uvprojx
    butterfly_ioc CubeMX 配置
```

## 硬件连接（以 `butterfly.ioc` 为准）

| 功能 | 引脚 | 说明 |
| --- | --- | --- |
| PWM 输出 | TIM1 CH1/CH2（PA8 / PA9）、TIM2 CH1/CH2（PA0 / PA1）、TIM3 CH1（PA6） | 舵机 / 电机 |
| 串口 | PB6 = USART1_TX / PB7 = USART1_RX | CRSF 遥控 |
| I2C | 软件模拟（`i2c_driver`） | 两路 AS5600 角度读取 |
| 晶振 | PD0 / PD1 | HSE 外部晶振 |
| 调试 | PA13 / PA14 | SWD |

## 构建与烧录

1. 用 STM32CubeMX 打开 `butterfly.ioc` 可查看/修改外设配置；
2. 打开 `MDK-ARM/butterfly.uvprojx`，编译后通过 ST-Link / 仿真器烧录；
3. 编译产物清理可用 `keilkill` 类脚本。

## 参数调整入口

| 要改什么 | 位置 |
| --- | --- |
| 引脚与外设 | `butterfly.ioc` / `Core/Src/` |
| PID 参数（Kp / Ki / Kd、输出限幅） | `Core/Src/main.c` 中 `PID_TypeDef` 与 `PID_Init` |
| 角度反馈 | `bsp/AS5600.c` |
| 遥控协议解析 | `bsp/crsf.c` |
| I2C 时序 | `bsp/i2c_driver.c` |

## 相关文档

| 文档 | 内容 |
| --- | --- |
| `butterfly.ioc` | CubeMX 工程配置 |
| `.mxproject` | CubeMX 工程元数据 |

## 补充说明

- 主程序定义了 `PID_TypeDef`（Kp / Ki / Kd、积分、误差、输出限幅），进行闭环控制。
- 仓库仅包含源码，`MDK-ARM/butterfly/`、`MDK-ARM/build/`、`MDK-ARM/RTE/` 及 CMSIS 预编译库/示例已通过 `.gitignore` 排除。
