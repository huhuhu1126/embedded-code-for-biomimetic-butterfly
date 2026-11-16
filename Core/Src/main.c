/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include <string.h>
#include <math.h>
#include "i2c_driver.h"
#include "AS5600.h"
#include "delay.h"
#include "crsf.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
	typedef struct {
			float Kp, Ki, Kd;
			float integral;
			float prev_error;
			float output_max;
			float output_min;
	} PID_TypeDef;
	
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
	#define PWM_MAX 199   // 最大计数值
	#define SPEED_MAX 100 // 速度范围
	#define TURN_DURATION 2000   // 转弯持续时间（ms)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
	extern TIM_HandleTypeDef htim1;
	extern TIM_HandleTypeDef htim2;
	extern TIM_HandleTypeDef htim3;
	extern void CRSF_PutByte(uint8_t data); // 声明
	extern volatile uint8_t crsf_state;   // 由 crsf.c 定义

	/* 变量 */
	uint8_t rx_buffer[16];
	uint8_t rx_index = 0;
	uint8_t last_state = 2;  
	uint32_t last_tick = 0;
	uint32_t turn_start_time = 0;
	double fabs(double x);
	volatile uint8_t current_state = 0; // 0:展翅立翅, 2:滑翔, 3:左转, 4:右转
	volatile uint8_t new_state_flag = 0;
	
	// 编码器角度
	uint16_t angle1_raw = 0, angle2_raw = 0;
	float angle1_deg = 0, angle2_deg = 0;
	
	// PID 控制器（速度环）
	PID_TypeDef pid_left, pid_right;
	float target_speed_left = 0, target_speed_right = 0;
	float actual_speed_left = 0, actual_speed_right = 0;
	
	// 角度闭环控制（用于转弯）
	float target_angle_left = 0, target_angle_right = 0;
	float current_angle_left = 0, current_angle_right = 0;
	float control_dt = 0.01f; // 10ms 控制周期
	
	// 转弯标志
	volatile uint8_t turning = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/*Motor1对应左侧电机*/
void Motor1_Control(int16_t speed) 
{
    int duty;
    if (speed > 0) {
        duty = (speed * PWM_MAX) / SPEED_MAX;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, duty);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    } else if (speed < 0) {
        duty = (-speed * PWM_MAX) / SPEED_MAX;
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, duty);
    } else {
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 0);
    }
}
/*Motor2对应右侧电机*/
void Motor2_Control(int16_t speed) 
{
    int duty;
    if (speed > 0) {
        duty = (speed * PWM_MAX) / SPEED_MAX;
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, duty);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
    } else if (speed < 0) {
        duty = (-speed * PWM_MAX) / SPEED_MAX;
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, duty);
    } else {
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 0);
        __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, 0);
    }
}


//CCR 值范围：500 ~ 2500 对应 0.5ms~2.5ms（1ms对应1000计数值）
void Servo_Init(void) 
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

void Servo_SetAngle(float angle) 
{
    if (angle < 0) angle = 0;
    if (angle > 180) angle = 180;
    // 映射：0° -> 500, 180° -> 2500
    uint32_t pulse = 500 + (uint32_t)((angle * 2000.0f) / 180.0f);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
}



void PID_Init(PID_TypeDef *pid, float kp, float ki, float kd, float out_min, float out_max) 
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->integral = 0;
    pid->prev_error = 0;
    pid->output_min = out_min;
    pid->output_max = out_max;
}

float PID_Update(PID_TypeDef *pid, float setpoint, float measurement, float dt)
{
    float error = setpoint - measurement;
    pid->integral += error * dt;
    // 积分限幅
    if (pid->integral > pid->output_max) pid->integral = pid->output_max;
    if (pid->integral < pid->output_min) pid->integral = pid->output_min;
    float derivative = (error - pid->prev_error) / dt;
    float output = pid->Kp * error + pid->Ki * pid->integral + pid->Kd * derivative;
    if (output > pid->output_max) output = pid->output_max;
    if (output < pid->output_min) output = pid->output_min;
    pid->prev_error = error;
    return output;
}

/*串口接收回调*/
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) 
		{
        for (int i = DMA_BUF_SIZE / 2; i < DMA_BUF_SIZE; i++) 
				{
            CRSF_PutByte(dma_buf[i]);
        }        
				uint8_t ch = rx_buffer[0];
        if (ch >= '0' && ch <= '9') 
				{
            current_state = ch - '0';
            new_state_flag = 1;
            printf("State changed to %d\r\n", current_state);
        }
        // 继续接收下一个字符
        HAL_UART_Receive_IT(&huart1, rx_buffer, 1);
    }
}

/*状态处理函数*/
void Process_State(void)
{
    switch (current_state)
		{
        case 0:
            // 展翅立翅：电机做往复运动，模拟展翅和立翅（这里简化为正反转交替）
            target_speed_left = 80;
            target_speed_right = 80;
            turning = 0;
            Servo_SetAngle(90); // 舵机回中
            break;

        case 2:
            // 滑翔：电机停止
            target_speed_left = 0;
            target_speed_right = 0;
            turning = 0;
            Servo_SetAngle(90);
            break;

        case 3:
            // 左转180°
            if (!turning) {
                // 记录当前角度作为目标
                current_angle_left = angle1_deg;
                target_angle_left = current_angle_left - 180.0f; // 左转减角度
                turning = 1;
                turn_start_time = HAL_GetTick();
                // 舵机向左偏转辅助
                Servo_SetAngle(60);
            }
            break;

        case 4:
            // 右转180°
            if (!turning) {
                current_angle_left = angle1_deg;
                target_angle_left = current_angle_left + 180.0f;
                turning = 1;
                turn_start_time = HAL_GetTick();
                Servo_SetAngle(120);
            }
            break;

        default:
            break;
    }
}
/*读取编码器*/
void Update_Encoder(void) 
{
    angle1_raw = AS5600_ReadAngle(1);
    angle2_raw = AS5600_ReadAngle(2);
    angle1_deg = AS5600_Angle2Deg(angle1_raw);
    angle2_deg = AS5600_Angle2Deg(angle2_raw);
}

/*PID 控制（速度环 + 转弯位置环*/
void PID_Control(void) 
{
    static uint32_t last_angle = 0;
    static uint32_t last_time = 0;
    uint32_t now = HAL_GetTick();

    // 速度计算（差分，左电机）
    if (now - last_time > 0) 
		{
        float dt = (now - last_time) / 1000.0f;
        int32_t delta = (int32_t)angle1_raw - (int32_t)last_angle;
        if (delta > 2048) delta -= 4096;
        if (delta < -2048) delta += 4096;
        actual_speed_left = (delta / dt) * 60.0f / 4096.0f; // rpm
        last_angle = angle1_raw;
        last_time = now;
    }

    // 转弯模式：使用位置闭环
    if (turning) 
		{
        float error = target_angle_left - angle1_deg;
        if (fabs(error) < 5.0f) { // 接近目标角度
            turning = 0;
            target_speed_left = 0;
            target_speed_right = 0;
            current_state = 2; // 转完后进入滑翔
            Servo_SetAngle(90); // 舵机回中
            printf("Turn complete\r\n");
        } else {
            // 位置闭环控制速度
            float output = PID_Update(&pid_left, target_angle_left, angle1_deg, control_dt);
            if (output > 100) output = 100;
            if (output < -100) output = -100;
            target_speed_left = output;
            target_speed_right = -output; // 差速转弯
        }
    }

    // 执行速度闭环
    float out_left = PID_Update(&pid_left, target_speed_left, actual_speed_left, control_dt);
    float out_right = PID_Update(&pid_right, target_speed_right, actual_speed_right, control_dt);

    Motor1_Control((int16_t)out_left);
    Motor2_Control((int16_t)out_right);

    // 调试打印（100ms 一次）
    static uint32_t last_print = 0;
    if (now - last_print > 100) {
        printf("State:%d, L:%.1f rpm, R:%.1f rpm, angle:%.1f\r\n",
						current_state, actual_speed_left, actual_speed_right, angle1_deg);
        last_print = now;
    }
	}
void PWM_Process(void)
{
	TIM3->ARR = 999;
	TIM3->CCR1 = 500;
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
	CRSF_Init();
	I2C1_Init();
	I2C2_Init();

	// 启动 PWM 输出
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

//	Servo_Init();
//  Servo_SetAngle(90); // 初始中位

//  // 初始化 PID 参数（速度环）
//  PID_Init(&pid_left, 0.5f, 0.1f, 0.05f, -100, 100);
//  PID_Init(&pid_right, 0.5f, 0.1f, 0.05f, -100, 100);

//  // 启动串口接收
//  HAL_UART_Receive_IT(&huart1, rx_buffer, 1);
//  printf("System Ready\r\n");
//	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		PWM_Process();
		
		
//    // 处理 CRSF 数据
//    CRSF_Process();

//    // 检查状态是否变化
//    if (crsf_state != last_state) {
//        last_state = crsf_state;
//        current_state = crsf_state;   // 将遥控器状态赋值给控制状态
//        new_state_flag = 1;           // 触发状态处理
//    }
//    // 状态更新
//    if (new_state_flag) {
//        new_state_flag = 0;
//        Process_State();
//    }

//    // 控制循环（10ms）
//    uint32_t now = HAL_GetTick();
//    if (now - last_tick >= 10) {
//        control_dt = (now - last_tick) / 1000.0f;
//        last_tick = now;

//        Update_Encoder();      // 读取编码器
////        PID_Control();         // 执行 PID 控制
//    }
		
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
