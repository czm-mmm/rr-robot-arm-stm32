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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <math.h>
#include <float.h>
#include <stdio.h>
#include <string.h>
#include "AS5600.h"
#include "claw.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define PI 3.14159265358979f

#define ARM_BIG 1
#define ARM_SMALL 2

// 大臂限制
#define RR_BIG_MIN (-30.0f)
#define RR_BIG_MAX (210.0f)

// 大小臂夹角不小于35度
#define RR_MIN_ANGLE (35.0f)
#define RR_SAFE_DIFF (180.0f - RR_MIN_ANGLE)

#define MOTOR_MIN_SPEED 0.05f
#define MOTOR_MAX_SPEED 1.5f
#define MOTOR_STEP_COUNT 6400.0f
#define MOTOR_TIMER_CLK 18000000.0f

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

// 串口接收
uint8_t uart_rx_char;
char rx_buffer[100];
uint8_t rx_buffer_index = 0;

// 输入指令后，输出的信息
char control_info_buffer[256];

// 返回的数据
char tx_buffer[512];

volatile uint8_t uart_flag = 0;

// 开始转的角度
float start_angle1 = 0;
float start_angle2 = 0;

// 当前角度
float current_angle1 = 0;
float current_angle2 = 0;

// 目标角度
float target_angle1 = 0;
float target_angle2 = 0;

// 当前速度
float target_speed1 = 0;
float target_speed2 = 0;

uint32_t speed_changed_tick = 0;
uint32_t uart_trans_tick = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_SPI2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM4_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// 串口中断
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    if (!uart_flag)
    {
      // 开始输入第一个字符时，清除上一次的返回信息
      if (rx_buffer_index == 0)
      {
        control_info_buffer[0] = '\0';
      }
      // 换行时交给主循环解析
      if (uart_rx_char == '\r' || uart_rx_char == '\n')
      {
        if (rx_buffer_index > 0)
        {
          rx_buffer[rx_buffer_index] = '\0';
          uart_flag = 1;
        }
      }
      // 退格时删掉一个字符
      else if (uart_rx_char == '\b')
      {
        if (rx_buffer_index > 0)
        {
          rx_buffer_index--;
          rx_buffer[rx_buffer_index] = '\0';
        }
      }
      else
      {
        // 加入收到的字符
        if (rx_buffer_index < sizeof(rx_buffer) - 1)
        {
          rx_buffer[rx_buffer_index] = uart_rx_char;
          rx_buffer_index++;
          rx_buffer[rx_buffer_index] = '\0';
        }
        else
        {
          rx_buffer_index = 0;
          rx_buffer[0] = '\0';
        }
      }
    }

    HAL_UART_Receive_IT(&huart1, &uart_rx_char, 1);
  }
}

// RR解算
uint8_t RR_IK(float x, float y, float L1, float L2, uint8_t solution, float *angle1, float *angle2)
{
  float r = sqrtf(x * x + y * y);

  // 检查目标是否可达
  if (r > L1 + L2 + 0.0001f || r < fabsf(L1 - L2) - 0.0001f)
    return 0;

  // 原点特殊处理
  if (r < 0.0001f)
  {
    if (fabsf(L1 - L2) > 0.0001f)
      return 0;

    *angle1 = 0.0f;
    *angle2 = 180.0f;
    return 1;
  }

  // 计算两个角度之间的几何关系
  float alpha = atan2f(y, x);

  float cos_beta = (r * r + L1 * L1 - L2 * L2) / (2.0f * r * L1);

  // 防止浮点误差
  if (cos_beta > 1.0f)
    cos_beta = 1.0f;
  if (cos_beta < -1.0f)
    cos_beta = -1.0f;

  float beta = acosf(cos_beta);

  // 选择两组解
  if (solution == 0)
    *angle1 = alpha + beta;
  else
    *angle1 = alpha - beta;

  // 计算第二个电机的绝对角度
  float a1 = *angle1;

  float end_x = x - L1 * cosf(a1);
  float end_y = y - L1 * sinf(a1);

  *angle2 = atan2f(end_y, end_x);

  // 弧度转角度
  *angle1 *= 180.0f / PI;
  *angle2 *= 180.0f / PI;

  return 1;
}

// 将角度折算到 0~180 度
static float RR_FoldAngle(float angle)
{
  float a = fmodf(angle, 360.0f);

  if (a < 0.0f)
    a += 360.0f;

  if (a > 180.0f)
    a = 360.0f - a;

  return a;
}

// 计算目标累加角度
// 例如从280，-220转到-280 -220时，小臂都是90度，但实际上小臂需要逆时针转360度
// 这个函数判断如何转才不会和大臂有冲突
uint8_t RR_GetTarget(
    float target1,
    float target2,
    float current1,
    float current2,
    float *out1,
    float *out2)
{
  // 值限制在-180~180
  while (target1 < -180.0f || target1 > +180.0f)
  {
    if (target1 < -180.0f)
      target1 += 360.0f;
    if (target1 > +180.0f)
      target1 -= 360.0f;
  }
  while (target2 < -180.0f || target2 > +180.0f)
  {
    if (target2 < -180.0f)
      target2 += 360.0f;
    if (target2 > +180.0f)
      target2 -= 360.0f;
  }

  // 检查输入范围
  if (current1 < RR_BIG_MIN || current1 > RR_BIG_MAX)
    return 0;

  // 检查当前姿态是否合法
  float current_diff = current2 - current1;

  if (RR_FoldAngle(current_diff) > RR_SAFE_DIFF)
    return 0;

  // 检查目标姿态是否合法
  if (RR_FoldAngle(target2 - target1) > RR_SAFE_DIFF)
    return 0;

  // 当前姿态所在的安全区间
  float band = floorf((current_diff + RR_SAFE_DIFF) / 360.0f);

  float lower = -RR_SAFE_DIFF + 360.0f * band;
  float upper = RR_SAFE_DIFF + 360.0f * band;

  // 寻找最优目标
  int found = 0;

  float best_score = FLT_MAX;
  float best1 = 0.0f;
  float best2 = 0.0f;

  // 大臂只需要检查相差 -360、0、+360 的情况
  for (int k1 = -1; k1 <= 1; k1++)
  {
    float candidate1 = target1 + 360.0f * k1;

    // 大臂机械限位
    if (candidate1 < RR_BIG_MIN || candidate1 > RR_BIG_MAX)
      continue;

    // 当前大臂目标下，小臂所需的相对角度
    float base_diff = target2 - candidate1;

    // 寻找落入当前安全区间的小臂累加角度
    float k2 = ceilf((lower - base_diff) / 360.0f);

    float final_diff = base_diff + 360.0f * k2;

    if (final_diff < lower || final_diff > upper)
      continue;

    float candidate2 = target2 + 360.0f * k2;

    // 再次检查最终姿态
    if (RR_FoldAngle(candidate2 - candidate1) > RR_SAFE_DIFF)
      continue;

    // 以两个关节总转动角度最小为优化目标
    float score = fabsf(candidate1 - current1) + fabsf(candidate2 - current2);

    if (!found || score < best_score)
    {
      found = 1;

      best_score = score;
      best1 = candidate1;
      best2 = candidate2;
    }
  }

  if (!found)
    return 0;

  *out1 = best1;
  *out2 = best2;

  return 1;
}

// 设置电机速度
void Arm_Speed(uint8_t motor, uint8_t direction, float speed)
{
  TIM_HandleTypeDef *htim;
  uint32_t channel;
  GPIO_TypeDef *dir_port;
  uint16_t dir_pin;

  uint32_t arr;
  uint32_t ccr;

  if (speed == 0.0f)
  {
    if (motor == ARM_BIG)
      HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
    else
      HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
  }

  if (speed < MOTOR_MIN_SPEED || speed > MOTOR_MAX_SPEED)
    return;

  // 选择电机
  if (motor == ARM_BIG)
  {
    htim = &htim2;
    channel = TIM_CHANNEL_1;
    dir_port = GPIOA;
    dir_pin = GPIO_PIN_1;
  }
  else
  {
    htim = &htim3;
    channel = TIM_CHANNEL_1;
    dir_port = GPIOA;
    dir_pin = GPIO_PIN_7;
    direction = !direction;
  }

  // 计算 ARR 和 CCR
  arr = (uint32_t)(MOTOR_TIMER_CLK / (MOTOR_STEP_COUNT * speed)) - 1;

  ccr = (arr + 1) / 2;

  // 停止当前 PWM
  HAL_TIM_PWM_Stop(htim, channel);

  // 设置方向
  HAL_GPIO_WritePin(dir_port, dir_pin, direction ? GPIO_PIN_SET : GPIO_PIN_RESET);

  // 设置 PWM 参数
  __HAL_TIM_SET_AUTORELOAD(htim, arr);
  __HAL_TIM_SET_COMPARE(htim, channel, ccr);

  // 清零计数器
  __HAL_TIM_SET_COUNTER(htim, 0);

  // 启动 PWM
  HAL_TIM_PWM_Start(htim, channel);

  return;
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
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */

  // 开启串口中断
  HAL_UART_Receive_IT(&huart1, &uart_rx_char, 1);

  HAL_UART_Transmit(&huart1, (uint8_t *)"\033[2J", 4, 100);

  // 停止电机
  Arm_Speed(ARM_BIG, 1, 0.0);
  Arm_Speed(ARM_SMALL, 1, 0.0);

  // 读一次角度
  if (AS5600_ReadTotalAngle(ARM_BIG, &current_angle1) == 0 || AS5600_ReadTotalAngle(ARM_SMALL, &current_angle2) == 0)
  {
    HAL_UART_Transmit(&huart1, (uint8_t *)"CAN NOT READ ANGLE\r\n", 20, 100);
    while (1)
    {
      HAL_Delay(1);
    }
  }

  // 初始化
  // 相当于HOME的内容
  do
  {
    float angle1, angle2;
    uint8_t target_calc_ok = RR_GetTarget(90, 90, current_angle1, current_angle2, &angle1, &angle2);
    if (target_calc_ok)
    {
      // 设置为目标
      start_angle1 = current_angle1;
      start_angle2 = current_angle2;
      target_angle1 = angle1;
      target_angle2 = angle2;

      sprintf(control_info_buffer, "INIT DONE");
    }
    else
    {
      HAL_UART_Transmit(&huart1, (uint8_t *)"CAN NOT GO HOME\r\n", 20, 100);
      while (1)
      {
        HAL_Delay(1);
      }
    }
  } while (0);

  // 初始化夹爪
  claw_init();

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 读取编码器角度
    uint8_t arm_big_angle_ok = AS5600_ReadTotalAngle(ARM_BIG, &current_angle1);
    uint8_t arm_small_angle_ok = AS5600_ReadTotalAngle(ARM_SMALL, &current_angle2);

    // 如果读不到，把目标角度设为当前角度（使后面计算速度为0）
    if (!arm_big_angle_ok)
    {
      target_angle1 = current_angle1;
    }
    if (!arm_small_angle_ok)
    {
      target_angle2 = current_angle2;
    }

    // 串口收到完整指令
    if (uart_flag)
    {
      char cmd[10];
      float arg1, arg2;

      sscanf(rx_buffer, "%8s", cmd);

      uint8_t unknown_flag = 0;

      switch (cmd[0])
      {
      case 'C':
        // 关闭夹爪
        if (strcmp(cmd, "CLOSE") == 0)
        {
          if (claw_close())
          {
            sprintf(control_info_buffer, "CLAW CLOSE");
          }
          else
          {
            sprintf(control_info_buffer, "CAN NOT CLOSE");
          }
        }
        // 夹爪设置零点
        else if (strcmp(cmd, "CZERO") == 0)
        {
          if (claw_set_open_reference())
          {
            sprintf(control_info_buffer, "CLAW ZERO");
          }
          else
          {
            sprintf(control_info_buffer, "CAN NOT ZERO");
          }
        }
        else
        {
          unknown_flag = 1;
        }
        break;

      case 'O':
        // 打开夹爪
        if (strcmp(cmd, "OPEN") == 0)
        {
          if (claw_open())
          {
            sprintf(control_info_buffer, "CLAW OPEN");
          }
          else
          {
            sprintf(control_info_buffer, "CAN NOT OPEN");
          }
        }
        else
        {
          unknown_flag = 1;
        }
        break;

      // 回原点
      case 'H':
        if (strcmp(cmd, "HOME") == 0)
        {
          float angle1, angle2;
          uint8_t target_calc_ok = RR_GetTarget(90, 90, current_angle1, current_angle2, &angle1, &angle2);
          if (target_calc_ok)
          {
            // 设置为目标
            start_angle1 = current_angle1;
            start_angle2 = current_angle2;
            target_angle1 = angle1;
            target_angle2 = angle2;
            sprintf(control_info_buffer, "OK");
          }
          else
          {
            sprintf(control_info_buffer, "CALC TARGET ERR");
          }
        }
        else
        {
          unknown_flag = 1;
        }
        break;

      case 'G':
        // 旋转到指定角度
        if (strcmp(cmd, "GO") == 0)
        {
          if (sscanf(rx_buffer, "%*s %f %f", &arg1, &arg2) == 2)
          {
            float raw_angle1, raw_angle2, angle1, angle2;
            raw_angle1 = arg1;
            raw_angle2 = arg2;

            // 获取实际要转到的角度
            uint8_t target_calc_ok = RR_GetTarget(raw_angle1, raw_angle2, current_angle1, current_angle2, &angle1, &angle2);
            if (target_calc_ok)
            {
              sprintf(control_info_buffer, "FROM\t%.02f\t%.02f\r\nTO\t%.02f\t%.02f", (float)current_angle1, (float)current_angle2, (float)angle1, (float)angle2);

              // 设置为目标
              start_angle1 = current_angle1;
              start_angle2 = current_angle2;
              target_angle1 = angle1;
              target_angle2 = angle2;
            }
            else
            {
              sprintf(control_info_buffer, "CALC TARGET ERR");
            }
          }
        }
        // 移动到指定坐标
        else if (strcmp(cmd, "GOTO") == 0)
        {
          if (sscanf(rx_buffer, "%*s %f %f", &arg1, &arg2) == 2)
          {
            float raw_angle1, raw_angle2, angle1, angle2;

            // x大于0时用正解，小于0时用反解
            uint8_t solution = 0;
            if (arg1 >= 0)
              solution = 0;
            else
              solution = 1;

            // ik解算
            uint8_t ik_calc_ok = RR_IK(arg1, arg2, 280, 220, solution, &raw_angle1, &raw_angle2);
            if (ik_calc_ok)
            {

              // 获取实际要转到的角度
              uint8_t target_calc_ok = RR_GetTarget(raw_angle1, raw_angle2, current_angle1, current_angle2, &angle1, &angle2);
              if (target_calc_ok)
              {
                sprintf(control_info_buffer, "FROM\t%.02f\t%.02f\r\nTO\t%.02f\t%.02f", (float)current_angle1, (float)current_angle2, (float)angle1, (float)angle2);

                // 设置为目标
                start_angle1 = current_angle1;
                start_angle2 = current_angle2;
                target_angle1 = angle1;
                target_angle2 = angle2;
              }
              else
              {
                sprintf(control_info_buffer, "CALC TARGET ERR");
              }
            }
            else
            {
              sprintf(control_info_buffer, "CALC IK ERR");
            }
          }
        }
        else
        {
          unknown_flag = 1;
        }
        break;

      case 'S':
        // 直接停止运动
        if (strcmp(cmd, "STOP") == 0)
        {
          target_angle1 = current_angle1;
          target_angle2 = current_angle2;
          sprintf(control_info_buffer, "STOPPED");
        }
        // 输出信息
        else if (strcmp(cmd, "STATUS") == 0)
        {
          sprintf(control_info_buffer, "CURRENT ANGLE\t%.2f\t%.2f\r\nTARGET ANGLE\t%.2f\t%.2f\r\nSPEED (r/s)\t%.2f\t%.2f", current_angle1, current_angle2, target_angle1, target_angle2, target_speed1, target_speed2);
        }
        else
        {
          unknown_flag = 1;
        }
        break;

      default:
        unknown_flag = 1;
        break;
      }

      if (unknown_flag)
        sprintf(control_info_buffer, "UNKNOWN CMD");

      rx_buffer_index = 0;
      uart_flag = 0;
    }

    uint32_t now = HAL_GetTick();

    // 1ms刷新一次电机速度
    if (now - speed_changed_tick >= 1)
    {
      speed_changed_tick = now;

      // 离起点的距离（绝对值）
      float start_error1_abs = fabsf(start_angle1 - current_angle1);
      float start_error2_abs = fabsf(start_angle2 - current_angle2);

      // 离目标的距离
      float target_error1 = target_angle1 - current_angle1;
      float target_error2 = target_angle2 - current_angle2;

      // 离目标的距离（绝对值）
      float target_error1_abs = fabsf(target_error1);
      float target_error2_abs = fabsf(target_error2);

      // 起始前20度加速，后40度减速
      float speed1 = 1.0f * fminf(start_error1_abs / 20.0f, target_error1_abs / 40.0f);
      float speed2 = 1.0f * fminf(start_error2_abs / 20.0f, target_error2_abs / 40.0f);

      // 限制最大速度
      if (speed1 > 1.0f)
        speed1 = 1.0f;
      if (speed2 > 1.0f)
        speed2 = 1.0f;

      // 限制最小速度
      if (speed1 <= 0.05f)
        speed1 = 0.05f;
      if (speed2 <= 0.05f)
        speed2 = 0.05f;

      // 双臂同步速度调整
      // 让双臂同时到达位置
      if (target_error1_abs > target_error2_abs && target_error1_abs != 0.0f)
      {
        speed2 *= target_error2_abs / target_error1_abs;
      }
      else if (target_error2_abs > target_error1_abs && target_error2_abs != 0.0f)
      {
        speed1 *= target_error1_abs / target_error2_abs;
      }

      // 再次限制最小速度
      if (speed1 <= 0.05f)
        speed1 = 0.05f;
      if (speed2 <= 0.05f)
        speed2 = 0.05f;

      // 防抖
      if (target_error1_abs < 0.5)
        speed1 = 0.0f;
      if (target_error2_abs < 0.5)
        speed2 = 0.0f;

      // 大臂电机
      if (fabsf(speed1 - target_speed1) > 0.01)
      {
        target_speed1 = speed1;
        Arm_Speed(ARM_BIG, target_error1 < 0 ? 0 : 1, speed1);
      }

      // 小臂电机
      if (fabsf(speed2 - target_speed2) > 0.01)
      {
        target_speed2 = speed2;
        Arm_Speed(ARM_SMALL, target_error2 < 0 ? 0 : 1, speed2);
      }

      // 100ms刷新一次终端
      if (now - uart_trans_tick >= 100)
      {
        uart_trans_tick = now;
        char current_angle1_str[8];
        char current_angle2_str[8];
        sprintf(current_angle1_str, "%.02f", current_angle1);
        sprintf(current_angle2_str, "%.02f", current_angle2);
        sprintf(tx_buffer,
                "\033[H" // 清屏
                "--------------------\033[K\r\n"
                "%s -> %.2f [%.2f r/s]\033[K\r\n"
                "%s -> %.2f [%.2f r/s]\033[K\r\n"
                "--------------------\033[K\r\n"
                "%s_\033[K\r\n"
                "--------------------\033[K\r\n"
                "%s"
                "\033[0J",
                arm_big_angle_ok ? current_angle1_str : "UNKNOWN", target_angle1, speed1, // 如果没读到角度，显示UNKNOWN
                arm_small_angle_ok ? current_angle2_str : "UNKNOWN", target_angle2, speed2,
                rx_buffer,
                control_info_buffer);
        HAL_UART_Transmit(&huart1, (uint8_t *)tx_buffer, strlen(tx_buffer), 100);
      }
    }

    // char str2[64];

    // sprintf(str2, "%.03f | %.03f\r\n", (float)current_angle1, (float)current_angle2);

    // HAL_UART_Transmit(&huart1, (uint8_t *)str2, strlen(str2), 100);
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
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
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief I2C1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 400000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */
}

/**
 * @brief I2C2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */
}

/**
 * @brief SPI2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_16BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 10;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */
}

/**
 * @brief TIM1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 71;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 999;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
}

/**
 * @brief TIM2 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 3;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 28124;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 14062;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);
}

/**
 * @brief TIM3 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 3;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 28124;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim3, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 14062;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);
}

/**
 * @brief TIM4 Initialization Function
 * @param None
 * @retval None
 */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 71;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 999;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);
}

/**
 * @brief USART1 Initialization Function
 * @param None
 * @retval None
 */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */
}

/**
 * @brief GPIO Initialization Function
 * @param None
 * @retval None
 */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, M1_DIR_Pin | M2_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(CLAW_DIR_GPIO_Port, CLAW_DIR_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, CLAW_CS_Pin | CLAW_EN_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : M1_DIR_Pin M2_DIR_Pin */
  GPIO_InitStruct.Pin = M1_DIR_Pin | M2_DIR_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : CLAW_DIR_Pin CLAW_CS_Pin CLAW_EN_Pin */
  GPIO_InitStruct.Pin = CLAW_DIR_Pin | CLAW_CS_Pin | CLAW_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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
#ifdef USE_FULL_ASSERT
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
