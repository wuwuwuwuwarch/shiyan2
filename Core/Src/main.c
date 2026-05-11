/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdio.h>
#include "button_handler.h"
#include "hm10_ble.h"
#include "oled_display.h"
#include "positioning.h"
#include "qmc5883l.h"
#include "gyro_only_heading.h"
#include <string.h>

UART_HandleTypeDef huart2;
UART_HandleTypeDef huart1;  // 新增USART1用于传感器数据输出
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;    // I2C2 专用于 OLED
TIM_HandleTypeDef htim6;    // TIM6 用于10ms定时中断更新陀螺仪航向

static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART1_UART_Init(void);  // 新增USART1初始化函数
static void MX_TIM6_Init(void);

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

// ★ 前向声明：I2C总线恢复函数（定义在文件后面，但I2C恢复代码块中需要调用）
static void I2C1_BusRecovery(void);

/* 重定向printf到USART1 */
int __io_putchar(int ch)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 100);
    return ch;
}

int __io_getchar(void)
{
    uint8_t ch = 0;
    HAL_UART_Receive(&huart1, &ch, 1, 100);
    return ch;
}

/* 传感器诊断函数（精简版） */
static void Sensor_Diagnostic(void)
{
    uint8_t qmc_ok = 0, mpu_ok = 0;
    
    // QMC5883L (0x0D)
    if (HAL_I2C_IsDeviceReady(&hi2c1, 0x0D << 1, 1, 10) == HAL_OK) {
        uint8_t qmc_id = QMC5883L_GetID();
        int16_t mx, my, mz;
        if (QMC5883L_GetData(&mx, &my, &mz) == HAL_OK) {
            qmc_ok = 1;
            printf("DIAG: QMC5883L=OK ID=0x%02X RAW=(%d,%d,%d)\r\n", qmc_id, mx, my, mz);
        }
    }
    if (!qmc_ok) printf("DIAG: QMC5883L=FAIL\r\n");
    
    // MPU6500 (0x68)
    if (HAL_I2C_IsDeviceReady(&hi2c1, 0x68 << 1, 1, 10) == HAL_OK) {
        uint8_t mpu_id = MPU9250_GetID();
        MPU9250_Data mpu_data;
        if (MPU9250_ReadData(&mpu_data) == MPU9250_OK) {
            mpu_ok = 1;
            printf("DIAG: MPU6500=OK ID=0x%02X A=(%.2f,%.2f,%.2f)g G=(%.1f,%.1f,%.1f)deg/s\r\n",
                   mpu_id, mpu_data.ax, mpu_data.ay, mpu_data.az,
                   mpu_data.gx, mpu_data.gy, mpu_data.gz);
        }
    }
    if (!mpu_ok) printf("DIAG: MPU6500=FAIL\r\n");
}

static void I2C_DiagnosticTest(void)
{
    const uint8_t addresses[] = {0x0D, 0x3C, 0x68, 0x76, 0x77, 0x19, 0x1E};
    printf("I2C TEST: scanning known addresses...\r\n");
    for (uint8_t i = 0; i < sizeof(addresses); i++) {
        uint8_t addr = addresses[i];
        HAL_StatusTypeDef status = HAL_I2C_IsDeviceReady(&hi2c1, addr << 1, 1, 10);
        printf("  0x%02X (7-bit) %s\r\n", addr, status == HAL_OK ? "OK" : "FAIL");
    }
    printf("I2C TEST: done.\r\n");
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
  MX_I2C2_Init();         // I2C2 先初始化，专用于 OLED
  MX_I2C1_Init();         // I2C1 用于传感器（MPU9250/QMC5883L）
  MX_USART2_UART_Init();
  MX_USART1_UART_Init();  // 初始化USART1用于传感器数据输出
  MX_TIM6_Init();         // TIM6 10ms定时中断，用于陀螺仪航向积分
  /* USER CODE BEGIN 2 */
  
  printf("\r\n===== POSITIONING SYSTEM =====\r\n");
  
  Button_Init();
  I2C_DiagnosticTest();
  OLED_Init(&hi2c2);      // OLED 使用独立的 I2C2 总线

  OLED_Clear();
  OLED_ShowString(0, 0, "BOOT OK", FONT_SIZE_6x8);
  OLED_ShowString(0, 16, "Starting...", FONT_SIZE_6x8);
  OLED_Refresh();
  HAL_Delay(300);

  Beacon_Init();
  
  Positioning_InitCompass(&hi2c1);
  
  // 初始化纯陀螺仪航向计算器
  GyroOnlyHeading_Init();
  
  // 立即校准陀螺仪零偏
  GyroOnlyHeading_Calibrate(50);
  
  // 重置纯陀螺仪航向为0度
  GyroOnlyHeading_ResetHeading(0.0f);
  
  // 执行传感器诊断
  Sensor_Diagnostic();
  
  HM10_Init(&huart2);
  HM10_StartScan();
  
  // 启动 TIM6 定时中断（10ms），开始自动积分陀螺仪航向
  HAL_TIM_Base_Start_IT(&htim6);
  
  printf("Ready.\r\n");

  OLED_ShowNavigationPanel(BEACON_1_NAME, 0.0f,
                           BEACON_2_NAME, 0.0f,
                           BEACON_3_NAME, 0.0f,
                           0.0f,
                           BEACON_1_NAME,
                           0.0f,
                           0.0f,
                           "Press point to scan",
                           "No point yet");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  {
    while (1)
    {
      if (!HM10_IsScanning()) {
        HM10_StartScan();
      }

      HM10_ProcessData();
      
      // ★ 新增：HM-10 看门狗检测 - 如果长时间未收到数据，自动恢复
      HM10_WatchdogCheck();
      
      Button_Process();

      // ★ 关键修复：在主循环中处理陀螺仪积分（读取I2C + 积分）
      // TIM6中断只设置标记，实际I2C读取在此完成，避免总线竞争
      static uint8_t s_gyroErrorCount = 0;
      static uint8_t s_i2cRecoveryInProgress = 0;
      
      if (!s_i2cRecoveryInProgress) {
          uint8_t gyro_ok = GyroOnlyHeading_Process();
          
          if (!gyro_ok) {
              s_gyroErrorCount++;
              // 连续失败超过20次（约200ms），触发I2C总线恢复
              if (s_gyroErrorCount >= 20) {
                  printf("I2C1: Gyro failed %u times, triggering bus recovery!\r\n", s_gyroErrorCount);
                  s_i2cRecoveryInProgress = 1;
              }
          } else {
              // 成功一次就清零错误计数
              if (s_gyroErrorCount > 0) {
                  s_gyroErrorCount = 0;
              }
          }
      } else {
          // 执行I2C总线恢复
          printf("I2C1: Bus recovery in progress...\r\n");
          
          // 停止I2C外设
          HAL_I2C_DeInit(&hi2c1);
          
          // 执行总线恢复（发送9个时钟脉冲+STOP条件）
          I2C1_BusRecovery();
          
          // 重新初始化I2C外设
          MX_I2C1_Init();
          
          // 重新初始化传感器
          Positioning_InitCompass(&hi2c1);
          
          // 重新校准陀螺仪零偏
          GyroOnlyHeading_Calibrate(30);
          
          printf("I2C1: Bus recovery complete!\r\n");
          
          s_gyroErrorCount = 0;
          s_i2cRecoveryInProgress = 0;
      }

      // 从陀螺仪获取最新航向（GYRO_REL）
      g_currentAzimuth = GyroOnlyHeading_GetRelativeHeading();

      // 位置更新定时器（每100ms更新一次，独立于OLED刷新，确保距离变化及时反映）
      static uint32_t lastPosUpdate = 0;
      if (g_systemState == STATE_NAVIGATING && HAL_GetTick() - lastPosUpdate >= 100) {
          lastPosUpdate = HAL_GetTick();
          UpdatePhonePositionWithConstraints();
      }

      // 统一 OLED 刷新定时器（每200ms刷新一次，避免阻塞）
      // ★ 修复：在所有状态下都刷新OLED，确保航向实时更新
      static uint32_t lastOledRefresh = 0;
      if (HAL_GetTick() - lastOledRefresh >= 200) {
          lastOledRefresh = HAL_GetTick();
          
          // ★ 如果信标坐标页面处于激活状态，跳过OLED刷新以保持页面显示
          if (Button_IsBeaconPosPageActive()) {
              continue;
          }
          
          if (g_systemState == STATE_NAVIGATING) {
              // 导航模式：显示导航面板（含航向、目标方向、距离）
              // ★ 使用带补偿的航向显示
               float displayHeading = GetCorrectedHeading();
               float targetAzimuth = CalculateTargetAzimuth(g_selectedBeaconIndex);
               // ★ 关键修复：转向角应使用补偿后的航向，与targetAzimuth坐标系对齐
               //    targetAzimuth使用补偿后的信标坐标，所以比较对象也需使用GetCorrectedHeading()
               float turnAngle = NormalizeAngle(targetAzimuth - displayHeading);
               turnAngle = -turnAngle;   // ★ 反转左右，使提示与实际转动一致

              // ★ 前进距离强制使用实时 RSSI 测距，不再用几何距离
              float forwardDistance = (float)Beacon_GetCurrentDistance(g_selectedBeaconIndex);
              
              // 如果实时距离已经很小（<2米），可简化提示
              const char* guide = (g_samplePointCount == 1) ? "Rec Origin" : "Move 2m, mark";
              if (forwardDistance < 2.0f) {
                  // 已接近信标
                  guide = "Near beacon";
                  turnAngle = 0;       // 不提示转向
              }
              
              uint8_t hasDistances = 0;
              if (g_samplePointCount > 0) {
                  for (uint8_t i = 0; i < 3; i++) {
                      if (g_samplePoints[g_samplePointCount - 1].distances[i] > 0) {
                          hasDistances++;
                      }
                  }
              }
              char status[32];
              if (hasDistances < 3) {
                  sprintf(status, "Pending %u pts", g_samplePointCount);
              } else {
                  sprintf(status, "%u points", g_samplePointCount);
              }
              OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                                       g_beacons[1].name, Beacon_GetCurrentDistance(1),
                                       g_beacons[2].name, Beacon_GetCurrentDistance(2),
                                       displayHeading,
                                       g_beacons[g_selectedBeaconIndex].name,
                                       turnAngle,
                                       forwardDistance,
                                       guide,
                                       status);
          } else if (g_systemState == STATE_COLLECTING || g_systemState == STATE_RECORD_ORIGIN) {
              // 采集模式：实时显示航向和信标距离（航向实时更新）
              float forwardDistance = Button_GetStepDistance();
              char status[32];
              sprintf(status, "Points: %u/%d", g_samplePointCount, MAX_SAMPLE_POINTS);
              const char *guide = (g_systemState == STATE_RECORD_ORIGIN) ? "Scanning..." : 
                                  (g_samplePointCount == 1) ? "Origin set, move & mark" : "Move 2m, mark";
              OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                                       g_beacons[1].name, Beacon_GetCurrentDistance(1),
                                       g_beacons[2].name, Beacon_GetCurrentDistance(2),
                                       GetCorrectedHeading(),
                                       g_beacons[g_selectedBeaconIndex].name,
                                       0.0f,
                                       forwardDistance,
                                       guide,
                                       status);
          } else {
              // STATE_IDLE 空闲模式：提前显示距离、RSSI和航向角度
              char status[32];
              sprintf(status, "Idle - Press POINT");
              OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                                       g_beacons[1].name, Beacon_GetCurrentDistance(1),
                                       g_beacons[2].name, Beacon_GetCurrentDistance(2),
                                       GetCorrectedHeading(),
                                       g_beacons[g_selectedBeaconIndex].name,
                                       0.0f,
                                       0.0f,
                                       "Press POINT to start",
                                       status);
          }
      }

      // 每500ms输出传感器数据到串口
      static uint32_t lastSensorPrint = 0;
      if (HAL_GetTick() - lastSensorPrint >= 500) {
          lastSensorPrint = HAL_GetTick();
          
          MPU9250_Data mpu_data;
          MPU9250_Error err = MPU9250_ReadData(&mpu_data);
          
          int16_t mx, my, mz;
          HAL_StatusTypeDef mag_status = QMC5883L_GetData(&mx, &my, &mz);
          
          float gyro_heading = GyroOnlyHeading_GetAbsoluteHeading();
          float gyro_relative = GyroOnlyHeading_GetRelativeHeading();
          
          // 自动设置参考零点（稳定后）
          static uint8_t gyro_reference_set = 0;
          if (!gyro_reference_set && err == MPU9250_OK && fabsf(mpu_data.gz) < 2.0f) {
              static uint32_t stable_count = 0;
              stable_count++;
              if (stable_count > 10) {
                  GyroOnlyHeading_SetReference();
                  gyro_reference_set = 1;
                  stable_count = 0;
              }
          }
          
          const char* dir_gyro = (gyro_relative >= 0) ? "L" : "R";
          if (mag_status == HAL_OK && err == MPU9250_OK) {
              printf("GYRO=%.1f GYRO_REL=%.1f%s GZ=%.1f MAG=(%d,%d,%d)\r\n",
                     gyro_heading, gyro_relative, dir_gyro, mpu_data.gz, mx, my, mz);
          } else if (err == MPU9250_OK) {
              printf("GYRO=%.1f GYRO_REL=%.1f%s GZ=%.1f (MAG FAIL)\r\n",
                     gyro_heading, gyro_relative, dir_gyro, mpu_data.gz);
          } else {
              printf("GYRO=%.1f GYRO_REL=%.1f%s (SENSORS FAIL)\r\n", 
                     gyro_heading, gyro_relative, dir_gyro);
          }
      }
    }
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart2) {
    HM10_UART_RxCallback();
  }
}

/**
  * @brief  I2C总线恢复：在MCU复位后释放卡住的I2C从设备
  * 
  * 问题说明：
  * 当按下RST按钮复位MCU时，I2C从设备(QMC5883L/MPU9250)保持供电，
  * 其I2C状态机可能停留在未完成的传输中（等待时钟脉冲）。
  * 此时重新初始化I2C会通信失败，必须断电重启传感器才能恢复。
  * 
  * 解决方法：
  * 1. 将SCL/SDA引脚切换为GPIO模式
  * 2. 发送9个SCL时钟脉冲，让从设备完成当前状态并释放总线
  * 3. 发送STOP条件（SDA在SCL高电平时从低到高变化）
  * 4. 重新配置为I2C功能引脚
  */
static void I2C1_BusRecovery(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    int i;
    
    // 确保GPIOB时钟已使能
    __HAL_RCC_GPIOB_CLK_ENABLE();
    
    // 1. 将PB6(SCL)和PB7(SDA)配置为开漏输出（低速率）
    GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
    
    // 先确保SCL和SDA都为高（空闲状态）
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(1);
    
    // 2. 发送9个时钟脉冲，释放卡住的从设备
    for (i = 0; i < 9; i++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); // SCL低
        HAL_Delay(1);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // SCL高
        HAL_Delay(1);
    }
    
    // 3. 发送STOP条件：SDA在SCL高电平时从低到高跳变
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); // SDA拉低
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);   // SCL高
    HAL_Delay(1);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET);   // SDA高（产生STOP条件）
    HAL_Delay(1);
    
    // 4. 释放SDA（都置高），让总线进入空闲状态
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
    HAL_Delay(2);
    
    // 恢复I2C引脚配置（由MX_I2C1_Init继续配置）
}

static void I2C1_ResetPeripheral(void)
{
    __HAL_RCC_I2C1_FORCE_RESET();
    __HAL_RCC_I2C1_RELEASE_RESET();
    HAL_Delay(1);
}

static void MX_I2C1_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C1_CLK_ENABLE();
  
  /* USER CODE BEGIN I2C1_Init */
  // ★★★ 关键修复：在初始化I2C外设前，先强制复位外设，再执行总线恢复 ★★★
  I2C1_ResetPeripheral();
  I2C1_BusRecovery();
  HAL_Delay(10);  // 给传感器一些时间稳定
  /* USER CODE END I2C1_Init */

  GPIO_InitStruct.Pin = GPIO_PIN_6 | GPIO_PIN_7;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C1;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    // 再次尝试总线恢复并重新初始化
    I2C1_BusRecovery();
    if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
        Error_Handler();
    }
  }
}

static void MX_I2C2_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_I2C2_CLK_ENABLE();

  // PB10 -> SCL, PB11 -> SDA, 复用功能 AF4
  GPIO_InitStruct.Pin = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;        // OLED 可工作于 400kHz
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
}

static void MX_USART2_UART_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART2_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

static void MX_USART1_UART_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART1_CLK_ENABLE();

  GPIO_InitStruct.Pin = GPIO_PIN_9 | GPIO_PIN_10;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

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
}

/* USER CODE BEGIN 5 */

static void MX_TIM6_Init(void)
{
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim6.Instance = TIM6;
    htim6.Init.Prescaler = 16 - 1;          // 16MHz / 16 = 1MHz (1us)
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 10000 - 1;          // 10000 * 1us = 10ms
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }

    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM6) {
        // ★ 关键修复：中断中只设置标记，不做I2C操作
        // I2C操作在主循环中完成，避免与主循环的I2C总线竞争
        GyroOnlyHeading_TimerTick();
    }
}

/* USER CODE END 5 */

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
  * @param  param: line: assert_param error line number
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
