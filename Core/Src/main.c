/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MPU6500 - Roll & Pitch Kalman Filter
  ******************************************************************************
  */

#include "main.h"
#include <stdio.h>
#include <math.h>
#include <string.h>

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1;
UART_HandleTypeDef huart1;
PCD_HandleTypeDef hpcd_USB_FS;

/* USER CODE BEGIN PV */

#define MPU6500_ADDR        (0x68 << 1)

#define WHO_AM_I_REG        0x75
#define PWR_MGMT_1_REG      0x6B
#define GYRO_CONFIG_REG     0x1B

#define GYRO_XOUT_H         0x43
#define GYRO_YOUT_H         0x45

#define ACCEL_XOUT_H        0x3B
#define ACCEL_YOUT_H        0x3D
#define ACCEL_ZOUT_H        0x3F


#define GYRO_SENSITIVITY    131.0f


#define LPF_CUTOFF_HZ       20.0f
#define PI                  3.14159265359f


#define KALMAN_Q            0.01f
#define KALMAN_R            0.5f


#define CALIBRATION_SAMPLES 1000
int64_t gyro_x_sum;
int64_t gyro_y_sum;
int64_t accel_x_sum;
int64_t accel_y_sum;
int i;



char uart_buffer[200];
uint16_t uart_length;
  
	

int16_t gyro_x_raw;
int16_t gyro_y_raw;

int16_t accel_x_raw;
int16_t accel_y_raw;
int16_t accel_z_raw;


int32_t gyro_x_offset;
int32_t gyro_y_offset;

int32_t accel_x_offset;
int32_t accel_y_offset;


int32_t gyro_x_corrected;
int32_t gyro_y_corrected;

int32_t accel_x_corrected;
int32_t accel_y_corrected;


float gyro_x;
float gyro_y;

float accel_x;
float accel_y;
float accel_z;


float roll_acc_angle;
float pitch_acc_angle;


float roll_acc_lpf;
float pitch_acc_lpf;

float lpf_alpha;
float RC;


float roll_kalman;
float roll_P;
float roll_K;
float roll_prediction;


float pitch_kalman;
float pitch_P;
float pitch_K;
float pitch_prediction;


uint32_t previous_time;
uint32_t current_time;
float dt;



long gyro_x_send;
long gyro_y_send;

long roll_acc_send;
long roll_lpf_send;
long roll_kalman_send;

long pitch_acc_send;
long pitch_lpf_send;
long pitch_kalman_send;


uint8_t config_data;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USB_PCD_Init(void);

/* USER CODE BEGIN PFP */

int16_t MPU6500_Read16(uint8_t reg);
void UART_Send(char *text);

/* USER CODE END PFP */


/* USER CODE BEGIN 0 */

int16_t MPU6500_Read16(uint8_t reg)
{
    uint8_t data[2];

    HAL_I2C_Mem_Read(&hi2c1,MPU6500_ADDR,reg,I2C_MEMADD_SIZE_8BIT,data,2,HAL_MAX_DELAY);

    return (int16_t)((data[0] << 8) | data[1]);
}



void UART_Send(char *text)
{
    HAL_UART_Transmit(&huart1,(uint8_t *)text,strlen(text),HAL_MAX_DELAY);
}


/* USER CODE END 0 */


int main(void)
{
    /* MCU Configuration------------------------------------------------------*/

    HAL_Init();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_SPI1_Init();
    MX_USART1_UART_Init();
    MX_USB_PCD_Init();


    /* USER CODE BEGIN 2 */

    config_data = 0x00;

    HAL_I2C_Mem_Write(&hi2c1, MPU6500_ADDR,PWR_MGMT_1_REG,I2C_MEMADD_SIZE_8BIT,&config_data,1, HAL_MAX_DELAY);

    HAL_Delay(100);


 
    config_data = 0x00;

    HAL_I2C_Mem_Write( &hi2c1, MPU6500_ADDR, GYRO_CONFIG_REG,  I2C_MEMADD_SIZE_8BIT, &config_data, 1,HAL_MAX_DELAY);

    UART_Send("\r\n");
    UART_Send("MPU6500 Roll + Pitch\r\n");
    UART_Send("Calibration...\r\n");

    gyro_x_sum = 0;
    gyro_y_sum = 0;

    accel_x_sum = 0;
    accel_y_sum = 0;


    for (i = 0; i < CALIBRATION_SAMPLES; i++)
    {
        gyro_x_raw = MPU6500_Read16(GYRO_XOUT_H);
        gyro_y_raw = MPU6500_Read16(GYRO_YOUT_H);

        accel_x_raw = MPU6500_Read16(ACCEL_XOUT_H);
        accel_y_raw = MPU6500_Read16(ACCEL_YOUT_H);

        gyro_x_sum += gyro_x_raw;
        gyro_y_sum += gyro_y_raw;

        accel_x_sum += accel_x_raw;
        accel_y_sum += accel_y_raw;

        HAL_Delay(2);
    }


    gyro_x_offset = (int32_t)(gyro_x_sum / CALIBRATION_SAMPLES);
    gyro_y_offset = (int32_t)(gyro_y_sum / CALIBRATION_SAMPLES);

    accel_x_offset = (int32_t)(accel_x_sum / CALIBRATION_SAMPLES);
    accel_y_offset = (int32_t)(accel_y_sum / CALIBRATION_SAMPLES);


    UART_Send("Calibration done.\r\n");



		
		
    roll_acc_lpf = 0.0f;
    pitch_acc_lpf = 0.0f;


   
		

    roll_kalman = 0.0f;
    roll_P = 1.0f;

    pitch_kalman = 0.0f;
    pitch_P = 1.0f;


    
    RC = 1.0f / (2.0f * PI * LPF_CUTOFF_HZ);


    /* CSV header */
    UART_Send(
        "time,gx,gy,roll_acc,roll_lpf,roll_kalman,"
        "pitch_acc,pitch_lpf,pitch_kalman\r\n"
    );


    previous_time = HAL_GetTick();


    /* USER CODE END 2 */


    while (1)
    {
       
        gyro_x_raw = MPU6500_Read16(GYRO_XOUT_H);
        gyro_y_raw = MPU6500_Read16(GYRO_YOUT_H);

        accel_x_raw = MPU6500_Read16(ACCEL_XOUT_H);
        accel_y_raw = MPU6500_Read16(ACCEL_YOUT_H);
        accel_z_raw = MPU6500_Read16(ACCEL_ZOUT_H);
			


        gyro_x_corrected =(int32_t)gyro_x_raw - gyro_x_offset;

        gyro_y_corrected =(int32_t)gyro_y_raw - gyro_y_offset;

        accel_x_corrected =(int32_t)accel_x_raw - accel_x_offset;

        accel_y_corrected =(int32_t)accel_y_raw - accel_y_offset;


			

        gyro_x =(float)gyro_x_corrected / GYRO_SENSITIVITY;

        gyro_y =(float)gyro_y_corrected / GYRO_SENSITIVITY;




        accel_x = (float)accel_x_corrected;
        accel_y = (float)accel_y_corrected;
        accel_z = (float)accel_z_raw;


       

        current_time = HAL_GetTick();

        dt =(float)(current_time - previous_time) / 1000.0f;

        previous_time = current_time;


        /* Safety */
        if (dt <= 0.0f)
        {dt = 0.005f;}

        if (dt > 0.1f)
        {dt = 0.005f;}



				
        roll_acc_angle = atan2f( accel_y,accel_z ) * 57.2957795f;

        pitch_acc_angle = atan2f( -accel_x, sqrtf( accel_y * accel_y + accel_z * accel_z)) * 57.2957795f;


			

        lpf_alpha = dt / (RC + dt);
        roll_acc_lpf = lpf_alpha * roll_acc_angle + (1.0f - lpf_alpha) * roll_acc_lpf;


				pitch_acc_lpf = lpf_alpha * pitch_acc_angle +(1.0f - lpf_alpha) * pitch_acc_lpf;




        roll_prediction = roll_kalman + gyro_x * dt;

        roll_P = roll_P + KALMAN_Q;

        roll_K = roll_P / (roll_P + KALMAN_R);

        roll_kalman = roll_prediction + roll_K * (roll_acc_lpf - roll_prediction);

        roll_P = (1.0f - roll_K) * roll_P;




        pitch_prediction = pitch_kalman + gyro_y * dt;

        pitch_P = pitch_P + KALMAN_Q;

        pitch_K = pitch_P /(pitch_P + KALMAN_R);

        pitch_kalman = pitch_prediction + pitch_K * (pitch_acc_lpf - pitch_prediction);

        pitch_P = (1.0f - pitch_K) * pitch_P;



        gyro_x_send = (long)(gyro_x * 100.0f);

        gyro_y_send = (long)(gyro_y * 100.0f);


        roll_acc_send =(long)(roll_acc_angle * 100.0f);

        roll_lpf_send =(long)(roll_acc_lpf * 100.0f);

        roll_kalman_send =(long)(roll_kalman * 100.0f);


        pitch_acc_send =(long)(pitch_acc_angle * 100.0f);

        pitch_lpf_send =(long)(pitch_acc_lpf * 100.0f);

        pitch_kalman_send =(long)(pitch_kalman * 100.0f);


        uart_length = sprintf(
            uart_buffer,
            "%lu,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld\r\n",

            (unsigned long)current_time,

            gyro_x_send,
            gyro_y_send,

            roll_acc_send,
            roll_lpf_send,
            roll_kalman_send,

            pitch_acc_send,
            pitch_lpf_send,
            pitch_kalman_send
        );


        HAL_UART_Transmit(
            &huart1,
            (uint8_t *)uart_buffer,
            uart_length,
            HAL_MAX_DELAY
        );


        /* ~200 Hz nominal */
        HAL_Delay(5);
    }
}


/**
  * @brief System Clock Configuration
  */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    RCC_OscInitStruct.OscillatorType =
        RCC_OSCILLATORTYPE_HSE;

    RCC_OscInitStruct.HSEState =
        RCC_HSE_BYPASS;

    RCC_OscInitStruct.HSIState =
        RCC_HSI_ON;

    RCC_OscInitStruct.HSICalibrationValue =
        RCC_HSICALIBRATION_DEFAULT;

    RCC_OscInitStruct.PLL.PLLState =
        RCC_PLL_ON;

    RCC_OscInitStruct.PLL.PLLSource =
        RCC_PLLSOURCE_HSE;

    RCC_OscInitStruct.PLL.PLLMUL =
        RCC_PLL_MUL6;

    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }


    RCC_ClkInitStruct.ClockType =
        RCC_CLOCKTYPE_HCLK |
        RCC_CLOCKTYPE_SYSCLK |
        RCC_CLOCKTYPE_PCLK1 |
        RCC_CLOCKTYPE_PCLK2;

    RCC_ClkInitStruct.SYSCLKSource =
        RCC_SYSCLKSOURCE_PLLCLK;

    RCC_ClkInitStruct.AHBCLKDivider =
        RCC_SYSCLK_DIV1;

    RCC_ClkInitStruct.APB1CLKDivider =
        RCC_HCLK_DIV2;

    RCC_ClkInitStruct.APB2CLKDivider =
        RCC_HCLK_DIV1;


    if (HAL_RCC_ClockConfig(
            &RCC_ClkInitStruct,
            FLASH_LATENCY_1) != HAL_OK)
    {
        Error_Handler();
    }


    PeriphClkInit.PeriphClockSelection =
        RCC_PERIPHCLK_USB |
        RCC_PERIPHCLK_USART1 |
        RCC_PERIPHCLK_I2C1;

    PeriphClkInit.Usart1ClockSelection =
        RCC_USART1CLKSOURCE_PCLK2;

    PeriphClkInit.I2c1ClockSelection =
        RCC_I2C1CLKSOURCE_HSI;

    PeriphClkInit.USBClockSelection =
        RCC_USBCLKSOURCE_PLL;


    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit)
        != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief I2C1 Initialization
  */
static void MX_I2C1_Init(void)
{
    hi2c1.Instance = I2C1;

    hi2c1.Init.Timing =
        0x00201D2B;

    hi2c1.Init.OwnAddress1 =
        0;

    hi2c1.Init.AddressingMode =
        I2C_ADDRESSINGMODE_7BIT;

    hi2c1.Init.DualAddressMode =
        I2C_DUALADDRESS_DISABLE;

    hi2c1.Init.OwnAddress2 =
        0;

    hi2c1.Init.OwnAddress2Masks =
        I2C_OA2_NOMASK;

    hi2c1.Init.GeneralCallMode =
        I2C_GENERALCALL_DISABLE;

    hi2c1.Init.NoStretchMode =
        I2C_NOSTRETCH_DISABLE;

    if (HAL_I2C_Init(&hi2c1) != HAL_OK)
    {
        Error_Handler();
    }


    if (HAL_I2CEx_ConfigAnalogFilter(
            &hi2c1,
            I2C_ANALOGFILTER_ENABLE) != HAL_OK)
    {
        Error_Handler();
    }


    if (HAL_I2CEx_ConfigDigitalFilter(
            &hi2c1,
            0) != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief SPI1 Initialization
  */
static void MX_SPI1_Init(void)
{
    hspi1.Instance = SPI1;

    hspi1.Init.Mode =
        SPI_MODE_MASTER;

    hspi1.Init.Direction =
        SPI_DIRECTION_2LINES;

    hspi1.Init.DataSize =
        SPI_DATASIZE_4BIT;

    hspi1.Init.CLKPolarity =
        SPI_POLARITY_LOW;

    hspi1.Init.CLKPhase =
        SPI_PHASE_1EDGE;

    hspi1.Init.NSS =
        SPI_NSS_SOFT;

    hspi1.Init.BaudRatePrescaler =
        SPI_BAUDRATEPRESCALER_2;

    hspi1.Init.FirstBit =
        SPI_FIRSTBIT_MSB;

    hspi1.Init.TIMode =
        SPI_TIMODE_DISABLE;

    hspi1.Init.CRCCalculation =
        SPI_CRCCALCULATION_DISABLE;

    hspi1.Init.CRCPolynomial =
        7;

    if (HAL_SPI_Init(&hspi1) != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief USART1 Initialization
  */
static void MX_USART1_UART_Init(void)
{
    huart1.Instance =
        USART1;

    huart1.Init.BaudRate =
        38400;

    huart1.Init.WordLength =
        UART_WORDLENGTH_8B;

    huart1.Init.StopBits =
        UART_STOPBITS_1;

    huart1.Init.Parity =
        UART_PARITY_NONE;

    huart1.Init.Mode =
        UART_MODE_TX_RX;

    huart1.Init.HwFlowCtl =
        UART_HWCONTROL_NONE;

    huart1.Init.OverSampling =
        UART_OVERSAMPLING_16;

    huart1.Init.OneBitSampling =
        UART_ONE_BIT_SAMPLE_DISABLE;

    huart1.AdvancedInit.AdvFeatureInit =
        UART_ADVFEATURE_NO_INIT;

    if (HAL_UART_Init(&huart1) != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief USB PCD Initialization
  */
static void MX_USB_PCD_Init(void)
{
    hpcd_USB_FS.Instance =
        USB;

    hpcd_USB_FS.Init.dev_endpoints =
        8;

    hpcd_USB_FS.Init.speed =
        PCD_SPEED_FULL;

hpcd_USB_FS.Init.ep0_mps = 8;

    hpcd_USB_FS.Init.low_power_enable =
        DISABLE;

    hpcd_USB_FS.Init.lpm_enable =
        DISABLE;

    hpcd_USB_FS.Init.battery_charging_enable =
        DISABLE;

    if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK)
    {
        Error_Handler();
    }
}


/**
  * @brief GPIO Initialization
  */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOE_CLK_ENABLE();

    HAL_GPIO_WritePin(
        GPIOE,
        GPIO_PIN_8,
        GPIO_PIN_RESET
    );

    GPIO_InitStruct.Pin =
        GPIO_PIN_8;

    GPIO_InitStruct.Mode =
        GPIO_MODE_OUTPUT_PP;

    GPIO_InitStruct.Pull =
        GPIO_NOPULL;

    GPIO_InitStruct.Speed =
        GPIO_SPEED_FREQ_LOW;

    HAL_GPIO_Init(
        GPIOE,
        &GPIO_InitStruct
    );
}


/**
  * @brief  This function is executed in case of error occurrence.
  */
void Error_Handler(void)
{
    __disable_irq();

    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
}
#endif