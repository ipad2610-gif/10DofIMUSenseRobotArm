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
#include "dac.h"
#include "i2c.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "stdbool.h"
#include "math.h"
#include "vqf9d.h"
#include "Estimate.h"
#include "utilzfunc.h"
#include "usbd_cdc_if.h"
#include "mtb_bmx160.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define DAC_MAX_VAL 0xFFF // 
#define I2C1_SCL_PORT          GPIOB
#define I2C1_SCL_PIN           GPIO_PIN_6

#define I2C1_SDA_PORT          GPIOB
#define I2C1_SDA_PIN           GPIO_PIN_7			

#define I2C2_SCL_PORT          GPIOB
#define I2C2_SCL_PIN           GPIO_PIN_10

#define I2C2_SDA_PORT          GPIOB
#define I2C2_SDA_PIN           GPIO_PIN_11	

#define GYRO_CONST						 0.00053263f	
#define ACC_CONST							 0.00119710f

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
typedef struct
{
	int16_t offset[3];
	float gain[3];
}AccCalib;
typedef struct
{
	float bias[3];
	float A[3][3];
}MagCalib;
bool GetCorrectedSensor(mtb_bmx160_t *bmx, float *corrected_acc, float *corrected_gyr, float *corrected_mag, 
												AccCalib accOffset, float *gyr_offset, MagCalib magOffset);
HAL_StatusTypeDef I2C_BusRecovery(I2C_HandleTypeDef *I2Cx);
void CalibIMU(void);
int16_t test_angular_rate_raw[3];
float theta = 0;
//float min(float a,float b);
//float max(float a,float b);



/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
uint8_t whoAmI1 = 0xFF, whoAmI2 = 0xFF;
uint8_t rst = 0;
uint8_t cnt1s = 0;
uint8_t i2c_timeout = 0;
static int32_t acc_raw_acum1[3],acc_raw_acum2[3];
static int32_t gyr_raw_acum1[3],gyr_raw_acum2[3];
float gyr_offset1[3] = {0.0f,0.0f,0.0f};
float gyr_offset2[3] = {0.0f,0.0f,0.0f};
volatile int16_t acc_offset[3] = {0, 0, 0};
uint16_t calib_step = 0;
float compute_time;
//int32_t test_sum_gyr[3] = {0, 0, 0};
//uint16_t test_count = 0;
//float test_bias_x,test_bias_y,test_bias_z;
bool calib_enable = false; bool calib_occur = false;
float gValue1[3],gValue2[3];
float gyro1[3],gyro2[3];
float mag1[3], mag2[3];
float acc_test = 0;
float mag_norm_test1 = 0, mag_norm_test2 = 0;
float dac_bending = 0;
float dac_twisting = 0;
float test_compute1 = 0;
float test_compute2 = 0;
HAL_StatusTypeDef status;
uint16_t i2c2_error = 0;
float quat1[4];
float quat2[4], quat26D[4];
mtb_bmx160_t bmx1,bmx2;
uint32_t error_i2c2;
static VQF9D vqf1;
static VQF9D vqf2;
Estimator estimator, estimator6D;
CalibProcess IMUCalib;
float roll,pitch,yaw;
float q_rel1[4],q_rel2[4],rot_angle;
AccCalib Acc1Calib = {
		.offset = {-79, 23, 131},
		.gain = {0.00119681f, 0.00120320f, 0.00118941f}
};
AccCalib Acc2Calib = {
		.offset = {-79, 23, 131},
		.gain = {0.00119681f, 0.00120320f, 0.00118941f}
};
MagCalib Mag1Calib = {
    .bias = {9.5611875f, 0.2016418f, -33.1208941f},
    .A = {
						{0.9856419f, -0.0059324f, 0.0029260f},
						{-0.0059324f, 1.0837886f, -0.0144400f},
						{0.0029260f, -0.0144400f, 0.9363617f}
    }
};
MagCalib Mag2Calib = {
    .bias = {9.2983912f, 4.7039156f, -30.8251576f},
    .A = {
						{1.1059572f, 0.0163781f, 0.0246195f},
						{0.0163781f, 1.0037323f, 0.0962645f},
						{0.0246195f, 0.0962645f, 0.9107625f}
    }
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_DAC_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_I2C2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN 2 */
	HAL_TIM_Base_Start(&htim1);
	HAL_TIM_Base_Start_IT(&htim2);
	HAL_TIM_Base_Start(&htim4);
	HAL_DAC_Start(&hdac, DAC_CHANNEL_1);
	HAL_DAC_Start(&hdac, DAC_CHANNEL_2);
	
	status = mtb_bmx160_init_i2c(&bmx1, &hi2c1, MTB_BMX160_ADDRESS_DEFAULT);
	status = mtb_bmx160_init_i2c(&bmx2, &hi2c2, MTB_BMX160_ADDRESS_DEFAULT);

//	uint8_t i;
//	for(i = 1; i < 128; i++)
//	{
//		 if(HAL_I2C_IsDeviceReady(&hi2c1, (i << 1), 1, 10) == HAL_OK) 
//		 {
//			 test_compute1 = i;
//			 break;
//     }
//		 else
//		 {
//				i2c2_error = HAL_I2C_GetError(&hi2c1);
//		 }
//	}
//	for(i = 1; i < 128; i++)
//	{
//		 if(HAL_I2C_IsDeviceReady(&hi2c2, (i << 1), 1, 10) == HAL_OK) 
//		 {
//			 test_compute2 = i;
//			 break;
//     }
//		 else
//		 {
//				i2c2_error = HAL_I2C_GetError(&hi2c2);
//		 }
//	}
	CalibIMU();
	VQF9D_Params p;
	VQF9D_GetDefaultParams(&p);
	VQF9D_Init(&vqf1, 0.01f, 0.01f, 0.01f, &p);
	VQF9D_Init(&vqf2, 0.01f, 0.01f, 0.01f, &p);
	
//	InitEstimator(&estimator);
	InitEstimator(&estimator6D);
	InitCalibProcess(&IMUCalib);
	HAL_TIM_Base_Start_IT(&htim3);
	
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

bool GetCorrectedSensor(mtb_bmx160_t *bmx, float *corrected_acc, float *corrected_gyr, float *corrected_mag, 
												AccCalib accOffset, float *gyr_offset, MagCalib magOffset)
{
		mtb_bmx160_data_t imu_data;
		status = mtb_bmx160_read(bmx, &imu_data);
		if (status != MTB_BMX160_OK) return 0;
    corrected_acc[0] = (imu_data.accel.x - accOffset.offset[0])*accOffset.gain[0];
    corrected_acc[1] = (imu_data.accel.y - accOffset.offset[1])*accOffset.gain[1];
    corrected_acc[2] = (imu_data.accel.z - accOffset.offset[2])*accOffset.gain[2];
		
		corrected_gyr[0] = (imu_data.gyro.x - gyr_offset[0])*GYRO_CONST;
    corrected_gyr[1] = (imu_data.gyro.y - gyr_offset[1])*GYRO_CONST;
    corrected_gyr[2] = (imu_data.gyro.z - gyr_offset[2])*GYRO_CONST;
//    
//		corrected_mag[0] = imu_data.mag.x;
//		corrected_mag[1] = imu_data.mag.y;
//		corrected_mag[2] = imu_data.mag.z;

//		
//		// CorrectMag
		float v[3] = {
				imu_data.mag.x - magOffset.bias[0],
				imu_data.mag.y - magOffset.bias[1],
				imu_data.mag.z - magOffset.bias[2]
		};

		for (uint8_t j = 0; j < 3; j++)
		{
				corrected_mag[j] = 0.0f;

				for (uint8_t i = 0; i < 3; i++)
				{
						corrected_mag[j] +=
								v[i] * magOffset.A[i][j];
				}
		}
		return 1;
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
			if (htim->Instance == TIM3) 
			{
				//Get Data
				__HAL_TIM_SET_COUNTER(&htim4, 0);
				if(GetCorrectedSensor(&bmx1, gValue1, gyro1, mag1, Acc1Calib, gyr_offset1, Mag1Calib))
				{
						VQF9D_Update(&vqf1, gyro1, gValue1, mag1);	
				}
				if(GetCorrectedSensor(&bmx2, gValue2, gyro2, mag2, Acc2Calib, gyr_offset2, Mag2Calib))
				{
						VQF9D_Update(&vqf2, gyro2, gValue2, mag2);
				} 
				mag_norm_test1 = sqrtf(mag1[0] * mag1[0] + mag1[1] * mag1[1] + mag1[2] * mag1[2]);
				mag_norm_test2 = sqrtf(mag2[0] * mag2[0] + mag2[1] * mag2[1] + mag2[2] * mag2[2]);
				//				// Run VQF Sensor Fushion
				VQF9D_GetQuat9D(&vqf1, quat1);
//				VQF9D_GetQuat9D(&vqf2, quat2);
				VQF9D_GetQuat6D(&vqf2, quat26D);
				if(estimator.zero_valid == 0)
				{
						if (++estimator.zero_wait >= 300U)
						{
//								EstimatorSetZero(&estimator, quat1, quat2);
								estimator.zero_valid = 1U;
								EstimatorSetZero(&estimator6D, quat1, quat26D);
						}				
				}
				else
				{
//						RelativeQuat(estimator.quat2_zero,quat2,q_rel2);
//						float dot = fabsf(estimator.quat2_zero[0]*quat2[0] + estimator.quat2_zero[1]*quat2[1]
//															+ estimator.quat2_zero[2]*quat2[2] + estimator.quat2_zero[3]*quat2[3]);
//						rot_angle = 2.0f*acosf(dot)*RAD2DEG;
//						roll = atan2f(2.0f * (q_rel2[0]*q_rel2[1] + q_rel2[2]*q_rel2[3]),1.0f - 2.0f * (q_rel2[1]*q_rel2[1] + q_rel2[2]*q_rel2[2])) * RAD2DEG;
//						float sinp = 2.0f * (q_rel2[0]*q_rel2[2] - q_rel2[3]*q_rel2[1]);
//						sinp = ClampF(sinp, -1.0f, 1.0f);
//						pitch = asinf(sinp) * RAD2DEG;
//						yaw = atan2f(2.0f * (q_rel2[0]*q_rel2[3] + q_rel2[1]*q_rel2[2]),1.0f - 2.0f * (q_rel2[2]*q_rel2[2] + q_rel2[3]*q_rel2[3])) * RAD2DEG;
//							ComputeAngles(&estimator,quat1, quat2);
							ComputeAngles(&estimator6D,quat1,quat26D);
//							static char tx_buf[160];
//							int len = snprintf(tx_buf, sizeof(tx_buf),
//									"M,%.6f,%.6f,%.6f\n",
//									mag2[0],mag2[1],mag2[2]);
//						int len = snprintf(tx_buf, sizeof(tx_buf),
//								"Q,%.6f,%.6f,%.6f,%.6f,"
//								"%.6f,%.6f,%.6f,%.6f,"
//								"%.6f,%.6f,%.6f,%.6f\n",
//								estimator.qrel_zero[0],estimator.qrel_zero[1],estimator.qrel_zero[2],estimator.qrel_zero[3],
//								quat1[0], quat1[1], quat1[2], quat1[3],
//								quat2[0], quat2[1], quat2[2], quat2[3]);

//						int len = snprintf(tx_buf, sizeof(tx_buf),
//								"G2,%.6f,%.6f,%.6f,"
//								"Q1,%.6f,%.6f,%.6f,%.6f,"
//								"Q2,%.6f,%.6f,%.6f,%.6f\n",
//								gyro2[0],gyro2[1],gyro2[2],
//								quat1[0], quat1[1], quat1[2], quat1[3],
//								quat2[0], quat2[1], quat2[2], quat2[3]);
//							if (len > 0 && len < sizeof(tx_buf))
//							{
//									CDC_Transmit_FS((uint8_t *)tx_buf, (uint16_t)len);
//							}
//				
						dac_bending = (uint16_t)(estimator6D.bending_angle*19.975f + 499.5f);
						dac_bending = (dac_bending > 4095)? 4095 : (dac_bending < 0) ? 0: dac_bending;
						dac_twisting = (uint16_t)(estimator6D.twist_angle*15.3653846f + 1021.92f);
						dac_twisting = (dac_twisting > 4095)? 4095 : (dac_twisting < 0) ? 0: dac_twisting;
						HAL_DAC_SetValue(&hdac,DAC_CHANNEL_1,DAC_ALIGN_12B_R, dac_bending);
						HAL_DAC_SetValue(&hdac,DAC_CHANNEL_2,DAC_ALIGN_12B_R, dac_twisting);
						cnt1s++;
						if(cnt1s > 100)
						{
							HAL_GPIO_TogglePin(GPIOD, GPIO_PIN_12);
							cnt1s = 0;
						}
					
//						UpdateJointAxis1(&IMUCalib, gyro2);
//						if(!IMUCalib.u1_locked)
//						{
//							ComputeJointAxis1(&IMUCalib);
//							if(IMUCalib.u1_confidence > 0.995) IMUCalib.u1_locked = 1;
//						}
//						else if (!IMUCalib.u2_locked)
//						{
//								float q1_dot = Dot3(IMUCalib.u1,gyro2);
//								q1_dot = (q1_dot < 0) ? -q1_dot : q1_dot;
//								UpdateJointAxis2(&IMUCalib, q1_dot, gyro2);
//								ComputeJointAxis2(&IMUCalib);
//						}

					uint16_t dt = __HAL_TIM_GET_COUNTER(&htim4);
					compute_time = dt*0.001f;
			}
	}	
}
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if(GPIO_Pin == GPIO_PIN_0) 
  {
    NVIC_SystemReset(); 
  }
}

void CalibIMU(void)
{
		calib_step = 0;
		calib_occur = true;
		gyr_raw_acum1[0] = 0; gyr_raw_acum1[1] = 0; gyr_raw_acum1[2] = 0;
		acc_raw_acum1[0] = 0; acc_raw_acum1[1] = 0; acc_raw_acum1[2] = 0;
	
		gyr_raw_acum2[0] = 0; gyr_raw_acum2[1] = 0; gyr_raw_acum2[2] = 0;
		acc_raw_acum2[0] = 0; acc_raw_acum2[1] = 0; acc_raw_acum2[2] = 0;
		while(calib_occur)
		{
				if(calib_step < 1000)
				{
						__HAL_TIM_SET_COUNTER(&htim4, 0);
						float data_raw_accelerometer[3], data_raw_angular_rate[3];	  
						mtb_bmx160_data_t imu_data1,imu_data2;
						status = mtb_bmx160_read(&bmx1, &imu_data1);
						if (status == !MTB_BMX160_OK) return;
						gyr_raw_acum1[0] += imu_data1.gyro.x;
						gyr_raw_acum1[1] += imu_data1.gyro.y;
						gyr_raw_acum1[2] += imu_data1.gyro.z;
					
						acc_raw_acum1[0] += imu_data1.accel.x;
						acc_raw_acum1[1] += imu_data1.accel.y;
						acc_raw_acum1[2] += imu_data1.accel.z;
					
						status = mtb_bmx160_read(&bmx2, &imu_data2);
						if (status == !MTB_BMX160_OK) return;
						gyr_raw_acum2[0] += imu_data2.gyro.x;
						gyr_raw_acum2[1] += imu_data2.gyro.y;
						gyr_raw_acum2[2] += imu_data2.gyro.z;
					
						acc_raw_acum2[0] += imu_data2.accel.x;
						acc_raw_acum2[1] += imu_data2.accel.y;
						acc_raw_acum2[2] += imu_data2.accel.z;
						calib_step++;
						
				}
				else
				{
						gyr_offset1[0] = (float)(gyr_raw_acum1[0])/(float)calib_step;
						gyr_offset1[1] = (float)(gyr_raw_acum1[1])/(float)calib_step;
						gyr_offset1[2] = (float)(gyr_raw_acum1[2])/(float)calib_step;
					
						acc_offset[0] = (float)(acc_raw_acum1[0])/(float)calib_step;
						acc_offset[1] = (float)(acc_raw_acum1[1])/(float)calib_step;
						acc_offset[2] = (float)(acc_raw_acum1[2])/(float)calib_step;
					
						gyr_offset2[0] = (float)(gyr_raw_acum2[0])/(float)calib_step;
						gyr_offset2[1] = (float)(gyr_raw_acum2[1])/(float)calib_step;
						gyr_offset2[2] = (float)(gyr_raw_acum2[2])/(float)calib_step;
						calib_occur = false;

				}
				uint16_t dt = __HAL_TIM_GET_COUNTER(&htim4);
				compute_time = dt*0.001f;
				delay_ms(2);
		}
}
HAL_StatusTypeDef I2C_BusRecovery(I2C_HandleTypeDef *I2Cx)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    
    GPIO_TypeDef *scl_port, *sda_port;
    uint16_t scl_pin, sda_pin;

    if (I2Cx->Instance == I2C1)
    {
        scl_port = I2C1_SCL_PORT;
        scl_pin  = I2C1_SCL_PIN;
        sda_port = I2C1_SDA_PORT;
        sda_pin  = I2C1_SDA_PIN;
    }
    else if (I2Cx->Instance == I2C2)
    {
        scl_port = I2C2_SCL_PORT;
        scl_pin  = I2C2_SCL_PIN;
        sda_port = I2C2_SDA_PORT;
        sda_pin  = I2C2_SDA_PIN;
    }
    else
    {
        return HAL_ERROR;
    }

    HAL_I2C_DeInit(I2Cx);

    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;

    GPIO_InitStruct.Pin = scl_pin;
    HAL_GPIO_Init(scl_port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = sda_pin;
    HAL_GPIO_Init(sda_port, &GPIO_InitStruct);

    HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_SET);
    HAL_Delay(1);

    if (HAL_GPIO_ReadPin(scl_port, scl_pin) == GPIO_PIN_RESET)
    {
        goto recovery_failed;
    }

    for (int i = 0; i < 9 && HAL_GPIO_ReadPin(sda_port, sda_pin) == GPIO_PIN_RESET; i++)
    {
        HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_RESET);
        HAL_Delay(1);

        HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
        HAL_Delay(1);

        if (HAL_GPIO_ReadPin(scl_port, scl_pin) == GPIO_PIN_RESET)
        {
            goto recovery_failed;
        }
    }

    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_RESET);
    HAL_Delay(1);

    HAL_GPIO_WritePin(scl_port, scl_pin, GPIO_PIN_SET);
    HAL_Delay(1);

    if (HAL_GPIO_ReadPin(scl_port, scl_pin) == GPIO_PIN_RESET)
    {
        goto recovery_failed;
    }

    HAL_GPIO_WritePin(sda_port, sda_pin, GPIO_PIN_SET);
    HAL_Delay(1);

    if (HAL_GPIO_ReadPin(sda_port, sda_pin) != GPIO_PIN_SET ||
        HAL_GPIO_ReadPin(scl_port, scl_pin) != GPIO_PIN_SET)
    {
        goto recovery_failed;
    }

    if (I2Cx->Instance == I2C1) {
        MX_I2C1_Init();
    } else if (I2Cx->Instance == I2C2) {
        MX_I2C2_Init();
    }
    
    return HAL_OK;

recovery_failed:
    if (I2Cx->Instance == I2C1) {
        MX_I2C1_Init();
    } else if (I2Cx->Instance == I2C2) {
        MX_I2C2_Init();
    }
    return HAL_ERROR;
}
//float min(float a,float b)
//{
//	return (a > b)? b : a;
//}
//float max(float a,float b)
//{
//	return (a>b)? a : b;
//}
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
