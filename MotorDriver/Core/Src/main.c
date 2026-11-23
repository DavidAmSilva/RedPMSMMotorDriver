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
#include "adc.h"
#include "tim.h"
#include "usb_device.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "arm_math.h"
#include "MotorDriver.h"
#include "usbd_cdc_if.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DFU_BOOT_FLAG 0xDEADBEEF
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
extern int _bflag;
uint32_t *dfu_boot_flag;
uint32_t push_count = 0;

Encoder encM1;
ThreePhaseInverter inversor;
Current_sensor PhaseA;
Current_sensor PhaseB;
Motor MotorRed1;
uint8_t Jflag= 1;
float ref = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void HAL_GPIO_EXTI_Callback (uint16_t GPIO_Pin){
	if(GPIO_Pin == BTN_Board_Pin){

		GPIO_PinState pinState = HAL_GPIO_ReadPin(BTN_Board_GPIO_Port, BTN_Board_Pin);
		if(pinState == GPIO_PIN_SET){
			push_count = HAL_GetTick();
		} else {
			if(HAL_GetTick() - push_count > 1000){
				*dfu_boot_flag = DFU_BOOT_FLAG;
				HAL_NVIC_SystemReset();
			}
			push_count = 0 ;
		}
	}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	dfu_boot_flag = (uint32_t *) (&_bflag);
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
  MX_USB_Device_Init();
  MX_ADC1_Init();
  MX_TIM1_Init();
  MX_ADC2_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */
  float Vbus = 18.5;
  SetInverter(&inversor, (TIM_HandleTypeDef*[]){&htim1,&htim1,&htim1} , (uint32_t[]){TIM_CHANNEL_1,TIM_CHANNEL_2,TIM_CHANNEL_3} , (GPIO_TypeDef*[]){GPIOA,GPIOA,GPIOA}, (uint16_t[]){GPIO_PIN_2,GPIO_PIN_3,GPIO_PIN_4}, 1);
  HAL_TIM_PWM_Init(&htim1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
  setEncoder(&encM1, &htim3, 4199);
 //HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  SetCurrentSensor(&PhaseA, &hadc1, ADC_CHANNEL_1, 1.117);
  SetCurrentSensor(&PhaseB, &hadc1, ADC_CHANNEL_2, 1.117);
  SetMotorParameters(&MotorRed1, 0.000787, 0.01154, 0.127, 0.19, 1, Vbus/SQRT3, 11, &encM1);
  SetMotorFOC(&MotorRed1,&inversor, (float[]){4.46, 4.46*0.35},(float[]){0.00181, 0.00181*0.8278}, &PhaseA, &PhaseB, 100, 10000);
  MotorRed1.Inverter->Bus_voltage = Vbus;



  CalibrateCurrentOffset(&MotorRed1);
  DetectAndConfigEncoderPPR(&MotorRed1, 3);

  MotorRed1.encoder->LastPulseCnt = 0;
  MotorRed1.encoder->AbsolutePositon = 0;
  MotorRed1.encoder->MechanicalAngle = 0.0f;
  MotorRed1.encoder->ElectricalAngle = 0.0f;
  MotorRed1.encoder->MechanicalCounter = 0;
  HAL_ADCEx_InjectedStart_IT(&hadc1);


  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_5, htim1.Instance->ARR - 5);
  HAL_TIM_OC_Start(&htim1, TIM_CHANNEL_5);
  //ApplyVoltageVector(&MotorRed1, 2,0, Vbus, 0);me f
  //HAL_TIM_OC_Start_IT(&htim1, TIM_CHANNEL_4);
  //ApplyVoltageVector(&MotorRed1, 0.0f, 0.0f, Vbus, 0.0f);

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  uint32_t now = 0, next_blink = 5, contador = 0;
  while (1)
  {
	  now = uwTick;
	  if  (now >= next_blink){
		  if(contador>300 && contador<=500){
			  ref=4*TWOPI;
		  }
		  if(contador>500 && contador<=700){
			  ref = 2*TWOPI;
		  } else if(contador >700){
			  contador = 0;
			  Jflag = 0;
		  }

		 contador +=1;
		 next_blink = now+5;
	  }
	  if(MotorRed1.PrintFlag == 1){
		  printf("%.3f,%.3f,%.3f\r\n",
				 ref,
				 MotorRed1.AngularSpeed,
				 MotorRed1.iq);
		  MotorRed1.PrintFlag = 0;
	  }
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
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 36;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV6;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
int _write(int file, char *ptr, int len)
{
    while (CDC_Transmit_FS((uint8_t *)ptr, len) == USBD_BUSY)
    {
        HAL_Delay(1);
    }
    return len;
}





void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC1)
    {


		updateFOCController(&MotorRed1,ref,1);



    }
}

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
