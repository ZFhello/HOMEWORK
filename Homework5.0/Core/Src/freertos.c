/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "adc.h"
#include "tim.h"
#include "usart.h"
#include "CRCs.h"
#include "stdio.h"
#include "string.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
	MODE_CENTER,//
	MODE_MANUAL,//shou
	MODE_PC//shang
}WorkMode;
typedef enum
{
	KEY_IDLE,
	KEY_PRESS_CHECK,
	KEY_PRESSED,
	KEY_RELEASE_CHECK
}KEY_STATE;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
WorkMode currentMode = MODE_CENTER;
volatile uint32_t adc_value = 0;
uint16_t angle = 90;
uint8_t rx; 
uint8_t state = 0;
uint8_t ang = 0;
uint8_t pcAngle = 90;
char msg[24];
/* USER CODE END Variables */
/* Definitions for InputTask */
osThreadId_t InputTaskHandle;
const osThreadAttr_t InputTask_attributes = {
  .name = "InputTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for LEDTask */
osThreadId_t LEDTaskHandle;
const osThreadAttr_t LEDTask_attributes = {
  .name = "LEDTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for ServoTask */
osThreadId_t ServoTaskHandle;
const osThreadAttr_t ServoTask_attributes = {
  .name = "ServoTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for UARTTask */
osThreadId_t UARTTaskHandle;
const osThreadAttr_t UARTTask_attributes = {
  .name = "UARTTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for uartRxQueue */
osMessageQueueId_t uartRxQueueHandle;
const osMessageQueueAttr_t uartRxQueue_attributes = {
  .name = "uartRxQueue"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
void servo(uint8_t a);
void Feed_Byte(uint8_t b);
/* USER CODE END FunctionPrototypes */

void StartInputTask(void *argument);
void StartLEDTask(void *argument);
void StartServoTask(void *argument);
void StartUARTTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of uartRxQueue */
  uartRxQueueHandle = osMessageQueueNew (32, sizeof(uint8_t), &uartRxQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of InputTask */
  InputTaskHandle = osThreadNew(StartInputTask, NULL, &InputTask_attributes);

  /* creation of LEDTask */
  LEDTaskHandle = osThreadNew(StartLEDTask, NULL, &LEDTask_attributes);

  /* creation of ServoTask */
  ServoTaskHandle = osThreadNew(StartServoTask, NULL, &ServoTask_attributes);

  /* creation of UARTTask */
  UARTTaskHandle = osThreadNew(StartUARTTask, NULL, &UARTTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartInputTask */
/**
  * @brief  Function implementing the InputTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartInputTask */
void StartInputTask(void *argument)
{
  /* USER CODE BEGIN StartInputTask */
	KEY_STATE keystate = KEY_IDLE;
	uint16_t count = 0;
  /* Infinite loop */
  for(;;)
  {
		switch(keystate)
		{
			case KEY_IDLE:
			{
				if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)==GPIO_PIN_RESET)
				{
					keystate = KEY_PRESS_CHECK;
				}
				break;
			}
			case KEY_PRESS_CHECK:
			{
				if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)==GPIO_PIN_SET)
				{ 
					count = 0;
					keystate = KEY_IDLE;
				}
				else
				{
					count++;
				   if(count>=2)
				   {
					   count = 0;
					   keystate = KEY_PRESSED;
				   }
				}			   
				break;
			}
			case KEY_PRESSED:
			{
				if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)==GPIO_PIN_RESET)
				{
					keystate = KEY_PRESSED;
				}
				else
				{
					keystate = KEY_RELEASE_CHECK;
				}
				break;
			}
			case KEY_RELEASE_CHECK:
			{
				count++;
				if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)==GPIO_PIN_RESET)
				{
					keystate = KEY_PRESSED;
					count = 0;
					break;
				}
				if(count>=2)
				{
					count = 0;
					if(HAL_GPIO_ReadPin(GPIOB,GPIO_PIN_0)==GPIO_PIN_SET)
				  {
					  switch(currentMode)
					  {
						  case MODE_CENTER:
						  {
							  currentMode = MODE_MANUAL;
							  break;
						  }
						  case MODE_MANUAL:
						  {
							  currentMode = MODE_PC;
							  break;
						  }
						  case MODE_PC:
						  {
							  currentMode = MODE_CENTER;
							  break;
						  }
					  }
					  keystate = KEY_IDLE;
				  }
				  else
				  {
					  keystate = KEY_PRESSED;
				  }				
				  break;
			  }
		  }				
		}
		if(HAL_ADC_Start(&hadc1)==HAL_OK)
		{
			if(HAL_ADC_PollForConversion(&hadc1,2)==HAL_OK)
		  {
				adc_value = HAL_ADC_GetValue(&hadc1);
        angle = adc_value*180/4095;			
			}
			HAL_ADC_Stop(&hadc1);
		}
    osDelay(10);
  }
  /* USER CODE END StartInputTask */
}

/* USER CODE BEGIN Header_StartLEDTask */
/**
* @brief Function implementing the LEDTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartLEDTask */
void StartLEDTask(void *argument)
{
  /* USER CODE BEGIN StartLEDTask */
  /* Infinite loop */
	uint16_t count = 0;
	WorkMode lastMode = MODE_CENTER;
  for(;;)
  {
		if(lastMode!=currentMode)
		{
			count = 0;
			lastMode = currentMode;
		}
		switch(currentMode)
		{
			case MODE_CENTER:
			{
				count++;
				if(count>=50)
				{
					HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_1);
					count = 0;
				}
				break;
			}
			case MODE_MANUAL:
			{
				HAL_GPIO_WritePin(GPIOB,GPIO_PIN_1,GPIO_PIN_SET);
        break; 			
			}
			case MODE_PC:
			{
				count++;
				if(count>=10)
				{
					HAL_GPIO_TogglePin(GPIOB,GPIO_PIN_1);
					count = 0;
				}
				break;
			}
		}
		osDelay(10);
  }
  /* USER CODE END StartLEDTask */
}

/* USER CODE BEGIN Header_StartServoTask */
/**
* @brief Function implementing the ServoTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartServoTask */
void StartServoTask(void *argument)
{
  /* USER CODE BEGIN StartServoTask */
  /* Infinite loop */
	int currentAngle = 90;
	int targetAngle = 90;
	int step = 2;
	uint32_t nextTick = osKernelGetTickCount();
  for(;;)
  {
		switch(currentMode)
		{
			case MODE_CENTER:
			{
				targetAngle = 90;
				break;
			}
			case MODE_MANUAL:
			{
				targetAngle = angle;
				break;
			}
			case MODE_PC:
			{
				targetAngle = pcAngle;
				break;
			}
		}	
		int diff = targetAngle -currentAngle;
		if(diff > step)
		{
			currentAngle+=step;
		}
		else if(diff<-step)
		{
			currentAngle-=step;
		}
		else
		{
		currentAngle = targetAngle;
		}
		servo(currentAngle);
    nextTick += osKernelGetTickFreq() / 50U;
		osDelayUntil(nextTick);
  }
  /* USER CODE END StartServoTask */
}

/* USER CODE BEGIN Header_StartUARTTask */
/**
* @brief Function implementing the UARTTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUARTTask */
void StartUARTTask(void *argument)
{
  /* USER CODE BEGIN StartUARTTask */
  /* Infinite loop */
	uint8_t data = 0;
	HAL_UART_Receive_IT(&huart1, &rx, 1);
  for(;;)
  {
		if(osMessageQueueGet(uartRxQueueHandle,&data,NULL,osWaitForever)==osOK)
		{
			Feed_Byte(data);
		}

  }
  /* USER CODE END StartUARTTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void servo(uint8_t a)
{
    uint32_t us;                          //2500 >uint8_t 
    if (a > 180) 
		{
			a = 180;
		}      
    us = 500 + (uint32_t)a * 2000 / 180;  //0.5ms~2.5ms
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, us);
}
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
    if (h->Instance != USART1) 
			return;
		osMessageQueuePut(uartRxQueueHandle,&rx,0,0);
    //Feed_Byte(rx, 0); //0->from chuan kou
    HAL_UART_Receive_IT(&huart1, &rx, 1);
}
void Feed_Byte(uint8_t b)
{
    switch (state) 
	{
    case 0:                 
        if(b == 0xA5)
				{
					state = 1;
				}
        break;

    case 1:                           
        ang = b;                                
        state = 2;
        break;

    default:
			{
        uint8_t buf[2] = { 0xA5, ang };
        if(b == CRC08_Calculate(buf, 2)&&ang<=180)
				{
            pcAngle = ang;
            sprintf(msg, "ANGLE %u\r\n", ang);
					HAL_UART_Transmit(&huart1,(uint8_t *)msg,(uint16_t)strlen(msg),100);
        }
        state = 0;
        break;
      }
   }
}
/* USER CODE END Application */

