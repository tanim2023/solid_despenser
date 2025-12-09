/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : FreeRTOS applicative file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "app_freertos.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include "HX711.h"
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
/* USER CODE BEGIN Variables */
#define MODBUS_RX_BUFFER_SIZE 256


#define COIL_COUNT           10
#define INPUT_REG_COUNT       10
#define HOLDING_REG_COUNT     16

extern uint8_t modbus_rx_buf[MODBUS_RX_BUFFER_SIZE];
extern uint16_t modbus_rx_index;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart1;
//extern UART_HandleTypeDef huart1;
extern bool coils[COIL_COUNT];
extern uint16_t input_registers[INPUT_REG_COUNT];   // 0x04
extern uint16_t holding_registers[HOLDING_REG_COUNT]; // 0x03 / 0x06 / 0x10
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim4;
extern ADC_HandleTypeDef hadc1;


extern void process_modbus_frame(uint8_t *data, uint16_t length);
extern uint16_t modbus_crc(const uint8_t *buf, uint16_t len);


typedef union {
    int32_t as_int32;       // The 32-bit signed value we want to use
    uint16_t as_regs[2];    // The 16-bit breakdown for Modbus
} modbus_32bit_wrapper_t;

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 400 * 4
};
/* Definitions for ModbusTask */
osThreadId_t ModbusTaskHandle;
const osThreadAttr_t ModbusTask_attributes = {
  .name = "ModbusTask",
  .priority = (osPriority_t) osPriorityRealtime,
  .stack_size = 1024 * 4
};
/* Definitions for dispense_task */
osThreadId_t dispense_taskHandle;
const osThreadAttr_t dispense_task_attributes = {
  .name = "dispense_task",
  .priority = (osPriority_t) osPriorityBelowNormal,
  .stack_size = 400 * 4
};
/* Definitions for ModbusSem */
osSemaphoreId_t ModbusSemHandle;
const osSemaphoreAttr_t ModbusSem_attributes = {
  .name = "ModbusSem"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

#define MOVING_AVERAGE_SIZE 15 // Number of samples to average
uint16_t adc_buffer[MOVING_AVERAGE_SIZE] = {0};
uint8_t adc_buffer_index = 0;
uint16_t adc_sum = 0;

// Simple moving average function
uint16_t get_moving_average_adc(uint16_t new_value) {
    // Subtract oldest value from sum
    adc_sum -= adc_buffer[adc_buffer_index];

    // Add new value to buffer and sum
    adc_buffer[adc_buffer_index] = new_value;
    adc_sum += new_value;

    // Update index (circular buffer)
    adc_buffer_index = (adc_buffer_index + 1) % MOVING_AVERAGE_SIZE;

    // Calculate average (cast to uint32_t to avoid integer division issues)
    return adc_sum / MOVING_AVERAGE_SIZE;
}

/*uint32_t read_adc_value(void) {
    uint32_t adc_value = 0;
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 5) == HAL_OK) {
        adc_value = HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);
    return adc_value;
}
*/

static inline void motor_stop(void){   // inline keyword has been used to directly inject the function body into the place where its invoked
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
  }

static inline void motor_fwd(uint32_t duty){ // Forward
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, duty);
  }

static inline void motor_rev(uint32_t duty){  // Reverse
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, duty);
  }

static inline void wheel_stop(void){
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
}
static inline void wheel_fwd(uint32_t duty){
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, 0);
  osDelay(3);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, duty);
}
static inline void wheel_rev(uint32_t duty){
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, 0);
  osDelay(3);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, duty);
}
/* USER CODE END FunctionPrototypes */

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
  /* creation of ModbusSem */
  ModbusSemHandle = osSemaphoreNew(1, 1, &ModbusSem_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of ModbusTask */
  ModbusTaskHandle = osThreadNew(ModbusTask_fn, NULL, &ModbusTask_attributes);

  /* creation of dispense_task */
  dispense_taskHandle = osThreadNew(StartDispense_task, NULL, &dispense_task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}
/* USER CODE BEGIN Header_StartDefaultTask */
/**
* @brief Function implementing the defaultTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN defaultTask */
  /* Infinite loop */
	  char buffer[200];
	  uint16_t adc_values[2];
	  HAL_ADC_Start_DMA(&hadc1, (uint32_t*)adc_values, 2);
	  modbus_32bit_wrapper_t recived_delay;
	  int32_t delay_val;
	  uint16_t  channel_one_value, channel_four_value;
	  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
	  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
	  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
	  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
	  for(;;){
		recived_delay.as_regs[0] = holding_registers[0]; // Low Word
		recived_delay.as_regs[1] = holding_registers[1]; // High Word
		delay_val = recived_delay.as_int32;
		channel_one_value = adc_values[0];  // Channel 0 motor
		channel_four_value = adc_values[1];  // Channel 1 actuator
		input_registers[2]= (uint16_t)get_moving_average_adc(channel_one_value);
		snprintf(buffer, sizeof(buffer), "input_register 0:%d, input_register 1:%d, expected weight:%ld,input_registers[2]:%d, channel0_value:%d,  channel1_value:%d\n", input_registers[0], input_registers[1], delay_val,input_registers[2], channel_one_value, channel_four_value);
		//snprintf(buffer, sizeof(buffer), "channel_one_value:%d,  channel_four_value:%d\n", channel_one_value, channel_four_value);
		HAL_UART_Transmit(&huart2, (uint8_t *)buffer, strlen(buffer), 100);
		osDelay(500);
	  }
  /* USER CODE END defaultTask */
}

/* USER CODE BEGIN Header_ModbusTask_fn */
/**
* @brief Function implementing the ModbusTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ModbusTask_fn */
void ModbusTask_fn(void *argument)
{
  /* USER CODE BEGIN ModbusTask */
  /* Infinite loop */
  for(;;)
  {
      osSemaphoreAcquire(ModbusSemHandle, osWaitForever);
      uint16_t len = modbus_rx_index;
      if (len > 0) {
          process_modbus_frame(modbus_rx_buf, len);
      }
      // Reset and re-arm
      memset(modbus_rx_buf, 0, MODBUS_RX_BUFFER_SIZE);
      modbus_rx_index = 0;
      HAL_UART_Receive_IT(&huart1, &modbus_rx_buf[modbus_rx_index], 1);
  }
  /* USER CODE END ModbusTask */
}

/* USER CODE BEGIN Header_StartDispense_task */
/**
* @brief Function implementing the dispense_task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartDispense_task */
void StartDispense_task(void *argument)
{
  /* USER CODE BEGIN dispense_task */
  float weight = 0;
  hx711_t hx;
  hx711_init(&hx, GPIOC, GPIO_PIN_2, GPIOC, GPIO_PIN_3);
  set_gain(&hx, 128, 32);
  set_scale(&hx, 1716.79f, 1);
  tare_all(&hx, 10);
  osDelay(100);
  tare(&hx, 20, CHANNEL_A);
  //modbus_32bit_wrapper_t recived_delay;
  //int32_t delay_val, last_delay = 0;
  coils[0] =0;
  motor_fwd(99); // sleep 3500 is good guess to half close the despenser
  /* Infinite loop */
  for(;;)
  {
		/*
			recived_delay.as_regs[0] = holding_registers[0]; // Low Word
			recived_delay.as_regs[1] = holding_registers[1]; // High Word
			delay_val = recived_delay.as_int32;

		*/
  if (coils[0]){
	  tare(&hx, 20, CHANNEL_A);
	  osDelay(80);
	  input_registers[0] = 0;
	  coils[0] = 0;
	  }

	weight = get_weight(&hx, 3, CHANNEL_A);
	input_registers[0] = (weight < 0) ? 0 : (uint16_t)lroundf(weight);
	input_registers[1] = !(uint16_t)HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8);
	if (holding_registers[0]> 5 ) {

		if(input_registers[1] ==1 && input_registers[0] < 2){

            uint8_t checkpoint_reached = 0;
            uint16_t seventy_percent_weight = (uint16_t)(holding_registers[0] * 0.7f);

            uint32_t wheel_start_time = 0;
            uint8_t wheel_state = 0; // 0=stopped, 1=forward, 2=stop_between, 3=reverse, 4=stop_complete

            motor_rev(99);
			while(input_registers[0] < holding_registers[0]){								 // input_registers[1] are there any cup (1) or not (0)
				weight = get_weight(&hx, 4, CHANNEL_A);										 // holding_registers[0] expected weight reset after successful operation
				input_registers[0] = (weight < 0) ? 0 : (uint16_t)lroundf(weight);
                // Check 70% weight checkpoint
                if (!checkpoint_reached && input_registers[0] >= seventy_percent_weight) {
                    checkpoint_reached = 1;
                    motor_stop();
                    osDelay(5);
                    motor_fwd(99);
                    osDelay(6000);
                    motor_stop();
                    osDelay(5);
                }


                if (input_registers[2] < 120) {    // 150 is totally based on experiment and guess
						switch(wheel_state) {
							case 0: // Forward movement for 3 seconds
								wheel_fwd(99);
								if ((HAL_GetTick() - wheel_start_time) >= 6000) {
									wheel_stop();
									wheel_state = 1;
									wheel_start_time = HAL_GetTick();
								}
								break;
							case 1: // Stop between movements (brief pause)
								if ((HAL_GetTick() - wheel_start_time) >= 100) {
									wheel_state = 2;
									wheel_start_time = HAL_GetTick();
								}
								break;
							case 2: // Reverse movement for 3 seconds
								wheel_rev(99);
								if ((HAL_GetTick() - wheel_start_time) >= 3000) {
									wheel_stop();
									wheel_state = 0; // Reset to forward (continuous cycle)
									wheel_start_time = HAL_GetTick();
								}
								break;
						}
					}else{
						wheel_stop();
						}
                osDelay(10);
			}
			motor_fwd(99);
			wheel_stop();
			holding_registers[0] =0;
		}else{
			//input_registers[3] = (input_registers[1] == 0) ? 3: input_registers[0] > 2 ? 5: 0;
			holding_registers[0] =0;
		}
 }
	osDelay(10);
  }
  /* USER CODE END dispense_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

