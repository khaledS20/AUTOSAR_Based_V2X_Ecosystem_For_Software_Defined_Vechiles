#include "main.h"
#include "tim.h"
#include "gpio.h"
#include "FreeRTOS.h"
#include "FreeRTOSConfig.h"
#include "queue.h"
#include "dwt_stm32_delay.h"
#include "ultrasonic.h"
#include "motor.h"
#include "UART.h"
#include "GPTM.h"

#define SYSTEM_MONITERING_TASK_PERIODICITY    (1000U)

#define EMERGENCY_DISTANCE                    (20U)
#define TARGET_SPEED 80 // Target speed in percentage (e.g., 80%)
#define MIN_SPEED 20    // Minimum speed in percentage (e.g., 20%)
#define SAFE_DISTANCE 50 // Safe distance in cm (e.g., 50 cm)
#define DEFAULT_LOWER_THRESHOLD 20 // Default lower threshold (20 cm)
#define DEFAULT_UPPER_THRESHOLD 30 // Default upper threshold (30 cm)

void SystemClock_Config(void);                              /* Prototype for Clock Configration */
void MX_FREERTOS_Init(void);                                /* Prototype for Free RTOS Initialization */

/* FreeRTOS tasks */
void vTaskDistanceMeasurement   (void *pvParameters);       /* Prototype for seat Distance Measurement task */
void vTaskMotorControl          (void *pvParameters);       /* Prototype for seat Motor Control task */
void vTaskEmergencyBraking      (void *pvParameters);       /* Prototype for seat Emergency Braking task */
void vTaskSystemMontering       (void *pvParameters);       /* Prototype for seat System Montering task */

uint32_t ullTasksOutTime[5];                                /* Array to hold tasks out time */
uint32_t ullTasksInTime[5];                                 /* Array to hold tasks in time */
uint32_t ullTasksTotalTime[5];                              /* Array to hold tasks total time */
uint32_t ullTasksExecutionTime[5];
/* Used to hold the handle of tasks */
TaskHandle_t xSystemMontering;                              /* Task handle for System Montering task */
TaskHandle_t xMotorControl;                                 /* Task handle for Motor Control task */
TaskHandle_t xDistanceMeasurement;                          /* Task handle for Distance Measurement task */
TaskHandle_t xEmergencyBraking;                             /* Task handle for Emergency Braking */

/* FreeRTOS Queues */
QueueHandle_t distanceQueue;


/* The HW setup function */
static void prvSetupHardware( void );
static void UpdateHysteresisThresholds(uint8_t speed);
uint8_t CalculateAdaptiveSpeed(uint32_t distance);

uint32_t LOWER_THRESHOLD = DEFAULT_LOWER_THRESHOLD;
uint32_t UPPER_THRESHOLD = DEFAULT_UPPER_THRESHOLD;

typedef enum {
    MOTOR_RUNNING,
    MOTOR_STOPPED
} MotorState_t;

typedef enum {
    STATE_NORMAL, // System is operating normally
    STATE_BRAKING // System is in braking mode
} SystemState_t;

MotorState_t motorState = MOTOR_RUNNING; // Initial motor state
SystemState_t systemState = STATE_NORMAL; // Initial system state


int main(void)
{
    /* Setup the hardware for use with the STM32F704 board. */
	prvSetupHardware();

    /* Create a queue capable of containing 10 uint32 values. */
    distanceQueue = xQueueCreate(10, sizeof(uint32_t));

    /* Create Tasks here */
    xTaskCreate(vTaskSystemMontering     ,"System Montering"     , 256, NULL, 1, &xSystemMontering    );
    xTaskCreate(vTaskMotorControl        ,"Motor Control"        , 256, NULL, 2, &xMotorControl       );
    xTaskCreate(vTaskDistanceMeasurement ,"Distance Measurement" , 256, NULL, 2, &xDistanceMeasurement);
    xTaskCreate(vTaskEmergencyBraking    ,"Emergency Braking"    , 256, NULL, 3, &xEmergencyBraking   );

    vTaskSetApplicationTaskTag( xSystemMontering      ,( TaskHookFunction_t ) 1 );
    vTaskSetApplicationTaskTag( xMotorControl         ,( TaskHookFunction_t ) 2 );
    vTaskSetApplicationTaskTag( xDistanceMeasurement  ,( TaskHookFunction_t ) 3 );
    vTaskSetApplicationTaskTag( xEmergencyBraking     ,( TaskHookFunction_t ) 4 );

	/* Now all the tasks have been started - start the scheduler.*/

	vTaskStartScheduler();

	/* Should never reach here!  If you do then there was not enough heap
	available for the idle task to be created. */
	for (;;);
}

/************************************************************************************
Service name:           prvSetupHardware
void                    prvSetupHardware(void)
Syntax:                 void prvSetupHardware(void )
Service ID[hex]:        N/A
Sync/Async:             Synchronous
Reentrancy:             non Reentrant
Parameters (in):        void
Parameters (inout):     None
Parameters (out):       None
Return value:           None
Description:            This Function to Init The Required Hardware
 ************************************************************************************/


void prvSetupHardware(void)
{

  HAL_Init();
  MX_GPIO_Init();
  MX_TIM4_Init();
  UART0_Init();
  SystemClock_Config();
  DWT_Delay_Init();
  DC_Motor_Init();

}


/************************************************************************************
Service name:           vTaskDistanceMeasurement
void                    vTaskDistanceMeasurement(void *pvParameters)
Syntax:                 void vTaskDistanceMeasurement(void *pvParameters)
Service ID[hex]:        N/A
Sync/Async:             Synchronous
Reentrancy:             Reentrant for different tasks
Parameters (in):        pvParameters :Pointer to task parameter
Parameters (inout):     None
Parameters (out):       None
Return value:           None
Description:            Task to read the ultrasonic sensor data periodically.
                        Calculate the distance to the obstacle.
                        Send te distance data to a queue.
 ************************************************************************************/
void vTaskDistanceMeasurement(void *pvParameters)
{
    const TickType_t xDelay = pdMS_TO_TICKS(100);
    for(;;)
    {
        uint32_t distance = Ultrasonic_GetDistance();
        xQueueSend(distanceQueue, &distance, portMAX_DELAY);
        vTaskDelay(xDelay);

    }
}



/************************************************************************************
Service name:           vTaskMotorControl
void                    vTaskMotorControl(void *pvParameters)
Syntax:                 void vTaskMotorControl(void *pvParameters)
Service ID[hex]:        N/A
Sync/Async:             Synchronous
Reentrancy:             Reentrant for different tasks
Parameters (in):        pvParameters :Pointer to task parameter
Parameters (inout):     None
Parameters (out):       None
Return value:           None
Description:            Control the DC motor speed and direction.
                        Moniter the distance data and apply braking if an obstacle is too close
 ************************************************************************************/
void vTaskMotorControl(void *pvParameters) {
    uint32_t distance;
    for(;;) {
        if (xQueueReceive(distanceQueue, &distance, portMAX_DELAY) == pdTRUE) {
            // Update hysteresis thresholds based on current speed
            UpdateHysteresisThresholds(GetMotorSpeed());

            switch (systemState) {
                case STATE_NORMAL:
                    if (distance < LOWER_THRESHOLD && motorState == MOTOR_RUNNING) {
                        Motor_Stop(); // Stop the motor
                        motorState = MOTOR_STOPPED;
                        systemState = STATE_BRAKING;
                    } else if (distance < SAFE_DISTANCE && motorState == MOTOR_RUNNING) {
                        // Adaptive speed adjustment
                        uint8_t newSpeed = CalculateAdaptiveSpeed(distance);
                        Motor_SetSpeed(newSpeed);
                    } else if (distance >= SAFE_DISTANCE && motorState == MOTOR_RUNNING) {
                        // Maintain target speed
                        Motor_SetSpeed(TARGET_SPEED);
                    }
                    break;

                case STATE_BRAKING:
                    if (distance > UPPER_THRESHOLD && motorState == MOTOR_STOPPED) {
                        Motor_SetSpeed(TARGET_SPEED); // Resume normal operation
                        motorState = MOTOR_RUNNING;
                        systemState = STATE_NORMAL;
                    }
                    break;
            }
        }
    }
}

/************************************************************************************
Service name:           vTaskEmergencyBraking
void                    vTaskEmergencyBraking(void *pvParameters)
Syntax:                 void vTaskEmergencyBraking(void *pvParameters)
Service ID[hex]:        N/A
Sync/Async:             Synchronous
Reentrancy:             Reentrant for different tasks
Parameters (in):        pvParameters :Pointer to task parameter
Parameters (inout):     None
Parameters (out):       None
Return value:           None
Description:            Moniter the distance data.
                        Trigger an emergency stop if the distance is below a threshold.
 ************************************************************************************/
void vTaskEmergencyBraking(void *pvParameters) {
    uint32_t distance;
    for(;;) {
        if (xQueueReceive(distanceQueue, &distance, portMAX_DELAY) == pdTRUE) {
            // Update hysteresis thresholds based on current speed
            UpdateHysteresisThresholds(GetMotorSpeed());

            switch (systemState) {
                case STATE_NORMAL:
                    if (distance < LOWER_THRESHOLD && motorState == MOTOR_RUNNING) {
                        Motor_Stop(); // Emergency brake
                        motorState = MOTOR_STOPPED;
                        systemState = STATE_BRAKING;
                    }
                    break;

                case STATE_BRAKING:
                    if (distance > UPPER_THRESHOLD && motorState == MOTOR_STOPPED) {
                        Motor_SetSpeed(TARGET_SPEED); // Resume normal operation
                        motorState = MOTOR_RUNNING;
                        systemState = STATE_NORMAL;
                    }
                    break;
            }
        }
    }
}


/************************************************************************************
Service name:           vTaskSystemMontering
void                    vTaskSystemMontering(void *pvParameters)
Syntax:                 void vTaskSystemMontering(void *pvParameters)
Service ID[hex]:        N/A
Sync/Async:             Synchronous
Reentrancy:             Reentrant for different tasks
Parameters (in):        pvParameters :Pointer to task parameter
Parameters (inout):     None
Parameters (out):       None
Return value:           None
Description:            Measures and updates the execution time for each Task
                        Measures and updates the total execution time of critical tasks and calculates
                        CPU load based on the execution times.
                        The Magor Purpose form this task , Dedugging for Development.
 ************************************************************************************/


void vTaskSystemMontering(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    for(;;)
    {
        uint8_t  ucCounter, ucCPU_Load;
        uint32_t ullTotalTasksTime = 0;
        vTaskDelayUntil(&xLastWakeTime, SYSTEM_MONITERING_TASK_PERIODICITY);
        for(ucCounter = 1; ucCounter < 5; ucCounter++)
        {
            ullTotalTasksTime += ullTasksTotalTime[ucCounter];
        }
        ucCPU_Load = (ullTotalTasksTime * 100) /  GPTM_Timer2Read();

        taskENTER_CRITICAL();

        UART0_SendString("Motor Control execution time is         ");
        UART0_SendInteger(ullTasksExecutionTime[2] / 10);
        UART0_SendString(" msec \r\n");

        UART0_SendString("Distance Measurement execution time is  ");
        UART0_SendInteger(ullTasksExecutionTime[3] / 10);
        UART0_SendString(" msec \r\n");

        UART0_SendString("Emergency Braking execution time is     ");
        UART0_SendInteger(ullTasksExecutionTime[4] / 10);
        UART0_SendString(" msec \r\n");


        UART0_SendString("CPU Load is                             ");
        UART0_SendInteger(ucCPU_Load);
        UART0_SendString("% \r\n");
        
        taskEXIT_CRITICAL();

    }
}


void UpdateHysteresisThresholds(uint8_t speed) {
    if (speed > 50) {
        // Increase thresholds at high speed for safety
        LOWER_THRESHOLD = 25; // Lower threshold = 25 cm
        UPPER_THRESHOLD = 35; // Upper threshold = 35 cm
    } else {
        // Use default thresholds at low speed
        LOWER_THRESHOLD = DEFAULT_LOWER_THRESHOLD;
        UPPER_THRESHOLD = DEFAULT_UPPER_THRESHOLD;
    }
}

uint8_t CalculateAdaptiveSpeed(uint32_t distance) {
    if (distance >= SAFE_DISTANCE) {
        return TARGET_SPEED; // Maintain target speed
    } else {
        // Reduce speed proportionally based on distance
        uint8_t speed = (distance * TARGET_SPEED) / SAFE_DISTANCE;
        return (speed < MIN_SPEED) ? MIN_SPEED : speed; // Ensure minimum speed
    }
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
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 64;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV4;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM2 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */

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
     tex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
