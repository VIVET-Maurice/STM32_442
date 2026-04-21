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
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "lwip.h"
#include "lwip/api.h"
#include "stm32746g_discovery_lcd.h"
#include "stm32746g_discovery_ts.h"
#include "weather.h"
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

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId udpReceptionHandle;
osThreadId udpEmissionHandle;
osThreadId weatherTaskHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void fUdpReception(void const * argument);
void fUdpEmission(void const * argument);

extern void MX_LWIP_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 256);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of udpReception */
  osThreadDef(udpReception, fUdpReception, osPriorityNormal, 0, 1024);
  udpReceptionHandle = osThreadCreate(osThread(udpReception), NULL);

  /* definition and creation of udpEmission */
  osThreadDef(udpEmission, fUdpEmission, osPriorityNormal, 0, 1024);
  udpEmissionHandle = osThreadCreate(osThread(udpEmission), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* Tâche station météo : stack 2048 mots (buffer HTTP + JSON parsing) */
  osThreadDef(weatherTask, WeatherTask, osPriorityBelowNormal, 0, 2048);
  weatherTaskHandle = osThreadCreate(osThread(weatherTask), NULL);
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
	  osDelay(500);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_fUdpReception */
/**
* @brief Function implementing the udpReception thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_fUdpReception */
void fUdpReception(void const * argument)
{
  /* USER CODE BEGIN fUdpReception */
	osDelay(4000);
	err_t err, recv_err;
	uint8_t addr_recue[4];
	uint32_t addr_uint;
	char text[50];
	static struct netconn *conn;
	static struct netbuf *buf;
	static ip_addr_t *addr;
	static unsigned short port;

	LWIP_UNUSED_ARG(argument);

	conn = netconn_new(NETCONN_UDP);
	if (conn != NULL) {
		err = netconn_bind(conn, IP_ADDR_ANY, 8080);
		if (err == ERR_OK) {
			/* Infinite loop */
			for (;;) {
				recv_err = netconn_recv(conn, &buf);

				if (recv_err == ERR_OK) {
					addr = netbuf_fromaddr(buf);
					addr_uint = (uint32_t) addr->addr;
					port = netbuf_fromport(buf);
					addr_recue[0] = (addr_uint & 0xFF000000) >> 24;
					addr_recue[1] = (addr_uint & 0x00FF0000) >> 16;
					addr_recue[2] = (addr_uint & 0x0000FF00) >> 8;
					addr_recue[3] = (addr_uint & 0x000000FF);
					sprintf(text, "adresse de l'emetteur : %d.%d.%d.%d",
							addr_recue[3], addr_recue[2], addr_recue[1],
							addr_recue[0]);
					BSP_LCD_DisplayStringAtLine(1, (uint8_t*) text);
					sprintf(text, "port de l'emetteur : %d",
							netbuf_fromport(buf));
					BSP_LCD_DisplayStringAtLine(2, (uint8_t*) text);
					netbuf_copy(buf, text, netbuf_len(buf));
					text[netbuf_len(buf)] = 0;
					BSP_LCD_DisplayStringAtLine(3, (uint8_t*) text);

					netbuf_delete(buf);
				}
			}
		}
		else
	    {
	      netconn_delete(conn);
	    }
	}
  /* USER CODE END fUdpReception */
}

/* USER CODE BEGIN Header_fUdpEmission */
/**
* @brief Function implementing the udpEmission thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_fUdpEmission */
void fUdpEmission(void const * argument)
{
  /* USER CODE BEGIN fUdpEmission */
	osDelay(4000);
	static int i = 0;
	err_t err;
	uint8_t addr_dest[4] = { 192, 168, 1, 73 }; //adresse IP du destinataire
	uint32_t a;
	char text[50] = { };
	static struct netconn *conn_emission;
	static struct netbuf *buf;
	static ip_addr_t *addr;
	static unsigned short port_dest = 8081; //port du destinataire
	addr = &a;
	addr->addr = ((uint32_t) addr_dest[3] << 24)
			+ ((uint32_t) addr_dest[2] << 16) + ((uint32_t) addr_dest[1] << 8)
			+ ((uint32_t) addr_dest[0]);
	conn_emission = netconn_new(NETCONN_UDP);
	buf = netbuf_new();
	/* Infinite loop */
	for (;;) {
		sprintf(text, "numero du cycle : %4d", i++);
		netbuf_ref(buf, text, strlen(text));
		netconn_connect(conn_emission, addr, port_dest);
		//buf->addr.addr = 0;
		netconn_send(conn_emission, buf);
		netbuf_delete(buf);
		osDelay(1000);
	}
  /* USER CODE END fUdpEmission */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

