/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    freertos.c
  * @brief   Station météo – STM32F746G-Discovery
  *
  * Capteurs
  *   • BME280  : température / humidité / pression  (I²C1 – PB8/PB9)
  *   • Anémomètre YGC-FS-KV-A1 : sortie 4-20 mA    (ADC3_IN8 – PF10)
  *   • Girouette 4-20 mA                             (ADC1_IN0 – PA0)
  *
  * ─────────────────────────────────────────────────────────────────────────
  * BRANCHEMENT
  * ─────────────────────────────────────────────────────────────────────────
  *  BME280
  *    GND → GND Discovery          3V3 → 3V3 Discovery
  *    SDA → PB9 (I2C1_SDA)         SCL → PB8 (I2C1_SCL)
  *    ADR → GND  (adresse 0x76)    CSB → 3V3  (force I²C)
  *
  *  Anémomètre YGC-FS-KV-A1  (alimentation externe 12-24 V)
  *    VCC     → +12-24 V externe
  *    GND     → GND commun (externe ET Discovery – OBLIGATOIRE)
  *    Output+ → résistance 150 Ω → PF10 (ADC3_IN8)
  *    Output- → GND Discovery
  *    Conversion : 4 mA → 0.6 V → 0 m/s  /  20 mA → 3.0 V → WIND_MAX m/s
  *
  *  Girouette  (alimentation externe 12-24 V, sortie 4-20 mA supposée)
  *    VCC     → +12-24 V externe
  *    GND     → GND commun
  *    Output+ → résistance 150 Ω → PA0 (ADC1_IN0)
  *    Output- → GND Discovery
  *    Conversion : 4 mA → 0° / 20 mA → 360°
  *
  * ─────────────────────────────────────────────────────────────────────────
  * DISPOSITION LCD  480 × 272
  * ─────────────────────────────────────────────────────────────────────────
  *  y=  0 ┌────────────────────────────────────────────────────────────────┐
  *        │  HEADER : heure numérique  |  date + calendrier  |  horloge   │
  *  y= 64 ├──────────────────────────────────────────────────────────────-─┤
  *        │  TEMP °C  │  HUMIDITÉ %  │  PRESSION hPa  │  VENT m/s  │ DIR  │
  *        │  valeur   │   valeur     │    valeur       │   valeur   │ rose │
  *        │  tendance │   tendance   │    tendance     │  tendance  │      │
  *  y=160 ├────────────────────────────────────────────────────────────────┤
  *        │  graphe T │  graphe H    │    graphe P     │  graphe W  │g.dir │
  *  y=272 └────────────────────────────────────────────────────────────────┘
  *
  *  5 colonnes de 96 px chacune (480 / 5 = 96)
  * ─────────────────────────────────────────────────────────────────────────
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
#include "rtc.h"
#include "i2c.h"
#include "adc.h"
#include "stm32746g_discovery_lcd.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "stm32f7xx_hal.h"
#include "meteo.h"   /* Station météo OpenWeatherMap */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    float temperature;   /* °C          */
    float humidity;      /* % RH        */
    float pressure;      /* hPa         */
} BME280_Data_t;

typedef struct {
    float wind_speed;    /* m/s  0-60   */
    float wind_dir;      /* °    0-360  */
} Wind_Data_t;

typedef enum { TREND_UP, TREND_DOWN, TREND_STABLE } Trend_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define PI_F        3.14159265f
#define PI_2_F      1.57079633f   /* π/2                                    */

/* ── Général ────────────────────────────────────────────────────────────── */
#define LCD_W       480u
#define LCD_H       272u

/* ── En-tête ────────────────────────────────────────────────────────────── */
#define HDR_H        64u          /* hauteur bande en-tête                  */

/* ── Horloge analogique (coin haut-droit de l'en-tête) ─────────────────── */
#define CLK_CX      452u          /* centre X                               */
#define CLK_CY       32u          /* centre Y                               */
#define CLK_R        28u          /* rayon                                  */

/* ── Colonnes capteurs  (5 × 96 px) ────────────────────────────────────── */
#define NB_COLS       5u
#define NB_PANELS     NB_COLS        /* alias utilisé dans LCD_DrawBackground */
#define COL_W        96u          /* 480 / 5                                */
#define PNL_W        COL_W        /* alias largeur panneau                  */
#define PNL_Y_LBL    66u          /* y label (juste sous en-tête)           */
#define PNL_Y_VAL    82u          /* y valeur numérique                     */
#define PNL_Y_TREND 122u          /* y indicateur tendance                  */
#define PNL_Y_SEP   158u          /* y séparateur panneaux / graphes        */

/* ── Rose des vents (colonne 4, milieu vertical de la zone panneau) ──── */
#define ROSE_CX     (uint16_t)(COL_W * 4u + COL_W / 2u)
#define ROSE_CY     (uint16_t)((PNL_Y_VAL + PNL_Y_TREND) / 2u + 10u)
#define ROSE_R       18u

/* ── Zone graphes ───────────────────────────────────────────────────────── */
#define GRF_Y0      162u          /* haut zone graphes                      */
#define GRF_H       108u          /* hauteur zone graphes (272-162-2)       */
#define GRF_PTS      48u          /* points historiques mémorisés           */

/* ── Paramètres tendance ────────────────────────────────────────────────── */
#define TREND_SAMPLES  6
#define TREND_THR_T   0.3f
#define TREND_THR_H   0.5f
#define TREND_THR_P   0.5f
#define TREND_THR_W   0.5f
#define TREND_THR_D   5.0f

/* ── Palette ────────────────────────────────────────────────────────────── */
#define COL_BG      LCD_COLOR_BLACK
#define COL_HDR     0xFF0A1628u   /* bleu marine profond                    */
#define COL_SEP     0xFF1E2A3Au   /* séparateurs                            */
#define COL_TEMP    LCD_COLOR_ORANGE
#define COL_HUM     0xFF00D4FFu   /* cyan vif                               */
#define COL_PRESS   0xFF00E676u   /* vert menthe                            */
#define COL_WIND    0xFFFFD740u   /* ambre                                  */
#define COL_DIR     0xFFCF6679u   /* rose saumon                            */
#define COL_UP      0xFF69F0AEu   /* vert tendance montante                 */
#define COL_DOWN    0xFFFF5252u   /* rouge tendance descendante             */
#define COL_STABLE  0xFF9E9E9Eu   /* gris tendance stable                   */
#define COL_GRID    0xFF151F2Eu   /* grille graphes                         */
#define COL_SEC     LCD_COLOR_RED /* trotteuse                              */

/* ── Anémomètre : pleine échelle ────────────────────────────────────────── */
#define WIND_MAX    60.0f         /* m/s à 20 mA – adapter si besoin        */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
QueueHandle_t QueueBME280;
QueueHandle_t QueueWind;

/* USER CODE BEGIN Variables */

//* Historiques circulaires (accès exclusif depuis TaskDisplay) */
static float   hist_temp [GRF_PTS];
static float   hist_hum  [GRF_PTS];
static float   hist_press[GRF_PTS];
static float   hist_wind [GRF_PTS];
static float   hist_dir  [GRF_PTS];
static uint8_t hist_idx = 0;
static uint8_t hist_cnt = 0;

extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc3;
extern I2C_HandleTypeDef hi2c1;
extern RTC_HandleTypeDef hrtc;


/* USER CODE END Variables */
osThreadId taskHeartbeatHandle;
osThreadId taskBMEHandle;
osThreadId taskDisplayHandle;
osThreadId taskWindHandle;
osThreadId taskMeteoHandle;
osMessageQId QueueBME280Handle;
osMessageQId QueueWindHandle;
osMutexId MutexLCDHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* LCD */
static void     LCD_DrawBackground   (void);
static void     LCD_DrawClockFace    (void);
static void     LCD_DrawClockHands   (uint8_t h, uint8_t m, uint8_t s, uint32_t col);
static void     LCD_UpdateClock      (uint8_t h, uint8_t m, uint8_t s);
static void     LCD_UpdateHeader     (const RTC_TimeTypeDef *t, const RTC_DateTypeDef *d);
static void     LCD_UpdateSensorPanel(uint8_t panel, float value,
                                      const char *fmt, const char *unit,
                                      Trend_t trend, uint32_t color);
static void     LCD_DrawWindRose     (float dir_deg, uint32_t color);
static void     LCD_UpdateGraphs     (void);
static void     LCD_GraphChannel     (const float *data, uint8_t cnt,
                                      uint16_t x_origin, uint32_t color);
/* Utilitaires */
static Trend_t  ComputeTrend         (const float *hist, uint8_t cnt, float thr);
static uint16_t ClipU16              (int32_t v, uint16_t lo, uint16_t hi);
static const char *DirToStr          (float deg);

/* BME280 */
static HAL_StatusTypeDef BME280_Init    (void);
static HAL_StatusTypeDef BME280_ReadAll (BME280_Data_t *out);

/* ADC anémomètre / girouette */
static float    ADC_ReadChannel      (ADC_HandleTypeDef *hadc, uint32_t channel);
static float    Current_to_Pct       (float adc_voltage);
static float    Current_to_Pct_dir       (float adc_voltage);
/* USER CODE END FunctionPrototypes */

void TaskHeartbeat_fn(void const * argument);
void TaskBME280_fn(void const * argument);
void TaskDisplay_fn(void const * argument);
void TaskWind_fn(void const * argument);
extern void TaskMeteo_fn(void const * argument);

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
  /* Create the mutex(es) */
  /* definition and creation of MutexLCD */
  osMutexDef(MutexLCD);
  MutexLCDHandle = osMutexCreate(osMutex(MutexLCD));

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
  /* definition and creation of QueueBME280 */
  osMessageQDef(QueueBME280, 1, BME280_Data_t);
  QueueBME280Handle = osMessageCreate(osMessageQ(QueueBME280), NULL);

  /* definition and creation of QueueWind */
  osMessageQDef(QueueWind, 1, Wind_Data_t);
  QueueWindHandle = osMessageCreate(osMessageQ(QueueWind), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* Bridge CMSIS queue objects to native FreeRTOS handles used by xQueue* API */
  QueueBME280 = (QueueHandle_t)QueueBME280Handle;
  QueueWind   = (QueueHandle_t)QueueWindHandle;
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of taskHeartbeat */
  osThreadDef(taskHeartbeat, TaskHeartbeat_fn, osPriorityIdle, 0, 256);
  taskHeartbeatHandle = osThreadCreate(osThread(taskHeartbeat), NULL);

  /* definition and creation of taskBME */
  osThreadDef(taskBME, TaskBME280_fn, osPriorityNormal, 0, 1024);
  taskBMEHandle = osThreadCreate(osThread(taskBME), NULL);

  /* definition and creation of taskDisplay */
  osThreadDef(taskDisplay, TaskDisplay_fn, osPriorityNormal, 0, 1024);
  taskDisplayHandle = osThreadCreate(osThread(taskDisplay), NULL);

  /* definition and creation of taskWind */
  osThreadDef(taskWind, TaskWind_fn, osPriorityNormal, 0, 512);
  taskWindHandle = osThreadCreate(osThread(taskWind), NULL);

  /* definition and creation of taskMeteo */
  osThreadDef(taskMeteo, TaskMeteo_fn, osPriorityBelowNormal, 0, 2048);
  taskMeteoHandle = osThreadCreate(osThread(taskMeteo), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* Tâche météo OWM : stack 2048 mots (buffer HTTP 10 Ko + JSON parsing) */
// osThreadDef(taskMeteo, TaskMeteo_fn, osPriorityBelowNormal, 0, 2048);
// taskMeteoHandle = osThreadCreate(osThread(taskMeteo), NULL);
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_TaskHeartbeat_fn */
/**
  * @brief  Function implementing the taskHeartbeat thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_TaskHeartbeat_fn */
void TaskHeartbeat_fn(void const * argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN TaskHeartbeat_fn */
  /* Infinite loop */
  for(;;)
  {
	  HAL_GPIO_TogglePin(LED11_GPIO_Port, LED11_Pin);
	  osDelay(500);
  }
  /* USER CODE END TaskHeartbeat_fn */
}

/* USER CODE BEGIN Header_TaskBME280_fn */
/**
* @brief Function implementing the taskBME thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TaskBME280_fn */
void TaskBME280_fn(void const * argument)
{
  /* USER CODE BEGIN TaskBME280_fn */
	BME280_Data_t data = {20.0f, 50.0f, 1013.25f};
	TickType_t xLastWakeTime;

	if (BME280_Init() != HAL_OK)
		HAL_GPIO_WritePin(LED13_GPIO_Port, LED13_Pin, GPIO_PIN_SET);

	xQueueOverwrite(QueueBME280, &data);
	xLastWakeTime = xTaskGetTickCount();   /* ← initialisation obligatoire */
  /* Infinite loop */
  for(;;)
  {
	  if (BME280_ReadAll(&data) == HAL_OK) {
		  xQueueOverwrite(QueueBME280, &data);
		  HAL_GPIO_WritePin(LED13_GPIO_Port, LED13_Pin, GPIO_PIN_RESET);
	  } else {
		  HAL_GPIO_WritePin(LED13_GPIO_Port, LED13_Pin, GPIO_PIN_SET);
	  }
	  osDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(5000));
  }
  /* USER CODE END TaskBME280_fn */
}

/* USER CODE BEGIN Header_TaskDisplay_fn */
/**
* @brief Function implementing the taskDisplay thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TaskDisplay_fn */
void TaskDisplay_fn(void const * argument)
{
  /* USER CODE BEGIN TaskDisplay_fn */
	static BME280_Data_t bme  = {20.0f, 50.0f, 1013.25f};
	static Wind_Data_t   wind = {0.0f, 0.0f};
	RTC_TimeTypeDef sTime;
	RTC_DateTypeDef sDate;
	TickType_t xLastWakeTime;

	/* ── Fond et structure fixe ── */
	osMutexWait(MutexLCDHandle, osWaitForever);
	BSP_LCD_SelectLayer(0);
	BSP_LCD_Clear(COL_BG);
	LCD_DrawBackground();
	osMutexRelease(MutexLCDHandle);

	xLastWakeTime = xTaskGetTickCount();   /* ← initialisation obligatoire */
  /* Infinite loop */
  for(;;)
  {
	  /* Récupération des mesures disponibles */
	  BME280_Data_t tmp_bme;
	  Wind_Data_t   tmp_wind;
	  if (xQueuePeek(QueueBME280, &tmp_bme,  0) == pdTRUE) bme  = tmp_bme;
	  if (xQueuePeek(QueueWind,   &tmp_wind, 0) == pdTRUE) wind = tmp_wind;

	  /* Archivage dans l'historique (synchronisé sur cette tâche) */
	  static uint32_t hist_tick = 0;
	  if (++hist_tick >= 10u) {          /* toutes les 10 × 500 ms = 5 s */
		  hist_tick = 0;
		  hist_temp [hist_idx] = bme.temperature;
		  hist_hum  [hist_idx] = bme.humidity;
		  hist_press[hist_idx] = bme.pressure;
		  hist_wind [hist_idx] = wind.wind_speed;
		  hist_dir  [hist_idx] = wind.wind_dir;
		  hist_idx = (hist_idx + 1u) % GRF_PTS;
		  if (hist_cnt < GRF_PTS) hist_cnt++;
	  }

	  /* Lecture RTC */
	  HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
	  HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

	  /* Tendances */
	  Trend_t tT = ComputeTrend(hist_temp,  hist_cnt, TREND_THR_T);
	  Trend_t tH = ComputeTrend(hist_hum,   hist_cnt, TREND_THR_H);
	  Trend_t tP = ComputeTrend(hist_press, hist_cnt, TREND_THR_P);
	  Trend_t tW = ComputeTrend(hist_wind,  hist_cnt, TREND_THR_W);
	  Trend_t tD = ComputeTrend(hist_dir,   hist_cnt, TREND_THR_D);

	  /* ── Rendu LCD ── */
	  osMutexWait(MutexLCDHandle, osWaitForever);
	  BSP_LCD_SetBackColor(COL_BG);

	  LCD_UpdateHeader(&sTime, &sDate);
	  LCD_UpdateClock(sTime.Hours, sTime.Minutes, sTime.Seconds);

	  /* Panneaux valeurs (5 colonnes de 96 px) */
	  LCD_UpdateSensorPanel(0, bme.temperature,  "%+.1f", " C",   tT, COL_TEMP);
	  LCD_UpdateSensorPanel(1, bme.humidity,     "%.1f",  " %",   tH, COL_HUM);
	  LCD_UpdateSensorPanel(2, bme.pressure,     "%.1f",  "hPa",  tP, COL_PRESS);
	  LCD_UpdateSensorPanel(3, wind.wind_speed,  "%.1f",  "m/s",  tW, COL_WIND);

	  /* Panneau direction : valeur numérique + rose des vents miniature */
	  LCD_UpdateSensorPanel(4, wind.wind_dir,    "%.0f",  " deg", tD, COL_DIR);
	  LCD_DrawWindRose(wind.wind_dir, COL_DIR);

	  if (g_owm_data.valid) {
		  /* Données OWM disponibles → affiche prévisions dans la zone basse */
		  Meteo_DisplayForecast();
	  } else if (hist_cnt >= 2u) {
		  /* Pas encore de connexion internet → affiche les graphes locaux */
		  LCD_UpdateGraphs();
	  }

	  osMutexRelease(MutexLCDHandle);

	  osDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(500));
  }
  /* USER CODE END TaskDisplay_fn */
}

/* USER CODE BEGIN Header_TaskWind_fn */
#define WIND_FULL_SCALE  45.0f

/**
* @brief Function implementing the taskWind thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_TaskWind_fn */
void TaskWind_fn(void const * argument)
{
  /* USER CODE BEGIN TaskWind_fn */
	Wind_Data_t   wind = {0.0f, 0.0f};
	TickType_t xLastWakeTime;

	xQueueOverwrite(QueueWind, &wind);
	xLastWakeTime = xTaskGetTickCount();   /* ← initialisation obligatoire */
  /* Infinite loop */
  for(;;)
  {
	  /* ── Anémomètre ── */
	  float v_speed = ADC_ReadChannel(&hadc3, ADC_CHANNEL_7);
	  float pct_s   = Current_to_Pct(v_speed);
	  wind.wind_speed = pct_s * WIND_FULL_SCALE;
	  if (wind.wind_speed < 0.0f)  wind.wind_speed = 0.0f;
	  if (wind.wind_speed > WIND_FULL_SCALE) wind.wind_speed = WIND_FULL_SCALE;

	  /* ── Girouette ── */
	  float v_dir = ADC_ReadChannel(&hadc1, ADC_CHANNEL_0);
	  float pct_d = Current_to_Pct_dir(v_dir);
	  wind.wind_dir = pct_d * 360.0f;
	  if (wind.wind_dir < 0.0f)   wind.wind_dir = 0.0f;
	  if (wind.wind_dir > 360.0f) wind.wind_dir = 360.0f;

	  xQueueOverwrite(QueueWind, &wind);

	  osDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(2000));
  }
  /* USER CODE END TaskWind_fn */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_DrawBackground  –  éléments fixes (une seule fois)
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_DrawBackground(void)
{
    /* En-tête */
    BSP_LCD_SetTextColor(COL_HDR);
    BSP_LCD_FillRect(0, 0, 480, HDR_H);

    /* Zone panneaux */
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect(0, HDR_H, 480, PNL_Y_SEP - HDR_H);

    /* Séparateurs verticaux panneaux */
    BSP_LCD_SetTextColor(COL_SEP);
    for (uint8_t p = 1; p < NB_PANELS; p++)
        BSP_LCD_DrawVLine((uint16_t)(PNL_W * p), HDR_H, PNL_Y_SEP - HDR_H);

    /* Ligne horizontale */
    BSP_LCD_DrawHLine(0, PNL_Y_SEP, 480);

    /* Séparateurs verticaux zone graphes */
    /*
    for (uint8_t p = 1; p < NB_PANELS; p++)
        BSP_LCD_DrawVLine((uint16_t)(PNL_W * p), GRF_Y0, GRF_H);

	*/

    /* Labels fixes panneaux */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);

    const char  *labels[] = {"TEMPERATURE", "HUMIDITE", "PRESSION", "VENT", "DIRECTION"};
    const uint32_t cols[] = {COL_TEMP, COL_HUM, COL_PRESS, COL_WIND, COL_DIR};
    for (uint8_t p = 0; p < NB_PANELS; p++) {
        BSP_LCD_SetTextColor(cols[p]);
        BSP_LCD_DisplayStringAt((uint16_t)(PNL_W * p + 4u), PNL_Y_LBL,
                                (uint8_t*)labels[p], LEFT_MODE);
    }

    /* Labels graphes */
    /*
    BSP_LCD_SetFont(&Font8);
    BSP_LCD_SetTextColor(COL_STABLE);
    const char *glbls[] = {"T(C)", "H(%)", "P(hPa)", "W(m/s)", "Dir(deg)"};
    for (uint8_t p = 0; p < NB_PANELS; p++) {
        BSP_LCD_DisplayStringAt((uint16_t)(PNL_W * p + 3u), GRF_Y0 + 1u,
                                (uint8_t*)glbls[p], LEFT_MODE);
    }
	*/

    /* Cadran horloge */
    LCD_DrawClockFace();
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_DrawClockFace  –  cadran + marques horaires
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_DrawClockFace(void)
{
    BSP_LCD_SetTextColor(0xFF3D3D6Bu);
    BSP_LCD_DrawCircle(CLK_CX, CLK_CY, (uint16_t)CLK_R);
    BSP_LCD_DrawCircle(CLK_CX, CLK_CY, (uint16_t)(CLK_R - 1u));

    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    for (int i = 0; i < 12; i++) {
        float a  = -PI_2_F + (float)i * 2.0f * PI_F / 12.0f;
        float ca = cosf(a), sa = sinf(a);
        BSP_LCD_DrawLine(
            ClipU16((int32_t)(CLK_CX + (CLK_R - 3u)  * ca), 0, 479),
            ClipU16((int32_t)(CLK_CY + (CLK_R - 3u)  * sa), 0, 271),
            ClipU16((int32_t)(CLK_CX + (CLK_R - 7u)  * ca), 0, 479),
            ClipU16((int32_t)(CLK_CY + (CLK_R - 7u)  * sa), 0, 271));
        if (i % 3 == 0) {
            BSP_LCD_DrawLine(
                ClipU16((int32_t)(CLK_CX + (CLK_R - 3u) * ca + sa), 0, 479),
                ClipU16((int32_t)(CLK_CY + (CLK_R - 3u) * sa - ca), 0, 271),
                ClipU16((int32_t)(CLK_CX + (CLK_R - 7u) * ca + sa), 0, 479),
                ClipU16((int32_t)(CLK_CY + (CLK_R - 7u) * sa - ca), 0, 271));
        }
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_DrawClockHands  –  trace / efface les trois aiguilles
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_DrawClockHands(uint8_t h, uint8_t m, uint8_t s, uint32_t color)
{
    float ah  = -PI_2_F + ((float)(h % 12u) + (float)m / 60.0f) * 2.0f * PI_F / 12.0f;
    float am  = -PI_2_F + ((float)m + (float)s / 60.0f)         * 2.0f * PI_F / 60.0f;
    float as_ = -PI_2_F + (float)s * 2.0f * PI_F / 60.0f;

    BSP_LCD_SetTextColor(color);
    /* Heures */
    BSP_LCD_DrawLine(CLK_CX, CLK_CY,
        ClipU16((int32_t)(CLK_CX + (float)CLK_R * 0.50f * cosf(ah)), 0, 479),
        ClipU16((int32_t)(CLK_CY + (float)CLK_R * 0.50f * sinf(ah)), 0, 271));
    BSP_LCD_DrawLine(CLK_CX + 1u, CLK_CY,
        ClipU16((int32_t)(CLK_CX + 1 + (float)CLK_R * 0.50f * cosf(ah)), 0, 479),
        ClipU16((int32_t)(CLK_CY +     (float)CLK_R * 0.50f * sinf(ah)), 0, 271));
    /* Minutes */
    BSP_LCD_DrawLine(CLK_CX, CLK_CY,
        ClipU16((int32_t)(CLK_CX + (float)CLK_R * 0.78f * cosf(am)), 0, 479),
        ClipU16((int32_t)(CLK_CY + (float)CLK_R * 0.78f * sinf(am)), 0, 271));
    /* Secondes */
    if (color != COL_HDR) BSP_LCD_SetTextColor(LCD_COLOR_RED);
    BSP_LCD_DrawLine(CLK_CX, CLK_CY,
        ClipU16((int32_t)(CLK_CX + (float)CLK_R * 0.90f * cosf(as_)), 0, 479),
        ClipU16((int32_t)(CLK_CY + (float)CLK_R * 0.90f * sinf(as_)), 0, 271));
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_UpdateClock  –  efface / redessine
 * ═══════════════════════════════════════════════════════════════════════════ */
static uint8_t prev_h = 0xFF, prev_m = 0xFF, prev_s = 0xFF;

static void LCD_UpdateClock(uint8_t h, uint8_t m, uint8_t s)
{
    if (prev_s != 0xFF) {
        LCD_DrawClockHands(prev_h, prev_m, prev_s, COL_HDR);
        LCD_DrawClockFace();
    }
    LCD_DrawClockHands(h, m, s, LCD_COLOR_WHITE);
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_FillCircle(CLK_CX, CLK_CY, 2u);
    prev_h = h; prev_m = m; prev_s = s;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_UpdateHeader  –  heure numérique + date + calendrier
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_UpdateHeader(const RTC_TimeTypeDef *t, const RTC_DateTypeDef *d)
{
    char txt[40];
    static const char *jours[] = {"Lun","Mar","Mer","Jeu","Ven","Sam","Dim"};
    static const char *mois[]  = {"Jan","Fev","Mar","Avr","Mai","Jun",
                                   "Jul","Aou","Sep","Oct","Nov","Dec"};

    /* Efface zone texte (pas la zone horloge) */
    BSP_LCD_SetTextColor(COL_HDR);
    BSP_LCD_FillRect(0, 0, 400, HDR_H);

    /* Heure */
    BSP_LCD_SetFont(&Font24);
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_SetBackColor(COL_HDR);
    sprintf(txt, "%02d:%02d:%02d", t->Hours, t->Minutes, t->Seconds);
    BSP_LCD_DisplayStringAt(10, 6, (uint8_t*)txt, LEFT_MODE);

    /* Date */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(0xFFB0BECDu);
    uint8_t wd = (d->WeekDay == 0u) ? 6u : (uint8_t)(d->WeekDay - 1u);
    sprintf(txt, "%s %02d %s 20%02d  sem.%d",
            jours[wd % 7u], d->Date,
            mois[(d->Month - 1u) % 12u], d->Year,
            /* numéro de semaine ISO simplifié (approximatif) */
            (int)((d->Date + 9) / 7));
    BSP_LCD_DisplayStringAt(10, 38, (uint8_t*)txt, LEFT_MODE);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_UpdateSensorPanel  –  valeur + unité + tendance
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_UpdateSensorPanel(uint8_t panel, float value,
                                  const char *fmt, const char *unit,
                                  Trend_t trend, uint32_t color)
{
    char val_str[16], full[24], tstr[16];
    uint16_t x0 = (uint16_t)(panel * PNL_W + 4u);

    /* Efface valeur */
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect((int16_t)(panel * PNL_W + 1), PNL_Y_VAL - 2u, PNL_W - 2u, 34u);

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetTextColor(color);
    BSP_LCD_SetBackColor(COL_BG);
    sprintf(val_str, fmt, value);
    sprintf(full, "%s%s", val_str, unit);
    BSP_LCD_DisplayStringAt(x0, PNL_Y_VAL, (uint8_t*)full, LEFT_MODE);

    /* Efface tendance */
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect((int16_t)(panel * PNL_W + 1), PNL_Y_TREND - 2u, PNL_W - 2u, 22u);

    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);
    switch (trend) {
        case TREND_UP:   BSP_LCD_SetTextColor(COL_UP);     strcpy(tstr, "^ HAUSSE"); break;
        case TREND_DOWN: BSP_LCD_SetTextColor(COL_DOWN);   strcpy(tstr, "v BAISSE"); break;
        default:         BSP_LCD_SetTextColor(COL_STABLE); strcpy(tstr, "- STABLE"); break;
    }
    BSP_LCD_DisplayStringAt(x0, PNL_Y_TREND, (uint8_t*)tstr, LEFT_MODE);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_DrawWindRose  –  petite aiguille directionnelle dans le panneau 4
 *  Centre : milieu du panneau 4, à mi-hauteur de la zone panneaux
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_DrawWindRose(float dir_deg, uint32_t color)
{
    static float prev_dir = -1.0f;

    /* Efface l'ancienne aiguille */
    if (prev_dir >= 0.0f) {
        float a_old = (prev_dir - 90.0f) * PI_F / 180.0f;
        BSP_LCD_SetTextColor(COL_BG);
        BSP_LCD_DrawLine(ROSE_CX, ROSE_CY,
            ClipU16((int32_t)(ROSE_CX + ROSE_R * cosf(a_old)), 0, 479),
            ClipU16((int32_t)(ROSE_CY + ROSE_R * sinf(a_old)), 0, 271));
    }

    /* Cercle de fond */
    BSP_LCD_SetTextColor(COL_SEP);
    BSP_LCD_DrawCircle(ROSE_CX, ROSE_CY, ROSE_R);

    /* Points cardinaux */
    BSP_LCD_SetFont(&Font8);
    BSP_LCD_SetTextColor(COL_STABLE);
    BSP_LCD_DisplayStringAt(ROSE_CX - 2u, ROSE_CY - ROSE_R - 8u, (uint8_t*)"N", LEFT_MODE);
    BSP_LCD_DisplayStringAt(ROSE_CX - 2u, ROSE_CY + ROSE_R + 1u, (uint8_t*)"S", LEFT_MODE);

    /* Nouvelle aiguille */
    float a = (dir_deg - 90.0f) * PI_F / 180.0f;
    BSP_LCD_SetTextColor(color);
    BSP_LCD_DrawLine(ROSE_CX, ROSE_CY,
        ClipU16((int32_t)(ROSE_CX + ROSE_R * cosf(a)), 0, 479),
        ClipU16((int32_t)(ROSE_CY + ROSE_R * sinf(a)), 0, 271));

    /* Point central */
    BSP_LCD_FillCircle(ROSE_CX, ROSE_CY, 2u);

    /* Nom de la direction */
    BSP_LCD_SetFont(&Font8);
    BSP_LCD_SetTextColor(color);
    BSP_LCD_DisplayStringAt((uint16_t)(PNL_W * 4u + 4u), PNL_Y_TREND + 12u,
                            (uint8_t*)DirToStr(dir_deg), LEFT_MODE);

    prev_dir = dir_deg;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_GraphChannel  –  courbe d'un canal dans sa colonne
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_GraphChannel(const float *data, uint8_t cnt,
                              uint16_t x_origin, uint32_t color)
{
    if (cnt < 2u) return;

    float mn = data[0], mx = data[0];
    uint8_t start = (hist_cnt < GRF_PTS) ? 0u : hist_idx;
    for (uint8_t i = 1u; i < cnt; i++) {
        uint8_t idx = (start + i) % GRF_PTS;
        if (data[idx] < mn) mn = data[idx];
        if (data[idx] > mx) mx = data[idx];
    }
    if ((mx - mn) < 0.2f) { mn -= 0.5f; mx += 0.5f; }

    uint16_t g_top = GRF_Y0 + 12u;
    uint16_t g_bot = GRF_Y0 + GRF_H - 2u;
    uint16_t g_h   = g_bot - g_top;
    uint16_t g_w   = PNL_W - 2u;

    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect((int16_t)(x_origin + 1u), (int16_t)g_top, g_w, g_h + 1u);

    BSP_LCD_SetTextColor(COL_GRID);
    BSP_LCD_DrawHLine(x_origin + 1u, g_top + g_h / 3u,      g_w);
    BSP_LCD_DrawHLine(x_origin + 1u, g_top + 2u * g_h / 3u, g_w);

    BSP_LCD_SetTextColor(color);
    float step  = (float)g_w / (float)(GRF_PTS - 1u);
    uint16_t ppx = 0u, ppy = 0u;

    for (uint8_t i = 0u; i < cnt; i++) {
        uint8_t  didx = (start + i) % GRF_PTS;
        float    norm = (data[didx] - mn) / (mx - mn);
        uint16_t px   = x_origin + 1u + (uint16_t)((float)i * step);
        uint16_t py   = ClipU16((int32_t)(g_bot - (uint16_t)(norm * (float)g_h)),
                                g_top, g_bot);
        if (i > 0u) BSP_LCD_DrawLine(ppx, ppy, px, py);
        BSP_LCD_DrawPixel(px, py, color);
        ppx = px; ppy = py;
    }

    char lbl[12];
    BSP_LCD_SetFont(&Font8);
    BSP_LCD_SetTextColor(0xFF888888u);
    BSP_LCD_SetBackColor(COL_BG);
    /* Evite %.1f (non supporté par nano-libc sans option) → entier + décimale */
    int mx_i = (int)mx, mx_d = (int)((mx - (float)mx_i) * 10.0f);
    int mn_i = (int)mn, mn_d = (int)((mn - (float)mn_i) * 10.0f);
    if (mx_d < 0) mx_d = -mx_d;
    if (mn_d < 0) mn_d = -mn_d;
    sprintf(lbl, "%d.%d", mx_i, mx_d);
    BSP_LCD_DisplayStringAt(x_origin + 2u, g_top,      (uint8_t*)lbl, LEFT_MODE);
    sprintf(lbl, "%d.%d", mn_i, mn_d);
    BSP_LCD_DisplayStringAt(x_origin + 2u, g_bot - 9u, (uint8_t*)lbl, LEFT_MODE);
}

/* ─── LCD_UpdateGraphs ───────────────────────────────────────────────────── */
static void LCD_UpdateGraphs(void)
{
	/*
    LCD_GraphChannel(hist_temp,  hist_cnt, PNL_W * 0u, COL_TEMP);
    LCD_GraphChannel(hist_hum,   hist_cnt, PNL_W * 1u, COL_HUM);
    LCD_GraphChannel(hist_press, hist_cnt, PNL_W * 2u, COL_PRESS);
    LCD_GraphChannel(hist_wind,  hist_cnt, PNL_W * 3u, COL_WIND);
    LCD_GraphChannel(hist_dir,   hist_cnt, PNL_W * 4u, COL_DIR);
*/
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Utilitaires
 * ═══════════════════════════════════════════════════════════════════════════ */
static Trend_t ComputeTrend(const float *hist, uint8_t cnt, float thr)
{
    if (cnt < 4u) return TREND_STABLE;
    uint8_t n    = (cnt < (uint8_t)TREND_SAMPLES) ? cnt : (uint8_t)TREND_SAMPLES;
    uint8_t half = n / 2u;
    uint8_t start = (hist_cnt < GRF_PTS) ? 0u : hist_idx;
    float old_avg = 0.0f, new_avg = 0.0f;
    for (uint8_t i = 0u;   i < half; i++) old_avg += hist[(start + i) % GRF_PTS];
    for (uint8_t i = half; i < n;    i++) new_avg += hist[(start + i) % GRF_PTS];
    old_avg /= (float)half;
    new_avg /= (float)(n - half);
    float delta = new_avg - old_avg;
    if      (delta >  thr) return TREND_UP;
    else if (delta < -thr) return TREND_DOWN;
    return TREND_STABLE;
}

static uint16_t ClipU16(int32_t v, uint16_t lo, uint16_t hi)
{
    if (v < (int32_t)lo) return lo;
    if (v > (int32_t)hi) return hi;
    return (uint16_t)v;
}

static const char *DirToStr(float deg)
{
    /* 8 secteurs de 45° */
    static const char *names[] = {"N","NE","E","SE","S","SO","O","NO"};
    uint8_t idx = (uint8_t)(((int32_t)(deg + 22.5f) % 360) / 45);
    return names[idx % 8u];
}

/* ─── Lecture ADC sur un canal précis ───────────────────────────────────── */
/*
 *  Note : cette fonction reconfigure le canal à chaque appel (polling simple).
 *  Pour de meilleures performances en production, utiliser le DMA ou la file
 *  de canaux réguliers.
 */
static float ADC_ReadChannel(ADC_HandleTypeDef *hadc, uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = channel;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;  /* ≥ 48 cycles conseillé */
    HAL_ADC_ConfigChannel(hadc, &sConfig);

    HAL_ADC_Start(hadc);
    if (HAL_ADC_PollForConversion(hadc, 10u) != HAL_OK) {
        HAL_ADC_Stop(hadc);
        return 0.0f;
    }
    uint32_t raw = HAL_ADC_GetValue(hadc);
    HAL_ADC_Stop(hadc);

    /* Convertit en tension (Vref = 3.3 V, 12 bits) */
    return (float)raw * 3.3f / 4095.0f;
}

/* ─── Conversion tension → pourcentage pleine échelle (4-20 mA / 150 Ω) ── */
static float Current_to_Pct(float v)
{
    /* 4 mA × 150 Ω = 0.600 V  →  0 %
     * 20 mA × 150 Ω = 3.000 V  → 100 % */
    float pct = (v - 0.600f) / (3.000f - 0.600f);
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 1.0f) pct = 1.0f;
    return pct;
}

/* ─── Conversion tension → pourcentage pleine échelle (0-5V) ── */
static float Current_to_Pct_dir(float v)
{
    /* 0.000 V  →  0 %
     * 5.000 V  → 100 % */
    float pct = v / (5.000f);
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 1.0f) pct = 1.0f;
    return pct;
}

/* ╔═══════════════════════════════════════════════════════════════════════════
 * ║  DRIVER BME280  (I²C1, adresse 0x77, compensation Bosch DS002)
 * ╚═══════════════════════════════════════════════════════════════════════════ */
#define BME280_I2C          hi2c1
#define BME280_ADDR         (0x77u << 1u)
#define BME280_CHIP_ID      0x60u
#define BME280_REG_ID       0xD0u
#define BME280_REG_RESET    0xE0u
#define BME280_REG_CTRL_HUM 0xF2u
#define BME280_REG_CONFIG   0xF5u
#define BME280_REG_CTRL_MSR 0xF4u
#define BME280_REG_DATA     0xF7u
#define BME280_I2C_TIMEOUT  20u

static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t  dig_P2,dig_P3,dig_P4,dig_P5,dig_P6,dig_P7,dig_P8,dig_P9;
static uint8_t  dig_H1;
static int16_t  dig_H2;
static uint8_t  dig_H3;
static int16_t  dig_H4, dig_H5;
static int8_t   dig_H6;
static int32_t  t_fine;

static HAL_StatusTypeDef BME_Write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return HAL_I2C_Master_Transmit(&BME280_I2C, BME280_ADDR, buf, 2u, BME280_I2C_TIMEOUT);
}

static HAL_StatusTypeDef BME_Read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef s;
    s = HAL_I2C_Master_Transmit(&BME280_I2C, BME280_ADDR, &reg, 1u, BME280_I2C_TIMEOUT);
    if (s != HAL_OK) return s;
    return HAL_I2C_Master_Receive(&BME280_I2C, BME280_ADDR, buf, len, BME280_I2C_TIMEOUT * 2u);
}

static HAL_StatusTypeDef BME280_Init(void)
{
    uint8_t id, raw[26];
    if (BME_Read(BME280_REG_ID, &id, 1u) != HAL_OK) return HAL_ERROR;
    if (id != BME280_CHIP_ID)                        return HAL_ERROR;
    BME_Write(BME280_REG_RESET, 0xB6u);
    osDelay(10u);
    if (BME_Read(0x88u, raw, 24u) != HAL_OK) return HAL_ERROR;
    dig_T1 = (uint16_t)(raw[ 1]<<8 | raw[ 0]);
    dig_T2 = (int16_t) (raw[ 3]<<8 | raw[ 2]);
    dig_T3 = (int16_t) (raw[ 5]<<8 | raw[ 4]);
    dig_P1 = (uint16_t)(raw[ 7]<<8 | raw[ 6]);
    dig_P2 = (int16_t) (raw[ 9]<<8 | raw[ 8]);
    dig_P3 = (int16_t) (raw[11]<<8 | raw[10]);
    dig_P4 = (int16_t) (raw[13]<<8 | raw[12]);
    dig_P5 = (int16_t) (raw[15]<<8 | raw[14]);
    dig_P6 = (int16_t) (raw[17]<<8 | raw[16]);
    dig_P7 = (int16_t) (raw[19]<<8 | raw[18]);
    dig_P8 = (int16_t) (raw[21]<<8 | raw[20]);
    dig_P9 = (int16_t) (raw[23]<<8 | raw[22]);
    if (BME_Read(0xA1u, raw, 1u) != HAL_OK) return HAL_ERROR;
    dig_H1 = raw[0];
    if (BME_Read(0xE1u, raw, 7u) != HAL_OK) return HAL_ERROR;
    dig_H2 = (int16_t)(raw[1]<<8  | raw[0]);
    dig_H3 =            raw[2];
    dig_H4 = (int16_t)((int8_t)raw[3] << 4 | (raw[4] & 0x0Fu));
    dig_H5 = (int16_t)((int8_t)raw[5] << 4 | (raw[4] >> 4u));
    dig_H6 = (int8_t)  raw[6];
    BME_Write(BME280_REG_CTRL_HUM, 0x01u);
    BME_Write(BME280_REG_CONFIG,   0x10u);
    BME_Write(BME280_REG_CTRL_MSR, 0x27u);
    osDelay(100);
    return HAL_OK;
}

static float BME280_CompTemp(int32_t adc_T)
{
    int32_t v1 = (((adc_T >> 3) - ((int32_t)dig_T1 << 1)) * dig_T2) >> 11;
    int32_t v2 = (((((adc_T >> 4) - (int32_t)dig_T1) *
                    ((adc_T >> 4) - (int32_t)dig_T1)) >> 12) * dig_T3) >> 14;
    t_fine = v1 + v2;
    return (float)((t_fine * 5 + 128) >> 8) / 100.0f;
}

static float BME280_CompPress(int32_t adc_P)
{
    int64_t v1 = (int64_t)t_fine - 128000;
    int64_t v2 = v1 * v1 * (int64_t)dig_P6;
    v2 += (v1 * (int64_t)dig_P5) << 17;
    v2 += ((int64_t)dig_P4) << 35;
    v1  = ((v1 * v1 * (int64_t)dig_P3) >> 8) + ((v1 * (int64_t)dig_P2) << 12);
    v1  = (((((int64_t)1) << 47) + v1) * (int64_t)dig_P1) >> 33;
    if (v1 == 0) return 0.0f;
    int64_t p = 1048576 - adc_P;
    p = (((p << 31) - v2) * 3125) / v1;
    v1 = ((int64_t)dig_P9 * (p >> 13) * (p >> 13)) >> 25;
    v2 = ((int64_t)dig_P8 * p) >> 19;
    p  = ((p + v1 + v2) >> 8) + ((int64_t)dig_P7 << 4);
    return (float)p / 25600.0f;
}
/*
static float BME280_CompHum(int32_t adc_H)
{
    int32_t v = (int32_t)t_fine - 76800;
    v = (((adc_H << 14) - ((int32_t)dig_H4 << 20) - ((int32_t)dig_H5 * v))
         + 16384) >> 15;
    v = (v * (((((v * (int32_t)dig_H6) >> 10) *
                (((v * (int32_t)dig_H3) >> 11) + 32768)) >> 10)
               + 2097152) * dig_H2 + 8192) >> 14;
    v -= ((((v >> 15) * (v >> 15)) >> 7) * (int32_t)dig_H1) >> 4;
    if (v < 0)         v = 0;
    if (v > 419430400) v = 419430400;
    return (float)((v >> 12) / 1024.0f);
}
*/

double BME280_CompHum(int32_t adc_H)
{
    double var_H;

    var_H = ((double)t_fine) - 76800.0;

    var_H = (adc_H - (((double)dig_H4) * 64.0 +
             ((double)dig_H5) / 16384.0 * var_H)) *
            (((double)dig_H2) / 65536.0 *
            (1.0 + ((double)dig_H6) / 67108864.0 * var_H *
            (1.0 + ((double)dig_H3) / 67108864.0 * var_H)));

    var_H = var_H * (1.0 - ((double)dig_H1) * var_H / 524288.0);

    if (var_H > 100.0)
        var_H = 100.0;
    else if (var_H < 0.0)
        var_H = 0.0;

    return var_H;
}

static HAL_StatusTypeDef BME280_ReadAll(BME280_Data_t *out)
{
    uint8_t raw[8];
    if (BME_Read(BME280_REG_DATA, raw, 8u) != HAL_OK) return HAL_ERROR;
    int32_t adc_P = (int32_t)((raw[0] << 12) | (raw[1] << 4) | (raw[2] >> 4));
    int32_t adc_T = (int32_t)((raw[3] << 12) | (raw[4] << 4) | (raw[5] >> 4));
    int32_t adc_H = (((int32_t)raw[6] <<  8) |  (int32_t)raw[7]);
    out->temperature = BME280_CompTemp(adc_T);
    out->pressure    = BME280_CompPress(adc_P);
    out->humidity    = BME280_CompHum(adc_H);
    return HAL_OK;
}
/* USER CODE END Application */

