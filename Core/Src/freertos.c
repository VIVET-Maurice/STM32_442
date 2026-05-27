/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    freertos.c
  * @brief   Station météo – STM32F746G-Discovery
  *
  * Capteurs
  *   • BME280  : température / humidité / pression  (I²C1 – PB8/PB9)
  *   • Anémomètre YGC-FS-KV-A1 : sortie 4-20 mA    (ADC3_IN8 – PF10)
  *   • Girouette 4-20 mA                             (ADC1_IN0 – PA0) (pas fonctionnelle)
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
  *  y=  0 ┌───────────────────────────────────────────────────────────────┐
  *        │  HEADER : heure numérique  |  date + calendrier  |  horloge   │
  *  y= 64 ├───────────────────────────────────────────────────────────────┤
  *        │  TEMP °C  │  HUMIDITÉ %  │  PRESSION hPa  │  VENT m/s  │ DIR  │
  *        │  valeur   │   valeur     │    valeur      │   valeur   │ rose │
  *        │  tendance │   tendance   │    tendance    │  tendance  │      │
  *  y=160 ├───────────────────────────────────────────────────────────────┤
  *        │           │              │                │            │      │
  *  y=272 └───────────────────────────────────────────────────────────────┘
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
#include "usart.h"
#include "rtc.h"
#include "i2c.h"
#include "adc.h"
#include "stm32746g_discovery_lcd.h"
#include "stdio.h"
#include "string.h"
#include "math.h"
#include "stm32f7xx_hal.h"
#include "meteo.h"   /* Station météo OpenWeatherMap */
extern volatile uint8_t g_diag_running;
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/**
 * @brief  Structure regroupant les trois grandeurs mesurées par le BME280.
 *
 *  Le BME280 est un capteur numérique Bosch communiquant en I²C.
 *  Il fournit trois mesures physiques dans un seul burst de 8 octets (0xF7..0xFE).
 *  Les valeurs brutes (20 bits pour T et P, 16 bits pour H) doivent être
 *  compensées via les formules de la datasheet avant d'obtenir des unités SI.
 */
typedef struct {
    float temperature;   /* °C          */
    float humidity;      /* % RH        */
    float pressure;      /* hPa         */
} BME280_Data_t;

/**
 * @brief  Structure regroupant les mesures anémométriques.
 *
 *  wind_speed : mesuré par le YGC-FS-KV-A1 via une boucle de courant 4-20 mA.
 *               La résistance de shunt (150 Ω) convertit le courant en tension
 *               lisible par l'ADC (0,6 V – 3,0 V).
 *  wind_dir   : mesurée par la girouette RS485/Modbus ; la réponse contient
 *               la direction en dixièmes de degré (ex. 1800 → 180,0°).
 */
typedef struct {
    float wind_speed;    /* m/s  0-60   */
    float wind_dir;      /* °    0-360  */
} Wind_Data_t;

/**
 * @brief  Indicateur de tendance d'une grandeur physique.
 *
 *  Calculé en comparant la moyenne du premier demi-groupe et du second
 *  demi-groupe des TREND_SAMPLES dernières valeurs archivées.
 *  - TREND_UP   : la grandeur augmente significativement
 *  - TREND_DOWN : la grandeur diminue significativement
 *  - TREND_STABLE : variation inférieure au seuil (TREND_THR_*)
 */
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

/*
 * Horloge analogique – positionnée dans le coin haut-droit de l'en-tête.
 * Le cadran est dessiné une seule fois dans LCD_DrawBackground().
 * À chaque cycle, les anciennes aiguilles sont effacées en repeignant avec
 * la couleur de fond (COL_HDR), le cadran est restauré, puis les nouvelles
 * aiguilles sont tracées — technique qui évite de flasher tout l'écran.
 */
#define CLK_CX      452u          /* centre X                               */
#define CLK_CY       32u          /* centre Y                               */
#define CLK_R        28u          /* rayon                                  */

/*
 * Colonnes capteurs : l'écran de 480 px est divisé en 5 colonnes égales
 * de 96 px, une par grandeur physique (T, H, P, Vent, Direction).
 * PNL_W est un alias de COL_W utilisé dans les fonctions d'affichage.
 *
 * Coordonnées verticales de la zone panneaux (y = 64..158) :
 *   PNL_Y_LBL   : label textuel fixe  ("TEMPERATURE", etc.)
 *   PNL_Y_VAL   : valeur numérique rafraîchie toutes les 500 ms
 *   PNL_Y_TREND : indicateur de tendance ("^ HAUSSE", "- STABLE", etc.)
 *   PNL_Y_SEP   : ligne de séparation horizontale avec la zone basse
 */
#define NB_COLS       5u
#define NB_PANELS     NB_COLS        /* alias utilisé dans LCD_DrawBackground */
#define COL_W        96u          /* 480 / 5                                */
#define PNL_W        COL_W        /* alias largeur panneau                  */
#define PNL_Y_LBL    66u          /* y label (juste sous en-tête)           */
#define PNL_Y_VAL    82u          /* y valeur numérique                     */
#define PNL_Y_TREND 122u          /* y indicateur tendance                  */
#define PNL_Y_SEP   158u          /* y séparateur panneaux                  */

/*
 * Rose des vents : petite boussole graphique dessinée dans la 5e colonne.
 * Son centre est calculé à partir des coordonnées de la colonne 4 (indice 4).
 * ROSE_R est le rayon de l'aiguille directionnelle.
 */
#define ROSE_CX     (uint16_t)(COL_W * 4u + COL_W / 2u)
#define ROSE_CY     (uint16_t)((PNL_Y_VAL + PNL_Y_TREND) / 2u + 10u)
#define ROSE_R       18u

/*
 * Zone basse (y = 162..272) : exemple d'utilisation pour un historique
 * visuel des 48 derniers points.
 * GRF_PTS correspond à environ 4 minutes (1 point toutes les 5 s).
 * La zone est volontairement laissée sans séparateurs verticaux pour
 * laisser de l'espace si des prévisions OWM sont affichées.
 */
#define GRF_Y0      162u          /* haut zone graphes                      */
#define GRF_H       108u          /* hauteur zone graphes (272-162-2)       */
#define GRF_PTS      48u          /* points historiques mémorisés           */

/*
 * Paramètres de calcul de tendance.
 * TREND_SAMPLES : nombre de points récents pris en compte.
 * TREND_THR_*   : seuil minimal de variation (en unité physique) pour
 *                 qu'une tendance soit déclarée HAUSSE ou BAISSE.
 *                 Des seuils trop bas génèrent du bruit ; trop hauts,
 *                 la tendance reste toujours STABLE.
 */
#define TREND_SAMPLES  6
#define TREND_THR_T   0.3f
#define TREND_THR_H   0.5f
#define TREND_THR_P   0.5f
#define TREND_THR_W   0.5f
#define TREND_THR_D   5.0f

/*
 * Palette de couleurs au format ARGB8888 (utilisé par le BSP LCD STM32F7).
 * Chaque grandeur a sa propre couleur pour faciliter la lecture d'un coup d'œil.
 * COL_HDR / COL_BG / COL_SEP forment la charte graphique générale.
 * COL_UP/DOWN/STABLE sont réservés aux indicateurs de tendance.
 */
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

/* Vitesse maximale de l'anémomètre à 20 mA (adapter selon la datasheet) */
#define WIND_MAX    60.0f         /* m/s à 20 mA – adapter si besoin        */

/*
 * Interface RS485 pour la girouette Modbus RTU.
 * RS485_UART     : handle UART utilisé (huart6 ici → USART6 du STM32).
 * RS485_TX_EN_*  : broche RE/DE du transceiver RS485 (ex. MAX485).
 *   → GPIO HIGH  (RS485_MODE_TX) : le transceiver est en mode émission.
 *   → GPIO LOW   (RS485_MODE_RX) : le transceiver est en mode réception.
 * Ce basculement est obligatoire avec un bus RS485 half-duplex.
 */
#define RS485_UART          huart6
#define RS485_TX_EN_Port    LED15_GPIO_Port
#define RS485_TX_EN_Pin     LED15_Pin

#define RS485_MODE_TX       HAL_GPIO_WritePin(RS485_TX_EN_Port, RS485_TX_EN_Pin, GPIO_PIN_SET)
#define RS485_MODE_RX       HAL_GPIO_WritePin(RS485_TX_EN_Port, RS485_TX_EN_Pin, GPIO_PIN_RESET)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/*
 * Files de messages inter-tâches (QueueHandle_t natif FreeRTOS).
 * Ces handles sont également stockés dans les *Handle CMSIS pour
 * compatibilité avec l'API osMessage* ; un bridge est effectué dans
 * MX_FREERTOS_Init() juste après la création des files.
 *
 * QueueBME280 : profondeur 1, type BME280_Data_t
 *   Producteur : TaskBME280_fn (toutes les 5 s)
 *   Consommateur : TaskDisplay_fn (lecture non-bloquante avec xQueuePeek)
 *   xQueueOverwrite() est utilisé côté producteur pour ne jamais bloquer
 *   et garantir que le lecteur obtient toujours la valeur la plus récente.
 *
 * QueueWind : même principe, type Wind_Data_t
 *   Producteur : TaskWind_fn (toutes les 2 s)
 *   Consommateur : TaskDisplay_fn
 */
QueueHandle_t QueueBME280;
QueueHandle_t QueueWind;

/*
 * Historiques circulaires – accessibles UNIQUEMENT depuis TaskDisplay_fn.
 * Il n'y a donc pas besoin de mutex pour ces tableaux.
 * Schéma d'un buffer circulaire de N=GRF_PTS éléments :
 *
 *   hist_idx pointe toujours sur la prochaine case à écrire.
 *   hist_cnt compte les éléments valides (0 → GRF_PTS, puis reste à GRF_PTS).
 *   Pour relire dans l'ordre chronologique :
 *     start = (hist_cnt < GRF_PTS) ? 0 : hist_idx
 *     for i in 0..hist_cnt : data[(start+i) % GRF_PTS]
 */
static float   hist_temp [GRF_PTS];
static float   hist_hum  [GRF_PTS];
static float   hist_press[GRF_PTS];
static float   hist_wind [GRF_PTS];
static float   hist_dir  [GRF_PTS];
static uint8_t hist_idx = 0;
static uint8_t hist_cnt = 0;

/* Handles HAL déclarés dans les fichiers CubeMX générés */
extern ADC_HandleTypeDef hadc1;
extern ADC_HandleTypeDef hadc3;
extern I2C_HandleTypeDef hi2c1;
extern RTC_HandleTypeDef hrtc;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart6;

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
static float    Current_to_Pct_dir   (float adc_voltage);
static uint16_t Modbus_CRC16         (uint8_t *buf, uint16_t len);

/* USER CODE END FunctionPrototypes */

void TaskHeartbeat_fn(void const * argument);
void TaskBME280_fn(void const * argument);
void TaskDisplay_fn(void const * argument);
void TaskWind_fn(void const * argument);
extern void TaskMeteo_fn(void const * argument);

extern void MX_LWIP_Init(void);
void MX_FREERTOS_Init(void);

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

/**
 * @brief  Fournit au scheduler la mémoire statique de la tâche Idle.
 *
 *  Lorsque configSUPPORT_STATIC_ALLOCATION = 1 dans FreeRTOSConfig.h,
 *  l'application doit implémenter cette fonction pour passer au noyau
 *  un TCB (Task Control Block) et une pile statiques — évitant ainsi
 *  tout appel à pvPortMalloc() pour la tâche Idle, ce qui garantit
 *  que le système démarre même si le heap est plein.
 */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* ═══════════════════════════════════════════════════════════════════════════
 *  MX_FREERTOS_Init
 *
 *  Crée l'ensemble des ressources FreeRTOS (mutex, files, tâches) AVANT
 *  que le scheduler ne soit lancé (appel depuis main() avant osKernelStart()).
 *
 *  Ordre des priorités :
 *    Idle          : TaskHeartbeat  (pas critique, simple supervision LED)
 *    BelowNormal   : TaskMeteo      (requêtes HTTP longues, peut être préemptée)
 *    Normal        : TaskBME280, TaskDisplay, TaskWind
 *
 *  Tailles de pile :
 *    256 mots  : tâches légères sans buffer
 *    512 mots  : TaskWind (buffer UART RS485)
 *    1024 mots : TaskBME280, TaskDisplay (sprintf, buffers locaux)
 *    2048 mots : TaskMeteo (buffer HTTP ~10 Ko + parsing JSON)
 * ═══════════════════════════════════════════════════════════════════════════ */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */

  /* ── Mutex LCD ──────────────────────────────────────────────────────────
   * Un seul mutex protège tous les accès au contrôleur LCD (LTDC + DMA2D).
   * Toutes les fonctions LCD_* doivent être appelées entre
   * osMutexWait(MutexLCDHandle, osWaitForever) et osMutexRelease().
   * Sans ce mutex, deux tâches pourraient écrire simultanément dans le
   * framebuffer SDRAM et produire des artefacts visuels.
   */
  osMutexDef(MutexLCD);
  MutexLCDHandle = osMutexCreate(osMutex(MutexLCD));

  /* ── Files de messages ─────────────────────────────────────────────────
   * Profondeur 1 : seule la mesure la plus récente est conservée.
   * xQueueOverwrite() côté producteur écrase silencieusement l'ancienne
   * valeur si elle n'a pas encore été lue — adapté à des capteurs dont
   * la période de mesure est plus courte que celle d'affichage.
   */
  osMessageQDef(QueueBME280, 1, BME280_Data_t);
  QueueBME280Handle = osMessageCreate(osMessageQ(QueueBME280), NULL);

  osMessageQDef(QueueWind, 1, Wind_Data_t);
  QueueWindHandle = osMessageCreate(osMessageQ(QueueWind), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  /*
   * Bridge CMSIS → FreeRTOS natif.
   * L'API CMSIS-OS v1 (osMessage*) renvoie un osMessageQId qui est en réalité
   * un QueueHandle_t castés. Ce bridge permet d'utiliser xQueueOverwrite()
   * et xQueuePeek() (absents de l'API CMSIS v1) directement sur ces files.
   */
  QueueBME280 = (QueueHandle_t)QueueBME280Handle;
  QueueWind   = (QueueHandle_t)QueueWindHandle;
  /* USER CODE END RTOS_QUEUES */

  /* ── Création des tâches ────────────────────────────────────────────── */
  osThreadDef(taskHeartbeat, TaskHeartbeat_fn, osPriorityBelowNormal, 0, 256);
  taskHeartbeatHandle = osThreadCreate(osThread(taskHeartbeat), NULL);

  osThreadDef(taskBME, TaskBME280_fn, osPriorityNormal, 0, 256);
  taskBMEHandle = osThreadCreate(osThread(taskBME), NULL);

  osThreadDef(taskDisplay, TaskDisplay_fn, osPriorityNormal, 0, 1024);
  taskDisplayHandle = osThreadCreate(osThread(taskDisplay), NULL);

  osThreadDef(taskWind, TaskWind_fn, osPriorityNormal, 0, 256);
  taskWindHandle = osThreadCreate(osThread(taskWind), NULL);

  /* TaskMeteo : tâche de consultation OWM (OpenWeatherMap) via HTTP/LwIP.
   * Sa pile de 2048 mots est nécessaire pour loger le buffer de réponse
   * HTTP (~10 Ko) et le parsing JSON en mémoire locale.               */
  osThreadDef(taskMeteo, TaskMeteo_fn, osPriorityBelowNormal, 0, 2048);
  taskMeteoHandle = osThreadCreate(osThread(taskMeteo), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  {
  const char *ok = "[BOOT] FreeRTOS tasks OK\r\n";
  const char *errMeteo = "[BOOT][ERR] TaskMeteo creation failed (heap?)\r\n";
  const char *errDisplay = "[BOOT][ERR] TaskDisplay creation failed (heap?)\r\n";
  const char *errHeartbeat = "[BOOT][ERR] TaskHeartbeat creation failed (heap?)\r\n";

  if (taskHeartbeatHandle == NULL) {
	g_owm_diag_stage = 0u;
	g_owm_diag_err = -101;
	HAL_UART_Transmit(&huart1, (uint8_t*)errHeartbeat, (uint16_t)strlen(errHeartbeat), 100);
  }
  if (taskDisplayHandle == NULL) {
	g_owm_diag_stage = 0u;
	g_owm_diag_err = -102;
	HAL_UART_Transmit(&huart1, (uint8_t*)errDisplay, (uint16_t)strlen(errDisplay), 100);
  }
  if (taskMeteoHandle == NULL) {
	g_owm_diag_stage = 0u;
	g_owm_diag_err = -103;
	HAL_UART_Transmit(&huart1, (uint8_t*)errMeteo, (uint16_t)strlen(errMeteo), 100);
  }
  if ((taskHeartbeatHandle != NULL) && (taskDisplayHandle != NULL) && (taskMeteoHandle != NULL)) {
	HAL_UART_Transmit(&huart1, (uint8_t*)ok, (uint16_t)strlen(ok), 100);
  	}
  }
  /* USER CODE END RTOS_THREADS */
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  TaskHeartbeat_fn
 *
 *  Rôle double :
 *   1. Initialiser LwIP (empilement TCP/IP) — doit être fait depuis une
 *      tâche, pas depuis main(), car LwIP crée ses propres tâches internes
 *      (tcpip_thread) qui nécessitent que le scheduler soit déjà démarré.
 *   2. Faire clignoter LED11 toutes les 500 ms comme témoin de vivacité :
 *      si la LED s'arrête, le scheduler est bloqué (deadlock ou watchdog).
 * ═══════════════════════════════════════════════════════════════════════════ */
void TaskHeartbeat_fn(void const * argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN TaskHeartbeat_fn */
  for(;;)
  {
	  HAL_GPIO_TogglePin(LED11_GPIO_Port, LED11_Pin);
	  osDelay(500);
  }
  /* USER CODE END TaskHeartbeat_fn */
}

/* USER CODE BEGIN Header_TaskHeartbeat_fn */
/* ═══════════════════════════════════════════════════════════════════════════
 *  TaskBME280_fn
 *
 *  Produit des mesures BME280 toutes les 5 secondes.
 *
 *  Séquence de démarrage :
 *    1. BME280_Init() : lecture de l'ID chip, reset logiciel, lecture des
 *       24+7 octets de coefficients de compensation stockés en ROM interne
 *       du capteur, configuration des oversampling et du filtre IIR.
 *    2. Envoi d'une valeur initiale plausible dans la file (évite que
 *       TaskDisplay affiche 0 ou NaN pendant le premier cycle de 5 s).
 *
 *  Utilisation de osDelayUntil (vTaskDelayUntil) plutôt que osDelay :
 *    - osDelay(5000) : attend 5 s APRÈS la fin du traitement → dérive
 *    - osDelayUntil  : attend jusqu'à l'instant de réveil prévu → stable
 *      La période reste exactement 5000 ms même si la lecture I²C prend
 *      quelques dizaines de ms.
 *
 *  LED13 : allumée si BME280_ReadAll() retourne HAL_ERROR (câble débranché,
 *          adresse I²C incorrecte, bus bloqué, etc.).
 * ═══════════════════════════════════════════════════════════════════════════ */
/* USER CODE END Header_TaskHeartbeat_fn */
void TaskBME280_fn(void const * argument)
{
  /* USER CODE BEGIN TaskBME280_fn */
	BME280_Data_t data = {20.0f, 50.0f, 1013.25f};
	TickType_t xLastWakeTime;

	if (BME280_Init() != HAL_OK)
		HAL_GPIO_WritePin(LED13_GPIO_Port, LED13_Pin, GPIO_PIN_SET);

	xQueueOverwrite(QueueBME280, &data);
	xLastWakeTime = xTaskGetTickCount();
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
/* ═══════════════════════════════════════════════════════════════════════════
 *  TaskDisplay_fn
 *
 *  Rafraîchit l'écran LCD toutes les 500 ms.
 *
 *  Stratégie d'affichage sans flicker :
 *    L'écran n'est JAMAIS effacé en totalité après le démarrage.
 *    Seules les régions qui changent sont effacées localement (FillRect)
 *    puis redessinées. Cela évite le scintillement causé par un Clear global.
 *
 *  Archivage de l'historique (hist_tick) :
 *    La tâche tourne à 500 ms mais n'archive qu'un point toutes les 10
 *    itérations (= 5 s), en phase avec la période de mesure du BME280.
 *    Cela évite de stocker plusieurs fois la même valeur si le capteur n'a
 *    pas encore été relu.
 *
 *  Accès aux données :
 *    xQueuePeek (non-bloquant, timeout=0) : lit la dernière valeur disponible
 *    sans la retirer de la file. Si aucune donnée n'est disponible (file vide
 *    au tout début), la valeur initiale déclarée en static est utilisée.
 *
 *  Données OWM :
 *    Si g_owm_data.valid est vrai (rempli par TaskMeteo_fn), la zone basse
 *    de l'écran affiche les prévisions météo plutôt que les graphes locaux.
 * ═══════════════════════════════════════════════════════════════════════════ */
/* USER CODE END Header_TaskDisplay_fn */
void TaskDisplay_fn(void const * argument)
{
  /* USER CODE BEGIN TaskDisplay_fn */
	static BME280_Data_t bme  = {20.0f, 50.0f, 1013.25f};
	static Wind_Data_t   wind = {0.0f, 0.0f};
	RTC_TimeTypeDef sTime;
	RTC_DateTypeDef sDate;
	TickType_t xLastWakeTime;

	/* ── Fond et structure fixe (exécuté une seule fois au démarrage) ── */
	osMutexWait(MutexLCDHandle, osWaitForever);
	BSP_LCD_SelectLayer(0);
	BSP_LCD_Clear(COL_BG);
	LCD_DrawBackground();
	osMutexRelease(MutexLCDHandle);

	xLastWakeTime = xTaskGetTickCount();
  for(;;)
  {
	  /* ── Récupération des dernières mesures (non-bloquant) ── */
	  BME280_Data_t tmp_bme;
	  Wind_Data_t   tmp_wind;
	  if (xQueuePeek(QueueBME280, &tmp_bme,  0) == pdTRUE) bme  = tmp_bme;
	  if (xQueuePeek(QueueWind,   &tmp_wind, 0) == pdTRUE) wind = tmp_wind;

	  /* ── Archivage décimé dans le buffer circulaire (toutes les 5 s) ── */
	  static uint32_t hist_tick = 0;
	  if (++hist_tick >= 10u) {
		  hist_tick = 0;
		  hist_temp [hist_idx] = bme.temperature;
		  hist_hum  [hist_idx] = bme.humidity;
		  hist_press[hist_idx] = bme.pressure;
		  hist_wind [hist_idx] = wind.wind_speed;
		  hist_dir  [hist_idx] = wind.wind_dir;
		  hist_idx = (hist_idx + 1u) % GRF_PTS;
		  if (hist_cnt < GRF_PTS) hist_cnt++;
	  }

	  /* ── Lecture RTC (accès direct, rapide, pas besoin de queue) ── */
	  HAL_RTC_GetTime(&hrtc, &sTime, RTC_FORMAT_BIN);
	  HAL_RTC_GetDate(&hrtc, &sDate, RTC_FORMAT_BIN);

	  /* ── Calcul des tendances sur l'historique ── */
	  Trend_t tT = ComputeTrend(hist_temp,  hist_cnt, TREND_THR_T);
	  Trend_t tH = ComputeTrend(hist_hum,   hist_cnt, TREND_THR_H);
	  Trend_t tP = ComputeTrend(hist_press, hist_cnt, TREND_THR_P);
	  Trend_t tW = ComputeTrend(hist_wind,  hist_cnt, TREND_THR_W);
	  Trend_t tD = ComputeTrend(hist_dir,   hist_cnt, TREND_THR_D);

	  /* ── Rendu LCD (protégé par mutex) ── */
	  osMutexWait(MutexLCDHandle, osWaitForever);
	  BSP_LCD_SetBackColor(COL_BG);

	  LCD_UpdateHeader(&sTime, &sDate);
	  LCD_UpdateClock(sTime.Hours, sTime.Minutes, sTime.Seconds);

	  /* Mise à jour des 5 panneaux (efface localement puis redessine) */
	  LCD_UpdateSensorPanel(0, bme.temperature,  "%+.1f", " C",   tT, COL_TEMP);
	  LCD_UpdateSensorPanel(1, bme.humidity,     "%.1f",  " %",   tH, COL_HUM);
	  LCD_UpdateSensorPanel(2, bme.pressure,     "%.1f",  "hPa",  tP, COL_PRESS);
	  LCD_UpdateSensorPanel(3, wind.wind_speed,  "%.1f",  "m/s",  tW, COL_WIND);

	  /* Panneau 4 : valeur numérique + rose des vents graphique */
	  LCD_UpdateSensorPanel(4, wind.wind_dir,    "%.0f",  " deg", tD, COL_DIR);
	  LCD_DrawWindRose(wind.wind_dir, COL_DIR);

	  if (g_owm_data.valid) {
		  /* Données OWM disponibles -> affiche prévisions dans la zone basse */
		  Meteo_DisplayForecast();
	  } else if (!g_diag_running) {
		  /* Zone basse reservee a la meteo internet: affiche etat de connexion */
		  Meteo_DisplayStatus();
	  }

	  osMutexRelease(MutexLCDHandle);

	  osDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(500));
  }
  /* USER CODE END TaskDisplay_fn */
}

/* USER CODE BEGIN Header_TaskWind_fn */
/* ═══════════════════════════════════════════════════════════════════════════
 *  TaskWind_fn
 *
 *  Lit l'anémomètre (ADC) et interroge la girouette (Modbus RTU/RS485)
 *  toutes les 2 secondes.
 *
 *  ── Anémomètre (ADC3_CH7 / PF10) ───────────────────────────────────────
 *    Capteur YGC-FS-KV-A1, sortie 4-20 mA convertie en tension par
 *    un shunt de 150 Ω. L'ADC mesure V = I × R ∈ [0.6 V, 3.0 V].
 *    La fonction Current_to_Pct() normalise cette plage en [0, 1],
 *    puis la vitesse est mise à l'échelle sur WIND_FULL_SCALE m/s.
 *
 *  ── Girouette RS485 Modbus RTU ──────────────────────────────────────────
 *    Protocole Modbus RTU (Function Code 03 – Read Holding Registers).
 *    Trame émise (8 octets) :
 *      [ID] [0x03] [0x00][0x00] [0x00][0x01] [CRC_L][CRC_H]
 *    Réponse attendue (7 octets) :
 *      [ID] [0x03] [0x02] [DATA_H][DATA_L] [CRC_L][CRC_H]
 *    La direction est encodée en dixièmes de degré :
 *      raw_dir = (response[3] << 8) | response[4]
 *      wind_dir = raw_dir / 10.0f  → 0.0° à 360.0°
 *
 *  ── Gestion de l'adresse Modbus inconnue ───────────────────────────────
 *    Si l'adresse de la girouette n'est pas connue, la tâche teste les
 *    IDs 1, 2, 3 successivement jusqu'à obtenir une réponse valide.
 *    Cette technique de scan d'ID est acceptable en phase de mise en
 *    service ; en production, l'ID devrait être fixé et mémorisé en Flash.
 * ═══════════════════════════════════════════════════════════════════════════ */
#define WIND_FULL_SCALE  45.0f
/* USER CODE END Header_TaskWind_fn */
void TaskWind_fn(void const * argument)
{
  /* USER CODE BEGIN TaskWind_fn */
	Wind_Data_t   wind = {0.0f, 0.0f};
	TickType_t xLastWakeTime;

	xQueueOverwrite(QueueWind, &wind);
	xLastWakeTime = xTaskGetTickCount();

	uint8_t test_id = 1;
	/* Trame Modbus RTU FC03 : lire 1 registre à l'adresse 0x0000.
	 * Les 2 derniers octets (CRC) sont calculés dynamiquement avant chaque envoi. */
	uint8_t request[8] = {0, 0x03, 0x00, 0x00, 0x00, 0x01, 0, 0};
	uint8_t response[8];
  for(;;)
  {
	  /* ── Lecture anémomètre via ADC ── */
	  float v_speed = ADC_ReadChannel(&hadc3, ADC_CHANNEL_7);
	  float pct_s   = Current_to_Pct(v_speed);
	  wind.wind_speed = pct_s * WIND_FULL_SCALE;
	  if (wind.wind_speed < 0.0f)  wind.wind_speed = 0.0f;
	  if (wind.wind_speed > WIND_FULL_SCALE) wind.wind_speed = WIND_FULL_SCALE;

	  /* ── Interrogation girouette Modbus RTU ── */

	  /* Calcul du CRC Modbus sur les 6 premiers octets de la trame */
	  request[0] = test_id;
	  uint16_t crc = Modbus_CRC16(request, 6);
	  request[6] = (uint8_t)(crc & 0xFF);   /* octet de poids faible en premier */
	  request[7] = (uint8_t)(crc >> 8);

	  /* Passage en émission, envoi, attente de fin d'émission, retour en réception */
	  RS485_MODE_TX;
	  HAL_UART_Transmit(&RS485_UART, request, 8, 50);
	  while(__HAL_UART_GET_FLAG(&RS485_UART, UART_FLAG_TC) == RESET);
	  RS485_MODE_RX;

	  /* Réception bloquante avec timeout de 100 ms */
	  if (HAL_UART_Receive(&RS485_UART, response, 7, 100) == HAL_OK)
	  {
		  /* Reconstruction de la direction depuis les deux octets de données */
		  uint16_t raw_dir = (response[3] << 8) | response[4];
		  wind.wind_dir = (float)raw_dir / 10.0f;
	  }
	  else
	  {
		  /* Pas de réponse : essai de l'ID suivant au prochain cycle */
		  test_id++;
		  if (test_id > 3) test_id = 1;
	  }

	  xQueueOverwrite(QueueWind, &wind);

	  osDelayUntil(&xLastWakeTime, pdMS_TO_TICKS(2000));
  }
  /* USER CODE END TaskWind_fn */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_DrawBackground
 *
 *  Dessine une seule fois au démarrage tous les éléments graphiques
 *  statiques : fond, séparateurs, labels de colonnes, cadran d'horloge.
 *  Ces éléments ne seront plus jamais redessinés sauf lors d'une
 *  restauration partielle du cadran après l'effacement des aiguilles.
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_DrawBackground(void)
{
    /* Bande d'en-tête (bleu nuit) */
    BSP_LCD_SetTextColor(COL_HDR);
    BSP_LCD_FillRect(0, 0, 480, HDR_H);

    /* Zone panneaux capteurs (fond noir) */
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect(0, HDR_H, 480, PNL_Y_SEP - HDR_H);

    /* Traits verticaux séparant les 5 colonnes */
    BSP_LCD_SetTextColor(COL_SEP);
    for (uint8_t p = 1; p < NB_PANELS; p++)
        BSP_LCD_DrawVLine((uint16_t)(PNL_W * p), HDR_H, PNL_Y_SEP - HDR_H);

    /* Séparateur horizontal entre panneaux et zone graphes */
    BSP_LCD_DrawHLine(0, PNL_Y_SEP, 480);

    /* Labels fixes des colonnes (couleur spécifique par grandeur) */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(COL_BG);
    const char  *labels[] = {"TEMPERATURE", "HUMIDITE", "PRESSION", "VENT", "DIRECTION"};
    const uint32_t cols[] = {COL_TEMP, COL_HUM, COL_PRESS, COL_WIND, COL_DIR};
    for (uint8_t p = 0; p < NB_PANELS; p++) {
        BSP_LCD_SetTextColor(cols[p]);
        BSP_LCD_DisplayStringAt((uint16_t)(PNL_W * p + 4u), PNL_Y_LBL,
                                (uint8_t*)labels[p], LEFT_MODE);
    }

    /* Cadran de l'horloge analogique */
    LCD_DrawClockFace();
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_DrawClockFace
 *
 *  Dessine le cadran fixe de l'horloge analogique :
 *    - Un double cercle de bordure
 *    - 12 marques horaires (les 4 marques cardinales 3h/6h/9h/12h
 *      sont doublées en largeur pour les différencier visuellement)
 *
 *  Cette fonction est appelée à chaque cycle d'horloge pour restaurer
 *  les marques éventuellement écrasées par l'effacement des aiguilles.
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_DrawClockFace(void)
{
    BSP_LCD_SetTextColor(0xFF3D3D6Bu);
    BSP_LCD_DrawCircle(CLK_CX, CLK_CY, (uint16_t)CLK_R);
    BSP_LCD_DrawCircle(CLK_CX, CLK_CY, (uint16_t)(CLK_R - 1u));

    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    for (int i = 0; i < 12; i++) {
        /* Angle de chaque marque : -π/2 pour partir de 12h, sens trigonométrique */
        float a  = -PI_2_F + (float)i * 2.0f * PI_F / 12.0f;
        float ca = cosf(a), sa = sinf(a);
        BSP_LCD_DrawLine(
            ClipU16((int32_t)(CLK_CX + (CLK_R - 3u)  * ca), 0, 479),
            ClipU16((int32_t)(CLK_CY + (CLK_R - 3u)  * sa), 0, 271),
            ClipU16((int32_t)(CLK_CX + (CLK_R - 7u)  * ca), 0, 479),
            ClipU16((int32_t)(CLK_CY + (CLK_R - 7u)  * sa), 0, 271));
        /* Marques principales plus épaisses (décalage d'un pixel perpendiculaire) */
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
 *  LCD_DrawClockHands
 *
 *  Trace OU EFFACE les trois aiguilles selon la couleur passée en paramètre.
 *    - Couleur LCD_COLOR_WHITE / LCD_COLOR_RED : dessine les aiguilles
 *    - Couleur COL_HDR (= fond de l'en-tête)  : efface les aiguilles
 *
 *  Calcul des angles (convention écran : y vers le bas, x vers la droite)
 *    - Heures   : (h%12 + m/60) × 30° = (h%12 + m/60) × 2π/12
 *    - Minutes  : (m + s/60) × 6°     = (m + s/60) × 2π/60
 *    - Secondes : s × 6°              = s × 2π/60
 *    Le décalage de -π/2 place 0° en haut (12h) plutôt qu'à droite (3h).
 *
 *  L'aiguille des heures est tracée deux fois (décalage de +1 px en X)
 *  pour simuler une épaisseur de 2 pixels sans fonction de tracé épais.
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_DrawClockHands(uint8_t h, uint8_t m, uint8_t s, uint32_t color)
{
    float ah  = -PI_2_F + ((float)(h % 12u) + (float)m / 60.0f) * 2.0f * PI_F / 12.0f;
    float am  = -PI_2_F + ((float)m + (float)s / 60.0f)         * 2.0f * PI_F / 60.0f;
    float as_ = -PI_2_F + (float)s * 2.0f * PI_F / 60.0f;

    BSP_LCD_SetTextColor(color);
    /* Aiguille des heures – longueur 50% du rayon */
    BSP_LCD_DrawLine(CLK_CX, CLK_CY,
        ClipU16((int32_t)(CLK_CX + (float)CLK_R * 0.50f * cosf(ah)), 0, 479),
        ClipU16((int32_t)(CLK_CY + (float)CLK_R * 0.50f * sinf(ah)), 0, 271));
    BSP_LCD_DrawLine(CLK_CX + 1u, CLK_CY,
        ClipU16((int32_t)(CLK_CX + 1 + (float)CLK_R * 0.50f * cosf(ah)), 0, 479),
        ClipU16((int32_t)(CLK_CY +     (float)CLK_R * 0.50f * sinf(ah)), 0, 271));
    /* Aiguille des minutes – longueur 78% du rayon */
    BSP_LCD_DrawLine(CLK_CX, CLK_CY,
        ClipU16((int32_t)(CLK_CX + (float)CLK_R * 0.78f * cosf(am)), 0, 479),
        ClipU16((int32_t)(CLK_CY + (float)CLK_R * 0.78f * sinf(am)), 0, 271));
    /* Trotteuse – longueur 90% du rayon, en rouge */
    if (color != COL_HDR) BSP_LCD_SetTextColor(LCD_COLOR_RED);
    BSP_LCD_DrawLine(CLK_CX, CLK_CY,
        ClipU16((int32_t)(CLK_CX + (float)CLK_R * 0.90f * cosf(as_)), 0, 479),
        ClipU16((int32_t)(CLK_CY + (float)CLK_R * 0.90f * sinf(as_)), 0, 271));
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_UpdateClock
 *
 *  Met à jour l'horloge analogique en trois étapes pour éviter le flicker :
 *    1. Efface les anciennes aiguilles en les retraçant en COL_HDR
 *    2. Restaure le cadran (les marques auraient été partiellement écrasées)
 *    3. Trace les nouvelles aiguilles + point central
 *
 *  Les variables prev_h/m/s mémorisent la position précédente.
 *  Leur valeur initiale 0xFF sert de sentinelle : premier appel → pas d'effacement.
 * ═══════════════════════════════════════════════════════════════════════════ */
static uint8_t prev_h = 0xFF, prev_m = 0xFF, prev_s = 0xFF;

static void LCD_UpdateClock(uint8_t h, uint8_t m, uint8_t s)
{
    if (prev_s != 0xFF) {
        LCD_DrawClockHands(prev_h, prev_m, prev_s, COL_HDR); /* 1. Efface */
        LCD_DrawClockFace();                                   /* 2. Restaure */
    }
    LCD_DrawClockHands(h, m, s, LCD_COLOR_WHITE);             /* 3. Dessine */
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_FillCircle(CLK_CX, CLK_CY, 2u);
    prev_h = h; prev_m = m; prev_s = s;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_UpdateHeader
 *
 *  Rafraîchit la zone textuelle de l'en-tête (heure + date) sans toucher
 *  à la zone circulaire de l'horloge analogique.
 *
 *  Le numéro de semaine affiché est une approximation ISO simplifiée
 *  (formule (date + 9) / 7) valable pour un usage indicatif.
 *
 *  HAL_RTC_GetDate() doit TOUJOURS être appelé après HAL_RTC_GetTime()
 *  (même si la date n'est pas utilisée) : sur STM32F7, les deux registres
 *  DR et TR sont verrouillés atomiquement à la lecture de TR.
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_UpdateHeader(const RTC_TimeTypeDef *t, const RTC_DateTypeDef *d)
{
    char txt[40];
    static const char *jours[] = {"Lun","Mar","Mer","Jeu","Ven","Sam","Dim"};
    static const char *mois[]  = {"Jan","Fev","Mar","Avr","Mai","Jun",
                                   "Jul","Aou","Sep","Oct","Nov","Dec"};

    /* Efface uniquement la zone texte (x=0..400) pour préserver l'horloge */
    BSP_LCD_SetTextColor(COL_HDR);
    BSP_LCD_FillRect(0, 0, 400, HDR_H);

    /* Heure numérique en grand (Font24) */
    BSP_LCD_SetFont(&Font24);
    BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
    BSP_LCD_SetBackColor(COL_HDR);
    sprintf(txt, "%02d:%02d:%02d", t->Hours, t->Minutes, t->Seconds);
    BSP_LCD_DisplayStringAt(10, 6, (uint8_t*)txt, LEFT_MODE);

    /* Date + numéro de semaine en plus petit (Font12) */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(0xFFB0BECDu);
    /* WeekDay HAL : 1=Lundi..7=Dimanche ; on mappe sur 0..6 pour l'index tableau */
    uint8_t wd = (d->WeekDay == 0u) ? 6u : (uint8_t)(d->WeekDay - 1u);
    sprintf(txt, "%s %02d %s 20%02d  sem.%d",
            jours[wd % 7u], d->Date,
            mois[(d->Month - 1u) % 12u], d->Year,
            (int)((d->Date + 9) / 7));
    BSP_LCD_DisplayStringAt(10, 38, (uint8_t*)txt, LEFT_MODE);
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  LCD_UpdateSensorPanel
 *
 *  Met à jour la valeur numérique et l'indicateur de tendance d'un panneau.
 *
 *  Paramètres :
 *    panel : indice de colonne 0..4
 *    value : valeur flottante à afficher
 *    fmt   : format printf (ex. "%.1f" ou "%+.1f" pour forcer le signe)
 *    unit  : chaîne d'unité accolée à la valeur (ex. " C", "hPa")
 *    trend : TREND_UP / TREND_DOWN / TREND_STABLE
 *    color : couleur de la valeur (spécifique à chaque grandeur)
 *
 *  Technique d'effacement local :
 *    FillRect avec COL_BG sur la zone exacte avant réécriture, ce qui évite
 *    les artefacts dus aux variations de largeur des chiffres (ex. "-10.0"
 *    est plus large que "8.2" en Font16 proportionnelle).
 * ═══════════════════════════════════════════════════════════════════════════ */
static void LCD_UpdateSensorPanel(uint8_t panel, float value,
                                  const char *fmt, const char *unit,
                                  Trend_t trend, uint32_t color)
{
    char val_str[16], full[24], tstr[16];
    uint16_t x0 = (uint16_t)(panel * PNL_W + 4u);

    /* Efface la zone valeur */
    BSP_LCD_SetTextColor(COL_BG);
    BSP_LCD_FillRect((int16_t)(panel * PNL_W + 1), PNL_Y_VAL - 2u, PNL_W - 2u, 34u);

    BSP_LCD_SetFont(&Font16);
    BSP_LCD_SetTextColor(color);
    BSP_LCD_SetBackColor(COL_BG);
    sprintf(val_str, fmt, value);
    sprintf(full, "%s%s", val_str, unit);
    BSP_LCD_DisplayStringAt(x0, PNL_Y_VAL, (uint8_t*)full, LEFT_MODE);

    /* Efface la zone tendance */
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
 *  LCD_DrawWindRose
 *
 *  Dessine une boussole miniature dans la colonne 4 (direction du vent).
 *
 *  Mécanisme d'effacement de l'ancienne aiguille :
 *    La position précédente est mémorisée dans prev_dir (initialisée à -1
 *    comme sentinelle). À chaque appel, l'ancienne aiguille est effacée en
 *    COL_BG avant de dessiner la nouvelle, sans redessiner tout le cercle.
 *
 *  Convention d'angle :
 *    dir_deg est un azimut météo (0° = Nord, 90° = Est, sens horaire).
 *    La conversion vers l'angle trigonométrique écran est :
 *      a = (dir_deg - 90°) × π/180
 *    Ainsi 0° (Nord) pointe vers le haut (−π/2 en trigonométrie écran).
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

    /* Cercle de fond et points cardinaux N/S */
    BSP_LCD_SetTextColor(COL_SEP);
    BSP_LCD_DrawCircle(ROSE_CX, ROSE_CY, ROSE_R);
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
    BSP_LCD_FillCircle(ROSE_CX, ROSE_CY, 2u);

    /* Nom de la direction (N, NE, E, SE, S, SO, O, NO) */
    BSP_LCD_SetFont(&Font8);
    BSP_LCD_SetTextColor(color);
    BSP_LCD_DisplayStringAt((uint16_t)(PNL_W * 4u + 4u), PNL_Y_TREND + 12u,
                            (uint8_t*)DirToStr(dir_deg), LEFT_MODE);

    prev_dir = dir_deg;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ComputeTrend
 *
 *  Calcule la tendance d'une grandeur à partir de son historique circulaire.
 *
 *  Algorithme :
 *    On prend les TREND_SAMPLES dernières valeurs, on les divise en deux
 *    moitiés (ancienne / récente), on compare leurs moyennes.
 *    Si la différence dépasse le seuil thr, on retourne UP ou DOWN.
 *
 *  Pré-conditions :
 *    cnt >= 4 : en dessous, on n'a pas assez de données → STABLE.
 *    start : index du plus ancien point valide dans le buffer circulaire.
 *      - Si le buffer n'est pas encore plein (hist_cnt < GRF_PTS), les données
 *        commencent à l'index 0.
 *      - Sinon elles commencent à hist_idx (le prochain à écrire = le plus ancien).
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

/* ═══════════════════════════════════════════════════════════════════════════
 *  ClipU16
 *
 *  Borne un entier signé 32 bits dans l'intervalle [lo, hi] et le retourne
 *  en uint16_t. Utilisé pour toutes les coordonnées pixel passées aux
 *  fonctions BSP_LCD_Draw* afin d'éviter les débordements de la zone écran
 *  (0..479 en X, 0..271 en Y) qui provoqueraient des écritures hors buffer.
 * ═══════════════════════════════════════════════════════════════════════════ */
static uint16_t ClipU16(int32_t v, uint16_t lo, uint16_t hi)
{
    if (v < (int32_t)lo) return lo;
    if (v > (int32_t)hi) return hi;
    return (uint16_t)v;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  DirToStr
 *
 *  Convertit un azimut en degrés (0..360) en sa dénomination cardinale
 *  sur 8 secteurs de 45° chacun.
 *    0°±22.5  → "N",  45°±22.5 → "NE", ..., 315°±22.5 → "NO"
 *  Le calcul (deg + 22.5) / 45 arrondit au secteur le plus proche.
 * ═══════════════════════════════════════════════════════════════════════════ */
static const char *DirToStr(float deg)
{
    static const char *names[] = {"N","NE","E","SE","S","SO","O","NO"};
    uint8_t idx = (uint8_t)(((int32_t)(deg + 22.5f) % 360) / 45);
    return names[idx % 8u];
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  ADC_ReadChannel
 *
 *  Effectue une conversion ADC simple canal en mode polling.
 *
 *  La reconfiguration du canal à chaque appel (HAL_ADC_ConfigChannel) est
 *  nécessaire car hadc1 et hadc3 sont partagés avec d'éventuels autres
 *  canaux. En production avec plusieurs canaux simultanés, il faudrait
 *  préférer le mode scan + DMA pour éviter ce surcoût.
 *
 *  Temps d'échantillonnage : ADC_SAMPLETIME_56CYCLES est recommandé pour
 *  les signaux issus d'une boucle de courant 4-20 mA car l'impédance de
 *  la résistance de shunt (150 Ω) nécessite un temps d'acquisition suffisant
 *  pour charger le condensateur d'échantillonnage interne de l'ADC.
 *
 *  Retour : tension en volts (0.0 à 3.3 V), ou 0.0 si timeout.
 * ═══════════════════════════════════════════════════════════════════════════ */
static float ADC_ReadChannel(ADC_HandleTypeDef *hadc, uint32_t channel)
{
    ADC_ChannelConfTypeDef sConfig = {0};
    sConfig.Channel      = channel;
    sConfig.Rank         = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_56CYCLES;
    HAL_ADC_ConfigChannel(hadc, &sConfig);

    HAL_ADC_Start(hadc);
    if (HAL_ADC_PollForConversion(hadc, 10u) != HAL_OK) {
        HAL_ADC_Stop(hadc);
        return 0.0f;
    }
    uint32_t raw = HAL_ADC_GetValue(hadc);
    HAL_ADC_Stop(hadc);

    /* Vref = 3.3 V, résolution 12 bits (4095 pas) */
    return (float)raw * 3.3f / 4095.0f;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Current_to_Pct
 *
 *  Convertit une tension mesurée aux bornes du shunt (150 Ω) en un
 *  pourcentage de la pleine échelle, pour un capteur 4-20 mA :
 *
 *    I_min = 4 mA  → V = 4e-3 × 150 = 0.600 V → 0%
 *    I_max = 20 mA → V = 20e-3 × 150 = 3.000 V → 100%
 *
 *  La linéarisation est exacte car la boucle de courant est idéalement
 *  linéaire entre ces deux bornes. Le résultat est borné en [0, 1].
 * ═══════════════════════════════════════════════════════════════════════════ */
static float Current_to_Pct(float v)
{
    float pct = (v - 0.600f) / (3.000f - 0.600f);
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 1.0f) pct = 1.0f;
    return pct;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  Current_to_Pct_dir
 *
 *  Variante pour un capteur à sortie tension 0-5 V (girouette alternative).
 *  Non utilisée dans la version RS485 actuelle, conservée pour compatibilité.
 *    0.0 V → 0%  (0°)
 *    5.0 V → 100% (360°)
 * ═══════════════════════════════════════════════════════════════════════════ */
static float Current_to_Pct_dir(float v)
{
    float pct = v / 5.000f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 1.0f) pct = 1.0f;
    return pct;
}

/* ╔═══════════════════════════════════════════════════════════════════════════
 * ║  DRIVER BME280
 * ║
 * ║  Implémentation du protocole I²C et des formules de compensation
 * ║  Bosch (datasheet BST-BME280-DS002, section 4.2.3).
 * ║
 * ║  Architecture interne du BME280 :
 * ║    ┌─────────────────────────────────────────────────────────────┐
 * ║    │  ROM : 32 coefficients de compensation (T×3, P×9, H×6)      │
 * ║    │  ADC : 20 bits (T et P), 16 bits (H)                        │
 * ║    │  Filtres : IIR configurable (×2, ×4, ×8, ×16)               │
 * ║    │  Modes  : sleep / forced / normal                           │
 * ║    └─────────────────────────────────────────────────────────────┘
 * ║
 * ║  Configuration utilisée (mode normal, oversampling ×1) :
 * ║    CTRL_HUM  = 0x01  → humidité   : oversampling ×1
 * ║    CONFIG    = 0x10  → filtre IIR ×4, t_standby = 62.5 ms
 * ║    CTRL_MEAS = 0x27  → T et P : oversampling ×1, mode normal
 * ║
 * ║  Note : CTRL_HUM doit OBLIGATOIREMENT être écrit avant CTRL_MEAS.
 * ╚═══════════════════════════════════════════════════════════════════════════ */
#define BME280_I2C          hi2c1
#define BME280_ADDR         (0x77u << 1u)   /* SDO tiré à VCC → 0x77        */
#define BME280_CHIP_ID      0x60u
#define BME280_REG_ID       0xD0u
#define BME280_REG_RESET    0xE0u
#define BME280_REG_CTRL_HUM 0xF2u
#define BME280_REG_CONFIG   0xF5u
#define BME280_REG_CTRL_MSR 0xF4u
#define BME280_REG_DATA     0xF7u           /* 8 octets : press(3)+temp(3)+hum(2) */
#define BME280_I2C_TIMEOUT  20u

/* Coefficients de compensation lus une seule fois lors de l'init */
static uint16_t dig_T1;
static int16_t  dig_T2, dig_T3;
static uint16_t dig_P1;
static int16_t  dig_P2,dig_P3,dig_P4,dig_P5,dig_P6,dig_P7,dig_P8,dig_P9;
static uint8_t  dig_H1;
static int16_t  dig_H2;
static uint8_t  dig_H3;
static int16_t  dig_H4, dig_H5;
static int8_t   dig_H6;
/* t_fine : variable intermédiaire partagée entre BME280_CompTemp()
 * et BME280_CompPress()/BME280_CompHum(). CompTemp() DOIT être
 * appelée en premier pour alimenter t_fine avant les deux autres. */
static int32_t  t_fine;

/**
 * @brief  Écrit un octet dans un registre du BME280 via I²C.
 */
static HAL_StatusTypeDef BME_Write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = {reg, val};
    return HAL_I2C_Master_Transmit(&BME280_I2C, BME280_ADDR, buf, 2u, BME280_I2C_TIMEOUT);
}

/**
 * @brief  Lit len octets depuis le registre reg du BME280 via I²C.
 *         Protocole : Transmit(reg) suivi de Receive(data).
 */
static HAL_StatusTypeDef BME_Read(uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef s;
    s = HAL_I2C_Master_Transmit(&BME280_I2C, BME280_ADDR, &reg, 1u, BME280_I2C_TIMEOUT);
    if (s != HAL_OK) return s;
    return HAL_I2C_Master_Receive(&BME280_I2C, BME280_ADDR, buf, len, BME280_I2C_TIMEOUT * 2u);
}

/**
 * @brief  Initialise le BME280 : vérification ID, lecture des coefficients,
 *         configuration des registres de contrôle.
 *
 *  Les 32 coefficients de compensation sont stockés dans deux zones mémoire
 *  du BME280 : 0x88..0x9F (T et P, 24 octets) et 0xA1 + 0xE1..0xE7 (H, 7+1 octets).
 *  Ils sont lus une seule fois et stockés dans les variables statiques dig_T* ; P* ; H*.
 *
 *  Un osDelay(100) est ajouté après la configuration pour laisser le capteur
 *  réaliser sa première mesure complète avant la première lecture.
 */
static HAL_StatusTypeDef BME280_Init(void)
{
    uint8_t id, raw[26];
    if (BME_Read(BME280_REG_ID, &id, 1u) != HAL_OK) return HAL_ERROR;
    if (id != BME280_CHIP_ID)                        return HAL_ERROR;
    BME_Write(BME280_REG_RESET, 0xB6u);   /* Reset logiciel */
    osDelay(10u);

    /* Coefficients température et pression (registres 0x88..0x9F) */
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

    /* Coefficient H1 (registre 0xA1) */
    if (BME_Read(0xA1u, raw, 1u) != HAL_OK) return HAL_ERROR;
    dig_H1 = raw[0];

    /* Coefficients H2..H6 (registres 0xE1..0xE7, 7 octets) */
    if (BME_Read(0xE1u, raw, 7u) != HAL_OK) return HAL_ERROR;
    dig_H2 = (int16_t)(raw[1]<<8  | raw[0]);
    dig_H3 =            raw[2];
    /* H4 et H5 partagent des bits dans raw[4] → extraction par masque */
    dig_H4 = (int16_t)((int8_t)raw[3] << 4 | (raw[4] & 0x0Fu));
    dig_H5 = (int16_t)((int8_t)raw[5] << 4 | (raw[4] >> 4u));
    dig_H6 = (int8_t)  raw[6];

    /* Configuration : oversampling ×1 pour T, H, P ; filtre IIR ×4 */
    BME_Write(BME280_REG_CTRL_HUM, 0x01u);  /* H : osrs_h = 001 (×1) */
    BME_Write(BME280_REG_CONFIG,   0x10u);  /* IIR ×4, t_sb = 62.5 ms */
    BME_Write(BME280_REG_CTRL_MSR, 0x27u);  /* T et P : ×1, mode normal */
    osDelay(100);
    return HAL_OK;
}

/**
 * @brief  Formule de compensation de la température (datasheet Bosch §4.2.3).
 *
 *  Entrée  : adc_T (valeur brute 20 bits, non-signée)
 *  Sortie  : température en °C (float)
 *  Effet de bord : met à jour t_fine, indispensable avant CompPress/CompHum.
 *
 *  La formule utilise des entiers 32 bits pour rester rapide sur Cortex-M7.
 */
static float BME280_CompTemp(int32_t adc_T)
{
    int32_t v1 = (((adc_T >> 3) - ((int32_t)dig_T1 << 1)) * dig_T2) >> 11;
    int32_t v2 = (((((adc_T >> 4) - (int32_t)dig_T1) *
                    ((adc_T >> 4) - (int32_t)dig_T1)) >> 12) * dig_T3) >> 14;
    t_fine = v1 + v2;
    return (float)((t_fine * 5 + 128) >> 8) / 100.0f;
}

/**
 * @brief  Formule de compensation de la pression (datasheet Bosch §4.2.3).
 *
 *  Entrée  : adc_P (valeur brute 20 bits)
 *  Sortie  : pression en hPa (float)
 *  Nécessite que t_fine soit à jour (appeler CompTemp en premier).
 *
 *  Utilise des entiers 64 bits (int64_t) pour éviter les débordements
 *  intermédiaires inhérents à la formule Bosch.
 *  La vérification v1==0 évite une division par zéro si dig_P1 est corrompu.
 */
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
    return (float)p / 25600.0f;   /* Pa → hPa : division par 100, ×256 interne */
}

/**
 * @brief  Formule de compensation de l'humidité (datasheet Bosch §4.2.3).
 *
 *  Entrée  : adc_H (valeur brute 16 bits)
 *  Sortie  : humidité relative en %RH (double, bornée à [0, 100])
 *  Nécessite que t_fine soit à jour.
 *
 *  Bosch recommande l'implémentation double précision pour cette formule
 *  en raison des plages de valeurs importantes des intermédiaires.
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
    if (var_H > 100.0) var_H = 100.0;
    else if (var_H < 0.0) var_H = 0.0;
    return var_H;
}

/**
 * @brief  Lit les 8 octets bruts du BME280 et applique les compensations.
 *
 *  Le registre 0xF7 contient les 8 octets de données dans l'ordre :
 *    [press_msb][press_lsb][press_xlsb][temp_msb][temp_lsb][temp_xlsb][hum_msb][hum_lsb]
 *  Les 4 bits de poids faible de press_xlsb et temp_xlsb sont ignorés (ADC 20 bits).
 *
 *  Ordre d'appel OBLIGATOIRE : CompTemp → CompPress → CompHum
 *  (t_fine doit être alimenté par CompTemp avant les deux autres).
 */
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

/* ═══════════════════════════════════════════════════════════════════════════
 *  Modbus_CRC16
 *
 *  Calcule le CRC-16 Modbus (polynôme 0xA001, initialisation 0xFFFF).
 *
 *  Algorithme bit-à-bit (sans table de lookup) :
 *    Pour chaque octet, XOR avec le CRC courant, puis pour chaque bit :
 *      - Si bit 0 du CRC vaut 1 : décalage droit + XOR avec le polynôme
 *      - Sinon : décalage droit uniquement
 *
 *  Le CRC est transmis en little-endian dans la trame Modbus :
 *    octet[n]   = CRC & 0xFF  (poids faible)
 *    octet[n+1] = CRC >> 8    (poids fort)
 * ═══════════════════════════════════════════════════════════════════════════ */
uint16_t Modbus_CRC16(uint8_t *buf, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t pos = 0; pos < len; pos++) {
        crc ^= (uint16_t)buf[pos];
        for (int i = 8; i != 0; i--) {
            if ((crc & 0x0001) != 0) {
                crc >>= 1;
                crc ^= 0xA001;
            } else crc >>= 1;
        }
    }
    return crc;
}
/* USER CODE END Application */
