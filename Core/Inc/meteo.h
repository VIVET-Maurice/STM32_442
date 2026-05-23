/**
 ******************************************************************************
 * @file    meteo.h
 * @brief   Station météo via API OpenWeatherMap
 *          Température actuelle, ressenti et prévisions 3 jours avec icônes.
 *
 * ⚠  Remplacez OWM_API_KEY par votre clé gratuite :
 *    https://home.openweathermap.org/api_keys
 ******************************************************************************
 */
#ifndef INC_METEO_H_
#define INC_METEO_H_

#include "cmsis_os.h"
#include <stdint.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  Configuration
 * ═══════════════════════════════════════════════════════════════════════════ */
#define OWM_API_KEY       "05cc225633cb67a5b731156d05d4c31f"   /* ← à remplacer            */
#define OWM_CITY          "Paris,fr"             /* Ville ciblée             */
#define OWM_HOST          "api.openweathermap.org"
#define OWM_PORT          80
/* Proxy HTTP sur le PC – contourne les limitations ICS Windows.
 * Lance proxy_owm.py sur le PC avant de démarrer la carte.
 * La STM32 se connecte en TCP LOCAL au PC, le PC relaie vers OWM. */
#define OWM_PROXY_HOST    "192.168.137.1"        /* IP PC (passerelle ICS)   */
#define OWM_PROXY_PORT    8080                   /* Port du proxy Python     */
#define OWM_REFRESH_MS    600000UL               /* Rafraîchissement 10 min  */
#define OWM_FORECAST_CNT  32                     /* Créneaux 3h (≈4 jours)   */

/* ═══════════════════════════════════════════════════════════════════════════
 *  Structures de données
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief Prévision pour un jour
 */
typedef struct {
    char    date[12];        /* Ex : "Mar 22/04"        */
    int16_t temp_min;        /* Température min du jour */
    int16_t temp_max;        /* Température max du jour */
    char    description[24]; /* Ex : "pluie légère"     */
    char    icon_code[4];    /* Code OWM : "01d","10d"… */
} OWM_Day_t;

/**
 * @brief Données météo complètes (actuel + 3 jours)
 */
typedef struct {
    char      city[24];          /* Nom de la ville récupéré depuis l'API  */
    int16_t   temp;              /* Température actuelle (°C)               */
    int16_t   feels_like;        /* Ressenti (°C)                           */
    int16_t   humidity;          /* Humidité (%)                            */
    char      description[24];   /* Description actuelle                    */
    OWM_Day_t days[3];           /* Prévisions jours 1, 2, 3               */
    uint8_t   valid;             /* 1 = données fraîches disponibles        */
} OWM_Data_t;

/* ═══════════════════════════════════════════════════════════════════════════
 *  Variable globale – partagée entre meteo.c et freertos.c
 * ═══════════════════════════════════════════════════════════════════════════ */
extern OWM_Data_t g_owm_data;

/* Dernier etat de diagnostic reseau (mis a jour dans meteo.c) */
extern volatile uint8_t g_owm_diag_stage;
extern volatile int32_t g_owm_diag_err;

/* ═══════════════════════════════════════════════════════════════════════════
 *  Prototypes publics
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief Tâche FreeRTOS : récupère les données OWM toutes les OWM_REFRESH_MS.
 *        À créer dans MX_FREERTOS_Init (stack recommandée : 2048 mots).
 */
void TaskMeteo_fn(void const *argument);

/**
 * @brief Affiche les prévisions dans la zone basse de l'écran (y=162..272).
 *        ⚠ Appeler depuis freertos.c sous protection MutexLCD.
 */
void Meteo_DisplayForecast(void);

/**
 * @brief Affiche l'etat de connexion/recuperation meteo dans la zone basse.
 *        Utilise quand g_owm_data.valid == 0.
 */
void Meteo_DisplayStatus(void);

#endif /* INC_METEO_H_ */
