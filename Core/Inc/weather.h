#ifndef INC_WEATHER_H_
#define INC_WEATHER_H_

#include "cmsis_os.h"

/* ------------------------------------------------------------------ */
/*  Configurez vos paramètres ici                                       */
/* ------------------------------------------------------------------ */
#define WEATHER_API_KEY     "VOTRE_CLE_API_ICI"   /* openweathermap.org */
#define WEATHER_CITY        "Paris,fr"
#define WEATHER_HOST        "api.openweathermap.org"
#define WEATHER_PORT        80
#define WEATHER_FORECAST_CNT 5                     /* Nombre de créneaux */
#define WEATHER_REFRESH_MS  600000UL               /* 10 minutes         */
/* ------------------------------------------------------------------ */

void WeatherTask(void const *argument);

#endif /* INC_WEATHER_H_ */
