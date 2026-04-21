/**
 ******************************************************************************
 * @file    weather.c
 * @brief   Tâche FreeRTOS : requête HTTP vers api.openweathermap.org,
 *          parse JSON prévisions et affichage LCD STM32F746G-Discovery.
 *
 * Endpoint utilisé :
 *   GET /data/2.5/forecast?q=<CITY>&appid=<KEY>&units=metric&cnt=<N>
 *
 * ⚠  Remplacez WEATHER_API_KEY dans weather.h par votre clé gratuite
 *    obtenue sur https://openweathermap.org/api
 ******************************************************************************
 */

#include "weather.h"
#include "lwip/api.h"
#include "lwip/dns.h"
#include "stm32746g_discovery_lcd.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* -------------------------------------------------------------------------- */
/*  Buffer de réception HTTP (réponse JSON ~3 Ko pour 5 créneaux)             */
/* -------------------------------------------------------------------------- */
#define RECV_BUF_SIZE  5120
static char recv_buf[RECV_BUF_SIZE];

/* -------------------------------------------------------------------------- */
/*  Helpers JSON minimalistes                                                  */
/* -------------------------------------------------------------------------- */

/**
 * Cherche  "key":"valeur"  dans json_str, copie la valeur dans out (max outlen).
 * Renvoie 1 si trouvé, 0 sinon.
 */
static int json_str(const char *json_str, const char *key,
                    char *out, int outlen)
{
    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\":\"", key);
    const char *p = strstr(json_str, pattern);
    if (!p) return 0;
    p += strlen(pattern);
    int i = 0;
    while (*p && *p != '"' && i < outlen - 1)
        out[i++] = *p++;
    out[i] = '\0';
    return 1;
}

/**
 * Cherche  "key":nombre  dans json_str, renvoie la valeur dans *out.
 * Renvoie 1 si trouvé, 0 sinon.
 */
static int json_float(const char *json_str, const char *key, float *out)
{
    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\":", key);
    const char *p = strstr(json_str, pattern);
    if (!p) return 0;
    p += strlen(pattern);
    *out = (float)atof(p);
    return 1;
}

/* -------------------------------------------------------------------------- */
/*  Affichage LCD                                                              */
/* -------------------------------------------------------------------------- */
static void lcd_display_weather(const char *json_body)
{
    char line[64];
    int  lcd_line;

    BSP_LCD_SelectLayer(1);
    BSP_LCD_Clear(0x00000000);
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(0x00000000);

    /* Titre */
    BSP_LCD_SetTextColor(LCD_COLOR_CYAN);
    BSP_LCD_DisplayStringAtLine(0, (uint8_t *)"  === Station Meteo ===");

    const char *ptr = json_body;
    int count = 0;
    lcd_line = 1;

    while (count < WEATHER_FORECAST_CNT)
    {
        /* Chaque créneau de prévision commence par "dt_txt" */
        const char *entry = strstr(ptr, "\"dt_txt\"");
        if (!entry) break;

        /* ---- Date / heure ---- */
        char dt[20] = "??-?? ??:??";
        const char *dt_val = strstr(entry, "\"dt_txt\":\"");
        if (dt_val)
        {
            dt_val += 10; /* saute "dt_txt":"  */
            int i = 0;
            /* Format OpenWeatherMap : "2024-04-21 12:00:00"
               On garde les 16 premiers caractères : "2024-04-21 12:00" */
            while (*dt_val && *dt_val != '"' && i < 16)
                dt[i++] = *dt_val++;
            dt[i] = '\0';
        }

        /* ---- Température (dans le bloc "main" suivant) ---- */
        float temp = -999.0f;
        const char *main_blk = strstr(entry, "\"main\":{");
        if (!main_blk) main_blk = strstr(entry, "\"main\": {");
        if (main_blk)
            json_float(main_blk + 8, "temp", &temp);

        /* ---- Humidité ---- */
        float humidity = 0.0f;
        if (main_blk)
            json_float(main_blk + 8, "humidity", &humidity);

        /* ---- Description météo ---- */
        char desc[32] = "?";
        const char *w_blk = strstr(entry, "\"weather\":");
        if (w_blk)
            json_str(w_blk, "description", desc, sizeof(desc));

        /* ---- Vent ---- */
        float wind = 0.0f;
        const char *wind_blk = strstr(entry, "\"wind\":{");
        if (!wind_blk) wind_blk = strstr(entry, "\"wind\": {");
        if (wind_blk)
            json_float(wind_blk + 8, "speed", &wind);

        /* ---- Affichage sur 3 lignes par créneau ---- */
        if (lcd_line > 20) break;

        /* Séparateur */
        BSP_LCD_SetTextColor(LCD_COLOR_DARKGRAY);
        BSP_LCD_DrawHLine(0, (lcd_line * 13) - 2, BSP_LCD_GetXSize());

        /* Ligne 1 : date + heure */
        BSP_LCD_SetTextColor(LCD_COLOR_YELLOW);
        snprintf(line, sizeof(line), "%s", dt);
        BSP_LCD_DisplayStringAtLine(lcd_line++, (uint8_t *)line);

        /* Ligne 2 : température + humidité (évite %f, non supporté en nano-libc) */
        BSP_LCD_SetTextColor(LCD_COLOR_WHITE);
        int temp_i    = (int)temp;
        int temp_dec  = (int)((temp  - (float)temp_i) * 10.0f);
        if (temp_dec < 0) temp_dec = -temp_dec;
        int hum_i     = (int)humidity;
        snprintf(line, sizeof(line), "  Temp:%d.%dC  Hum:%d%%",
                 temp_i, temp_dec, hum_i);
        BSP_LCD_DisplayStringAtLine(lcd_line++, (uint8_t *)line);

        /* Ligne 3 : description + vent */
        BSP_LCD_SetTextColor(LCD_COLOR_LIGHTBLUE);
        int wind_i   = (int)wind;
        int wind_dec = (int)((wind - (float)wind_i) * 10.0f);
        snprintf(line, sizeof(line), "  %s  V:%d.%dm/s", desc, wind_i, wind_dec);
        BSP_LCD_DisplayStringAtLine(lcd_line++, (uint8_t *)line);

        /* Avance le pointeur après l'entrée courante */
        ptr = entry + 8;
        count++;
    }

    /* Horodatage de la dernière mise à jour */
    BSP_LCD_SetTextColor(LCD_COLOR_DARKGRAY);
    snprintf(line, sizeof(line), "Mis a jour toutes les 10 min");
    BSP_LCD_DisplayStringAtLine(lcd_line + 1, (uint8_t *)line);
}

/* -------------------------------------------------------------------------- */
/*  Tâche principale                                                           */
/* -------------------------------------------------------------------------- */
void WeatherTask(void const *argument)
{
    /* Attendre que LwIP soit initialisé (defaultTask l'initialise) */
    osDelay(8000);

    /* Prépare la requête HTTP une seule fois */
    char http_request[256];
    snprintf(http_request, sizeof(http_request),
             "GET /data/2.5/forecast?q=%s&appid=%s&units=metric&cnt=%d HTTP/1.0\r\n"
             "Host: %s\r\n"
             "Connection: close\r\n"
             "\r\n",
             WEATHER_CITY,
             WEATHER_API_KEY,
             WEATHER_FORECAST_CNT,
             WEATHER_HOST);

    for (;;)
    {
        /* ---- 1. Résolution DNS ---- */
        ip_addr_t server_ip;
        err_t err = netconn_gethostbyname(WEATHER_HOST, &server_ip);
        if (err != ERR_OK)
        {
            BSP_LCD_SelectLayer(1);
            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_DisplayStringAtLine(2, (uint8_t *)"Meteo: erreur DNS");
            osDelay(30000);
            continue;
        }

        /* ---- 2. Connexion TCP ---- */
        struct netconn *conn = netconn_new(NETCONN_TCP);
        if (!conn)
        {
            osDelay(30000);
            continue;
        }
        netconn_set_recvtimeout(conn, 10000); /* 10 s timeout réception */

        err = netconn_connect(conn, &server_ip, WEATHER_PORT);
        if (err != ERR_OK)
        {
            BSP_LCD_SelectLayer(1);
            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_DisplayStringAtLine(2, (uint8_t *)"Meteo: connexion refusee");
            netconn_delete(conn);
            osDelay(30000);
            continue;
        }

        /* ---- 3. Envoi requête HTTP ---- */
        netconn_write(conn, http_request, strlen(http_request), NETCONN_COPY);

        /* ---- 4. Réception réponse ---- */
        memset(recv_buf, 0, sizeof(recv_buf));
        int total = 0;
        struct netbuf *nbuf;
        err_t recv_err;

        while ((recv_err = netconn_recv(conn, &nbuf)) == ERR_OK)
        {
            void    *data;
            u16_t    len;
            netbuf_data(nbuf, &data, &len);
            if (total + len < RECV_BUF_SIZE - 1)
            {
                memcpy(recv_buf + total, data, len);
                total += len;
            }
            netbuf_delete(nbuf);
        }
        recv_buf[total] = '\0';

        netconn_close(conn);
        netconn_delete(conn);

        /* ---- 5. Localise le corps JSON (après les en-têtes HTTP) ---- */
        char *json_body = strstr(recv_buf, "\r\n\r\n");
        if (json_body)
        {
            json_body += 4;
            lcd_display_weather(json_body);
        }
        else
        {
            BSP_LCD_SelectLayer(1);
            BSP_LCD_SetTextColor(LCD_COLOR_RED);
            BSP_LCD_DisplayStringAtLine(2, (uint8_t *)"Meteo: reponse invalide");
        }

        /* ---- 6. Attendre avant la prochaine mise à jour ---- */
        osDelay(WEATHER_REFRESH_MS);
    }
}
