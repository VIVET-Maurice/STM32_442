/**
 ******************************************************************************
 * @file    meteo.c
 * @brief   Récupération et affichage météo via OpenWeatherMap API
 *          Plateforme : STM32F746G-Discovery  |  FreeRTOS + LwIP (netconn)
 *
 * ─────────────────────────────────────────────────────────────────────────
 * FONCTIONNEMENT
 * ─────────────────────────────────────────────────────────────────────────
 *  1. TaskMeteo_fn attend 10 s que LwIP soit prêt (initialisé par TaskHeartbeat)
 *  2. Toutes les OWM_REFRESH_MS ms :
 *       a. Résolution DNS de api.openweathermap.org
 *       b. Connexion TCP port 80 + requête HTTP GET
 *       c. Réception + parsing JSON minimaliste
 *       d. Mise à jour de g_owm_data (variable globale)
 *  3. TaskDisplay_fn dans freertos.c appelle Meteo_DisplayForecast()
 *     qui dessine la zone basse de l'écran (y = 162..272).
 *
 * ─────────────────────────────────────────────────────────────────────────
 * ENDPOINT UTILISÉ
 * ─────────────────────────────────────────────────────────────────────────
 *  GET /data/2.5/forecast?q=<CITY>&appid=<KEY>&units=metric&cnt=32
 *
 *  Réponse JSON :
 *    { "list": [ { "main":{temp, feels_like, temp_min, temp_max, humidity},
 *                  "weather":[{description, icon}],
 *                  "dt_txt":"YYYY-MM-DD HH:MM:SS" }, … ],
 *      "city": { "name":"Paris" } }
 ******************************************************************************
 */

#include "meteo.h"
#include "lwip/api.h"        /* netconn_new / netconn_connect / netconn_recv */
#include "lwip/dns.h"        /* netconn_gethostbyname                        */
#include "stm32746g_discovery_lcd.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  Buffer de réception HTTP  (corps JSON ≈ 6–8 Ko pour 32 créneaux)
 * ═══════════════════════════════════════════════════════════════════════════ */
#define RECV_BUF_SIZE  10240u
static char recv_buf[RECV_BUF_SIZE];

/* IP v4 de api.openweathermap.org figee pour eviter les dependances DNS netconn */
#define OWM_HOST_IP0   188u
#define OWM_HOST_IP1   166u
#define OWM_HOST_IP2   247u
#define OWM_HOST_IP3   6u

/* ═══════════════════════════════════════════════════════════════════════════
 *  Constantes d'affichage
 *  (identiques aux définitions de freertos.c pour cohérence visuelle)
 * ═══════════════════════════════════════════════════════════════════════════ */
#define ZONE_Y        162u   /* Haut de la zone prévisions (= GRF_Y0)       */
#define ZONE_H        110u   /* Hauteur (272 - 162)                          */
#define ZONE_BG       0xFF000000u  /* Fond noir = COL_BG de freertos.c      */
#define LCD_W_PX      480u
#define CARD_W        160u   /* Largeur d'une carte prévision  (480 / 3)     */

/* Palette couleurs */
#define C_TITLE       0xFF00D4FFu   /* Cyan   : titre                        */
#define C_CURR        LCD_COLOR_ORANGE
#define C_FEELS       0xFFB0BECDu   /* Gris clair : ressenti                 */
#define C_DAY         LCD_COLOR_YELLOW
#define C_TEMP        LCD_COLOR_WHITE
#define C_DESC        0xFF9E9E9Eu   /* Gris moyen : description              */
#define C_ICON        0xFFFFD740u   /* Ambre : icônes météo                  */
#define C_SEP         0xFF1E2A3Au   /* Bleu foncé : séparateurs              */
#define C_RAIN_DROP   0xFF00D4FFu   /* Cyan : gouttes de pluie               */
#define C_LIGHTNING   LCD_COLOR_YELLOW

/* ═══════════════════════════════════════════════════════════════════════════
 *  Variable globale partagée avec freertos.c
 * ═══════════════════════════════════════════════════════════════════════════ */
OWM_Data_t g_owm_data = { .valid = 0 };

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 1 — Helpers JSON minimalistes
 *  Pas de bibliothèque externe : on cherche les clés à la main avec strstr.
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Extrait la valeur d'une clé JSON de type chaîne : "key":"valeur"
 * @param  json   : pointeur dans le JSON à parcourir
 * @param  key    : nom de la clé recherchée
 * @param  out    : buffer de sortie
 * @param  outlen : taille max du buffer
 * @return Pointeur juste après la valeur trouvée, ou NULL si non trouvé
 */
static const char *json_str(const char *json, const char *key,
                              char *out, int outlen)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":\"", key);
    const char *p = strstr(json, pat);
    if (!p) { out[0] = '\0'; return NULL; }
    p += strlen(pat);
    int i = 0;
    while (*p && *p != '"' && i < outlen - 1)
        out[i++] = *p++;
    out[i] = '\0';
    return p;
}

/**
 * @brief  Extrait la valeur d'une clé JSON numérique : "key":nombre
 *         Renvoie la valeur arrondie en entier 16 bits signé.
 * @return 1 si trouvé, 0 sinon
 */
static int json_int(const char *json, const char *key, int16_t *out)
{
    char pat[64];
    snprintf(pat, sizeof(pat), "\"%s\":", key);
    const char *p = strstr(json, pat);
    if (!p) return 0;
    p += strlen(pat);
    float v = (float)atof(p);
    /* Arrondi correct pour positif et négatif */
    *out = (int16_t)(v + (v >= 0.0f ? 0.5f : -0.5f));
    return 1;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 2 — Requête HTTP GET
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Envoie un GET HTTP à OWM_HOST, stocke la réponse dans recv_buf.
 * @param  path : chemin + paramètres (ex : "/data/2.5/forecast?...")
 * @return Pointeur sur le corps JSON (après \r\n\r\n), ou NULL si erreur
 */
static char *http_get_owm(const char *path)
{
    ip_addr_t server_ip;
    IP4_ADDR(ip_2_ip4(&server_ip), OWM_HOST_IP0, OWM_HOST_IP1, OWM_HOST_IP2, OWM_HOST_IP3);

    /* ── 2. Connexion TCP ── */
    struct netconn *conn = netconn_new(NETCONN_TCP);
    if (!conn) return NULL;

    if (netconn_connect(conn, &server_ip, OWM_PORT) != ERR_OK) {
        netconn_delete(conn);
        return NULL;
    }

    /* ── 3. Requête HTTP/1.0 (connection close → pas de chunked transfer) ── */
    char req[512];
    snprintf(req, sizeof(req),
             "GET %s HTTP/1.0\r\n"
             "Host: %s\r\n"
             "Connection: close\r\n"
             "\r\n",
             path, OWM_HOST);
    netconn_write(conn, req, strlen(req), NETCONN_COPY);

    /* ── 4. Réception de la réponse ── */
    memset(recv_buf, 0, sizeof(recv_buf));
    int total = 0;
    struct netbuf *nbuf;
    while (netconn_recv(conn, &nbuf) == ERR_OK) {
        void  *data;
        u16_t  len;
        netbuf_data(nbuf, &data, &len);
        if (total + (int)len < (int)RECV_BUF_SIZE - 1) {
            memcpy(recv_buf + total, data, len);
            total += (int)len;
        }
        netbuf_delete(nbuf);
    }
    recv_buf[total] = '\0';

    netconn_close(conn);
    netconn_delete(conn);

    /* ── 5. Localise le corps JSON (après les en-têtes HTTP) ── */
    char *body = strstr(recv_buf, "\r\n\r\n");
    if (!body) return NULL;
    return body + 4;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 3 — Parsing JSON
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Calcule le jour de la semaine (0=Dim … 6=Sam)
 *         Formule de Tomohiko Sakamoto.
 */
static int day_of_week(int y, int m, int d)
{
    static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3) y--;
    return (y + y/4 - y/100 + y/400 + t[m - 1] + d) % 7;
}

/**
 * @brief  Parse la réponse JSON du endpoint /forecast et remplit g_owm_data.
 * @param  json : pointeur sur le corps JSON (après les en-têtes HTTP)
 */
static void parse_forecast(const char *json)
{
    static const char *jours[] = {"Dim","Lun","Mar","Mer","Jeu","Ven","Sam"};

    if (!json) return;

    /* ── Nom de la ville (bloc "city":{"name":…}) ── */
    const char *city_blk = strstr(json, "\"city\":");
    if (city_blk)
        json_str(city_blk, "name", g_owm_data.city, sizeof(g_owm_data.city));

    /* ── Localise le tableau "list" ── */
    const char *list_start = strstr(json, "\"list\":[");
    if (!list_start) return;
    list_start = strchr(list_start, '[');
    if (!list_start) return;
    list_start++;   /* pointe sur le premier objet '{' */

    /* ── Données actuelles : premier élément de la liste ── */
    const char *main_blk = strstr(list_start, "\"main\":{");
    if (!main_blk) main_blk = strstr(list_start, "\"main\": {");
    if (main_blk) {
        json_int(main_blk, "temp",       &g_owm_data.temp);
        json_int(main_blk, "feels_like", &g_owm_data.feels_like);
        json_int(main_blk, "humidity",   &g_owm_data.humidity);
    }
    const char *w_blk = strstr(list_start, "\"weather\":[");
    if (w_blk)
        json_str(w_blk, "description",
                 g_owm_data.description, sizeof(g_owm_data.description));

    /* ── Date du créneau courant (pour ne pas l'inclure dans les jours) ── */
    char cur_date[11] = {0};
    const char *first_dt = strstr(list_start, "\"dt_txt\":\"");
    if (first_dt) {
        first_dt += 10;
        /* Copie "YYYY-MM-DD" (10 caractères) */
        for (int i = 0; i < 10 && first_dt[i] && first_dt[i] != '"'; i++)
            cur_date[i] = first_dt[i];
    }

    /* ── Prévisions 3 jours : on cherche les créneaux à "12:00:00" ── */
    /*   Un créneau à midi est représentatif de la journée.            */
    int day_idx = 0;
    const char *ptr = list_start;

    while (day_idx < 3) {
        /* Cherche le prochain "12:00:00" dans dt_txt */
        const char *noon_str = strstr(ptr, "12:00:00");
        if (!noon_str) break;

        /* Remonte au "dt_txt" juste avant ce "12:00:00" */
        const char *entry_dt = NULL;
        const char *scan = ptr;
        while (1) {
            const char *found = strstr(scan, "\"dt_txt\":\"");
            if (!found || found >= noon_str) break;
            entry_dt = found;
            scan = found + 1;
        }
        if (!entry_dt) { ptr = noon_str + 1; continue; }

        /* Extrait "YYYY-MM-DD HH:MM:SS" */
        char full_dt[20] = {0};
        const char *dt_val = entry_dt + 10; /* saute "dt_txt":" */
        for (int i = 0; i < 19 && dt_val[i] && dt_val[i] != '"'; i++)
            full_dt[i] = dt_val[i];

        /* Saute si même date que le jour courant */
        if (strncmp(full_dt, cur_date, 10) == 0) {
            ptr = noon_str + 1;
            continue;
        }

        /* ── Formate la date affichée ── */
        /* full_dt = "2024-04-22 12:00:00" */
        int year  = atoi(full_dt);          /* "2024" */
        int month = atoi(full_dt + 5);      /* "04"   */
        int mday  = atoi(full_dt + 8);      /* "22"   */
        int dow   = day_of_week(year, month, mday);

        snprintf(g_owm_data.days[day_idx].date,
                 sizeof(g_owm_data.days[day_idx].date),
                 "%s %02d/%02d", jours[dow], mday, month);

        /* ── Températures min / max ── */
        const char *m_blk = strstr(entry_dt, "\"main\":{");
        if (!m_blk) m_blk = strstr(entry_dt, "\"main\": {");
        if (m_blk) {
            json_int(m_blk, "temp_min", &g_owm_data.days[day_idx].temp_min);
            json_int(m_blk, "temp_max", &g_owm_data.days[day_idx].temp_max);
        }

        /* ── Description + code icône ── */
        const char *w = strstr(entry_dt, "\"weather\":[");
        if (w) {
            json_str(w, "description",
                     g_owm_data.days[day_idx].description,
                     sizeof(g_owm_data.days[day_idx].description));
            json_str(w, "icon",
                     g_owm_data.days[day_idx].icon_code, 4);
        }

        ptr = noon_str + 1;
        day_idx++;
    }

    /* Données valides */
    g_owm_data.valid = 1;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 4 — Icônes météo (24 × 20 px, dessinées avec BSP_LCD_Draw*)
 *
 *  Codes OWM retenus :
 *    01 = ciel dégagé    02 = peu nuageux    03/04 = nuageux
 *    09/10 = pluie       11 = orage          13 = neige   50 = brume
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Dessine une icône météo 24×20 px au point (x, y) haut-gauche.
 * @param  x, y      : position sur l'écran
 * @param  icon_code : code OWM ("01d", "10d", …)
 * @param  col       : couleur principale
 */
static void draw_icon(uint16_t x, uint16_t y,
                       const char *icon_code, uint32_t col)
{
    BSP_LCD_SetTextColor(col);
    int id = atoi(icon_code);   /* "01d" → 1 ,  "10d" → 10 */

    switch (id) {

        /* ── 01 : Soleil – cercle + 8 rayons ── */
        case 1:
            BSP_LCD_DrawCircle(x + 12, y + 10, 5);
            BSP_LCD_DrawLine(x+12, y+1,  x+12, y+4);   /* N  */
            BSP_LCD_DrawLine(x+12, y+16, x+12, y+19);  /* S  */
            BSP_LCD_DrawLine(x+2,  y+10, x+5,  y+10);  /* O  */
            BSP_LCD_DrawLine(x+19, y+10, x+22, y+10);  /* E  */
            BSP_LCD_DrawLine(x+4,  y+3,  x+7,  y+6);   /* NO */
            BSP_LCD_DrawLine(x+17, y+3,  x+20, y+6);   /* NE */
            BSP_LCD_DrawLine(x+4,  y+17, x+7,  y+14);  /* SO */
            BSP_LCD_DrawLine(x+17, y+17, x+20, y+14);  /* SE */
            break;

        /* ── 02 : Peu nuageux – petit soleil + nuage ── */
        case 2:
            BSP_LCD_DrawCircle(x + 7, y + 6, 4);
            BSP_LCD_DrawLine(x+7, y+1, x+7, y+2);
            BSP_LCD_DrawLine(x+13, y+3, x+14, y+5);
            /* Nuage */
            BSP_LCD_DrawCircle(x+15, y+13, 5);
            BSP_LCD_DrawCircle(x+9,  y+15, 4);
            BSP_LCD_DrawLine(x+9, y+19, x+20, y+19);
            break;

        /* ── 03 / 04 : Nuageux ── */
        case 3:
        case 4:
            BSP_LCD_DrawCircle(x+15, y+10, 6);
            BSP_LCD_DrawCircle(x+9,  y+13, 5);
            BSP_LCD_DrawLine(x+9, y+18, x+21, y+18);
            break;

        /* ── 09 / 10 : Pluie – nuage + 3 gouttes ── */
        case 9:
        case 10:
            BSP_LCD_DrawCircle(x+14, y+8,  5);
            BSP_LCD_DrawCircle(x+8,  y+11, 4);
            BSP_LCD_DrawLine(x+8, y+15, x+20, y+15);
            BSP_LCD_SetTextColor(C_RAIN_DROP);
            BSP_LCD_DrawLine(x+8,  y+16, x+7,  y+19);
            BSP_LCD_DrawLine(x+13, y+16, x+12, y+19);
            BSP_LCD_DrawLine(x+18, y+16, x+17, y+19);
            BSP_LCD_SetTextColor(col);
            break;

        /* ── 11 : Orage – nuage + éclair ── */
        case 11:
            BSP_LCD_DrawCircle(x+14, y+8,  5);
            BSP_LCD_DrawCircle(x+8,  y+11, 4);
            BSP_LCD_DrawLine(x+8, y+15, x+20, y+15);
            BSP_LCD_SetTextColor(C_LIGHTNING);
            BSP_LCD_DrawLine(x+14, y+15, x+10, y+20);
            BSP_LCD_DrawLine(x+10, y+20, x+13, y+20);
            BSP_LCD_SetTextColor(col);
            break;

        /* ── 13 : Neige – étoile à 6 branches ── */
        case 13:
            BSP_LCD_DrawLine(x+12, y+1,  x+12, y+19); /* vertical    */
            BSP_LCD_DrawLine(x+3,  y+6,  x+21, y+14); /* diagonal /  */
            BSP_LCD_DrawLine(x+3,  y+14, x+21, y+6);  /* diagonal \  */
            break;

        /* ── 50 / défaut : Brume – 3 tirets horizontaux ── */
        default:
            BSP_LCD_DrawHLine(x+3, y+6,  18);
            BSP_LCD_DrawHLine(x+3, y+11, 18);
            BSP_LCD_DrawHLine(x+3, y+16, 18);
            break;
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 5 — Affichage LCD
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Dessine la zone prévisions (y=162..272) avec les données OWM.
 *
 *  Disposition :
 *   y=162 ┌──────────────────── METEO INTERNET : Paris ───────────────────┐
 *   y=175 │ Actuel: 18°C   Ressenti: 15°C                                 │
 *   y=188 │ Description courante  Hum: 65%                                │
 *   y=202 ├───────────────────────────────────────────────────────────────┤
 *         │   Lun 21/04    │   Mar 22/04    │   Mer 23/04                 │
 *         │   [icône]      │   [icône]      │   [icône]                   │
 *         │   12 / 20 °C   │   10 / 17 °C   │   8 / 14 °C                │
 *         │   nuageux      │   pluie légère  │   ensoleillé               │
 *   y=272 └───────────────────────────────────────────────────────────────┘
 *
 * ⚠ Appeler sous protection MutexLCD depuis TaskDisplay_fn (freertos.c).
 */
void Meteo_DisplayForecast(void)
{
    char txt[40];

    /* ── Efface toute la zone ── */
    BSP_LCD_SetTextColor(ZONE_BG);
    BSP_LCD_FillRect(0, ZONE_Y, LCD_W_PX, ZONE_H);
    BSP_LCD_SetBackColor(ZONE_BG);

    /* ═══ Ligne 0 : titre + ville ═══ */
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(C_TITLE);
    snprintf(txt, sizeof(txt), "  METEO : %s", g_owm_data.city);
    BSP_LCD_DisplayStringAt(0, ZONE_Y + 1, (uint8_t *)txt, LEFT_MODE);

    BSP_LCD_SetTextColor(C_SEP);
    BSP_LCD_DrawHLine(0, ZONE_Y + 13, LCD_W_PX);

    /* ═══ Ligne 1 : température actuelle + ressenti ═══ */
    BSP_LCD_SetTextColor(C_CURR);
    snprintf(txt, sizeof(txt), " Actuel: %d C   Ressenti: %d C",
             g_owm_data.temp, g_owm_data.feels_like);
    BSP_LCD_DisplayStringAt(0, ZONE_Y + 15, (uint8_t *)txt, LEFT_MODE);

    /* ═══ Ligne 2 : description + humidité ═══ */
    BSP_LCD_SetTextColor(C_FEELS);
    snprintf(txt, sizeof(txt), " %s   Hum: %d%%",
             g_owm_data.description, g_owm_data.humidity);
    BSP_LCD_DisplayStringAt(0, ZONE_Y + 28, (uint8_t *)txt, LEFT_MODE);

    /* Séparateur avant les cartes */
    BSP_LCD_SetTextColor(C_SEP);
    BSP_LCD_DrawHLine(0, ZONE_Y + 41, LCD_W_PX);

    /* ═══ 3 cartes prévisions ═══ */
    for (int d = 0; d < 3; d++) {
        uint16_t xc = (uint16_t)(d * CARD_W);  /* x de départ de la carte */

        /* Séparateur vertical entre les cartes */
        if (d > 0) {
            BSP_LCD_SetTextColor(C_SEP);
            BSP_LCD_DrawVLine(xc, ZONE_Y + 41, ZONE_H - 41);
        }

        /* Date du jour */
        BSP_LCD_SetFont(&Font12);
        BSP_LCD_SetTextColor(C_DAY);
        BSP_LCD_DisplayStringAt(xc + 4, ZONE_Y + 43,
                                (uint8_t *)g_owm_data.days[d].date, LEFT_MODE);

        /* Icône météo (24 × 20 px) */
        draw_icon(xc + 4, ZONE_Y + 57,
                  g_owm_data.days[d].icon_code, C_ICON);

        /* Températures min / max à droite de l'icône */
        BSP_LCD_SetFont(&Font12);
        BSP_LCD_SetTextColor(C_TEMP);
        snprintf(txt, sizeof(txt), "%d/%dC",
                 g_owm_data.days[d].temp_min,
                 g_owm_data.days[d].temp_max);
        BSP_LCD_DisplayStringAt(xc + 32, ZONE_Y + 63, (uint8_t *)txt, LEFT_MODE);

        /* Description (tronquée à 19 caractères pour tenir dans la carte) */
        BSP_LCD_SetFont(&Font8);
        BSP_LCD_SetTextColor(C_DESC);
        char desc[20];
        strncpy(desc, g_owm_data.days[d].description, 19);
        desc[19] = '\0';
        BSP_LCD_DisplayStringAt(xc + 4, ZONE_Y + 82, (uint8_t *)desc, LEFT_MODE);
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 6 — Tâche FreeRTOS
 * ═══════════════════════════════════════════════════════════════════════════ */

/**
 * @brief  Tâche principale météo.
 *         Récupère les données OWM toutes les OWM_REFRESH_MS ms.
 *         Stack conseillée : 2048 mots (buffer HTTP + JSON parsing).
 */
void TaskMeteo_fn(void const *argument)
{
    /*
     * Attente de 10 s : laisse le temps à TaskHeartbeat d'appeler
     * MX_LWIP_Init() et à l'interface Ethernet d'obtenir son adresse IP.
     */
    osDelay(10000);

    /* Construit le chemin de la requête une seule fois */
    char path[256];
    snprintf(path, sizeof(path),
             "/data/2.5/forecast?q=%s&appid=%s&units=metric&cnt=%d",
             OWM_CITY, OWM_API_KEY, OWM_FORECAST_CNT);

    for (;;) {
        /* ── Récupère et parse la réponse HTTP ── */
        char *json = http_get_owm(path);
        if (json) {
            parse_forecast(json);
        }
        /* Si erreur réseau : on conserve les dernières données affichées
           (g_owm_data.valid reste à 1 si des données ont déjà été reçues). */

        /* ── Attend avant le prochain rafraîchissement ── */
        osDelay(OWM_REFRESH_MS);
    }
}
