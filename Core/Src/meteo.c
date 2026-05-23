

#include "meteo.h"
#include "lwip/api.h"
#include "lwip/dns.h"
#include "lwip/netif.h"
#include "lwip/ip4_addr.h"
#include "stm32746g_discovery_lcd.h"
#include "usart.h"
#include "cmsis_os.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/* ═══════════════════════════════════════════════════════════════════════════
 *  Buffer de réception HTTP 
 * ═══════════════════════════════════════════════════════════════════════════ */
#define RECV_BUF_SIZE  10240u
static char recv_buf[RECV_BUF_SIZE];

/* IP v4 de api.openweathermap.org (verifiee le 2026-05-11 via DNS) */
#define OWM_HOST_IP0   176u
#define OWM_HOST_IP1   9u
#define OWM_HOST_IP2   23u
#define OWM_HOST_IP3   98u

/* Delai max d'attente DHCP (ms) */
#define DHCP_WAIT_MS   20000u

/* Code diagnostic interne: cle API non configuree */
#define OWM_ERR_API_KEY_PLACEHOLDER  (-9)

/* ═══════════════════════════════════════════════════════════════════════════
 *  Constantes d'affichage
 *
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
volatile uint8_t g_owm_diag_stage = 1u;
volatile int32_t g_owm_diag_err = 0;

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 1 — Helpers JSON minimalistes
 * ═══════════════════════════════════════════════════════════════════════════ */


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


static char *http_get_owm(const char *path)
{

    ip_addr_t proxy_ip;
    IP4_ADDR(ip_2_ip4(&proxy_ip), 192u, 168u, 137u, 1u);

    struct netconn *conn = netconn_new(NETCONN_TCP);
    if (!conn) return NULL;

    netconn_set_recvtimeout(conn, 7000);

    if (netconn_connect(conn, &proxy_ip, OWM_PROXY_PORT) != ERR_OK) {
        netconn_delete(conn);
        return NULL;
    }

    /* ── 3. Requête HTTP/1.0  ── */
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

    /* ── 5. Localise le corps JSON── */
    char *body = strstr(recv_buf, "\r\n\r\n");
    if (!body) return NULL;
    return body + 4;
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 3 — Parsing JSON
 * ═══════════════════════════════════════════════════════════════════════════ */


static int day_of_week(int y, int m, int d)
{
    static const int t[] = {0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4};
    if (m < 3) y--;
    return (y + y/4 - y/100 + y/400 + t[m - 1] + d) % 7;
}


static void parse_forecast(const char *json)
{
    static const char *jours[] = {"Dim","Lun","Mar","Mer","Jeu","Ven","Sam"};

    if (!json) return;

    /* ── Nom de la ville  ── */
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
    int day_idx = 0;
    const char *ptr = list_start;

    while (day_idx < 3) {
    
        const char *noon_str = strstr(ptr, "12:00:00");
        if (!noon_str) break;

       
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

void Meteo_DisplayStatus(void)
{
    char txt[64];
    const char *step_txt = "Attente initialisation";

    switch (g_owm_diag_stage) {
        case 0:  step_txt = "Init tache meteo"; break;
        case 1:  step_txt = "LwIP/netif"; break;
        case 2:  step_txt = "Lien Ethernet"; break;
        case 3:  step_txt = "Adresse IP (DHCP)"; break;
        case 4:  step_txt = "Connexion TCP OWM"; break;
        case 5:  step_txt = "Requete HTTP"; break;
        case 6:  step_txt = "Diagnostic termine"; break;
        case 7:  step_txt = "Recuperation forecast"; break;
        case 8:  step_txt = "Forecast valide"; break;
        case 9:  step_txt = "JSON invalide/API"; break;
        default: step_txt = "Etat inconnu"; break;
    }

    BSP_LCD_SetTextColor(ZONE_BG);
    BSP_LCD_FillRect(0, ZONE_Y, LCD_W_PX, ZONE_H);
    BSP_LCD_SetBackColor(ZONE_BG);

    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(C_TITLE);
    BSP_LCD_DisplayStringAt(0, ZONE_Y + 1, (uint8_t *)"  METEO INTERNET - ETAT", LEFT_MODE);

    BSP_LCD_SetTextColor(C_SEP);
    BSP_LCD_DrawHLine(0, ZONE_Y + 13, LCD_W_PX);

    BSP_LCD_SetTextColor(C_FEELS);
    snprintf(txt, sizeof(txt), " Etape: %u (%s)", (unsigned)g_owm_diag_stage, step_txt);
    BSP_LCD_DisplayStringAt(0, ZONE_Y + 18, (uint8_t *)txt, LEFT_MODE);

    BSP_LCD_SetTextColor((g_owm_diag_err == 0) ? C_DAY : C_CURR);
    snprintf(txt, sizeof(txt), " Code: %ld", (long)g_owm_diag_err);
    BSP_LCD_DisplayStringAt(0, ZONE_Y + 33, (uint8_t *)txt, LEFT_MODE);

    BSP_LCD_SetTextColor(C_DESC);
    BSP_LCD_DisplayStringAt(0, ZONE_Y + 50,
                            (uint8_t *)" Voir COM16 (traces [DIAG]/[RUN]) pour le detail.",
                            LEFT_MODE);

    BSP_LCD_SetTextColor(C_TEMP);
    if (g_owm_diag_err == OWM_ERR_API_KEY_PLACEHOLDER) {
        BSP_LCD_DisplayStringAt(0, ZONE_Y + 72,
                                (uint8_t *)" Cle API absente: editer OWM_API_KEY dans meteo.h",
                                LEFT_MODE);
    } else {
        BSP_LCD_DisplayStringAt(0, ZONE_Y + 72,
                                (uint8_t *)" Si code HTTP=401: renseigner OWM_API_KEY dans meteo.h",
                                LEFT_MODE);
    }
}

/* ═══════════════════════════════════════════════════════════════════════════
 *  SECTION 6 — Diagnostic réseau + Tâche FreeRTOS
 * ═══════════════════════════════════════════════════════════════════════════ */

/* Variable globale : 1 pendant le diagnostic pour bloquer TaskDisplay sur la zone basse */
volatile uint8_t g_diag_running = 0;

/* ── Couleurs diagnostic ── */
#define C_DIAG_OK    0xFF69F0AEu
#define C_DIAG_ERR   0xFFFF5252u
#define C_DIAG_WARN  0xFFFFD740u
#define C_DIAG_INFO  0xFF00D4FFu
#define DIAG_BG      0xFF101010u

#define DIAG_Y       162u
#define DIAG_H       110u
#define DIAG_LINE_H   13u

/* UART1 = ST-Link VCP */
extern UART_HandleTypeDef huart1;

/* Mutex LCD partagé avec freertos.c */
extern osMutexId MutexLCDHandle;

/* ── Envoi UART (ST-Link VCP 115200) ── */
static void diag_uart(const char *msg)
{
    char buf[128];
    int len = snprintf(buf, sizeof(buf), "[DIAG] %s\r\n", msg);
    if (len > 0)
        HAL_UART_Transmit(&huart1, (uint8_t *)buf, (uint16_t)len, 100);
}

/* ── Écriture LCD directe  ── */
static uint8_t diag_line_idx = 0;

static void diag_lcd(const char *msg, uint32_t color)
{
    uint16_t y = DIAG_Y + 2u + (uint16_t)(diag_line_idx * DIAG_LINE_H);
    if (y + DIAG_LINE_H > 272u) return;   /* débordement écran */

    /* Force layer 0 et état LCD cohérent */
    BSP_LCD_SelectLayer(0);
    BSP_LCD_SetTextColor(DIAG_BG);
    BSP_LCD_FillRect(0, (uint16_t)y, 480u, DIAG_LINE_H);
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetBackColor(DIAG_BG);
    BSP_LCD_SetTextColor(color);
    BSP_LCD_DisplayStringAt(4u, y, (uint8_t *)msg, LEFT_MODE);

    diag_line_idx++;
}

/* Combiné UART + LCD */
static void diag_print(const char *msg, uint32_t color)
{
    diag_uart(msg);
    diag_lcd(msg, color);
}

/**
 * @brief  Diagnostic réseau complet.
 */
static void Net_Diagnose(void)
{
    g_diag_running = 1;
    g_owm_diag_stage = 1u;
    g_owm_diag_err = 0;
    diag_line_idx  = 0;

    char txt[100];

    /* ── Efface toute la zone basse (fond sombre pour contraste) ── */
    BSP_LCD_SelectLayer(0);
    BSP_LCD_SetTextColor(DIAG_BG);
    BSP_LCD_FillRect(0u, DIAG_Y, 480u, DIAG_H);

    /* Barre de titre colorée bien visible */
    BSP_LCD_SetTextColor(C_DIAG_INFO);
    BSP_LCD_FillRect(0u, DIAG_Y, 480u, DIAG_LINE_H);
    BSP_LCD_SetBackColor(C_DIAG_INFO);
    BSP_LCD_SetFont(&Font12);
    BSP_LCD_SetTextColor(0xFF000000u);
    BSP_LCD_DisplayStringAt(4u, DIAG_Y + 1u,
                            (uint8_t *)"=== DIAGNOSTIC RESEAU ===", LEFT_MODE);
    diag_line_idx = 1;   /* saute la ligne titre */

    diag_uart("=== DIAGNOSTIC RESEAU ===");

    osDelay(200);   /* laisser le temps au LCD de rendre */

    /* ── ETAPE 1 : lien physique ── */
    struct netif *nif = netif_list;
    if (!nif) {
        g_owm_diag_stage = 1u;
        g_owm_diag_err = -1;
        diag_print("[1] ERREUR: netif_list NULL (LwIP non init)", C_DIAG_ERR);
        goto end;
    }

    g_owm_diag_stage = 2u;
    if (netif_is_link_up(nif)) {
        diag_print("[1] Lien ETH: UP  OK", C_DIAG_OK);
    } else {
        g_owm_diag_err = -2;
        diag_print("[1] Lien ETH: DOWN (verif cable!)", C_DIAG_ERR);
    }

    /* ── ETAPE 2 : adresse IP ── */
    g_owm_diag_stage = 3u;
    ip4_addr_t ip = *netif_ip4_addr(nif);
    uint32_t waited = 0u;
    while (ip4_addr_isany_val(ip) && (waited < DHCP_WAIT_MS)) {
        if ((waited % 5000u) == 0u) {
            snprintf(txt, sizeof(txt), "[2] DHCP en cours... %lus", (unsigned long)(waited / 1000u));
            diag_print(txt, C_DIAG_WARN);
        }
        osDelay(500u);
        waited += 500u;
        ip = *netif_ip4_addr(nif);
    }

    if (ip4_addr_isany_val(ip)) {
        g_owm_diag_err = -3;
        diag_print("[2] IP: 0.0.0.0  -> DHCP timeout", C_DIAG_WARN);
    } else {
        snprintf(txt, sizeof(txt), "[2] IP: %lu.%lu.%lu.%lu  OK",
                 ip.addr & 0xFFu, (ip.addr >> 8) & 0xFFu,
                 (ip.addr >> 16) & 0xFFu, (ip.addr >> 24) & 0xFFu);
        diag_print(txt, C_DIAG_OK);
    }

    /* Passerelle */
    ip4_addr_t gw = *netif_ip4_gw(nif);
    snprintf(txt, sizeof(txt), "    GW: %lu.%lu.%lu.%lu",
             gw.addr & 0xFFu, (gw.addr >> 8) & 0xFFu,
             (gw.addr >> 16) & 0xFFu, (gw.addr >> 24) & 0xFFu);
    diag_print(txt, ip4_addr_isany_val(gw) ? C_DIAG_WARN : C_DIAG_INFO);

    /* ── ETAPE 3 : connexion TCP vers le proxy local ── */
    {
        g_owm_diag_stage = 4u;
        ip_addr_t srv;
        IP4_ADDR(ip_2_ip4(&srv), 192u, 168u, 137u, 1u);

        diag_print("[3] TCP: connexion proxy 192.168.137.1:8080...", C_DIAG_WARN);

        struct netconn *conn = netconn_new(NETCONN_TCP);
        if (!conn) {
            g_owm_diag_err = -4;
            diag_print("[3] TCP: pas de socket libre", C_DIAG_ERR);
        } else {
            netconn_set_recvtimeout(conn, 5000);
            err_t e = netconn_connect(conn, &srv, OWM_PROXY_PORT);
            if (e == ERR_OK) {
                diag_print("[3] TCP proxy:8080 OK", C_DIAG_OK);

                /* ── ETAPE 4 : HTTP ── */
                g_owm_diag_stage = 5u;
                const char *req =
                    "GET /data/2.5/weather?q=Paris&appid=test HTTP/1.0\r\n"
                    "Host: api.openweathermap.org\r\n"
                    "Connection: close\r\n\r\n";
                e = netconn_write(conn, req, strlen(req), NETCONN_COPY);
                if (e != ERR_OK) {
                    g_owm_diag_err = (int32_t)e;
                    diag_print("[4] HTTP write: ERREUR", C_DIAG_ERR);
                } else {
                    struct netbuf *nbuf = NULL;
                    e = netconn_recv(conn, &nbuf);
                    if (e == ERR_OK && nbuf) {
                        void *data; u16_t len;
                        netbuf_data(nbuf, &data, &len);
                        char resp[65] = {0};
                        uint16_t cp = (len < 64u) ? len : 64u;
                        memcpy(resp, data, cp);
                        char *nl = strchr(resp, '\r');
                        if (nl) *nl = '\0';
                        snprintf(txt, sizeof(txt), "[4] %s", resp);
                        if (strstr(resp, "200")) {
                            g_owm_diag_err = 200;
                            diag_print(txt, C_DIAG_OK);
                        } else if (strstr(resp, "401")) {
                            g_owm_diag_err = 401;
                            diag_print(txt, C_DIAG_WARN);
                        } else {
                            g_owm_diag_err = -5;
                            diag_print(txt, C_DIAG_WARN);
                        }
                        netbuf_delete(nbuf);
                    } else {
                        g_owm_diag_err = -6;
                        diag_print("[4] HTTP: timeout (pas de reponse)", C_DIAG_ERR);
                    }
                }
            } else {
                g_owm_diag_err = (int32_t)e;
                snprintf(txt, sizeof(txt), "[3] TCP ECHEC err=%d (proxy pas lance?)", (int)e);
                diag_print(txt, C_DIAG_ERR);
            }
            netconn_close(conn);
            netconn_delete(conn);
        }
    }

end:
    g_owm_diag_stage = 6u;
    diag_print(">> Diag termine. Reprise dans 5s...", C_DIAG_INFO);
    osDelay(5000);
    g_diag_running = 0;
}


void TaskMeteo_fn(void const *argument)
{
    g_owm_diag_stage = 1u;
    g_owm_diag_err = 0;
    diag_uart("TaskMeteo demarree");

    /*
     * Attente initiale : laisse le temps a TaskHeartbeat d'appeler MX_LWIP_Init().
     */
    {
        char tmp[64];
        for (int w = 0; w < 4; w++) {
            snprintf(tmp, sizeof(tmp), "TaskMeteo: attente LwIP... %d/4", w + 1);
            diag_uart(tmp);
            osDelay(500);
        }
    }

    g_owm_diag_stage = 2u;


    /* ── DIAGNOSTIC RESEAU (s'affiche sur l'écran pendant ~30 s) ── */
    Net_Diagnose();

    /* Construit le chemin de la requête une seule fois */
    char path[256];
    snprintf(path, sizeof(path),
             "/data/2.5/forecast?q=%s&appid=%s&units=metric&cnt=%d",
             OWM_CITY, OWM_API_KEY, OWM_FORECAST_CNT);

    for (;;) {
        /* ── Récupère et parse la réponse HTTP ── */
        g_owm_diag_stage = 7u;

        /* Trace UART permanente pour suivi sans terminal qui défile */
        {
            char hb[80];
            snprintf(hb, sizeof(hb),
                     "[METEO] stage=%u err=%ld valid=%u – tentative requete OWM\r\n",
                     (unsigned)g_owm_diag_stage, (long)g_owm_diag_err,
                     (unsigned)g_owm_data.valid);
            HAL_UART_Transmit(&huart1, (uint8_t *)hb, (uint16_t)strlen(hb), 200);
        }

        char *json = http_get_owm(path);
        if (json) {
            parse_forecast(json);
            if (g_owm_data.valid) {
                g_owm_diag_stage = 8u;
                if (g_owm_diag_err <= 0) g_owm_diag_err = 200;
                diag_uart("OWM: forecast OK - donnees valides");
            } else {
                g_owm_diag_stage = 9u;
                g_owm_diag_err = -7;
                diag_uart("OWM: reponse recue mais JSON invalide");
            }
        } else {
            g_owm_diag_stage = 7u;
            g_owm_diag_err = -8;
            diag_uart("OWM: pas de reponse HTTP ");
        }

        /* Trace finale de l'etat */
        {
            char hb[80];
            snprintf(hb, sizeof(hb),
                     "[METEO] resultat: stage=%u err=%ld valid=%u. Prochaine req dans %lus\r\n",
                     (unsigned)g_owm_diag_stage, (long)g_owm_diag_err,
                     (unsigned)g_owm_data.valid,
                     (unsigned long)(OWM_REFRESH_MS / 1000UL));
            HAL_UART_Transmit(&huart1, (uint8_t *)hb, (uint16_t)strlen(hb), 200);
        }

        /* Si erreur réseau : on conserve les dernières données affichées
           (g_owm_data.valid reste à 1 si des données ont déjà été reçues). */

        /* ── Attend avant le prochain rafraîchissement ── */
        osDelay(OWM_REFRESH_MS);
    }
}
