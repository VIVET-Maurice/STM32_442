# 🌤️ Station Météo Connectée - STM32F746G-DISCO

![Badge C](https://img.shields.io/badge/Language-C-blue.svg)
![Badge Python](https://img.shields.io/badge/Proxy-Python-yellow.svg)
![Badge RTOS](https://img.shields.io/badge/OS-FreeRTOS-orange.svg)
![Badge STM32](https://img.shields.io/badge/Hardware-STM32F746G--DISCO-lightgrey.svg)

## 📋 Description du Projet

Ce projet consiste en la réalisation d'une **station météorologique connectée** utilisant la carte de développement **STM32F746G-Discovery**. Le système récupère des données météorologiques en temps réel (via OpenWeatherMap) grâce à l'implémentation d'une pile réseau (LwIP) et affiche ces informations via une interface graphique interactive sur l'écran LCD tactile de la carte.

En complément, la station acquiert localement des mesures physiques via des capteurs embarqués : température, humidité, pression atmosphérique (BME280) et vitesse du vent (anémomètre YGC-FS-KV-A1).

Le projet est divisé en plusieurs tâches gérées par un système d'exploitation temps réel (**FreeRTOS**), assurant fluidité et robustesse.

## 👥 Auteurs

* **Jules Keil** - *Développement exploitation capteur pour météo actuelle (affichage, RTOS, DMA)*
* **Maurice Vivet** - *Développement exploitation réseau pour prévision météo (réseau, affichage, RTOS, tâche, queue)*

---

## 🏗️ Architecture du Système

### Architecture Matérielle (Hardware)

* **Microcontrôleur** : STM32F746NGHx (Cortex-M7)
* **Écran** : LCD TFT 4.3" 480 × 272 px avec contrôleur tactile capacitif (FT5336)
* **Réseau** : Interface Ethernet RJ45 (physique LAN8742)

#### Capteurs connectés

| Capteur | Grandeur | Interface | Broche | État |
|---|---|---|---|---|
| BME280 | Température / Humidité / Pression | I²C1 | PB8 (SCL), PB9 (SDA) | ✅ Fonctionnel |
| YGC-FS-KV-A1 | Vitesse du vent (4-20 mA) | ADC3_IN8 | PF10 | ✅ Fonctionnel |
| Girouette | Direction du vent (4-20 mA) | ADC1_IN0 | PA0 | ⚠️ Non fonctionnelle |

Le signal 4-20 mA de l'anémomètre est converti en tension par une résistance de shunt de **150 Ω** :
- 4 mA → 0,6 V → 0 m/s
- 20 mA → 3,0 V → 45 m/s (pleine échelle)

Le BME280 est configuré avec SDO relié à VCC (adresse I²C `0x77`), oversampling ×1 sur T/H/P, et filtre IIR ×4.

### Architecture Logicielle (Software)

* **Système d'Exploitation (RTOS)** : FreeRTOS (gestion des tâches réseau, affichage et acquisition).
* **Pile TCP/IP** : LwIP (Lightweight IP) pour la communication Ethernet.
* **Interface Graphique** : BSP (Board Support Package) STM32 pour l'affichage LCD.
* **Passerelle (Proxy)** : Un script Python (`proxy_owm.py`) agissant comme intermédiaire pour simplifier la communication avec l'API REST d'OpenWeatherMap depuis l'embarqué (le STM32 ne supportant pas TLS/HTTPS).

---

## 📁 Structure du Dépôt

* **`/Core/`** : Cœur de l'application (initialisation des périphériques, tâches FreeRTOS).
  * `/Src/main.c` & `/Src/freertos.c` : Points d'entrée de l'application et définition de l'ordonnanceur.
  * `/Src/meteo.c` & `/Inc/meteo.h` : Logique métier de la station météo, requêtes OWM, diagnostic réseau et affichage des prévisions.
* **`/LWIP/`** : Configuration et application réseau TCP/IP.
* **`/Drivers/`** : Pilotes ST (HAL, BSP, CMSIS).
* **`proxy_owm.py`** : Serveur relai Python pour récupérer et formater les requêtes de l'API OpenWeatherMap à destination de la carte STM32.
* **`miniprojet_station_partie_jules_ok3.ioc`** : Fichier de configuration STM32CubeMX.

---

## ⚙️ Architecture FreeRTOS

Cinq tâches indépendantes se partagent le CPU selon les priorités suivantes :

| Tâche | Nom dans le code | Priorité | Pile (mots) | Rôle |
|---|---|---|---|---|
| Supervision | `TaskHeartbeat` | BelowNormal | 256 | Initialise LwIP, fait clignoter LED11 toutes les 500 ms |
| BME280 | `TaskBME280` | Normal | 256 | Lit le capteur I²C toutes les 5 s, publie dans `QueueBME280` |
| Vent | `TaskWind` | Normal | 256 | Lit l'ADC anémomètre toutes les 2 s, publie dans `QueueWind` |
| Affichage | `TaskDisplay` | Normal | 1024 | Rafraîchit l'écran LCD toutes les 500 ms |
| Météo internet | `TaskMeteo` | BelowNormal | 2048 | Diagnostic réseau au démarrage, puis requêtes OWM périodiques |

### Communication inter-tâches

Les données circulent via des **files de messages FreeRTOS** de profondeur 1. L'API `xQueueOverwrite()` garantit que la tâche d'affichage reçoit toujours la mesure la plus récente sans risque de blocage :

```
TaskBME280  ──xQueueOverwrite──►  QueueBME280  ──xQueuePeek──►  TaskDisplay
TaskWind    ──xQueueOverwrite──►  QueueWind    ──xQueuePeek──►  TaskDisplay
TaskMeteo   ──────────────────►  g_owm_data   ─────────────►   TaskDisplay
```

Un **mutex LCD** (`MutexLCDHandle`) protège tous les accès au framebuffer SDRAM, empêchant tout artefact visuel lors d'écritures concurrentes.

---

## 🖥️ Disposition de l'Écran LCD (480 × 272)

```text
y=  0 ┌─────────────────────────────────────────────────────────────┐
      │  Heure numérique     │  Date + n° semaine  │  Horloge analog │
y= 64 ├──────────┬──────────┬─────────────┬──────────┬─────────────┤
      │  TEMP °C │  HUM %   │  PRESS hPa  │  VENT    │  DIRECTION  │
      │  valeur  │  valeur  │   valeur    │  valeur  │  rose vents │
      │ tendance │ tendance │  tendance   │ tendance │  tendance   │
y=160 ├──────────┴──────────┴─────────────┴──────────┴─────────────┤
      │  Si OWM valide : ville + T actuel + prévisions 3 jours     │
      │  Sinon         : étape de diagnostic + code erreur         │
y=272 └─────────────────────────────────────────────────────────────┘
```

5 colonnes de **96 px** chacune (480 / 5). Les indicateurs de tendance (^ HAUSSE / - STABLE / v BAISSE) sont calculés sur les 6 derniers points archivés, avec des seuils différenciés par grandeur (±0,3 °C, ±0,5 %RH, ±0,5 hPa, ±0,5 m/s).

L'horloge analogique est mise à jour à chaque seconde sans effacer l'écran : les anciennes aiguilles sont redessinées en couleur de fond, le cadran est restauré, puis les nouvelles aiguilles sont tracées.

---

## 🌐 Météo Internet (OpenWeatherMap)

### Principe

La tâche `TaskMeteo` interroge l'endpoint `/data/2.5/forecast` via le **proxy Python local**, qui relaie la requête vers `api.openweathermap.org`. Le STM32 ne gérant pas TLS, toutes les connexions passent en HTTP/1.0 sur le port configuré.

### Paramètres à configurer dans `meteo.h`

```c
#define OWM_API_KEY       "votre_cle_api"          /* Clé OWM gratuite      */
#define OWM_CITY          "Paris"                   /* Ville souhaitée       */
#define OWM_HOST          "api.openweathermap.org"
#define OWM_PROXY_PORT    8080                      /* Port du proxy local   */
#define OWM_REFRESH_MS    600000                    /* Rafraîchissement 10 min */
#define OWM_FORECAST_CNT  24                        /* Créneaux 3h récupérés */
```

### Données affichées

Quand `g_owm_data.valid == 1`, la zone basse (y = 162..272) affiche :
- Température actuelle et ressenti, humidité, description météo
- Prévisions des **3 prochains jours** : date, icône dessinée en pixels, températures min/max, description

Les icônes météo (soleil, nuages, pluie, orage, neige, brume) sont dessinées directement avec les primitives BSP_LCD sur 24 × 20 px.

---

## 🔧 Diagnostic Réseau

Au démarrage, `TaskMeteo` exécute un diagnostic séquentiel en 4 étapes, visible sur l'écran LCD et sur le port **UART1 (ST-Link VCP)** :

*   **Étape 1 — Lien physique :** vérifie que `netif_list` est initialisé et que le lien Ethernet est `UP`.
*   **Étape 2 — Adresse IP :** attend l'attribution DHCP jusqu'à 20 secondes, affiche l'IP et la passerelle obtenues.
*   **Étape 3 — Connexion TCP :** tente une connexion TCP au proxy local sur `192.168.137.1:OWM_PROXY_PORT`.
*   **Étape 4 — Requête HTTP :** envoie une requête de test et vérifie le code HTTP retourné (200 = OK, 401 = clé API invalide).

### Traces UART (115200 bauds, COM16)

| Préfixe | Contenu |
|---|---|
| `[BOOT]` | Démarrage système, création des tâches FreeRTOS |
| `[DIAG]` | Étapes du diagnostic réseau |
| `[METEO]` | Résultat de chaque requête OWM (étape, code erreur, validité) |

---

## 🚀 Instructions d'Installation et d'Utilisation

### 1. Prérequis

* **STM32CubeIDE** (v1.19.0 ou supérieur recommandé)
* **Python 3.x** installé sur l'ordinateur hôte
* Une connexion Ethernet filaire reliant la carte au même réseau que l'ordinateur

### 2. Démarrage du Serveur Proxy

Pour que la carte puisse récupérer les prévisions météo, le proxy Python doit tourner sur votre machine :

```bash
# Dans le dossier racine du projet
python proxy_owm.py
```

Le proxy écoute sur le port défini par `OWM_PROXY_PORT` dans `meteo.h` (par défaut 8080). Vérifier que l'adresse IP de la machine hôte correspond bien à `192.168.137.1` (partage de connexion Windows), ou adapter la valeur dans `meteo.h`.

### 3. Configuration de la Clé API

Renseigner la clé API OpenWeatherMap dans `meteo.h` :

```c
#define OWM_API_KEY  "votre_cle_ici"
```

Une clé gratuite est disponible sur [openweathermap.org](https://openweathermap.org/api). Si la clé est absente, le diagnostic affiche le code `-9` et un message d'aide sur l'écran.

### 4. Compilation et Flashage

Ouvrir le projet dans STM32CubeIDE, compiler en **Release**, puis flasher via ST-Link. La LED11 clignote toutes les 500 ms dès que le scheduler FreeRTOS est actif. Le diagnostic réseau s'affiche automatiquement dans la zone basse de l'écran au démarrage.

---

## ⚠️ Limitations Actuelles et Évolutions Possibles

*   **Incompatibilité de la girouette :** faute de documentation et d'informations sur les branchements, et malgré l'utilisation du bus, la girouette n'a pas pu être intégrée à la station.
*   **Proxy HTTP obligatoire :** La contrainte TLS impose l'usage d'un proxy local. Ce proxy doit être lancé manuellement avant la mise sous tension de la carte.
*   **Adresse IP proxy codée en dur :** `192.168.137.1` correspond au partage de connexion Windows et doit être adaptée selon l'environnement réseau.
*   **Absence de DHCP côté STM32 :** La carte utilise une adresse IP statique, ce qui peut provoquer un conflit si une autre machine du réseau utilise la même adresse.
*   **Évolutions possibles :** rendre la girouette fonctionnelle, intégrer un client DHCP, archivage des séries temporelles sur carte SD, affichage des graphes historiques locaux en l'absence de connexion internet.

---

## 📚 Références

*   [Datasheet BME280 – Bosch BST-BME280-DS002](https://www.bosch-sensortec.com/products/environmental-sensors/humidity-sensors-bme280/)
*   [Datasheet YGC-FS-KV-A1](https://www.ygtech.com.cn)
*   [API OpenWeatherMap – Forecast 5 days](https://openweathermap.org/forecast5)
*   [STM32F746G-Discovery – STMicroelectronics](https://www.st.com/en/evaluation-tools/32f746gdiscovery.html)
*   [LwIP – Lightweight IP stack](https://savannah.nongnu.org/projects/lwip/)
*   [FreeRTOS – Real Time Engineers Ltd.](https://www.freertos.org)
