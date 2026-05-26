# Station Météo Connectée (FreeRTOS & UDP)

## Description du projet

L'objectif de ce projet est de mettre en œuvre une station météo embarquée sur carte **STM32F746G-Discovery**. Le système repose sur deux cartes interconnectées via Ethernet : la première acquiert les données des capteurs et les transmet par UDP, la seconde les reçoit et les affiche sur son écran LCD.

Les grandeurs mesurées sont la température, l'humidité et la pression atmosphérique (capteur BME280), ainsi que la vitesse et la direction du vent (anémomètre YGC-FS-KV-A1 à sortie 4-20 mA et girouette Modbus RTU sur bus RS485).

## Architecture matérielle

Le système est constitué de deux cartes **STM32F746G-Discovery** reliées au même réseau local.

### Carte émettrice (capteurs)

| Capteur | Interface | Broche |
|---|---|---|
| BME280 (T / H / P) | I²C1 | PB8 (SCL), PB9 (SDA) |
| Anémomètre YGC-FS-KV-A1 (4-20 mA) | ADC3_IN8 | PF10 |
| Girouette (RS485 / Modbus RTU) | USART6 | RE/DE sur LED15 |

Le signal 4-20 mA de l'anémomètre est converti en tension par une résistance de shunt de 150 Ω :
- 4 mA → 0,6 V → 0 m/s
- 20 mA → 3,0 V → pleine échelle

### Carte réceptrice (affichage)

Reçoit les trames UDP et affiche les données sur l'écran LCD 480 × 272 pixels intégré à la Discovery.

## Architecture FreeRTOS

L'intégration d'un système d'exploitation temps réel (RTOS) a permis de découpler l'acquisition des capteurs, la communication réseau et l'affichage en plusieurs tâches indépendantes.

### Carte émettrice

*   **Tâche Capteurs (`TaskSensors`) :** Lit le BME280 via I²C et l'anémomètre via ADC toutes les 2 secondes. Interroge la girouette par trame Modbus RTU sur le bus RS485. Place le résultat dans une file d'attente (`QueueSensorsToNet`).
*   **Tâche Réseau (`TaskNetwork`) :** Récupère la dernière mesure disponible dans la file et l'envoie par datagramme UDP au format JSON vers l'adresse IP de la carte réceptrice.
*   **Tâche Supervision (`TaskHeartbeat`) :** Fait clignoter la LED11 toutes les 500 ms comme témoin de vivacité du scheduler.

### Carte réceptrice

*   **Tâche Affichage (`TaskDisplay`) :** Ouvre un socket UDP en écoute sur le port 5000. À chaque trame reçue, parse le JSON, met à jour l'historique circulaire et rafraîchit l'écran toutes les 500 ms. Calcule les tendances (hausse / stable / baisse) sur les derniers points archivés.
*   **Tâche Supervision (`TaskHeartbeat`) :** Même rôle que côté émetteur.

## Format des trames réseau

La communication repose sur des datagrammes UDP au format JSON, envoyés toutes les 2 secondes :

```json
{"T":23.4,"H":65.1,"P":1013.2,"W":12.5}
```

| Champ | Grandeur | Unité |
|---|---|---|
| `T` | Température | °C |
| `H` | Humidité relative | % RH |
| `P` | Pression atmosphérique | hPa |
| `W` | Vitesse du vent | m/s |

## Disposition de l'écran LCD (480 × 272)

```text
y=  0 ┌─────────────────────────────────────────────────────────────┐
      │  Heure numérique  │  Date + jour  │  Horloge analogique     │
y= 64 ├──────────┬──────────┬─────────────┬──────────┬─────────────┤
      │  TEMP °C │  HUM %   │  PRESS hPa  │  VENT    │  DIRECTION  │
      │  valeur  │  valeur  │   valeur    │  valeur  │  rose vents │
      │ tendance │ tendance │  tendance   │ tendance │  tendance   │
y=160 ├──────────┴──────────┴─────────────┴──────────┴─────────────┤
      │   Graphe T  │  Graphe H  │  Graphe P  │  Graphe Vent       │
y=272 └─────────────────────────────────────────────────────────────┘
```

5 colonnes de 96 px chacune (480 / 5). La zone basse affiche l'historique des 48 derniers points (environ 4 minutes).

## Chaîne de traitement du signal anémomètre

```mermaid
flowchart LR
  A[Anémomètre YGC-FS-KV-A1<br/>4-20 mA] --> B[Shunt 150 Ω<br/>0.6 – 3.0 V]
  B --> C[ADC3 12 bits<br/>STM32F746]
  C --> D[Linéarisation<br/>0 – 45 m/s]
  D --> E[File QueueSensorsToNet]
  E --> F[Trame UDP JSON]
```

## Protocole Modbus RTU (girouette)

La girouette communique sur bus RS485 half-duplex avec le protocole Modbus RTU (Function Code 03). La tâche `TaskWind` émet une requête de lecture toutes les 2 secondes et reçoit la direction en dixièmes de degré :

```text
Requête  : [ID] [03] [00 00] [00 01] [CRC_L][CRC_H]
Réponse  : [ID] [03] [02] [DIR_H][DIR_L] [CRC_L][CRC_H]
Direction: raw / 10.0  →  0.0° à 360.0°
```

Le CRC-16 Modbus (polynôme 0xA001, init 0xFFFF) est recalculé dynamiquement avant chaque envoi.

## Limitations actuelles et évolutions possibles

*   **Adresse IP distante codée en dur :** L'adresse IP de la carte réceptrice est définie à la compilation dans `RECEIVER_IP`. Elle doit être adaptée manuellement à chaque déploiement.
*   **Absence de DHCP :** Les deux cartes utilisent des adresses IP statiques, ce qui présente un risque de conflit sur le réseau local si une autre machine utilise la même adresse.
*   **Adresse Modbus de la girouette :** En l'absence de connaissance préalable de l'adresse Modbus, la tâche scanne les IDs 1 à 3 en séquence. Cette approche est acceptable en mise en service mais devrait être remplacée par un ID fixé et mémorisé en Flash en production.
*   **Direction du vent sans archivage Ethernet :** La direction est mesurée localement sur la carte émettrice mais n'est pas encore intégrée à la trame JSON envoyée à la carte réceptrice.
*   **Évolutions possibles :** intégrer un client DHCP, ajouter la direction du vent dans la trame réseau, implémenter un archivage sur carte SD des séries temporelles.

## Références

*   [Datasheet BME280 – Bosch BST-BME280-DS002](https://www.bosch-sensortec.com/products/environmental-sensors/humidity-sensors-bme280/)
*   [Datasheet YGC-FS-KV-A1](https://www.ygtech.com.cn)
*   [STM32F746G-Discovery – STMicroelectronics](https://www.st.com/en/evaluation-tools/32f746gdiscovery.html)
*   [LwIP – Lightweight IP stack](https://savannah.nongnu.org/projects/lwip/)
*   [FreeRTOS – Real Time Engineers Ltd.](https://www.freertos.org)
