# 🌤️ Station Météo Connectée - STM32F746G-DISCO

![Badge C](https://img.shields.io/badge/Language-C-blue.svg)
![Badge Python](https://img.shields.io/badge/Proxy-Python-yellow.svg)
![Badge RTOS](https://img.shields.io/badge/OS-FreeRTOS-orange.svg)
![Badge STM32](https://img.shields.io/badge/Hardware-STM32F746G--DISCO-lightgrey.svg)

##  Description du Projet
Ce projet consiste en la réalisation d'une **station météorologique connectée** utilisant la carte de développement **STM32F746G-Discovery**. Le système récupère des données météorologiques en temps réel (via OpenWeatherMap) grâce à l'implémentation d'une pile réseau (LwIP) et affiche ces informations via une interface graphique interactive sur l'écran LCD tactile de la carte.

Le projet est divisé en plusieurs tâches gérées par un système d'exploitation temps réel (**FreeRTOS**), assurant fluidité et robustesse.

##  Auteurs
* **Jules Keil** - *Développement exploitation capteur pour météo actuelle (affichage, RTOS, DMA)*
* **Maurice Vivet ** - *Développement exploitation réseau pour prévision météo (réseau, affichage, RTOS, tache, queue)*

---

##  Architecture du Système

### Architecture Matérielle (Hardware)
* **Microcontrôleur** : STM32F746NGHx (Cortex-M7)
* **Écran** : LCD TFT 4.3" avec contrôleur tactile capacitif (FT5336)
* **Réseau** : Interface Ethernet RJ45 (physique LAN8742)

### Architecture Logicielle (Software)
* **Système d'Exploitation (RTOS)** : FreeRTOS (Gestion des tâches réseau, affichage et acquisition).
* **Pile TCP/IP** : LwIP (Lightweight IP) pour la communication Ethernet.
* **Interface Graphique** : BSP (Board Support Package) STM32 pour l'affichage LCD .
* **Passerelle (Proxy)** : Un script Python (`proxy_owm.py`) agissant comme intermédiaire pour simplifier la communication avec l'API REST d'OpenWeatherMap depuis l'embarqué.

---

##  Structure du Dépôt

* **`/Core/`** : Cœur de l'application (initialisation des périphériques, tâches FreeRTOS).
  * `/Src/main.c` & `/Src/freertos.c` : Points d'entrée de l'application et définition de l'ordonnanceur.
  * `/Src/meteo.c` : Logique métier de la station météo et traitement des données.
* **`/LWIP/`** : Configuration et application réseau TCP/IP.
* **`/Drivers/`** : Pilotes ST (HAL, BSP, CMSIS).
* **`proxy_owm.py`** : Serveur relai Python pour récupérer et formater les requêtes de l'API OpenWeatherMap à destination de la carte STM32.
* **`miniprojet_station_partie_jules_ok3.ioc`** : Fichier de configuration STM32CubeMX.

---

##  Instructions d'Installation et d'Utilisation

### 1. Prérequis
* **STM32CubeIDE** (v1.19.0 ou supérieur recommandé)
* **Python 3.x** installé sur l'ordinateur hôte.
* Une connexion Ethernet filaire reliant la carte au même réseau que l'ordinateur.

### 2. Démarrage du Serveur Proxy
Pour que la carte puisse récupérer les paramètres météo, le proxy Python doit tourner sur votre machine :
```bash
# Dans le dossier racine du projet
python proxy_owm.py
