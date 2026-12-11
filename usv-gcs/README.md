# 🚤 USV Autonomous Navigation & Ground Control Station (ROS 2 Jazzy + ArduPilot)

[![ROS 2](https://shields.io)](https://ros.org)
[![ArduPilot](https://shields.io)](https://ardupilot.org)
[![Platform](https://shields.io)](https://raspberrypi.com)
[![License](https://shields.io)](https://opensource.org)

Architecture logicielle et matérielle complète pour le pilotage, la sécurité et la supervision temps réel d'un **robot mobile aquatique autonome de surface (USV — *Unmanned Surface Vehicle*)** à propulsion différentielle (2 propulseurs brushless sans gouvernail).

---

## 📋 Table des matières
1. [Architecture du Système](#-architecture-du-système)
2. [Fonctionnalités Clés](#-fonctionnalités-clés)
3. [Câblage & Paramètres ArduRover](#-câblage--paramètres-ardurover)
4. [Installation & Prérequis](#-installation--prérequis)
5. [Lancement Rapide (Simulation SITL & Web GCS)](#-lancement-rapide-simulation-sitl--web-gcs)
6. [Structure du Dépôt](#-structure-du-dépôt)
7. [Sécurité & Failsafes](#-sécurité--failsafes)

---

## 🏗 Architecture du Système

Le projet repose sur une **architecture découplée** séparant le contrôle bas niveau temps réel (stabilisation, armement, failsafes) de l'intelligence haut niveau et de la supervision :

```text
┌─────────────────────────────┐      WebSocket (9090)      ┌──────────────────────────────┐
│   Station Web (USV GCS)     │ ◄────────────────────────► │    rosbridge_server (ROS 2)  │
│ HTML5 / JS / Leaflet / ROS  │                            └──────────────┬───────────────┘
└─────────────────────────────┘                                           │ /cmd_vel & /mavros/*
                                                                          ▼
┌─────────────────────────────┐     UART 921600 bauds      ┌──────────────────────────────┐
│     Autopilote Pixhawk 6C   │ ◄────────────────────────► │   Raspberry Pi 5 (Ubuntu)    │
│ ArduRover (FRAME_CLASS = 2) │       (MAVLink 2)          │  Package `usv_control`       │
└──────────────┬──────────────┘                            └──────────────────────────────┘
               │ PWM (1100–1900 µs)
               ├──► MAIN OUT 1 : ESC + Propulseur Gauche (`SERVO1_FUNCTION = 73`)
               └──► MAIN OUT 3 : ESC + Propulseur Droit  (`SERVO3_FUNCTION = 74`)
```

---

## ✨ Fonctionnalités Clés

* **Pont de commande sécurisé (`usv_command_bridge.py`) :**
  * Traduction des consignes `geometry_msgs/Twist` (`/cmd_vel`) vers `/mavros/setpoint_raw/local` en repère mobile **`FRAME_BODY_NED`**.
  * **Rampe d'accélération anti-cavitation :** Lissage progressif des vitesses linéaires (`0.4` à `1.2 m/s²`) et angulaires pour préserver les variateurs (ESC) et éviter la cavitation des hélices.
  * **Watchdog embarqué :** Remise à zéro automatique des consignes après `0.5 s` sans réception de commande valide.
* **Station de Contrôle au Sol Web (`usv-gcs`) :**
  * Télémétrie temps réel : état de connexion MAVLink, mode de vol (`MANUAL`, `GUIDED`, `HOLD`, `AUTO`), état d'armement, niveau de batterie (%), cap magnétique et vitesse sol.
  * Carte interactive (Leaflet.js) avec tracé de trajectoire en direct et pose interactive de waypoints GPS au clic.
  * Double pilotage : mode manuel sécurisé (« homme mort » à 10 Hz) et lancement **Mission Auto** en un clic (`GUIDED` → `Arm` → `WP 1` → `AUTO`).
  * Bouton **ARRÊT D'URGENCE** forçant la vitesse à zéro et basculant l'autopilote en mode `HOLD`.
* **Automatisation du démarrage :** Script Bash (`start_usv.sh`) et lanceur bureau Ubuntu orchestrant simultanément le simulateur, ROS 2, MAVROS, `rosbridge` et l'interface web.

---

## 🔌 Câblage & Paramètres ArduRover

### Brochage Matériel (Prototype Réel)
* **Pixhawk 6C `TELEM 2` ↔ Raspberry Pi 5 GPIO :** `TX -> GPIO 15 (RXD)`, `RX -> GPIO 14 (TXD)`, `GND -> GND` (921 600 bauds).
* **Propulseurs :** ESC Gauche sur `MAIN OUT 1`, ESC Droit sur `MAIN OUT 3` *(fil rouge +5V BEC des ESC débranché ; alimentation logique assurée par Power Module PM02 et UBEC 5V/5A dédié au RPi 5)*.

### Paramètres ArduPilot Obligatoires
```text
FRAME_CLASS = 2        # Mode Bateau (Boat)
SERVO1_FUNCTION = 73   # ThrottleLeft (Moteur Gauche)
SERVO3_FUNCTION = 74   # ThrottleRight (Moteur Droit)
SERVO1_TRIM = 1500     # Point mort ESC bidirectionnel (1100 Arrière / 1900 Avant)
SERVO3_TRIM = 1500     # Point mort ESC bidirectionnel (1100 Arrière / 1900 Avant)
SERIAL2_PROTOCOL = 2   # MAVLink 2 sur TELEM 2
SERIAL2_BAUD = 921     # 921 600 bauds
BATT_FS_LOW_ACT = 2    # RTL automatique sur batterie faible
```

---

## 🛠 Installation & Prérequis

* **OS :** Ubuntu 24.04 LTS
* **Middleware :** ROS 2 Jazzy Jalisco (`mavros`, `mavros-extras`, `rosbridge-server`)
* **Simulateur :** ArduPilot SITL (`Rover` / frame `motorboat`)

### 1. Installer les dépendances ROS 2
```bash
sudo apt update
sudo apt install -y ros-jazzy-mavros ros-jazzy-mavros-extras ros-jazzy-rosbridge-server
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh
```

### 2. Compiler le package `usv_control`
```bash
cd ~/ros2_ws
colcon build --packages-select usv_control
source install/setup.bash
```

---

## 🚀 Lancement Rapide (Simulation SITL & Web GCS)

### Option 1 : Démarrage automatique complet (1 commande)
```bash
~/start_usv.sh
```
Ouvre les 4 terminaux (ArduPilot SITL, MAVROS/Bridge, Rosbridge WebSocket, Serveur HTTP) et lance l'interface sur `http://localhost:8080`.

### Option 2 : Déploiement sur matériel réel (Raspberry Pi 5)
```bash
ros2 launch usv_control usv_bringup.launch.py fcu_url:=/dev/ttyAMA0:921600
```

---

## 🎥 Démonstration Vidéo (Mission Autonome Complète)

> *Démonstration accélérée (x8) : lancement de la mission autonome depuis l'interface **USV GCS**, suivi de trajectoire GPS sous **ArduPilot SITL** et décélération contrôlée.*

[▶️ Voir la vidéo de démonstration complète (demo_usv.mp4)](docs/demo_usv.mp4)

### Démonstration Pilotage Manuel Sécurisé (Web GCS)
> *Démonstration accélérée (x10) : commande directionnelle temps réel depuis le navigateur (`±1.5 m/s`), rampe anti-cavitation et manœuvres différentielles.*

[▶️ Voir la vidéo du pilotage manuel (demo_usv_manuel.mp4)](docs/demo_usv_manuel.mp4)

---

## 📸 Aperçu du Système en Fonctionnement

### 1. Station de Contrôle au Sol Web (USV GCS)
![Interface USV GCS](docs/interface_gcs.png)

### 2. Validation de Navigation Autonome par Waypoints (ArduPilot SITL)
![Simulation ArduPilot SITL](docs/simulation_sitl.png)

---

## 📂 Structure du Dépôt

```text
├── ros2_ws/src/usv_control/
│   ├── config/
│   │   ├── usv_params.yaml          # Limites de vitesse, accélérations et timeout
│   │   └── mavros_overrides.yaml    # Configuration repère BODY_NED
│   ├── launch/
│   │   └── usv_bringup.launch.py    # Lancement couplé MAVROS + usv_command_bridge
│   └── usv_control/
│       └── usv_command_bridge.py    # Nœud ROS 2 de contrôle sécurisé
├── usv-gcs/
│   ├── index.html                   # Interface Web Ground Control Station
│   ├── style.css                    # Feuille de style responsive
│   └── app.js                       # Client roslibjs, carte Leaflet & Mission Auto
└── start_usv.sh                     # Script d'orchestration multi-terminaux
```

---

## 🛡 Sécurité & Failsafes
1. **Bornage strict des vitesses :** `linear.x` plafonné à `±1.5 m/s`, `angular.z` plafonné à `±0.8 rad/s`.
2. **Double arrêt d'urgence :** Arrêt logiciel instantané (`HOLD`) depuis l'interface web + reprise en main prioritaire via radiocommande RC matérielle.
3. **Étanchéité :** Caisson électronique testé IP68 avec presse-étoupes résinés et dessiccateur interne.

---
*Développé par **Peko Emmanuel** — Projet de Robotique Mobile Autonome.*
