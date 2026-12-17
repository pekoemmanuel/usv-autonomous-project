<div align="center">

# 🚤 USV Autonomous Project

**Robot mobile aquatique autonome de surface (USV) — ROS 2 Jazzy · Gazebo Harmonic · Station sol Web**
**Autonomous Unmanned Surface Vehicle — ROS 2 Jazzy · Gazebo Harmonic · Web Ground Control Station**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58113)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-E95420?logo=ubuntu&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)
![Nav2](https://img.shields.io/badge/Nav2-navigation-4c8bf5)
![SLAM](https://img.shields.io/badge/SLAM-slam__toolbox-2ea44f)
![MAVROS](https://img.shields.io/badge/MAVROS-ArduPilot%20Rover-0b6bcb)
![Web](https://img.shields.io/badge/GCS-Leaflet%20%2B%20rosbridge-199900?logo=leaflet&logoColor=white)
![License](https://img.shields.io/badge/License-Apache--2.0-blue)

[🇫🇷 Français](#fr) · [🇬🇧 English](#en)

</div>

---

<a id="fr"></a>

# 🇫🇷 Français

## Présentation

Ce dépôt regroupe un **USV à propulsion différentielle** (2 propulseurs arrière, sans gouvernail) et son environnement complet de développement :

- **`usv_control/`** — package ROS 2 (`ament_python`) : pilote automatique simulé, capteurs, évitement d'obstacles, SLAM, Nav2, pont de commande MAVROS pour le bateau réel.
- **`usv-gcs/`** — station sol Web (HTML/JS) : carte, caméra, pilotage manuel, missions, télémétrie, contrôle de la simulation.

Le projet se développe **sans GPU dédié** (testé sur un portable avec GPU Intel intégré) : le LiDAR 360° et les ultrasons sont simulés sur CPU.

La cible matérielle est un **Pixhawk 6C** (ArduRover, mode *Boat*) piloté par un **Raspberry Pi 5** via MAVROS. Principe de sécurité : *l'autopilote garde l'armement, les modes et les failsafes ; ROS 2 ne fournit que des consignes.* Le câblage et les paramètres ArduRover sont décrits dans [`usv-gcs/README.md`](usv-gcs/README.md).

## ✨ Fonctionnalités clés

| | |
|---|---|
| **Capteurs synthétiques sur CPU** | LiDAR 360° (`/lidar/scan`) et 3 ultrasons (`/ultrasonic/{left,center,right}/scan`) simulés par **lancer de rayons 2D** (`synthetic_sensors.py`, `raycast.py`) à partir de `/odom` et des obstacles du monde. Option `sensors:=gazebo` pour utiliser les capteurs `gpu_lidar` de Gazebo (exige `ogre2`). |
| **Obstacles ajoutés en direct** | Les objets **insérés, déplacés ou supprimés à la souris dans Gazebo** sont lus dans la scène (`scene_watcher.py` / `scene_obstacles.py`, service `/world/aquatic_obstacles/scene/info`) et détectés sans modifier le `.sdf` ni redémarrer. |
| **Pilote automatique simulé** | `gazebo_fcu_bridge.py` imite ArduRover : modes `HOLD` / `GUIDED` / `AUTO`, armement, mission (services `/mavros/mission/*`), télémétrie MAVROS, **un seul propriétaire de `/usv/cmd_vel`** — `HOLD` ou désarmement coupent les moteurs immédiatement. |
| **Évitement réactif (`AUTO`)** | À partir du `/scan` fusionné des 3 ultrasons : ralentissement progressif, arrêt, virage du côté dégagé puis dépassement (`navigation.py`), avec rampes d'accélération anti-cavitation (`motion.py`). |
| **Missions depuis RViz2** | **2D Goal Pose** (`/goal_pose`) lance une mission `AUTO` vers le point ; **Publish Point** (`/clicked_point`) ajoute des waypoints. La mission est sauvegardée en JSON ; la route prévue (`/usv_mission_plan`) et la cible suivante (`/usv_next_target`) sont publiées pour RViz2. |
| **Mode hybride temps réel / temps virtuel accéléré** | Depuis l'interface web : **temps réel** (physique Gazebo, odométrie, évitement) ou **simulation virtuelle accélérée** (×1, ×5, ×10, ×60, ×360) où la position est intégrée directement vers les waypoints pour parcourir de longues distances (boutons villes : Douala, Yaoundé, Garoua, Maroua, Bamenda, Buéa). Commande via le topic `/simulation/control`. En mode virtuel, le déplacement est cinématique : pas de physique ni d'évitement d'obstacles. |
| **SLAM** | `slam_toolbox` sur le LiDAR 360° (`/map`, TF `map → odom`), argument `slam:=true`. |
| **Navigation Nav2** | Lancement dédié `nav2_usv.launch.py` (+ `config/nav2_params.yaml`). |
| **RViz2 préconfiguré** | `config/usv_auto.rviz` : carte SLAM, balayage LiDAR 360°, TF, bateau (`/usv_marker`), trajet parcouru (`/usv_path`), route prévue, cible suivante. `config/usv_slam.rviz` : vue SLAM seule. |
| **Station sol Web** | Télémétrie (état MAVLink, armement/mode, batterie, cap, vitesse), carte Leaflet avec trajectoire et pose de waypoints au clic, flux caméra MJPEG, pilotage manuel « homme mort », **Mission AUTO** en un clic, **arrêt d'urgence** (`HOLD`), distance minimale des ultrasons, points LiDAR, sonar bathymétrique, panneau de simulation virtuelle. **Fonctionne hors ligne** (Leaflet et roslib dans `usv-gcs/vendor/`). |
| **Bathymétrie** | `bathymetric_sonar_sim.py` et `bathymetry_mapper.py` : profondeur simulée et points cartographiés. |
| **Chemin matériel réel** | `usv_command_bridge.py` : `/cmd_vel` → MAVROS avec rampe d'accélération, watchdog et vérification du mode `GUIDED` ; `usv_bringup.launch.py` lance MAVROS, l'EKF (`robot_localization`), Nav2 et la bathymétrie. |

## 🏗️ Architecture

```
┌──────────────────────── Gazebo Harmonic — aquatic_obstacles.sdf ────────────────────────┐
│  bateau usv_boat · bouées · caisse · objets insérés à la souris                         │
└────────┬───────────────────────────▲──────────────────────────────────┬─────────────────┘
      /odom, /camera, /clock    /usv/cmd_vel                  scene/info (géométrie réelle)
         │                           │                                   │
 ┌───────▼────────┐        ┌─────────┴───────────┐              ┌────────▼──────────┐
 │ ros_gz_bridge  │        │ gazebo_fcu_bridge   │◄── /scan ─┐  │ synthetic_sensors │
 └────────────────┘        │ (autopilote simulé) │           │  │  + raycast (CPU)  │
                           │ HOLD · GUIDED · AUTO│   ┌───────┴──┴───┐ /ultrasonic/*  │
 ┌────────────────┐        │ mode virtuel ×N     │   │ultrasonic_to_│◄───────────────┤
 │ odom_tf_relay  │        └──▲──────────────▲───┘   │laserscan     │                │
 │ TF · /usv_path │      /cmd_vel      /mavros/*     └──────────────┘          /lidar/scan
 └───────┬────────┘           │              │                                      │
         │ TF           ┌─────┴─────┐  ┌─────┴──────┐                                │
         └───► slam_toolbox ──► /map │ usv-gcs    │◄── rosbridge (9090)             │
                   │              └──┤ (Web 8080) │                                 │
                   ▼                 └────────────┘                                 │
                 RViz2  (usv_auto.rviz) ◄───────────────────────────────────────────┘
```

**Chaîne de commande (un seul propriétaire de `/usv/cmd_vel`)** :
`usv-gcs` / téléopération → `/cmd_vel` → **`gazebo_fcu_bridge`** (arbitrage par mode, bornes, rampes) → `/usv/cmd_vel` → Gazebo.

### Arborescence

```
usv-autonomous-project/
├── usv_control/                        # package ROS 2 (ament_python)
│   ├── usv_control/
│   │   ├── gazebo_fcu_bridge.py              autopilote simulé, missions, mode virtuel
│   │   ├── synthetic_sensors.py              LiDAR 360° + ultrasons (CPU)
│   │   ├── raycast.py · scan_fusion.py       lancer de rayons, fusion des ultrasons
│   │   ├── scene_watcher.py · scene_obstacles.py   synchronisation avec la scène Gazebo
│   │   ├── ultrasonic_to_laserscan.py        3 ultrasons → /scan, /obstacle/status
│   │   ├── odom_tf_relay.py                  TF odom→base_link, /usv_marker, /usv_path
│   │   ├── navigation.py · motion.py         suivi de waypoint, évitement, rampes (logique pure)
│   │   ├── send_test_mission.py              mission de test anticollision
│   │   ├── usv_command_bridge.py             /cmd_vel → MAVROS (bateau réel)
│   │   ├── odom_cov_fix.py                   covariances d'odométrie pour l'EKF
│   │   └── bathymetric_sonar_sim.py · bathymetry_mapper.py
│   ├── launch/    sim_gazebo_aquatic · usv_bringup · nav2_usv · ekf_localization
│   ├── config/    nav2_params · slam_params · ekf · usv_params · mavros_overrides · *.rviz
│   ├── worlds/    aquatic_obstacles.sdf
│   └── test/      tests pytest
└── usv-gcs/                            # station sol Web
    ├── index.html · app.js · style.css
    ├── vendor/    Leaflet + roslib (hors ligne)
    └── docs/      captures d'écran
```

## 🚀 Démarrage rapide

### Prérequis

Ubuntu 24.04, **ROS 2 Jazzy**, **Gazebo Harmonic**.

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-rosbridge-server ros-jazzy-web-video-server \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-rviz2 ros-jazzy-tf2-ros ros-jazzy-robot-localization \
  ros-jazzy-mavros ros-jazzy-mavros-extras \
  python3-pytest python3-colcon-common-extensions

# Recommandé : détection < 1 s des objets ajoutés à la souris dans Gazebo
sudo apt install -y python3-gz-transport13 python3-gz-msgs10
```

> Sans ces deux paquets Python, le projet bascule sur la commande `gz service` (détection en 1 à 2 s, plus gourmande en CPU).

### Installation

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/pekoemmanuel/usv-autonomous-project.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select usv_control --symlink-install
source install/setup.bash
```

### Lancer la simulation

```bash
ros2 launch usv_control sim_gazebo_aquatic.launch.py \
  slam:=true \
  gcs_dir:=$HOME/ros2_ws/src/usv-autonomous-project/usv-gcs
```

Ouvrir **http://localhost:8080** (station sol, rosbridge sur `ws://localhost:9090`, caméra sur `:8081`).

| Argument | Défaut | Rôle |
|---|---|---|
| `sensors` | `synthetic` | `synthetic` (CPU, sans GPU) ou `gazebo` (`gpu_lidar`, exige `ogre2`) |
| `slam` | `false` | lance `slam_toolbox` sur `/lidar/scan` |
| `auto_arm` | `false` | démarre armé (tests sans interface web) |
| `use_sim_time` | `true` | horloge de simulation (`/clock`) pour tous les nœuds |
| `serve_gcs` / `gcs_dir` | `true` / `~/usv-gcs` | sert la station sol (port `web_port`, défaut `8080`) |
| `world` / `render_engine` | monde du package / `ogre2` | monde SDF et moteur de rendu |

RViz2 se lance séparément, **toujours en temps simulé** :

```bash
rviz2 -d ~/ros2_ws/src/usv-autonomous-project/usv_control/config/usv_auto.rviz \
  --ros-args -p use_sim_time:=true
```

Nav2 (optionnel) :

```bash
ros2 launch usv_control nav2_usv.launch.py use_sim_time:=true start_scan_fusion:=false
```

### Missions et évitement d'obstacles

- **Station sol** : cliquer des waypoints sur la carte puis **Lancer mission AUTO**.
- **RViz2** : **2D Goal Pose** pour aller en un point ; **Publish Point** pour ajouter des waypoints, puis démarrer avec  
  `ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'AUTO'}"`.
- **Mission de test anticollision** : `ros2 run usv_control send_test_mission`.
- **Obstacles dynamiques** : insérer un cylindre ou une boîte dans Gazebo, à la souris, sur la trajectoire.
- **Simulation accélérée** : panneau « Simulation virtuelle » de l'interface (facteur de temps, **Activer simulation**, boutons villes) ; **Mode Temps Réel** pour revenir à la physique Gazebo.

### Tests

```bash
cd ~/ros2_ws/src/usv-autonomous-project/usv_control
python3 -m pytest test/test_navigation.py test/test_scene_obstacles.py test/test_synthetic_world.py -q
```

### Bateau réel (Pixhawk 6C + Raspberry Pi 5)

```bash
ros2 launch usv_control usv_bringup.launch.py fcu_url:=/dev/ttyAMA0:921600
```

> ⚠️ Ne **jamais** lancer `usv_bringup` en même temps que `sim_gazebo_aquatic` : les deux publient `/mavros/state`.

## 🎥 Présentation Technique (Vidéo)

https://github.com/user-attachments/assets/3c3b0ae7-a88c-4307-8429-38a59ce98b1e


## 📸 Aperçus

| Station sol Web (USV GCS) | Mission par waypoints (ArduPilot SITL) |
|---|---|
| ![Interface USV GCS](usv-gcs/docs/interface_gcs.png) | ![Simulation ArduPilot SITL](usv-gcs/docs/simulation_sitl.png) |

## 🎥 Démonstrations en Simulation (ROS 2 Jazzy + Gazebo + USV GCS)

### 1. Pilotage Manuel, Cartographie SLAM & Évitement d'Obstacles
Validation du contrôle manuel depuis l'interface web **USV GCS**, construction de la carte d'occupation ROS 2 en temps réel et manœuvres d'évitement.

https://github.com/user-attachments/assets/49b68cfd-9ec7-4839-88cb-90aedd84049c

### 2. Navigation Autonome par Waypoints & Suivi de Trajectoire
Exécution d'une mission GPS autonome avec régulation de cap, suivi de waypoints sur carte interactive et télémétrie MAVLink temps réel.

https://github.com/user-attachments/assets/52a83734-1fb1-403e-b0be-2377c34c3e66

### 3. Simulation Longue Distance en Temps Accéléré (Kribi – Douala)
Validation de traversées maritimes longue distance en temps virtuel accéléré (jusqu'à **×360**), avec enregistrement continu de la télémétrie et suivi de mission multi-waypoints.

https://github.com/user-attachments/assets/c7bbfbfb-2d81-48dd-a88e-cd19523a630f

## 👤 Auteur

**Emmanuel PEKO** — Ingénieur Spécialisé en Robotique
GitHub : [@pekoemmanuel](https://github.com/pekoemmanuel) · LinkedIn : [pekoemmanuel](https://www.linkedin.com/in/pekoemmanuel)

## 📄 Licence

Licence **Apache-2.0** (déclarée dans `usv_control/setup.py`).

---

<a id="en"></a>

# 🇬🇧 English

## Overview

This repository contains a **differential-thrust USV** (two stern thrusters, no rudder) and its complete development environment:

- **`usv_control/`** — ROS 2 package (`ament_python`): simulated autopilot, sensors, obstacle avoidance, SLAM, Nav2, and the MAVROS command bridge for the real boat.
- **`usv-gcs/`** — Web ground control station (HTML/JS): map, camera, manual control, missions, telemetry, simulation control.

It is built to run **without a dedicated GPU** (tested on a laptop with an integrated Intel GPU): the 360° LiDAR and the ultrasonics are simulated on the CPU.

The hardware target is a **Pixhawk 6C** (ArduRover, *Boat* mode) driven by a **Raspberry Pi 5** through MAVROS. Safety principle: *the autopilot keeps arming, modes and failsafes; ROS 2 only provides setpoints.* Wiring and ArduRover parameters are documented in [`usv-gcs/README.md`](usv-gcs/README.md).

## ✨ Key features

| | |
|---|---|
| **CPU synthetic sensors** | 360° LiDAR (`/lidar/scan`) and 3 ultrasonics (`/ultrasonic/{left,center,right}/scan`) simulated by **2D ray casting** (`synthetic_sensors.py`, `raycast.py`) from `/odom` and the world obstacles. Use `sensors:=gazebo` for Gazebo's `gpu_lidar` sensors (needs `ogre2`). |
| **Live-added obstacles** | Objects **inserted, moved or deleted with the mouse in Gazebo** are read from the scene (`scene_watcher.py` / `scene_obstacles.py`, `/world/aquatic_obstacles/scene/info` service) and detected without editing the `.sdf` or restarting. |
| **Simulated autopilot** | `gazebo_fcu_bridge.py` mimics ArduRover: `HOLD` / `GUIDED` / `AUTO` modes, arming, missions (`/mavros/mission/*` services), MAVROS telemetry, **a single owner of `/usv/cmd_vel`** — `HOLD` or disarming cut the motors immediately. |
| **Reactive avoidance (`AUTO`)** | From the fused 3-ultrasonic `/scan`: progressive slow-down, stop, turn toward the clear side, then pass the obstacle (`navigation.py`), with anti-cavitation acceleration ramps (`motion.py`). |
| **Missions from RViz2** | **2D Goal Pose** (`/goal_pose`) starts an `AUTO` mission to the point; **Publish Point** (`/clicked_point`) appends waypoints. The mission is saved as JSON; the planned route (`/usv_mission_plan`) and the next target (`/usv_next_target`) are published for RViz2. |
| **Hybrid real-time / accelerated virtual-time mode** | From the web UI: **real time** (Gazebo physics, odometry, avoidance) or **accelerated virtual simulation** (×1, ×5, ×10, ×60, ×360) where the position is integrated straight toward the waypoints to cover long distances (city buttons: Douala, Yaoundé, Garoua, Maroua, Bamenda, Buéa). Controlled through the `/simulation/control` topic. In virtual mode the motion is kinematic: no physics, no obstacle avoidance. |
| **SLAM** | `slam_toolbox` on the 360° LiDAR (`/map`, `map → odom` TF), `slam:=true` argument. |
| **Nav2 navigation** | Dedicated `nav2_usv.launch.py` (+ `config/nav2_params.yaml`). |
| **Preconfigured RViz2** | `config/usv_auto.rviz`: SLAM map, 360° LiDAR sweep, TF, boat (`/usv_marker`), travelled path (`/usv_path`), planned route, next target. `config/usv_slam.rviz`: SLAM-only view. |
| **Web ground station** | Telemetry (MAVLink state, arming/mode, battery, heading, speed), Leaflet map with track and click-to-add waypoints, MJPEG camera feed, hold-to-move manual control, one-click **AUTO mission**, **emergency stop** (`HOLD`), minimum ultrasonic distance, LiDAR points, bathymetric sonar, virtual-simulation panel. **Works offline** (Leaflet and roslib bundled in `usv-gcs/vendor/`). |
| **Bathymetry** | `bathymetric_sonar_sim.py` and `bathymetry_mapper.py`: simulated depth and mapped points. |
| **Real-hardware path** | `usv_command_bridge.py`: `/cmd_vel` → MAVROS with acceleration ramp, watchdog and `GUIDED` mode monitoring; `usv_bringup.launch.py` starts MAVROS, the EKF (`robot_localization`), Nav2 and bathymetry. |

## 🏗️ Architecture

```
┌──────────────────────── Gazebo Harmonic — aquatic_obstacles.sdf ────────────────────────┐
│  usv_boat · buoys · crate · objects inserted with the mouse                             │
└────────┬───────────────────────────▲──────────────────────────────────┬─────────────────┘
      /odom, /camera, /clock    /usv/cmd_vel                  scene/info (real geometry)
         │                           │                                   │
 ┌───────▼────────┐        ┌─────────┴───────────┐              ┌────────▼──────────┐
 │ ros_gz_bridge  │        │ gazebo_fcu_bridge   │◄── /scan ─┐  │ synthetic_sensors │
 └────────────────┘        │ (simulated autopilot)│          │  │  + raycast (CPU)  │
                           │ HOLD · GUIDED · AUTO│   ┌───────┴──┴───┐ /ultrasonic/*  │
 ┌────────────────┐        │ virtual mode ×N     │   │ultrasonic_to_│◄───────────────┤
 │ odom_tf_relay  │        └──▲──────────────▲───┘   │laserscan     │                │
 │ TF · /usv_path │      /cmd_vel      /mavros/*     └──────────────┘          /lidar/scan
 └───────┬────────┘           │              │                                      │
         │ TF           ┌─────┴─────┐  ┌─────┴──────┐                                │
         └───► slam_toolbox ──► /map │ usv-gcs    │◄── rosbridge (9090)             │
                   │              └──┤ (Web 8080) │                                 │
                   ▼                 └────────────┘                                 │
                 RViz2  (usv_auto.rviz) ◄───────────────────────────────────────────┘
```

**Command chain (single owner of `/usv/cmd_vel`)**:
`usv-gcs` / teleop → `/cmd_vel` → **`gazebo_fcu_bridge`** (mode arbitration, limits, ramps) → `/usv/cmd_vel` → Gazebo.

### Repository layout

```
usv-autonomous-project/
├── usv_control/                        # ROS 2 package (ament_python)
│   ├── usv_control/
│   │   ├── gazebo_fcu_bridge.py              simulated autopilot, missions, virtual mode
│   │   ├── synthetic_sensors.py              360° LiDAR + ultrasonics (CPU)
│   │   ├── raycast.py · scan_fusion.py       ray casting, ultrasonic fusion
│   │   ├── scene_watcher.py · scene_obstacles.py   Gazebo scene synchronisation
│   │   ├── ultrasonic_to_laserscan.py        3 ultrasonics → /scan, /obstacle/status
│   │   ├── odom_tf_relay.py                  odom→base_link TF, /usv_marker, /usv_path
│   │   ├── navigation.py · motion.py         waypoint following, avoidance, ramps (pure logic)
│   │   ├── send_test_mission.py              anti-collision test mission
│   │   ├── usv_command_bridge.py             /cmd_vel → MAVROS (real boat)
│   │   ├── odom_cov_fix.py                   odometry covariances for the EKF
│   │   └── bathymetric_sonar_sim.py · bathymetry_mapper.py
│   ├── launch/    sim_gazebo_aquatic · usv_bringup · nav2_usv · ekf_localization
│   ├── config/    nav2_params · slam_params · ekf · usv_params · mavros_overrides · *.rviz
│   ├── worlds/    aquatic_obstacles.sdf
│   └── test/      pytest tests
└── usv-gcs/                            # Web ground station
    ├── index.html · app.js · style.css
    ├── vendor/    Leaflet + roslib (offline)
    └── docs/      screenshots
```

## 🚀 Quick start

### Requirements

Ubuntu 24.04, **ROS 2 Jazzy**, **Gazebo Harmonic**.

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-rosbridge-server ros-jazzy-web-video-server \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-rviz2 ros-jazzy-tf2-ros ros-jazzy-robot-localization \
  ros-jazzy-mavros ros-jazzy-mavros-extras \
  python3-pytest python3-colcon-common-extensions

# Recommended: < 1 s detection of objects added with the mouse in Gazebo
sudo apt install -y python3-gz-transport13 python3-gz-msgs10
```

> Without these two Python packages the project falls back to the `gz service` command (1–2 s detection, heavier on CPU).

### Install

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/pekoemmanuel/usv-autonomous-project.git
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select usv_control --symlink-install
source install/setup.bash
```

### Run the simulation

```bash
ros2 launch usv_control sim_gazebo_aquatic.launch.py \
  slam:=true \
  gcs_dir:=$HOME/ros2_ws/src/usv-autonomous-project/usv-gcs
```

Open **http://localhost:8080** (ground station; rosbridge on `ws://localhost:9090`, camera on `:8081`).

| Argument | Default | Purpose |
|---|---|---|
| `sensors` | `synthetic` | `synthetic` (CPU, no GPU) or `gazebo` (`gpu_lidar`, needs `ogre2`) |
| `slam` | `false` | starts `slam_toolbox` on `/lidar/scan` |
| `auto_arm` | `false` | starts armed (tests without the web UI) |
| `use_sim_time` | `true` | simulation clock (`/clock`) for every node |
| `serve_gcs` / `gcs_dir` | `true` / `~/usv-gcs` | serves the ground station (port `web_port`, default `8080`) |
| `world` / `render_engine` | package world / `ogre2` | SDF world and rendering engine |

RViz2 is started separately, **always on simulation time**:

```bash
rviz2 -d ~/ros2_ws/src/usv-autonomous-project/usv_control/config/usv_auto.rviz \
  --ros-args -p use_sim_time:=true
```

Nav2 (optional):

```bash
ros2 launch usv_control nav2_usv.launch.py use_sim_time:=true start_scan_fusion:=false
```

### Missions and obstacle avoidance

- **Ground station**: click waypoints on the map, then **Start AUTO mission**.
- **RViz2**: **2D Goal Pose** to go to a point; **Publish Point** to append waypoints, then start with  
  `ros2 service call /mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'AUTO'}"`.
- **Anti-collision test mission**: `ros2 run usv_control send_test_mission`.
- **Dynamic obstacles**: insert a cylinder or a box in Gazebo, with the mouse, in the boat's path.
- **Accelerated simulation**: "Simulation virtuelle" panel of the UI (time factor, **Activer simulation**, city buttons); **Mode Temps Réel** returns to Gazebo physics.

### Tests

```bash
cd ~/ros2_ws/src/usv-autonomous-project/usv_control
python3 -m pytest test/test_navigation.py test/test_scene_obstacles.py test/test_synthetic_world.py -q
```

### Real boat (Pixhawk 6C + Raspberry Pi 5)

```bash
ros2 launch usv_control usv_bringup.launch.py fcu_url:=/dev/ttyAMA0:921600
```

> ⚠️ **Never** run `usv_bringup` together with `sim_gazebo_aquatic`: both publish `/mavros/state`.

## 🎥 Technical Presentation (Video)

https://github.com/user-attachments/assets/1890344e-8b05-4abf-a4c1-b8e73d4d3377

## 📸 Screenshots

| Web ground station (USV GCS) | Waypoint mission (ArduPilot SITL) |
|---|---|
| ![USV GCS interface](usv-gcs/docs/interface_gcs.png) | ![ArduPilot SITL simulation](usv-gcs/docs/simulation_sitl.png) |

### 🎥 Simulation Video Demonstrations

#### 1. Manual Control, SLAM Mapping & Obstacle Avoidance

https://github.com/user-attachments/assets/49b68cfd-9ec7-4839-88cb-90aedd84049c

#### 2. Autonomous Waypoint Navigation & Path Tracking

https://github.com/user-attachments/assets/52a83734-1fb1-403e-b0be-2377c34c3e66

### 3. Long-Distance Time-Accelerated Simulation (Kribi – Douala)
Validation of long-distance maritime crossings in accelerated virtual time (up to **360×**), featuring continuous telemetry logging and multi-waypoint mission tracking.

https://github.com/user-attachments/assets/c7bbfbfb-2d81-48dd-a88e-cd19523a630f

## 👤 Author

**Emmanuel PEKO** — Robotics Engineer (Specialised Engineer in Robotics)
GitHub: [@pekoemmanuel](https://github.com/pekoemmanuel) · LinkedIn: [pekoemmanuel](https://www.linkedin.com/in/pekoemmanuel)

## 📄 License

**Apache-2.0** license (declared in `usv_control/setup.py`).
