[Rapport_projet_robot_avec_lidar.pdf](https://github.com/user-attachments/files/35513949/Rapport_projet_robot_avec_lidar.pdf)
# Contrôleur de Navigation TurtleBot3 (ROS Noetic)

Nœud de contrôle en C++ (`controleur_node`) développé sous **ROS Noetic** (Ubuntu 20.04) pour la navigation d'un **TurtleBot3**. Ce projet intègre la gestion dynamique des comportements par service, la navigation asynchrone par serveur d'action (`actionlib`), un asservissement PID en position et en orientation, ainsi qu'un mode de pilotage manuel.

---

## Architecture du package

```text
tb3_projet_lb/
├── action/
│   └── Move.action                       # Définition Goal / Result / Feedback
├── srv/
│   └── set_behavior.srv                  # Définition du service de changement de mode
├── launch/
│   └── run_controleur_and_detector.launch
├── src/
│   └── controleur.cpp                    # Nœud principal (Service, Action Server, PID, Téléop)
├── CMakeLists.txt
└── package.xml
```

---

## Interfaces ROS

### 1. Service `/set_behavior` (`tb3_projet_lb/set_behavior`)
Permet de basculer dynamiquement entre les différents modes de navigation et d'ajuster la vitesse linéaire maximale autorisée :

| Mode | Valeur `mode` (`int8`) | Chaîne `behavior` acceptée | Vitesse max (`max_linear_speed`) |
| :--- | :---: | :--- | :--- |
| **Manuel** | `0` | `"manuel"`, `"MANUEL"` | Pilotage clavier via `/keyboard_input` |
| **Auto Standard** | `1` | `"standard"`, `"auto_standard"` | $0.15\text{ m/s}$ |
| **Auto Turbo** | `2` | `"turbo"`, `"auto_turbo"` | $0.22\text{ m/s}$ |

### 2. Serveur d'Action `/move_action` (`tb3_projet_lb/MoveAction`)
Permet d'envoyer une cible de déplacement de manière asynchrone sans bloquer le nœud appelant, avec gestion de l'annulation (*preemption*) :
- **Goal** : `float32 pos_x` — Position cible sur l'axe $X$ (en mètres).
- **Result** : `bool reached` — Indique si la cible a été atteinte avec succès.
- **Feedback** : `float32 pos_x_intermediaire` — Position $X$ courante du robot issue de l'odométrie.

### 3. Topics principaux
- **Abonnements (`Subscribers`)** :
  - `/odom` (`nav_msgs/Odometry`) : Récupération de la pose $(x, y, \theta)$ du robot.
  - `/keyboard_input` (`std_msgs/Int8`) : Réception des touches clavier pour le contrôle manuel.
- **Publications (`Publishers`)** :
  - `/cmd_vel` (`geometry_msgs/Twist`) : Envoi des consignes de vitesse linéaire et angulaire.
  - `/log` (`std_msgs/String`) : Journalisation de l'état d'activité du contrôleur.

---

## Prérequis et Compilation

### Dépendances ROS
- `roscpp`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `tf`
- `actionlib`, `actionlib_msgs`, `message_generation`, `message_runtime`

### Compilation du workspace
> **Remarque :** Lors de la première compilation ou après modification des fichiers `.srv` / `.action`, `catkin_make` génère d'abord les en-têtes C++ avant de compiler l'exécutable.

```bash
cd ~/catkin_ws
catkin_make
source ~/catkin_ws/devel/setup.bash
```

---

## Utilisation

### 1. Lancement via le fichier `.launch`
```bash
source ~/catkin_ws/devel/setup.bash
roslaunch tb3_projet_lb run_controleur_and_detector.launch
```

*(Ou lancement individuel du nœud contrôleur : `rosrun tb3_projet_lb controleur_node`)*

### 2. Changer de mode via le service `/set_behavior`
```bash
# Passer en mode Auto Standard (1)
rosservice call /set_behavior "behavior: ''
mode: 1"

# Passer en mode Auto Turbo (2)
rosservice call /set_behavior "behavior: ''
mode: 2"

# Passer en mode Manuel (0)
rosservice call /set_behavior "behavior: ''
mode: 0"
```

### 3. Envoyer un objectif au Serveur d'Action `/move_action`

**Écouter les retours intermédiaires (Feedback) :**
```bash
rostopic echo /move_action/feedback
```

**Publier un objectif (Goal) depuis le terminal :**
```bash
rostopic pub -1 /move_action/goal tb3_projet_lb/MoveActionGoal "goal:
  pos_x: 2.0"
```

**Ou via l'interface graphique `axclient` (si `ros-noetic-actionlib-tools` est installé) :**
```bash
rosrun actionlib_tools axclient.py /move_action
```

---

## Commandes Clavier (Mode Manuel)

Lorsque le robot est en mode manuel (`mode: 0`), les touches publiées sur `/keyboard_input` permettent de piloter le robot :

| Touche | Action |
| :---: | :--- |
| `z` / `Z` | Avancer |
| `s` / `S` | Reculer |
| `q` / `Q` | Pivoter à gauche |
| `d` / `D` | Pivoter à droite |
| `o` / `Espace` | Arrêt d'urgence (`cmd_vel` nul) |
| `m` / `M` | Basculer en mode **Manuel** |
| `a` / `A` | Basculer en mode **Auto Standard** |
| `+` / `-` | Augmenter / diminuer la vitesse linéaire |
| `*` / `/` | Augmenter / diminuer la vitesse angulaire |


## Rapport 

rapport : [Rapport_projet_robot_avec_lidar.pdf](https://github.com/user-attachments/files/35514069/Rapport_projet_robot_avec_lidar.pdf)
