# STORM Robot — Navigation Benchmark (TEB vs DRL)

Progetto di simulazione del robot **STORM** in ROS 2 Humble + Ignition Gazebo
Fortress, finalizzato al confronto fra approcci classici (TEB local planner) e
Deep Reinforcement Learning per la navigazione locale e collision avoidance.

Basato sul paper:
> Feng, S.; Sebastian, B.; Ben-Tzvi, P.
> *A Collision Avoidance Method Based on Deep Reinforcement Learning.*
> Robotics 2021, 10, 73.

## Struttura del repository

```
storm_robot/
├── README.md
├── install_dependencies.sh        Script per installare le dipendenze
├── .gitignore
└── src/
    ├── storm_description/         Robot URDF, world Gazebo, RViz config
    │   ├── launch/sim.launch.py
    │   ├── urdf/storm_robot.urdf.xacro
    │   ├── worlds/*.world
    │   └── config/storm_nav.rviz
    │
    └── storm_navigation/          Nav2 + TEB config, mappe, evaluator
        ├── launch/
        │   ├── navigation.launch.py
        │   └── full_stack.launch.py
        ├── config/
        │   ├── nav2_params.yaml
        │   └── scenarios.yaml
        ├── maps/
        │   ├── labirinto/map_a.{pgm,yaml}
        │   └── poligoni/test_map_3.{pgm,yaml}
        ├── scripts/matlab/analyze_results.m
        └── storm_navigation/
            ├── odom_to_tf.py
            ├── evaluator.py
            └── run_evaluation.py
```

## Prerequisiti

- **Ubuntu 22.04** (testato su Parallels con Mac Apple Silicon, dovrebbe funzionare
  anche su x86_64 nativo o altre VM)
- **ROS 2 Humble**: [istruzioni installazione](https://docs.ros.org/en/humble/Installation.html)
- **Ignition Gazebo Fortress** (versione di default su Humble; verifica con `ign --version`)

## Installazione

### Opzione A: script automatico

```bash
git clone <URL_DEL_REPO> ~/storm_robot
cd ~/storm_robot
bash install_dependencies.sh
```

Lo script installa tutti i pacchetti apt necessari e compila `teb_local_planner`
da sorgente in `~/teb_ws/`.

### Opzione B: manuale

```bash
# Pacchetti apt
sudo apt update
sudo apt install -y \
    ros-humble-nav2-bringup \
    ros-humble-nav2-rviz-plugins \
    ros-humble-ros-gz-sim \
    ros-humble-ros-gz-bridge \
    ros-humble-xacro \
    python3-colcon-common-extensions \
    python3-yaml \
    git

# teb_local_planner da sorgente (non disponibile come pacchetto apt su Humble)
mkdir -p ~/teb_ws/src
cd ~/teb_ws/src
git clone --branch humble-devel https://github.com/rst-tu-dortmund/teb_local_planner.git
cd ~/teb_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## Build del progetto

```bash
cd ~/storm_robot
source /opt/ros/humble/setup.bash
source ~/teb_ws/install/setup.bash
colcon build --symlink-install
source install/setup.bash
```

**In ogni nuovo terminale** devi rifare i quattro `source` sopra (oppure
mettili in un alias del tuo `.bashrc`).

## Esecuzione

### Avvio rapido (tutto in un comando)

```bash
ros2 launch storm_navigation full_stack.launch.py
```

Apre Gazebo + RViz + Nav2 + TEB con il labirinto di default. Attendere il
messaggio `Managed nodes are active` nel log prima di dare goal.

### Avvio manuale (due terminali)

**Terminale 1: Gazebo + RViz**
```bash
ros2 launch storm_description sim.launch.py
```

**Terminale 2: Nav2 + TEB**
```bash
ros2 launch storm_navigation navigation.launch.py
```

### Cambiare mappa

```bash
ros2 launch storm_navigation full_stack.launch.py \
    world:=test_map_3 map:=poligoni/test_map_3
```

### Dare un goal da terminale

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'},
    pose: {position: {x: -2.3, y: -1.0, z: 0.0},
           orientation: {z: 0.707, w: 0.707}}}"
```

Oppure usare il tool **2D Goal Pose** in RViz (clicca-trascina sulla mappa).

## Valutazione quantitativa

### Esecuzione automatica degli scenari

Con `full_stack.launch.py` attivo in un terminale, in un altro:

```bash
ros2 run storm_navigation run_evaluation --ros-args \
    -p output_csv:=/tmp/teb_results.csv
```

Lo script:
1. Carica `config/scenarios.yaml`
2. Per ogni scenario pubblica il goal e lancia il nodo `evaluator`
3. Raccoglie 7 metriche per ogni run e le salva nel CSV

### Metriche calcolate

| # | Metrica | Cosa misura |
|---|---|---|
| 1 | `success`              | Goal raggiunto entro timeout (0/1) |
| 2 | `time_to_goal_s`       | Tempo dal goal received al goal reached |
| 3 | `path_length_m`        | Lunghezza traiettoria percorsa |
| 4 | `path_efficiency`      | Distanza euclidea / lunghezza traiettoria |
| 5 | `collisions`           | Eventi `min(/scan) < 0.18m` |
| 6 | `mean_clearance_m`     | Distanza media ai muri |
| 7 | `smoothness_jerk_rmsd` | RMS della derivata di omega (smoothness) |
| 8 | `recoveries_triggered` | Numero di `spin`/`backup` attivati |

### Analisi in MATLAB

`scripts/matlab/analyze_results.m` legge il CSV, calcola media+std per
scenario e produce 4 figure pronte per relazione.

## Note implementative

### Workaround TF Ignition->ROS

Il plugin `DiffDrive` di Ignition Fortress pubblica la TF `odom->base_footprint`
su `/model/storm/tf` (formato `ignition.msgs.Pose_V`). Il `ros_gz_bridge` di
Humble non riesce a convertire questo topic in `tf2_msgs/msg/TFMessage` su `/tf`.

Soluzione: il nodo `odom_to_tf` (in `storm_navigation/odom_to_tf.py`):
- subscriba a `/odom`
- ripubblica gli stessi dati come TF su `/tf`

Viene lanciato automaticamente da `navigation.launch.py`.

### Localizzazione statica

Non si usa AMCL: il robot spawna in una posa nota nella mappa
(`-2.3, -3.0, yaw=1.57` per `map_a`) e una `static_transform_publisher`
ancora `map` ad `odom` con quegli stessi valori.

Per usare un'altra mappa con spawn diverso, sovrascrivere via launch arg:

```bash
ros2 launch storm_navigation navigation.launch.py \
    map:=poligoni/test_map_3 \
    map_origin_x:=0.0 \
    map_origin_y:=0.0 \
    map_origin_yaw:=0.0
```

## Troubleshooting

**`Package 'storm_navigation' not found`** dopo `colcon build`:
hai dimenticato `source install/setup.bash`.

**`map_server: parameter 'yaml_filename' is not initialized`**:
problema noto se si edita `nav2_params.yaml` rimuovendo la chiave
`yaml_filename` dal blocco `map_server`. Va lasciata come placeholder
(es. `yaml_filename: "PLACEHOLDER"`); il vero path viene iniettato
dal launch.

**Robot incagliato che gira su se stesso**:
probabilmente l'inflation radius e' troppo grande per il corridoio. Riduci
`inflation_radius` (in `local_costmap` e `global_costmap`) e `inflation_dist`
(in `FollowPath`) in `config/nav2_params.yaml`.

## TODO

- [ ] Calibrare i goal degli scenari su coordinate reali del labirinto
- [ ] Reset automatico della posa del robot tra una run e l'altra
      (via service `/world/<world>/set_pose`)
- [ ] Aggiungere training pipeline DRL (package `storm_drl`)
- [ ] Confronto numerico TEB vs DRL su stessi scenari
