# Manipolatore mobile per la rimozione di muri

Progetto tecnico del corso **Robotics Lab 2026** (Prof. Mario Selvaggio, Università di Napoli Federico II).

Autore: Paolo Iaccarino

## Panoramica

Un manipolatore mobile, cioè una base Clearpath Husky con un braccio Universal Robots UR5e, deve raggiungere una destinazione lungo un percorso in cui alcuni passaggi sono chiusi da muri leggeri. Quando la navigazione trova il passaggio bloccato, la base si allinea davanti al muro e chiede al braccio di rimuoverlo. Il braccio individua il muro con una telecamera sul polso, lo afferra con un giunto staccabile di Gazebo e lo sposta di lato. Poi la base riprende la navigazione.

Base e braccio sono trattati come due robot che collaborano, con controllori, sensori e topic separati. In Gazebo però formano un unico modello e condividono un solo gestore dei controllori (`controller_manager`). I topic della base sono sotto `/platform/...`, i controllori del braccio si chiamano `arm_*`.

In sintesi:

- **Braccio:** controllo in coppia con il nodo del corso `ros2_kdl_node`, adattato all'UR5e. Il punto di presa segue rette cartesiane, con cinematica inversa ad anello chiuso e dinamica inversa KDL.
- **Visione:** la posa del muro arriva dal marcatore ArUco sulla sommità, rilevato da `aruco_ros`, oppure senza marcatore, dall'immagine di profondità della telecamera elaborata con PCL. Un nodo di presa trasforma la posa del muro nelle pose della sequenza di presa e controlla con TF che la pinza sia sulla piastra prima di agganciare.
- **Base:** mappa costruita con `slam_toolbox`, localizzazione con AMCL, navigazione con Nav2. L'odometria è un filtro di Kalman esteso (EKF) di `robot_localization`, che fonde le ruote con il giroscopio di una IMU simulata.
- **Passaggio bloccato:** con la mappa salvata, un nodo riconosce il blocco dalle manovre di recupero di Nav2 e dalla mappa dei costi, e ferma la base. In un ambiente mai mappato il muro viene riconosciuto durante il moto, come in Basiri et al.: un segmento della scansione del lidar lungo quanto la faccia del muro, confermato dalla telecamera che vede il muro da lontano. Un nodo basato sul lidar stima la retta della faccia del muro e porta la base di fronte al muro, alla distanza di presa.
- **Missione:** ogni passo è un'azione ROS 2 (moto del braccio, allineamento della base, passo di presa), con aggiornamenti durante l'esecuzione e un risultato finale. Un coordinatore esegue le azioni in sequenza, con un tempo massimo per ciascuna, e le ripete per ogni muro trovato lungo il percorso. Tutto parte da un unico file di avvio.

**Stato:** fasi 0–5 completate (ambiente, modello, braccio, visione, navigazione, integrazione). Restano da misurare i criteri di successo su missioni ripetute. La fase 6 (estensioni) è in corso: la missione completa funziona anche in un ambiente mai mappato, con più muri senza marcatore. Vedi [Piano di lavoro](#piano-di-lavoro).

## Requisiti

- Computer Linux con Docker.
- Scheda grafica NVIDIA con [`nvidia-container-toolkit`](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html), per la grafica accelerata di Gazebo.
- Il repository deve trovarsi dentro la propria cartella home.

Il container fornisce Ubuntu 22.04, ROS 2 Humble e Gazebo Fortress.

**Senza scheda NVIDIA:** in `docker_scripts/docker_run_container.sh` togliere `--gpus all` e le tre opzioni `--env` di NVIDIA dalla riga `docker run`. Gazebo userà la grafica software.

## Avvio rapido

Sul computer:

```bash
cd ~
git clone https://github.com/iaccapaolo/Progetto-ROBOTICS-LAB.git
cd Progetto-ROBOTICS-LAB
chmod +x start.sh connect.sh docker_scripts/*.sh
./start.sh
```

`start.sh` costruisce l'immagine Docker la prima volta, avvia il container con la cartella `src/` montata come spazio di lavoro ROS 2, compila il codice e apre un terminale già configurato. Se il container è già in esecuzione, apre un altro terminale al suo interno.

Nel terminale del container, la missione completa:

```bash
ros2 launch husky_ur_navigation mission.launch.py
```

Il robot si dirige verso la seconda stanza, trova la porta chiusa dal muro, si allinea, rimuove il muro con il braccio e raggiunge la destinazione. Il coordinatore stampa ogni passo e alla fine scrive `Mission completed in ... s`.

Per aprire un altro terminale nello stesso container, dalla cartella del repository:

```bash
./connect.sh
```

Il container viene eliminato all'uscita: il codice in `src/` resta sul computer, mentre `build/` e `install/` vengono ricompilati a ogni avvio. Per ricompilare dopo una modifica, senza riavviare il container:

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
```

## Struttura del repository

```text
Progetto-ROBOTICS-LAB/
├── start.sh, connect.sh         # avvio del container e terminali aggiuntivi
├── docker_scripts/              # Dockerfile e script del corso
└── src/
    ├── husky_ur_description/    # modello del robot, controllori, mondi, avvio di Gazebo
    │   ├── urdf/                # robot completo, ros2_control del braccio, sensori, pinza
    │   ├── config/              # controllers.yaml, localization.yaml (EKF)
    │   ├── models/wall/         # il muro da rimuovere, con il marcatore ArUco
    │   ├── models/wall_plain/   # lo stesso muro senza marcatore
    │   ├── worlds/              # arena (due stanze), wall e wall_plain (solo braccio), office (mai mappato, due muri)
    │   ├── scripts/             # start_simulation (avvio), magnet_gripper (pinza con più muri)
    │   └── launch/gazebo.launch.py
    ├── husky_ur_control/        # controllo del braccio (struttura di ros2_kdl_package)
    │   ├── include/, src/kdl_*.cpp   # classi KDL del corso
    │   ├── src/ros2_kdl_node.cpp     # controllo in coppia, azione MoveArm
    │   ├── src/aruco_grasp_node.cpp  # sequenza di presa, azione GraspStep
    │   ├── src/wall_detector_node.cpp # posa del muro senza marcatore, dalla profondità (PCL)
    │   ├── config/kdl_param.yaml
    │   └── launch/husky_ur_kdl.launch.py  # simulazione, braccio e visione
    ├── husky_ur_interfaces/     # azioni MoveArm, AlignBase, GraspStep
    └── husky_ur_navigation/     # mappa e navigazione (struttura di ros2_fra2mo)
        ├── config/              # slam.yaml, navigation.yaml, mission.yaml
        ├── launch/              # husky_slam, husky_navigation, mission
        ├── maps/arena.*         # mappa dell'arena
        ├── scripts/             # cmd_vel_relay, blocked_passage, mission_coordinator
        └── src/laser_align_node.cpp  # allineamento al muro, azione AlignBase
```

## Uso

### Missione completa

```bash
ros2 launch husky_ur_navigation mission.launch.py
```

Il file di avvio fa partire la simulazione con il braccio e, dopo `nav_delay` secondi, la navigazione, `laser_align_node` e `mission_coordinator.py`. Il coordinatore aspetta che Nav2 e i tre server delle azioni siano pronti, poi:

1. invia la destinazione nella seconda stanza. Alla prima manovra di recupero di Nav2 annulla la richiesta e cerca l'ostacolo nella mappa dei costi;
2. allinea la base davanti al muro, a 0,75 m (`AlignBase`);
3. porta il braccio nella posa di osservazione (`MoveArm`);
4. esegue la sequenza di presa (`GraspStep`): `approach` e `grasp` fino a 3 tentativi, poi `attach`, `lift`, `place`, `lower`, `release`. Infine riporta il braccio nella posa di trasporto, passando per quella di osservazione;
5. svuota le mappe dei costi, dove il muro è ancora segnato, e invia di nuovo la destinazione. Se trova un altro muro ripete i passi da 2 a 5, per un massimo di 5 muri (`max_walls`).

Ogni passo ha un tempo massimo: 60 s per l'allineamento, 30 s per un moto del braccio o un passo di presa. La missione si ferma al primo errore e stampa `Mission failed: <passo>`.

**Missione in un ambiente mai mappato.** Nel mondo `office`, con lo SLAM e due muri senza marcatore, uno in ciascuna delle due porte da attraversare:

```bash
ros2 launch husky_ur_navigation mission.launch.py world:=office use_slam:=true wall_detection:=depth goal_x:=7.0 goal_y:=0.0
```

Non c'è una mappa salvata, quindi il coordinatore cambia il passo 1 e aggiunge due manovre:

1. porta il braccio nella posa di trasporto, con la telecamera rivolta in avanti, e fa ruotare la base di un giro completo sul posto: il lidar vede solo il semipiano anteriore, e il giro mostra subito alle mappe dei costi e allo SLAM i muri attorno alla base;
2. durante la navigazione, a ogni ciclo, confronta i segmenti della scansione lunghi quanto la faccia del muro con il muro visto dalla telecamera. Quando coincidono, entro 0,5 m, il passaggio è bloccato e la richiesta viene annullata. Se Nav2 avvia una manovra di recupero prima, il muro visto dalla telecamera basta;
3. se il muro è a più di 2 m (`align_range`), Nav2 porta la base in un punto davanti al muro, lungo la sua normale: a 1,5 m se lì la base ha spazio per ruotare sul posto, altrimenti più vicino, fino a 1,0 m; poi la base ruota verso il muro e parte l'allineamento con il lidar, che riceve la posizione del muro.

Il resto è come nell'arena. Il muro rimosso sparisce dalle mappe dei costi appena il lidar vede il passaggio libero.

| Argomento | Predefinito | Descrizione |
| --- | --- | --- |
| `world` | `arena` | `arena`, `office`, `wall` |
| `rviz` | `true` | avvia RViz |
| `mission` | `true` | avvia il coordinatore; con `false` parte tutto il resto, per eseguire i passi a mano |
| `nav_delay` | `15.0` | secondi tra l'avvio della simulazione e quello della navigazione |
| `use_slam` | `false` | navigazione senza mappa (SLAM e Nav2); il passaggio bloccato si riconosce con lidar e telecamera |
| `remove_wall` | `false` | con `use_slam`: rimuove tutti i muri `wall_N`, per provare solo la navigazione |
| `wall_detection` | `aruco` | sorgente della posa del muro per la presa: `aruco` (marcatore) o `depth` (profondità, senza marcatore) |
| `goal_x`, `goal_y`, `goal_yaw` | `6.0`, `0.0`, `0.0` | destinazione finale nel sistema di riferimento `map` (scrivere `6.0`, non `6`) |

### Solo il braccio

```bash
ros2 launch husky_ur_control husky_ur_kdl.launch.py world:=wall
```

Il mondo `wall` contiene il robot e un solo muro davanti a lui, ruotato di 20°. La simulazione parte in pausa e si avvia da sola quando i controllori sono pronti (`Simulation started, controllers active`). Il braccio resta nella posa di riposo (gomito piegato, pinza e telecamera rivolte in basso) finché non riceve una posa da raggiungere.

| Argomento | Predefinito | Valori |
| --- | --- | --- |
| `world` | `arena` | `arena`, `wall`, `wall_plain`, `office` |
| `wall_detection` | `aruco` | `aruco`, `depth`: da dove il nodo di presa legge la posa del muro |
| `traj_type` | `linear` | `linear`, `circular` (non ancora provata; le nuove pose sono accettate solo con `linear`) |
| `s_type` | `trapezoidal` | `trapezoidal`, `cubic` |
| `cmd_interface` | `effort` | solo `effort` |
| `params_file` | `config/kdl_param.yaml` | parametri dei nodi |
| `gz_args` | `-v 1 <mondo>.sdf` | opzioni di Gazebo; aggiungendo `-s` si avvia senza interfaccia grafica |

**Posa di osservazione.** Prima della presa il braccio va 40 cm sopra il muro, dove la telecamera vede il marcatore e tutta la sommità del muro:

```bash
ros2 action send_goal --feedback /arm/move_arm husky_ur_interfaces/action/MoveArm "{pose: {position: {x: 0.62, y: 0.0, z: 0.40}, orientation: {x: 0.0, y: 1.0, z: 0.0, w: 0.0}}}"
```

Ogni moto dura 1 s. Durante il moto l'azione riporta l'errore di posizione, alla fine l'errore finale. Il terminale della simulazione stampa `Motion completed` con l'errore medio, massimo e finale di posizione e di orientamento. La stessa posa si può pubblicare, senza aggiornamenti, sul topic `/arm/goal_pose` (`geometry_msgs/msg/Pose`).

L'orientamento è il quaternione del punto di presa nel sistema `arm_base_link`. `[0, 1, 0, 0]` è la pinza rivolta in basso; una rotazione ψ attorno alla verticale dà `[-sin(ψ/2), cos(ψ/2), 0, 0]`. L'orientamento va sempre indicato: il quaternione predefinito `[0, 0, 0, 1]` girerebbe la pinza verso l'alto.

**Sequenza di presa.** Dalla posa di osservazione, un passo alla volta. Ogni comando termina con `SUCCEEDED` (riuscito) oppure con il motivo del fallimento:

```bash
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: approach}"  # 30 cm sopra il marcatore, allineato
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: grasp}"     # ricontrolla il marcatore, poi scende sulla piastra
ros2 action send_goal /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: attach}"               # solo se la pinza è sulla piastra
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: lift}"
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: place}"     # punto di deposito, muro ruotato di 90°
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: lower}"
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: release}"   # sgancia, poi il braccio sale
```

Con `wall_detection:=depth` la stessa sequenza usa la posa stimata dalla profondità, senza il marcatore; il mondo `wall_plain` ha il muro senza marcatore. La posizione del muro si controlla con `ign model -m wall_1 -p`. Il punto di deposito e la rotazione del muro in quel punto sono parametri di `aruco_grasp_node` in `kdl_param.yaml`.

Per guidare la base con la tastiera (tasti `i`, `,`, `j`, `l`, e `k` per fermarsi):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_unstamped
```

### Navigazione della base

I comandi seguenti usano il mondo `arena`. Ogni prova va fatta con una simulazione nuova, perché l'odometria deve partire da zero nella posa in cui è ancorato il sistema di riferimento `map`.

**Costruzione della mappa.** La mappa `maps/arena.yaml` è già nel repository. Per ricostruirla:

```bash
ros2 launch husky_ur_control husky_ur_kdl.launch.py
# in un altro terminale
ros2 launch husky_ur_navigation husky_slam.launch.py
# in un altro terminale: guidare piano in entrambe le stanze, vicino ai muri
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_unstamped
# quando tutta l'arena compare nella mappa
cd ~/ros2_ws/src/husky_ur_navigation/maps && ros2 run nav2_map_server map_saver_cli -f arena --ros-args -p save_map_timeout:=10.0
```

L'avvio dello SLAM toglie il muro dalla simulazione, perché non finisca nella mappa. Conviene ruotare piano (circa 0,2 rad/s): le rotazioni sul posto, in cui le ruote slittano, sono la principale fonte di errore dell'odometria.

**Navigazione sulla mappa.**

```bash
ros2 launch husky_ur_navigation husky_navigation.launch.py
```

Avvia il server della mappa, AMCL, Nav2, il nodo che inoltra i comandi di velocità alla base e RViz. In RViz la scansione del lidar deve cadere sui muri della mappa; altrimenti si corregge la posa con il pulsante `2D Pose Estimate`. Le destinazioni si inviano con il pulsante `Nav2 Goal` oppure da terminale:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {z: 0.0, w: 1.0}}}}" --feedback
```

**Navigazione senza mappa.** Con `use_slam:=true` la mappa si costruisce durante il moto e Nav2 pianifica anche attraverso le zone non ancora esplorate. Nel mondo `office`, mai mappato, la destinazione è nella stanza C, nel punto (7, 0):

```bash
ros2 launch husky_ur_navigation mission.launch.py world:=office use_slam:=true remove_wall:=true
```

Con `mission:=false` il coordinatore non parte e la destinazione si invia da RViz o con il comando precedente.

**Passaggio bloccato e allineamento, a mano.** Con la navigazione in esecuzione:

```bash
ros2 run husky_ur_navigation laser_align_node --ros-args -p use_sim_time:=true -r cmd_vel:=/platform/cmd_vel_unstamped -r scan:=/platform/scan
# in un altro terminale
ros2 run husky_ur_navigation blocked_passage.py --ros-args -p use_sim_time:=true -p goal_x:=6.0 -p goal_y:=0.0
# quando compare "passage blocked, run the laser alignment"
ros2 action send_goal --feedback /platform/align_base husky_ur_interfaces/action/AlignBase "{target_distance: 0.75}"
```

Quando compare `Base aligned` si prosegue con la posa di osservazione e la sequenza di presa. Senza il muro, `blocked_passage.py` raggiunge la destinazione e stampa `Goal reached`. Il muro si toglie con:

```bash
ign service -s /world/arena/remove --reqtype ignition.msgs.Entity --reptype ignition.msgs.Boolean --timeout 3000 --req 'name: "wall_1" type: MODEL'
```

### Topic e azioni principali

| Nome | Tipo | Descrizione |
| --- | --- | --- |
| `/platform/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` | comando di velocità della base |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | comando di Nav2, inoltrato alla base da `cmd_vel_relay.py` |
| `/platform/odom` | `nav_msgs/msg/Odometry` | odometria delle ruote, ingresso dell'EKF |
| `/platform/odom/filtered` | `nav_msgs/msg/Odometry` | odometria dell'EKF, usata da Nav2 |
| `/platform/imu` | `sensor_msgs/msg/Imu` | IMU della base, 100 Hz |
| `/platform/ground_truth` | `nav_msgs/msg/Odometry` | posa reale da Gazebo, per misurare gli errori e per simulare il magnete della pinza |
| `/platform/scan` | `sensor_msgs/msg/LaserScan` | lidar 2D anteriore, 180° |
| `/platform/joint_states` | `sensor_msgs/msg/JointState` | stato di tutti i giunti (ruote e braccio) |
| `/arm_effort_controller/commands` | `std_msgs/msg/Float64MultiArray` | coppie ai giunti del braccio |
| `/arm/goal_pose` | `geometry_msgs/msg/Pose` | posa da raggiungere con il punto di presa, in `arm_base_link` |
| `/arm/gripper/attach`, `/detach` | `std_msgs/msg/Empty` | aggancio e rilascio del muro |
| `/arm/gripper/state` | `std_msgs/msg/String` | `attached` (agganciato) o `detached` (sganciato) |
| `/arm/gripper/wall_N/attach`, `detach`, `state` | `std_msgs/msg/Empty`, `String` | giunto staccabile del singolo muro, usato da `magnet_gripper.py` |
| `/model/wall_N/pose` | `geometry_msgs/msg/Pose` | posa reale del muro da Gazebo, solo per simulare il magnete |
| `/arm/camera/image`, `depth_image`, `camera_info` | `sensor_msgs/msg/...` | telecamera RGB-D sul polso |
| `/aruco_single/pose` | `geometry_msgs/msg/PoseStamped` | posa del marcatore in `arm_base_link` |
| `/wall_detector/pose` | `geometry_msgs/msg/PoseStamped` | posa del muro senza marcatore, dalla profondità, in `arm_base_link` |
| `/wall_detector/far` | `geometry_msgs/msg/PoseArray` | muri visti da lontano: posizione e rotazione di ognuno in `arm_base_link` |
| `/wall_detector/top` | `sensor_msgs/msg/PointCloud2` | punti della sommità del muro trovata, da vedere in RViz |
| `/wall_segments` | `geometry_msgs/msg/PoseArray` | segmenti della scansione lunghi quanto la faccia del muro, in `base_footprint` |
| `/arm/move_arm` | azione `MoveArm` | moto del braccio verso una posa |
| `/arm/grasp_step` | azione `GraspStep` | un passo della sequenza di presa |
| `/platform/align_base` | azione `AlignBase` | base davanti al muro alla distanza richiesta |
| `/navigate_to_pose` | azione `NavigateToPose` | destinazione di navigazione di Nav2 |
| `/map` | `nav_msgs/msg/OccupancyGrid` | mappa, dal server della mappa o da `slam_toolbox` |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | posa della base in `map` stimata da AMCL |
| `/plan`, `/global_costmap/costmap` | `nav_msgs/msg/Path`, `OccupancyGrid` | percorso del pianificatore e mappa dei costi globale |
| `/clock` | `rosgraph_msgs/msg/Clock` | tempo simulato di Gazebo |
| `/tf` | `tf2_msgs/msg/TFMessage` | trasformazioni tra sistemi di riferimento, tra cui `odom → base_link` dall'EKF e `map → odom` da AMCL o dallo SLAM |

## Note di progetto

### Modello e simulazione

- **Robot:** la base è la macro `a200` di Clearpath, il braccio la macro `ur_robot` di `ur_description`, montato sulla piastra superiore 25 cm avanti al centro. I link del braccio hanno il prefisso `arm_`, perché sia l'Husky sia l'UR definiscono un `base_link`.
- **Interfacce del braccio:** il blocco `ros2_control` del braccio è scritto in questo progetto e dichiara solo l'interfaccia di comando in coppia (`effort`). Con `ign_ros2_control` su Humble, dichiararla insieme a quella di posizione impedisce ai giunti di seguire i comandi di posizione.
- **Avvio senza caduta:** Gazebo parte in pausa e `start_simulation.py` lo fa partire solo a robot pronto: carica e configura i controllori controllandone lo stato dopo ogni richiesta, sgancia i muri (i giunti staccabili li agganciano appena il robot compare), chiede l'attivazione dei controllori e toglie la pausa. I controllori si attivano al primo passo di simulazione, così il braccio riceve subito la compensazione della gravità. Prima la simulazione partiva dopo 5 s fissi: se la risposta di `controller_manager` a uno `spawner` andava persa, questo riprovava solo dopo 30 s e intanto il braccio, senza coppie, cadeva.
- **Mondi:** il nome del mondo dentro il file deve coincidere con il nome del file, perché da esso si ricavano i servizi `/world/<mondo>/control` e `/world/<mondo>/remove`. Con un nome diverso la simulazione resta in pausa. Nell'arena la porta è larga 1,4 m ed è chiusa dal muro ruotato di 20°: i varchi ai lati del muro (circa 0,5 m) sono troppo stretti per l'Husky, largo 0,67 m.
- **Muro:** un parallelepipedo di 0,10 × 0,40 × 0,35 m e 1 kg, con una piastra bianca e il marcatore sulla sommità. È un modello riutilizzabile (`models/wall/`); massa e inerzia vengono lette da `model.sdf` all'avvio del braccio, quindi sono scritte in un solo posto. Nei mondi ogni muro ha un nome con un indice (`wall_1`, `wall_2`, …): il file di avvio legge questi nomi dal file del mondo, quindi per aggiungere un muro basta inserirlo lì.
- **Sensori:** un lidar `gpu_lidar` davanti al paraurti, con un campo visivo di 180° (la metà posteriore sarebbe coperta dal robot stesso) e il piano di scansione a 0,22 m da terra, quindi i muri devono essere più alti. Una telecamera RGB-D sul polso, con l'asse ottico lungo la direzione di avvicinamento della pinza e campo visivo di una RealSense D435, a 320 × 240 pixel e 10 Hz. Una IMU a 100 Hz sul centro della base.
- **Simulazione alleggerita:** con il passo della fisica di 1 ms e la telecamera a 640 × 480 e 15 Hz la simulazione andava a circa 0,4 volte il tempo reale. Con il passo di 2 ms, cioè un passo per ogni periodo del controllo del braccio (500 Hz), e la telecamera a 320 × 240 e 10 Hz va a 0,75–1,0 volte (`real_time_factor` di `/world/<mondo>/stats`). Il rilevatore senza marcatore legge ora ogni pixel invece di uno ogni due, quindi la nuvola ha gli stessi punti di prima. Il prezzo è nel trasporto del muro al punto di deposito, il moto più impegnativo (carico di 1 kg e rotazione di 90°): nell'arena l'errore finale è salito da 1,5–1,8 a 3,5 mm, ma il moto successivo torna a 0,2 mm e il muro viene deposto al suo posto.

### Controllo del braccio

- **Nodo:** `ros2_kdl_node` del corso, con la modalità in coppia completata. Legge i giunti del braccio per nome da `/platform/joint_states` ed esegue un passo di controllo per ogni messaggio (500 Hz), invece del timer da 100 ms dell'originale, troppo lento per il controllo in coppia.
- **Dinamica inversa:** `τ = M(q̈d + Kd·ė + Kp·e) + C + g`, con `Kp = 100` e `Kd = 20`: pulsazione naturale di 10 rad/s, smorzamento critico.
- **Traiettoria:** una retta dalla posizione attuale a quella richiesta, con profilo di velocità trapezoidale (1 s, di cui 0,20 s di accelerazione). L'orientamento ruota attorno a un asse fisso con la stessa legge oraria `s(t)` della posizione, così posizione e orientamento partono e si fermano insieme. La cinematica inversa ad anello chiuso `q̇d = J⁺(ṗd + Kp·e_p; ω_d + Ko·e_o)`, con `Kp = Ko = 10 s⁻¹`, dà i riferimenti di velocità; `qd` è il loro integrale e `q̈d` la loro differenza finita. Il passo di integrazione è `traj_duration / trajectory_len` = 1 s / 500 = 2 ms, cioè l'intervallo tra due messaggi dei giunti a 500 Hz: i due parametri vanno cambiati insieme. Con 2 s per moto la sequenza di presa durava circa 16 s di tempo simulato, con 1 s circa 8 s, con errori finali ancora sotto 1 mm.
- **Posa di riposo e nuove pose:** la posa iniziale è lontana dalle singolarità e il nodo la mantiene finché non arriva una richiesta (`initial_motion: false`). Una posa viene rifiutata se il braccio è già in moto o se è oltre `max_reach = 0,80 m`: lo sbraccio dell'UR5e (0,85 m) corrisponde alla singolarità a braccio teso.
- **Posa di trasporto:** telecamera rivolta in avanti e 20° verso il basso, sull'asse della base, quindi uguale per un deposito a sinistra o a destra. Il punto di presa è 0,40 m avanti ad `arm_base_link`: a 0,25 m il centro del polso cade quasi sull'asse del giunto della spalla (singolarità di spalla) e la cinematica inversa ad anello chiuso divergeva tornando dal deposito. Dal deposito il braccio passa per la posa di osservazione, perché la retta diretta richiede velocità dei giunti sopra il limite dell'UR5e (π rad/s). Le pose sono state confrontate con una simulazione cinematica in PyKDL: con quella scelta il valore singolare minimo del Jacobiano è 0,15. In Gazebo, con quattro depositi alternati a sinistra e a destra e senza carico, l'errore finale massimo è 0,7 mm e la velocità massima dei giunti 3,0 rad/s. Il punto di presa sporge di 15 cm dall'ingombro usato da Nav2, ma a più di 0,7 m da terra, sopra i muri dei mondi (0,5 m): con ostacoli più alti l'ingombro va allungato.
- **Carico:** quando il muro è agganciato, `KDLRobot::setPayload` aggiunge la sua inerzia all'ultimo segmento della catena e la toglie al rilascio. Senza questa correzione l'inerzia del polso è sottostimata di circa 70 volte e il braccio oscilla, con errori di circa 10 mm.
- **Ritardo iniziale:** il robot cade di circa 17 cm quando parte la simulazione, quindi il nodo mantiene ferma la configurazione per 2 s (`start_delay`).

### Visione e presa

- **Rilevamento:** `aruco_ros single`, con i parametri del suo `single.launch.py`, pubblica la posa del marcatore direttamente in `arm_base_link`. Il lato del marcatore (`marker_size`, 0,08 m) deve essere esatto: con un valore sbagliato tutte le distanze stimate sono scalate dello stesso fattore.
- **Posa di osservazione:** 40 cm sopra il muro, con il punto di presa 7 cm oltre il marcatore, perché la telecamera è 7 cm dietro il punto di presa. Così il marcatore resta al centro dell'immagine anche se la base si ferma fino a 15 cm fuori posizione.
- **Nodo di presa:** `aruco_grasp_node` riceve la posa del muro sul topic relativo `wall_pose`, così un rilevatore senza marcatore potrà sostituire ArUco senza modificare il nodo. Il passo `approach` congela la posa (vicino alla piastra il marcatore non è più visibile) e ne ricava il sistema di riferimento di presa, riducendo la rotazione del muro alla sola rotazione attorno alla verticale. Tutte le pose della sequenza sono questo sistema di riferimento arretrato lungo l'asse z della pinza.
- **Controlli:** prima di scendere, il passo `grasp` confronta un nuovo rilevamento con quello congelato e ripete l'avvicinamento se il muro si è spostato di più di 1 cm o 3°. Il passo `attach` parte solo se la pinza, misurata con TF, è entro 1 cm dal centro della piastra, 5 mm in altezza e 3° in rotazione. Il giunto di Gazebo aggancerebbe a qualsiasi distanza: questi controlli sostituiscono la fisica di un magnete.
- **Rilevamento senza marcatore:** `wall_detector_node` (C++, con PCL) costruisce la nuvola di punti dall'immagine di profondità con il modello della telecamera (`image_geometry`). I raggi dei pixel campionati si calcolano una sola volta, dal primo `camera_info`; ogni punto viene portato in `arm_base_link` (TF, `tf2_eigen`) e tenuto solo tra 20 cm e 1 m dal pavimento. Poi la libreria: un punto per cella di 5 mm (`VoxelGrid`), oggetti separati (`EuclideanClusterExtraction`), sommità di ogni oggetto come piano orizzontale (`SACSegmentation`, RANSAC). Il riquadro orientato della sommità si ricava dagli autovettori della covarianza 2 × 2 delle coordinate orizzontali, con lo stesso risultato di `MomentOfInertiaEstimation`. L'oggetto con la sommità di 0,40 × 0,10 m a 0,355 m da terra è il muro; la posa è il centro della sommità, alla quota della piastra, con la rotazione perpendicolare al lato lungo, nello stesso formato della posa ArUco.
- **Muro visto da lontano:** dalla posa di trasporto la telecamera vede il muro di lato e non ne vede la sommità. Un oggetto che poggia sul pavimento, con il punto più alto alla quota del muro e l'ingombro orizzontale non più grande del muro, viene pubblicato su `/wall_detector/far` con posizione e rotazione, insieme agli altri muri della stessa immagine. La portata della telecamera è stata portata da 5 a 10 m, quella del lidar.
- **Tempi del rilevamento:** il pacchetto si compila senza ottimizzazioni, e in quella modalità i prodotti di Eigen fatti pixel per pixel rallentavano il nodo a 4 pose al secondo, con 0,3 s di ritardo. Il ciclo sui pixel usa quindi operazioni su `float` e dà 10 pose al secondo con 0,025 s di ritardo. Il nodo elabora sempre l'immagine più recente (coda di un solo messaggio): con una coda di 10 le pose arrivavano con 0,7 s di ritardo e il nodo di presa le scartava come vecchie (`max_marker_age` 0,5 s).
- **Pinza:** una piastra magnetica di 2 cm su `arm_tool0`, come negli articoli della competizione MBZIRC 2020. Il sistema di riferimento `arm_grasp_point`, al centro della faccia esterna, è l'estremità della catena KDL.
- **Pinza con più muri:** un `DetachableJoint` di Gazebo fissa un modello preciso, a qualsiasi distanza. Il robot ha quindi un giunto per ogni muro, e `magnet_gripper.py` aggancia solo il muro più vicino al punto di presa, entro 3 cm in orizzontale; se non ce n'è nessuno rifiuta la richiesta. Usa le pose reali di Gazebo, ma solo per fare la parte del magnete: i muri li trovano i sensori. Gli altri nodi vedono una sola pinza, con gli stessi topic di prima.

### Base e navigazione

- **Controllore delle ruote:** `diff_drive_controller`, perché le due ruote di ciascun lato ricevono lo stesso comando. Il moltiplicatore della carreggiata è tarato a 1,90 in Gazebo: il valore di Clearpath per il robot reale (1,875) dava una rotazione stimata del 5% più grande di quella vera (rapporto 1,053; 0,963 con 1,92), misurata ruotando sul posto a 0,2 rad/s e confrontando con la posa di Gazebo.
- **Odometria con EKF:** `robot_localization` pubblica `odom → base_link` fondendo le velocità delle ruote con la velocità di rotazione misurata dal giroscopio, come fa Clearpath. Non usa l'angolo di rotazione calcolato dalle ruote, che deriva a causa dello slittamento. È l'EKF locale della convenzione REP-105 (`map → odom → base_link`), in 2D; i pesi sono le covarianze (0,01 sulla rotazione delle ruote, quelle dell'IMU vuote e portate al minimo dal filtro), quindi la velocità di rotazione la decide il giroscopio. La IMU è un sensore di Gazebo sul centro della base (100 Hz, rumore dell'esempio IMU di Gazebo); la posa reale del robot (`/platform/ground_truth`, sistema `OdometryPublisher`) serve solo a misurare gli errori. In una prova con diverse rotazioni sul posto, l'errore sull'orientamento è stato di 0,06° con l'EKF contro 21° con le sole ruote.
- **Mappa:** `slam_toolbox` in modalità sincrona, con il file `slam.yaml` del corso. Con un lidar di soli 180° e muri lunghi e senza dettagli, i valori del corso ruotavano un'intera stanza di circa 25°. Il problema è stato risolto con due modifiche: `minimum_travel_distance` e `minimum_travel_heading` portati a 0,2, e la funzione di perdita robusta `HuberLoss`.
- **Localizzazione:** AMCL con i parametri del corso e posa iniziale `(0, 0, 0,087)`. La mappa salvata è ruotata di circa 5° rispetto al mondo di Gazebo; con orientamento iniziale nullo i muri lontani apparivano spostati di circa 17 cm e venivano scambiati per ostacoli.
- **Nav2:** il file `navigation.yaml` del corso, adattato all'Husky: ingombro rettangolare di 0,99 × 0,67 m, `inflation_radius` di 0,55 m (tiene il percorso al centro della porta) e tolleranza sulla destinazione di 0,25 m, perché il posizionamento fine lo fa l'allineamento con il lidar. La mappa dei costi globale è una finestra mobile di 24 × 24 m centrata sul robot, perché con lo SLAM la mappa copre solo ciò che il lidar ha già visto. Limite: la destinazione deve essere entro 12 m dal robot. Nel mondo `office` (stanza di partenza e stanza della destinazione separate da un ripostiglio chiuso, collegate da un corridoio con un pilastro) senza la finestra mobile il pianificatore rifiutava la destinazione, fuori dalla mappa dei costi. SLAM e simulazione vanno avviati insieme: la mappa nasce sull'odometria del momento.
- **Velocità massima:** 1,0 m/s e 1,0 rad/s, i limiti dell'Husky. A piena velocità la base allargava le curve e si fermava vicino ai muri. Il controllore prevede il moto del comando per 1 s e si ferma se l'ingombro tocca un ostacolo: in una prova, 444 avvisi `detected collision ahead`. In curva deve valere v ≤ ω_max·r. Il problema è stato risolto mantenendo la curvatura dei comandi: velocità scalate insieme nel filtro di velocità (`scale_velocities`), raggio minimo di rallentamento `regulated_linear_scaling_min_radius` = 1,2 m ≥ v_max/ω_max, punto di inseguimento più vicino e rallentamento in prossimità degli ostacoli. Con più muri restavano soste davanti agli spigoli (pilastro, uscita dalla porta, punto davanti al muro): a 1 m/s il punto inseguito era fino a 1,2 m avanti, e subito dopo una porta finiva oltre lo spigolo; la base tagliava la curva o ruotava sul posto vicino al muro, e il controllo delle collisioni la fermava. Le registrazioni di posa, percorso e mappa dei costi hanno mostrato che gli ostacoli erano veri: la localizzazione sbagliava di 1–10 cm. Con il punto inseguito entro 0,9 m (`max_lookahead_dist`) e 0,6 s (`lookahead_time`) le soste sono sparite. Un'inflazione di 0,70 m, provata prima, le aveva peggiorate: copriva tutta la porta e il pianificatore alternava percorsi diversi. L'allineamento con il lidar resta a 0,25 m/s.
- **Mappe dei costi senza mappa salvata:** con lo SLAM, come in Basiri et al., le mappe dei costi contengono solo ciò che vede il lidar: lo strato statico è spento (`RewrittenYaml` in `husky_navigation.launch.py`) e la mappa dei costi globale segna e libera gli ostacoli fino a 10 m. La mappa di `slam_toolbox` si aggiorna solo quando la base si muove: come strato statico avrebbe tenuto il muro nel passaggio dopo la rimozione, fatta a base ferma.
- **File di avvio:** l'argomento si chiama `use_slam` e non `slam`, perché `bringup_launch.py` di Nav2 dichiara già un argomento `slam` e gli argomenti passano anche ai file inclusi. Per lo stesso motivo `mission.launch.py` include la simulazione in un gruppo isolato (`GroupAction`): altrimenti il suo `params_file` arrivava anche a Nav2.

### Passaggio bloccato e allineamento

- **Riconoscimento del blocco:** `blocked_passage.py` invia la destinazione con `nav2_simple_commander`. Quando il muro chiude la porta, il pianificatore non trova un percorso e Nav2 avvia una manovra di recupero. Il nodo allora annulla la richiesta, il che ferma la base, e cerca nella mappa dei costi globale le celle occupate che nella mappa statica sono libere, con 15 cm di tolleranza attorno ai muri mappati. Il loro baricentro è l'ostacolo. Se non ci sono celle nuove, la manovra di recupero viene segnalata come errore e non come passaggio bloccato.
- **Allineamento con il lidar:** `laser_align_node`, a ogni scansione (10 Hz), esegue questi passi:
  - **segmento del muro:** parte dal punto più vicino in un cono di ±0,5 rad, poi dal punto più vicino al centro atteso del muro. Il segmento cresce sui due lati finché due punti consecutivi distano più di 10 cm;
  - **retta della faccia:** minimi quadrati totali (baricentro e direzione principale dei punti), che funzionano anche con la faccia perpendicolare all'asse x della base;
  - **posa da raggiungere:** il punto a 0,75 m dalla faccia lungo la normale, con la base rivolta verso il muro. Viene salvata nel sistema `odom`, così la base la raggiunge anche quando il muro esce dal campo visivo del lidar;
  - **controllo in tre fasi:** verso il punto girando e avanzando; rotazione sul posto entro 15 cm dal punto; correzione rettilinea della distanza finché la faccia è entro 2 cm dal valore richiesto;
  - **sicurezza:** distanze richieste sotto 0,75 m vengono rifiutate, e l'allineamento si interrompe se la faccia scende sotto 0,60 m, il raggio della circonferenza che contiene l'ingombro della base.

  La tolleranza di posizione è di 15 cm perché la base non può spostarsi di lato: correggere pochi centimetri laterali richiede grandi rotazioni, che nelle prime prove facevano uscire il muro dal campo visivo. L'errore laterale resta comunque entro i ±27 cm che la telecamera vede dalla posa di osservazione.

  Se la richiesta contiene la posizione del muro (`wall_hint`, nel sistema `map`), il segmento parte dal punto più vicino a quella posizione, entro 40 cm, ovunque sia attorno alla base.
- **Riconoscimento del muro in un ambiente mai mappato** (Basiri et al.): a ogni scansione `laser_align_node` divide la scansione in segmenti, separati da raggi non validi o da salti di più di 10 cm tra punti consecutivi, e stima la retta di ognuno con i minimi quadrati totali. I segmenti lunghi 0,40 ± 0,05 m, come la faccia del muro, vengono pubblicati su `/wall_segments` con la normale. `blocked_passage.py` li porta nel sistema `map` e li confronta con i muri visti dalla telecamera, che ricorda in `map`, entro 8 m dalla base. Un segmento entro 0,5 m da uno di questi è il muro: il passaggio è bloccato. Il lidar da solo scambierebbe per il muro qualsiasi tratto lungo 40 cm; la telecamera da sola, da lontano, vede anche oggetti che non chiudono il passaggio. Le manovre di recupero di Nav2 restano come riserva, e in quel caso conta solo un muro visto negli ultimi 10 s (`wall_timeout`). La telecamera da sola, con il muro visto in parte (per esempio durante il giro iniziale), può sbagliarne l'orientamento di 90°: se un segmento della scansione è entro 0,5 m, posizione e normale vengono da quello.
- **Punto davanti al muro:** mentre ruota sul posto la base occupa un cerchio di 0,65 m di raggio (gli angoli dell'ingombro, margine compreso). Il punto viene quindi scelto a 1,5 m dal muro (`approach_distance`) se nella mappa non ci sono celle occupate entro 0,70 m (`turn_radius`), altrimenti più vicino, a passi di 5 cm, fino a 1,0 m (`approach_min_distance`). Si usa la mappa e non la mappa dei costi globale, perché la manovra di recupero che può aver rivelato il blocco l'ha appena svuotata. Nel mondo `office` il secondo muro è inclinato e il punto a 1,5 m cadeva a 0,6 m dal muro del corridoio: la base non riusciva a girarsi.
- **Memoria dei muri:** un muro visto entro 0,5 m da uno già ricordato è lo stesso muro, e ne aggiorna la posa. Prima del rilascio il coordinatore legge da TF dove sta posando il muro: i muri visti entro 0,5 m da quel punto vengono ignorati, altrimenti la base tornerebbe a rimuovere il muro appena spostato. Dopo ogni rimozione gli altri muri vengono dimenticati e rivisti dalla posa di trasporto, perché da vicino, mentre il braccio lavora, parti dell'edificio possono sembrare un muro. Limiti: ogni muro riconosciuto entro 8 m viene considerato un blocco, anche se non è sul percorso, quindi la mappa va disegnata di conseguenza; con la mappa salvata (`obstacle_check: map`) è previsto un solo ostacolo nuovo alla volta.
- **Trasformazioni nel sistema `map`:** `slam_toolbox` pubblica `map → odom` con un certo ritardo, quindi una trasformazione all'istante esatto di una scansione richiederebbe di estrapolare nel futuro. Si usa `lookup_transform_full` con `odom` come sistema fisso: `odom → base` all'istante della misura, `map → odom` all'ultimo disponibile. Le trasformazioni si fanno nel ciclo di `navigate()` e non nelle funzioni chiamate all'arrivo dei messaggi: il ricevitore di TF condivide il thread del nodo, quindi un'attesa nel callback bloccherebbe proprio l'arrivo della trasformazione. Un messaggio che non si può ancora trasformare viene riprovato al ciclo successivo.

### Azioni e missione

- **Azioni:** definite in `husky_ur_interfaces`. I server delle azioni seguono il tutorial di ROS 2, ma senza un thread di esecuzione separato: in `ros2_kdl_node` e `laser_align_node` il ciclo esiste già (il passo di controllo, la funzione chiamata a ogni scansione), quindi all'arrivo di una richiesta si avvia solo il moto, e il ciclo pubblica gli aggiornamenti e chiude l'azione. Tutto gira in un unico thread, senza variabili condivise tra thread. Senza richieste in corso, `laser_align_node` non pubblica comandi e non interferisce con Nav2.
- **Coordinatore:** `mission_coordinator.py` eredita da `blocked_passage.py` ed esegue la missione come una sequenza scritta in Python (Basiri et al. usano una macchina a stati, SMACH). Un passo riesce solo con stato `SUCCEEDED` e `success` vero; scaduto il tempo massimo, la richiesta viene annullata. Si ripetono solo `approach` (marcatore rilevato un attimo dopo la fine del moto) e `grasp` (muro spostato). Le pose del braccio sono in `config/mission.yaml`, ciascuna con un nome. Il controllo dell'ostacolo è isolato nella funzione `check_obstacle`: ostacolo fuori dalla mappa salvata (`obstacle_check: map`) oppure muro riconosciuto da lidar e telecamera (`camera`, scelto dal file di avvio con `use_slam:=true`).
- **Ambiente mai mappato:** prima della navigazione la base ruota di un giro sul posto (`initial_scan`). Senza questo giro le mappe dei costi conoscevano solo il semipiano davanti alla base: alla prima curva il percorso sembrava bloccato da muri appena visti e Nav2 tornava indietro. Come in Basiri et al., l'allineamento con il lidar parte entro 2 m dal muro (`align_range`); più lontano, Nav2 porta prima la base in un punto davanti al muro. Prima dell'allineamento la base si gira verso il muro (`Spin` di Nav2), nel caso una manovra di recupero l'abbia lasciato alle spalle. Dopo la rimozione il muro deposto accanto alla base viene ignorato (vedi *Memoria dei muri*).
- **Avvio ritardato:** la navigazione parte dopo `nav_delay` secondi. Se partissero insieme alla simulazione, AMCL e le mappe dei costi aspetterebbero scansioni e trasformazioni che non esistono ancora.

## Risultati

- **Braccio:** con la base ferma, errore di inseguimento sotto 0,11 mm a fine moto. Con la base che parte bruscamente a 0,8 m/s girando durante il moto, picco di circa 10 mm e ritorno a 0,08 mm. Trasportando il muro, errore sotto 0,24 mm in posizione e sotto 3·10⁻³ rad in orientamento.
- **Visione:** posa del marcatore con errori di 0,6, 0,2 e 1,5 mm e di 0,2° nella rotazione, rispetto alla posa reale di Gazebo. La posa senza marcatore, dalla profondità, coincide con quella ArUco entro 0,1 mm nel piano, 1,2 mm in quota e 0,12° nella rotazione, e la sequenza di presa funziona con entrambe.
- **Allineamento:** partendo a 2,8 m dal muro, la base arriva al punto entro 8 cm, con la faccia entro 2 cm da 0,75 m.
- **Missione nell'arena, mappa salvata e AMCL:** completata in 3 prove su 3, in 34,5–35,7 s, con il passo della fisica di 1 ms. La base si ferma a circa 2,6 m dal muro, si allinea, il braccio sposta il muro di lato e la base raggiunge la destinazione. I moti del braccio finiscono con meno di 0,6 mm di errore, tranne il trasporto del muro al punto di deposito (1,5–1,8 mm).
- **Navigazione senza mappa (mondo `office`):** stanza C raggiunta in circa 14 s a velocità massima, attraversando zone non esplorate e un corridoio.
- **Missione nell'arena senza mappa (SLAM e Nav2, muro senza marcatore):** completata in 52,9 s, giro iniziale compreso, nella prova con la simulazione alleggerita. Muro riconosciuto a 3,45 m, punto davanti al muro a 1,5 m, nessuna sosta.
- **Missione senza mappa, due muri senza marcatore (mondo `office`):** con le correzioni di questa fase (punto davanti al muro con spazio per ruotare, punto inseguito più vicino, simulazione alleggerita) completata in 82,8 s: nessun avviso di collisione, nessuna manovra di recupero oltre al giro iniziale, presa al primo tentativo per entrambi i muri, errore finale del braccio sotto 0,71 mm. Prima delle correzioni era completata in 3 prove su 3, in 74,2–90,9 s, ma con 1–4 soste del controllore sul percorso verso il secondo muro e, nella prova più lenta, una rotazione di recupero. Le prove con le correzioni sono singole: la verifica su 10 missioni è prevista alla fine del progetto.
- **Avvio della simulazione:** con l'attesa fissa di 5 s il braccio è caduto in 1 avvio su 8; con `start_simulation.py` in nessuno di 8.

**Criteri di successo** (da misurare su missioni ripetute): missione completata in almeno 9 prove su 10; dopo l'allineamento, faccia entro 2 cm da 0,75 m e orientamento entro 0,02 rad; presa al primo tentativo in almeno 9 prove su 10; durata media e massima della missione.

## Piano di lavoro

- [x] **Fase 0** — Ambiente di sviluppo (Docker, Gazebo Fortress, dipendenze)
- [x] **Fase 1** — Modello del robot: base Husky, braccio UR5e, lidar e telecamera
- [x] **Fase 2** — Braccio: controllo in coppia, traiettorie cartesiane, presa con giunto staccabile
- [x] **Fase 3** — Visione: posa del muro dal marcatore ArUco, sequenza di presa con controlli
- [x] **Fase 4** — Base: arena, mappa, AMCL e Nav2, passaggio bloccato, allineamento con il lidar
- [x] **Fase 5** — Integrazione: azioni, coordinatore, file di avvio unico
  - [ ] criteri di successo misurati su missioni ripetute
- [ ] **Fase 6** — Estensioni
  - [x] 6.0 — Codice predisposto per le estensioni
  - [x] 6.1 — Odometria con EKF (ruote e IMU) e posa reale da Gazebo
  - [ ] 6.2 — Navigazione in un ambiente sconosciuto
    - [x] SLAM e Nav2 insieme, mondo mai mappato, velocità massima
    - [ ] esplorazione automatica delle zone sconosciute (`explore_lite`), facoltativa
    - [x] missione senza mappa statica: muro riconosciuto da lidar e telecamera
  - [ ] 6.3 — Riconoscimento dei muri senza marcatore
    - [x] posa del muro dalla profondità con PCL, confrontata con ArUco
    - [x] presa senza marcatore (`wall_detection:=depth`)
    - [x] mondo con il muro senza marcatore
    - [x] riconoscimento da lontano con la telecamera rivolta in avanti (profondità), per la missione senza mappa statica
  - [ ] 6.4 — Più muri
    - [x] pinza con un giunto per muro, missione ripetuta per ogni muro, memoria dei muri visti e deposti
    - [x] avvio della simulazione a controllori pronti
    - [x] soste davanti agli spigoli: punto davanti al muro con spazio per ruotare, punto inseguito più vicino
    - [x] simulazione alleggerita (fisica a 2 ms, telecamera a 320 × 240 e 10 Hz)
    - [ ] muri rimovibili riconosciuti dal colore rosso
    - [ ] muro visto di spigolo (due facce nella scansione)
    - [ ] scelta del lato di deposito
    - [ ] mappa più complessa con più muri
  - [ ] valutazione misurata della localizzazione rispetto alla posa reale (rotazioni a più velocità, moltiplicatore non tarato, percorso chiuso, missione)
  - [ ] robot su una rampa: EKF in 3D, gravità del modello del braccio ricavata dall'orientamento della base, presa con l'orientamento completo del muro
  - [ ] localizzazione con GPS all'aperto, come in Basiri et al. (due EKF e `navsat_transform_node`)
  - [ ] scelta tra più sorgenti di comando della base (`twist_mux`)
  - [ ] verifica della presa (contatto, controllo dopo il sollevamento)
  - [ ] durata dei moti del braccio calcolata dalla lunghezza e da una velocità massima
  - [ ] muri che si muovono: posa aggiornata durante l'avvicinamento (controllo visivo)
  - [ ] filtro della posa del muro su più rilevamenti; carico non noto stimato dopo la presa
  - [ ] lidar con un campo visivo più ampio

L'elenco completo dei file creati e modificati in ogni fase è nella cronologia dei commit (`git log --stat`), un commit per fase.

## Crediti

- **Corso RoboticsLab2026:** script Docker (`ros2_docker_scripts`), struttura del file di avvio del robot (`iiwa.launch.py` di `ros2_sensors_and_actuators`), classi KDL e `ros2_kdl_node` con il suo file di avvio (`ros2_kdl_package`), file di SLAM e navigazione, viste RViz e `reach_goal.py` (`ros2_fra2mo`), struttura dei nodi publisher e subscriber (`ros2_package`) e del pacchetto delle interfacce (`ros2_package_interfaces`), immagine del marcatore (`arucotag` di `ros2_iiwa`).
- **Librerie:** modello dell'Husky, parametri del controllore delle ruote e dell'EKF (Clearpath: `clearpath_platform_description`, `clearpath_control`, `clearpath_sensors_description`); modello dell'UR5e (`ur_description`); `aruco_ros` (PAL Robotics); `slam_toolbox`, Nav2 e `nav2_simple_commander`; `robot_localization`; PCL, OpenCV, `cv_bridge`, `image_geometry`; `tf2`, `tf2_kdl`, `tf2_eigen`; mondo vuoto ed esempio del giunto staccabile di Gazebo.
- **Documentazione di ROS 2:** tutorial sulla creazione delle azioni e su server e client delle azioni (C++ e Python).
- **Idee senza codice:** segmentazione a distanza di salto di `laser_segmentation` (A. J. Tudela); da Basiri et al.: allineamento con il laser entro 2 m dal muro, riconoscimento del muro dalla lunghezza dei segmenti della scansione, mappe dei costi dal solo lidar e coordinamento della missione; presa magnetica dalla competizione MBZIRC 2020.

## Origine del codice

**Corso:** un repository del corso RoboticsLab2026. **Libreria:** un pacchetto ROS o Gazebo esterno. **Nuovo:** scritto per questo progetto, con l'aiuto dell'assistente di intelligenza artificiale.

| File | Origine | Modifiche |
| --- | --- | --- |
| `docker_scripts/` | Corso (`ros2_docker_scripts`) | dipendenze del progetto, opzioni per la scheda grafica, comando come argomento aggiuntivo, prompt colorato |
| `start.sh`, `connect.sh` | Nuovo | semplificano l'uso degli script del corso |
| `husky_ur_description/urdf/` | Nuovo, con macro di Libreria | macro `a200` (Clearpath) e `ur_robot` (Universal Robots); IMU sul modello di `microstrain_imu`; giunto staccabile configurato come nell'esempio di Gazebo `detachable_joint.sdf` |
| `husky_ur_description/config/` | Libreria | parametri della base e dell'EKF da `clearpath_control`, moltiplicatore tarato |
| `husky_ur_description/launch/gazebo.launch.py` | Corso (`ros2_sensors_and_actuators`) | struttura di `iiwa.launch.py`; nuovi: avvio in pausa, muri letti dal file del mondo, argomento `world`, EKF |
| `husky_ur_description/scripts/` | Nuovo, su modello del Corso | struttura dei nodi di `ros2_package`; `start_simulation.py` usa i servizi di `controller_manager` al posto dei suoi `spawner` |
| `husky_ur_description/worlds/` | Libreria | da `empty.sdf` di Gazebo Fortress; stanze e muri nuovi |
| `husky_ur_description/models/wall/`, `wall_plain/` | Nuovo e Corso | struttura e immagine del marcatore dal modello `arucotag` (`ros2_iiwa`); `wall_plain` senza marcatore |
| `husky_ur_control/include/`, `src/kdl_*.cpp` | Corso (`ros2_kdl_package`) | `KDLRobot`: catena tra due link indicati per nome, dimensioni dei Jacobiani, `setPayload`, tolto un secondo calcolo inutilizzato della derivata del Jacobiano |
| `husky_ur_control/src/ros2_kdl_node.cpp` | Corso (`ros2_kdl_package`) | vedi sotto |
| `husky_ur_control/src/aruco_grasp_node.cpp` | Nuovo | nello stile del nodo del corso; server e client delle azioni dal tutorial di ROS 2; conversioni con `tf2_kdl` |
| `husky_ur_control/src/wall_detector_node.cpp` | Nuovo, su modello del Corso | struttura dei nodi di `ros2_package`; elaborazione della nuvola con le funzioni di PCL |
| `husky_ur_control/launch/`, `config/` | Corso (`ros2_kdl_package`) | da `iiwa_kdl.launch.py`; `aruco_ros` configurato come in `ros2_vision`; carico letto dal modello del muro |
| `husky_ur_interfaces/` | Corso (`ros2_package_interfaces`) | file `.action` come nel tutorial di ROS 2 sulla creazione delle azioni |
| `husky_ur_navigation/config/`, `rviz/` | Corso (`ros2_fra2mo`) | sistemi di riferimento e topic dell'Husky, più le modifiche descritte nelle note di progetto; `mission.yaml` nuovo |
| `husky_ur_navigation/launch/` | Corso (`ros2_fra2mo`) | da `fra2mo_slam`, `fra2mo_navigation` e `fra2mo_explore`; `mission.launch.py` nuovo, con la stessa struttura |
| `husky_ur_navigation/maps/` | Generato | con `slam_toolbox` e `map_saver_cli` |
| `husky_ur_navigation/scripts/blocked_passage.py` | Corso (`ros2_fra2mo`) | da `reach_goal.py`; nuovi il riconoscimento del blocco, il controllo della mappa dei costi, calcolato con NumPy (immagine integrale), e il riconoscimento del muro da scansione e telecamera |
| `husky_ur_navigation/scripts/mission_coordinator.py`, `cmd_vel_relay.py` | Nuovo | client delle azioni dal tutorial di ROS 2 per Python |
| `husky_ur_navigation/src/laser_align_node.cpp` | Nuovo, su modello del Corso | struttura dei nodi di `ros2_package`; segmentazione con il metodo di `laser_segmentation` (il metodo, non il codice); allineamento e segmenti lunghi quanto il muro da Basiri et al. |

**Modifiche a `ros2_kdl_node.cpp`:** le modalità in posizione e in velocità sono invariate. Le modifiche sono:

- catena tra due link indicati per nome, limiti dei giunti dell'UR5e, 6 comandi invece di 7;
- giunti letti per nome da `/platform/joint_states`, con un passo di controllo per ogni messaggio;
- modalità in coppia: cinematica inversa ad anello chiuso con orientamento, integrazione e derivazione dei riferimenti, dinamica inversa con `idCntr` (l'originale invia una sinusoide di prova);
- ritardo iniziale e parametro `initial_motion`;
- nuove pose dal topic `/arm/goal_pose` e dall'azione `MoveArm`, con controlli sul tipo di traiettoria, sul moto in corso e sullo sbraccio;
- carico dell'oggetto afferrato aggiunto al modello KDL e tolto al rilascio;
- un messaggio all'inizio e uno alla fine di ogni moto, con le statistiche dell'errore;
- tolto un secondo aggiornamento del modello nello stesso passo, già fatto con la stessa misura all'inizio del passo.

## Uso di strumenti di intelligenza artificiale

Il progetto è stato sviluppato con l'aiuto di Claude (Anthropic). L'assistente è stato usato per cercare pacchetti e repository di riferimento, leggere gli articoli suggeriti, discutere l'architettura, proporre codice e configurazioni, scrivere i nodi nuovi (indicati come **Nuovo** in [Origine del codice](#origine-del-codice)), analizzare mappe e misure di odometria, trovare le cause dei fallimenti delle prove e scrivere la documentazione. Fino alla fase 6.2 l'autore ha inserito ogni modifica nel repository, eseguito le prove in simulazione e revisionato il codice. Per la missione in un ambiente mai mappato (fase 6.3: riconoscimento del muro da scansione e telecamera, giro iniziale, posa di trasporto, durata dei moti del braccio) l'assistente ha scritto le modifiche direttamente in un ramo separato e le ha verificate con prove sintetiche, simulazioni senza interfaccia grafica e la simulazione cinematica del braccio. L'autore ha eseguito le missioni complete, ha fatto leggere i risultati all'assistente e ha deciso l'unione nel ramo principale. Per la missione con più muri (fase 6.4) l'autore ha scelto l'impostazione: un modello di muro con un indice per ogni muro, la missione ripetuta, la memoria dei muri, la posa di trasporto centrale e nessun criterio per distinguere i muri fuori dal percorso. L'assistente ha scritto il codice in un ramo separato, ha trovato e corretto la caduta del braccio all'avvio e ha eseguito le missioni riportate nei risultati, senza interfaccia grafica. Per le soste davanti agli spigoli l'assistente ha registrato e analizzato le missioni (posa, percorso, mappa dei costi) e ha proposto le correzioni; l'autore ne ha inserite una parte, ha eseguito le missioni con l'interfaccia grafica e ha fatto leggere i log all'assistente, che ha inserito le altre su sua richiesta.
