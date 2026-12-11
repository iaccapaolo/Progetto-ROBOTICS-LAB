# Manipolatore mobile per la rimozione di muri

Progetto tecnico del corso **Robotics Lab 2026** (Prof. Mario Selvaggio, Università di Napoli Federico II).

Autore: Paolo Iaccarino

## Panoramica

Un manipolatore mobile, cioè una base Clearpath Husky con un braccio Universal Robots UR5e, deve raggiungere una destinazione lungo un percorso in cui alcuni passaggi sono chiusi da muri leggeri. Ogni *muro* è un blocco rosso di 0,40 × 0,10 × 0,35 m e 1 kg, ruotato nella porta in modo che i varchi ai lati siano più stretti della base; le pareti dell'edificio si chiamano invece *pareti*. Quando la navigazione trova il passaggio bloccato, la base si allinea davanti al muro e chiede al braccio di rimuoverlo. Il braccio individua il muro con una telecamera sul polso, lo afferra con un giunto staccabile di Gazebo e lo sposta di lato. Poi la base riprende la navigazione.

Base e braccio sono trattati come due robot che collaborano, con controllori, sensori e topic separati. In Gazebo però formano un unico modello e condividono un solo gestore dei controllori (`controller_manager`). I topic della base sono sotto `/platform/...`, i controllori del braccio si chiamano `arm_*`.

In sintesi:

- **Braccio:** controllo in coppia con il nodo del corso `ros2_kdl_node`, adattato all'UR5e. Il punto di presa segue rette cartesiane, con cinematica inversa ad anello chiuso e dinamica inversa KDL.
- **Visione:** la posa del muro arriva dal marcatore ArUco sulla sommità, rilevato da `aruco_ros`, oppure senza marcatore, dall'immagine di profondità della telecamera elaborata con PCL. Un nodo di presa trasforma la posa del muro nelle pose della sequenza di presa e controlla con TF che la pinza sia sulla piastra prima di agganciare.
- **Base:** mappa costruita con `slam_toolbox`, localizzazione con AMCL, navigazione con Nav2. L'odometria è un filtro di Kalman esteso (EKF) di `robot_localization`, che fonde le ruote con il giroscopio di una IMU simulata.
- **Passaggio bloccato:** con la mappa salvata, un nodo riconosce il blocco dalle manovre di recupero di Nav2 e dalla mappa dei costi, e ferma la base. In un ambiente mai mappato il muro viene riconosciuto durante il moto, come in Basiri et al. (vedi [Crediti](#crediti)): un segmento della scansione lungo quanto la faccia del muro, confermato dalla telecamera che vede da lontano un oggetto rosso della forma del muro. Un nodo basato sul lidar stima la retta della faccia del muro, anche visto di spigolo, e porta la base di fronte al muro, alla distanza di presa.
- **Missione:** ogni passo è un'azione ROS 2 (moto del braccio, allineamento della base, passo di presa), con aggiornamenti durante l'esecuzione e un risultato finale. Un coordinatore esegue le azioni in sequenza, con un tempo massimo per ciascuna, e le ripete per ogni muro trovato lungo il percorso. Tutto parte da un unico file di avvio.

**Stato:** fasi 0–5 completate (ambiente, modello, braccio, visione, navigazione, integrazione); restano da misurare i criteri di successo su missioni ripetute. Fase 6 (estensioni) in corso: la missione funziona anche in un ambiente mai mappato, con più muri senza marcatore riconosciuti dal colore. Vedi [Piano di lavoro](#piano-di-lavoro).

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
    │   ├── config/              # controllers.yaml, localization.yaml (EKF), twist_mux.yaml (comandi della base)
    │   ├── models/              # wall (muro con marcatore ArUco), wall_plain (senza), arredi del deposito da Gazebo Fuel
    │   ├── worlds/              # vedi la tabella dei mondi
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
        ├── scripts/             # blocked_passage, mission_coordinator
        └── src/laser_align_node.cpp  # allineamento al muro, azione AlignBase
```

## Uso

Tutti i file di avvio accettano `world:=<mondo>`. I mondi disponibili:

| Mondo | Contenuto |
| --- | --- |
| `arena` (predefinito) | due stanze, una porta chiusa da un muro con marcatore; mappa salvata in `maps/` |
| `wall`, `wall_plain` | il robot e un muro davanti, con e senza marcatore: per provare il solo braccio |
| `office` | tre stanze in fila, mai mappate, con un muro senza marcatore in ciascuna delle due porte; destinazione nella terza stanza, in (7, 0) |
| `office_test` | `office` con un blocco grigio della forma del muro |
| `warehouse` | capannone mai mappato di tre stanze, con arredi da Gazebo Fuel e tre muri senza marcatore |

### Missione completa

```bash
ros2 launch husky_ur_navigation mission.launch.py
```

Il file di avvio fa partire la simulazione con il braccio e, dopo `nav_delay` secondi, la navigazione, `laser_align_node` e `mission_coordinator.py`. Il coordinatore aspetta che Nav2 e i server delle azioni `MoveArm`, `AlignBase` e `GraspStep` siano pronti, poi:

1. porta il braccio nella posa di trasporto (`MoveArm`), con la telecamera rivolta in avanti;
2. invia la destinazione, nella seconda stanza dell'arena. Alla prima manovra di recupero di Nav2 annulla la richiesta e cerca l'ostacolo nella mappa dei costi;
3. allinea la base davanti al muro, a 0,75 m (`AlignBase`);
4. sceglie dalla mappa il lato del deposito, cioè dove posare il muro, a sinistra o a destra della base; se nessun lato è libero si ferma prima di muovere il braccio;
5. porta il braccio nella posa di osservazione ed esegue la sequenza di presa (`GraspStep`): `approach` e `grasp` fino a 3 tentativi, poi `attach`, `lift`, `place`, `lower`, `release`. Infine riporta il braccio nella posa di trasporto, passando per quella di osservazione;
6. svuota le mappe dei costi, dove il muro è ancora segnato, e invia di nuovo la destinazione. Se trova un altro muro ripete i passi da 3 a 6, per un massimo di 5 muri (`max_walls`).

Ogni passo ha un tempo massimo: 60 s per l'allineamento, 30 s per un moto del braccio o un passo di presa. Alcuni errori hanno un ripiego:
- una navigazione fallita senza un muro in vista viene ripetuta, fino a 3 volte (`retries`);
- dopo una rimozione, una manovra di recupero senza un nuovo ostacolo non è un errore: il coordinatore invia di nuovo la destinazione;
- se Nav2 non raggiunge il punto davanti al muro (vedi sotto), l'allineamento parte da dove si trova la base;
- se dopo `lift` il muro è ancora a terra, la pinza lo lascia e la presa ricomincia da `approach`, fino a 3 volte.

Gli altri errori fermano la missione, che stampa `Mission failed: <passo>`.

**Missione in un ambiente mai mappato.** Nel mondo `office`, con lo SLAM e due muri senza marcatore, uno in ciascuna delle due porte da attraversare:

```bash
ros2 launch husky_ur_navigation mission.launch.py world:=office use_slam:=true wall_detection:=depth goal_x:=7.0 goal_y:=0.0
```

Il mondo `office_test` è `office` con in più un blocco grigio fisso, delle dimensioni del muro, nella stanza di partenza: il robot deve ignorarlo (vedi *Colore* nelle note). Si avvia con `world:=office_test`.

**Missione nel mondo `warehouse`.** Un capannone di 14 × 11,8 m con pareti alte 2,5 m e arredi realistici, mai mappato. Ha tre stanze collegate solo da passaggi chiusi da muri rossi:
- **ricevimento merci** (partenza): carrello elevatore, transpallet, bancali carichi;
- **magazzino**: diviso da una fila di scaffalature per pallet con un solo varco;
- **ufficio** (arrivo): scrivanie, sedie, armadi.

Il robot deve togliere `wall_1` sulla porta del magazzino, `wall_2` nel varco tra le scaffalature e `wall_3` sulla porta dell'ufficio; accanto a `wall_2` una cassa occupa il lato sinistro della base allineata, quindi il coordinatore deve scegliere il deposito a destra.

```bash
ros2 launch husky_ur_navigation mission.launch.py world:=warehouse use_slam:=true wall_detection:=depth goal_x:=10.3 goal_y:=0.0
```

Senza mappa salvata (`use_slam:=true`) la missione cambia in tre punti:

- **a) tra i passi 1 e 2:** la base fa un giro sul posto, così mappe dei costi e SLAM vedono subito le pareti attorno alla base;
- **b) al posto del riconoscimento del passo 2:** durante la navigazione il coordinatore confronta i segmenti della scansione lunghi quanto la faccia del muro con i muri rossi visti dalla telecamera; quando coincidono, entro 0,5 m, il passaggio è bloccato;
- **c) tra i passi 2 e 3:** se il muro è a più di 2 m, Nav2 porta prima la base in un punto davanti al muro, lungo la sua normale; poi la base si gira verso il muro e parte l'allineamento.

Il resto è come nell'arena. Il muro rimosso sparisce dalle mappe dei costi appena il lidar vede il passaggio libero.

| Argomento | Predefinito | Descrizione |
| --- | --- | --- |
| `world` | `arena` | `arena`, `office`, `office_test`, `warehouse`, `wall` |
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
| `world` | `arena` | `arena`, `wall`, `wall_plain`, `office`, `office_test`, `warehouse` |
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
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: place}"     # punto di deposito a sinistra, muro ruotato di 90° (a destra: {command: place, side: right})
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: lower}"
ros2 action send_goal --feedback /arm/grasp_step husky_ur_interfaces/action/GraspStep "{command: release}"   # sgancia, poi il braccio sale
```

Con `wall_detection:=depth` la stessa sequenza usa la posa stimata dalla profondità, senza il marcatore; il mondo `wall_plain` ha il muro senza marcatore. La posizione del muro si controlla con `ign model -m wall_1 -p`. Il punto di deposito a sinistra e la rotazione del muro in quel punto sono parametri di `aruco_grasp_node` in `kdl_param.yaml`; quello a destra è il suo simmetrico rispetto all'asse della base.

Per guidare la base con la tastiera (tasti `i`, `,`, `j`, `l`, e `k` per fermarsi); la tastiera ha la priorità su Nav2 e sull'allineamento, quindi funziona anche durante una missione:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_teleop
```

### Navigazione della base

I comandi seguenti usano il mondo `arena`. Ogni prova va fatta con una simulazione nuova, perché l'odometria deve partire da zero nella posa in cui è ancorato il sistema di riferimento `map`.

**Costruzione della mappa.** La mappa `maps/arena.yaml` è già nel repository. Per ricostruirla:

```bash
ros2 launch husky_ur_control husky_ur_kdl.launch.py
# in un altro terminale
ros2 launch husky_ur_navigation husky_slam.launch.py
# in un altro terminale: guidare piano in entrambe le stanze, vicino ai muri
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/platform/cmd_vel_teleop
# quando tutta l'arena compare nella mappa
cd ~/ros2_ws/src/husky_ur_navigation/maps && ros2 run nav2_map_server map_saver_cli -f arena --ros-args -p save_map_timeout:=10.0
```

`husky_slam.launch.py` toglie il muro dalla simulazione, perché non finisca nella mappa salvata; nella missione con `use_slam:=true` i muri restano, salvo `remove_wall:=true`. Conviene ruotare piano (circa 0,2 rad/s): le rotazioni sul posto, in cui le ruote slittano, sono la principale fonte di errore dell'odometria.

**Navigazione sulla mappa.**

```bash
ros2 launch husky_ur_navigation husky_navigation.launch.py
```

Avvia il server della mappa, AMCL, Nav2 e RViz; i comandi di Nav2 arrivano alla base attraverso `twist_mux`, avviato con la simulazione. In RViz la scansione del lidar deve cadere sui muri della mappa; altrimenti si corregge la posa con il pulsante `2D Pose Estimate`. Le destinazioni si inviano con il pulsante `Nav2 Goal` oppure da terminale:

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 2.0, y: 1.0}, orientation: {z: 0.0, w: 1.0}}}}" --feedback
```

**Navigazione senza mappa.** Con `use_slam:=true` la mappa si costruisce durante il moto e Nav2 pianifica anche attraverso le zone non ancora esplorate. Nel mondo `office`, mai mappato e senza muri (`remove_wall:=true`), la destinazione è nella terza stanza, nel punto (7, 0):

```bash
ros2 launch husky_ur_navigation mission.launch.py world:=office use_slam:=true remove_wall:=true goal_x:=7.0 goal_y:=0.0
```

Con `mission:=false` il coordinatore non parte e la destinazione si invia da RViz o con il comando precedente.

**Passaggio bloccato e allineamento, a mano.** Con la navigazione in esecuzione:

```bash
ros2 run husky_ur_navigation laser_align_node --ros-args -p use_sim_time:=true -r cmd_vel:=/platform/cmd_vel_align -r scan:=/platform/scan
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
| `/platform/cmd_vel_unstamped` | `geometry_msgs/msg/Twist` | comando di velocità della base, scelto da `twist_mux` |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | comando di Nav2, ingresso di `twist_mux` (priorità 10) |
| `/platform/cmd_vel_align` | `geometry_msgs/msg/Twist` | comando di `laser_align_node`, ingresso di `twist_mux` (priorità 50) |
| `/platform/cmd_vel_teleop` | `geometry_msgs/msg/Twist` | comando da tastiera, ingresso di `twist_mux` (priorità 100) |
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
- **Avvio senza caduta:** Gazebo parte in pausa. `start_simulation.py` carica e configura i controllori controllandone lo stato dopo ogni richiesta, sgancia i muri (i giunti staccabili li agganciano appena il robot compare), attiva i controllori e toglie la pausa: il braccio riceve la compensazione della gravità dal primo passo. Con gli `spawner` e un'attesa fissa di 5 s, una risposta persa di `controller_manager` faceva riprovare lo `spawner` dopo 30 s, e intanto il braccio senza coppie cadeva.
- **Mondi:** il nome del mondo dentro il file deve coincidere con il nome del file, perché da esso si ricavano i servizi `/world/<mondo>/control` e `/world/<mondo>/remove`; con un nome diverso la simulazione resta in pausa. Nell'arena la porta è larga 1,4 m ed è chiusa dal muro ruotato di 20°: i varchi ai lati (circa 0,5 m) sono troppo stretti per l'Husky, largo 0,67 m.
- **Muro:** un parallelepipedo rosso di 0,10 × 0,40 × 0,35 m e 1 kg, con una piastra bianca sulla sommità (in `wall` anche il marcatore ArUco). Massa e inerzia vengono lette da `model.sdf` all'avvio del braccio, quindi sono scritte in un solo posto. Nei mondi ogni muro ha un nome con un indice (`wall_1`, `wall_2`, …): il file di avvio legge questi nomi dal file del mondo, quindi per aggiungere un muro basta inserirlo lì, come `<include>` di nome `wall_N`.
- **Sensori:** un lidar `gpu_lidar` davanti al paraurti, con un campo visivo di 180° (la metà posteriore sarebbe coperta dal robot) e il piano di scansione a 0,22 m da terra. Una telecamera RGB-D sul polso, con l'asse ottico lungo la direzione di avvicinamento della pinza e il campo visivo di una RealSense D435, a 320 × 240 pixel e 10 Hz. Una IMU a 100 Hz sul centro della base.
- **Passo della fisica:** 3 ms. Con 1 ms e la telecamera a 640 × 480 e 15 Hz la simulazione andava a 0,4 volte il tempo reale; con 2 ms a 0,75–1,0 nei mondi semplici, ma a circa 0,5 nel mondo `warehouse` con la missione e le interfacce grafiche. I controllori (`update_rate` 500 Hz) girano al massimo una volta per passo, quindi con 3 ms a 333 Hz, e i messaggi dei giunti arrivano a 333 Hz. Il moto più impegnativo è il trasporto del muro al deposito (1 kg, rotazione di 90°): nell'arena l'errore finale era 1,5–1,8 mm con 1 ms e 3,5 mm con 2 ms; con 3 ms, nel mondo `warehouse`, 0,85–1,37 mm (picco di 4,6 mm durante il moto), e il moto successivo torna a 0,3 mm. Gli altri moti finiscono entro 1,1 mm.
- **Mondo `warehouse`:** gli arredi vengono da Gazebo Fuel (vedi [Crediti](#crediti)). Ognuno tiene la mesh visibile originale, ma è statico e ha una sola scatola di collisione: anche in un modello statico ogni forma di collisione costa alla fisica a ogni passo. Con le scatole originali (25 per ogni cassa e per il carrello elevatore, 18 per ogni scaffalatura) il mondo aveva 349 forme contro le 13 di `office`, e andava a 0,3–0,46 volte il tempo reale; con una scatola per arredo il solo Gazebo è veloce come in `office`. Lidar e telecamera vedono la mesh, non la collisione: per alleggerire il rendering le texture sono ridotte da 4096 a 1024 pixel e le ombre sono spente (con pareti di 2,5 m scurirebbero intere stanze). Il lidar vede un solo piano a 0,22 m: per questo ogni ripiano basso porta una scatola e ogni campata delle scaffalature un bancale con una cassa, altrimenti gli scaffali sembrerebbero vuoti e la base potrebbe passare sotto le travi (la prima a 1,5 m). Travi e carrello elevatore, rossi e arancioni, sono stati resi gialli: i muri rimovibili restano gli unici oggetti rossi. Le distanze nei punti della missione sono state controllate sulla vista dall'alto delle collisioni, con la base allineata lungo la normale del muro come in `laser_align_node`: lo spazio accanto ai punti di deposito coincide entro 1–7 cm con quello misurato dal coordinatore. `wall_2` è ruotato in modo che la base allineata si giri verso una cassa sulla sinistra, che copre il deposito sinistro di circa 13 cm: quel muro va posato a destra.

### Controllo del braccio

- **Nodo:** `ros2_kdl_node` del corso, con la modalità in coppia completata. Legge i giunti del braccio per nome da `/platform/joint_states` ed esegue un passo di controllo per ogni messaggio, invece del timer da 100 ms dell'originale, troppo lento per il controllo in coppia.
- **Dinamica inversa:** `τ = M(q̈d + Kd·ė + Kp·e) + C + g`, con `Kp = 100` e `Kd = 20`: pulsazione naturale di 10 rad/s, smorzamento critico.
- **Traiettoria:** una retta dalla posizione attuale a quella richiesta, con profilo di velocità trapezoidale (1 s, di cui 0,20 s di accelerazione). L'orientamento ruota attorno a un asse fisso con la stessa legge oraria `s(t)`, così posizione e orientamento partono e si fermano insieme. La cinematica inversa ad anello chiuso `q̇d = J⁺(ṗd + Kp·e_p; ω_d + Ko·e_o)`, con `Kp = Ko = 10 s⁻¹`, dà i riferimenti di velocità; `qd` è il loro integrale e `q̈d` la loro differenza finita. Il passo di integrazione `traj_duration / trajectory_len` = 1 s / 333 deve essere l'intervallo tra due messaggi dei giunti (3 ms): `trajectory_len`, `traj_duration` e il passo della fisica vanno cambiati insieme, altrimenti il tempo della traiettoria non scorre con quello simulato.
- **Pose richieste:** la posa iniziale è lontana dalle singolarità e il nodo la mantiene finché non arriva una richiesta (`initial_motion: false`). Una posa viene rifiutata se il braccio è già in moto o se è oltre `max_reach = 0,80 m`: lo sbraccio dell'UR5e (0,85 m) corrisponde alla singolarità a braccio teso.
- **Posa di trasporto:** telecamera rivolta in avanti e 20° verso il basso, sull'asse della base, quindi uguale per un deposito a sinistra o a destra. Il punto di presa è 0,40 m avanti ad `arm_base_link`: a 0,25 m il centro del polso cade quasi sull'asse della spalla (singolarità di spalla) e la cinematica inversa divergeva tornando dal deposito. Dal deposito il braccio passa per la posa di osservazione, perché la retta diretta richiede velocità dei giunti oltre il limite dell'UR5e (π rad/s). Con queste pose il valore singolare minimo del Jacobiano è 0,15 (simulazione cinematica in PyKDL). Limite: il punto di presa sporge di 15 cm dall'ingombro usato da Nav2, a più di 0,7 m da terra; nel mondo `warehouse`, con pareti e scaffali più alti, lo sbalzo non è protetto dalle mappe dei costi.
- **Carico:** quando il muro è agganciato, `KDLRobot::setPayload` aggiunge la sua inerzia all'ultimo segmento della catena e la toglie al rilascio. Senza questa correzione l'inerzia del polso è sottostimata di circa 70 volte e il braccio oscilla, con errori di circa 10 mm.

### Visione e presa

- **Marcatore:** `aruco_ros single`, con i parametri del suo `single.launch.py`, pubblica la posa del marcatore in `arm_base_link`. Il lato del marcatore (`marker_size`, 0,08 m) deve essere esatto: con un valore sbagliato tutte le distanze sono scalate dello stesso fattore.
- **Posa di osservazione:** 40 cm sopra il muro, con il punto di presa 7 cm oltre il centro del muro perché la telecamera è 7 cm dietro il punto di presa. Così il muro resta al centro dell'immagine anche se la base si ferma fino a 15 cm fuori posizione.
- **Nodo di presa:** `aruco_grasp_node` riceve la posa del muro sul topic relativo `wall_pose`, collegato dal file di avvio ad ArUco o al rilevatore senza marcatore. Il passo `approach` congela la posa (vicino alla piastra il muro non si vede più) e ne ricava il sistema di riferimento di presa, con la sola rotazione attorno alla verticale; tutte le pose della sequenza sono questo sistema arretrato lungo l'asse z della pinza.
- **Verifica dopo il sollevamento:** il piano del lidar è a 0,22 m da terra e il muro sollevato di 0,35 m ne esce. Prima della presa il coordinatore memorizza la faccia del muro vista dal lidar; dopo `lift`, alla prima scansione successiva, la faccia non deve esserci più entro 10 cm (`lift_check_distance`). Se c'è, il muro non è salito (magnete che non ha tenuto, muro scivolato): il coordinatore manda lo sgancio, riporta il braccio nella posa di osservazione e ripete la presa. Il controllo usa un sensore diverso da quello che ha guidato la presa, e non dipende dalla simulazione del magnete.
- **Controlli:** prima di scendere, `grasp` confronta un nuovo rilevamento con quello congelato e ripete l'avvicinamento se il muro si è spostato di più di 1 cm o 3°. `attach` parte solo se la pinza, misurata con TF, è entro 1 cm dal centro della piastra, 5 mm in altezza e 3° in rotazione: il giunto di Gazebo aggancerebbe a qualsiasi distanza, e questi controlli sostituiscono la fisica di un magnete.
- **Rilevamento senza marcatore:** `wall_detector_node` (C++, PCL) costruisce la nuvola di punti dall'immagine di profondità con il modello della telecamera (`image_geometry`); i raggi dei pixel si calcolano una sola volta dal primo `camera_info`. Ogni punto viene portato in `arm_base_link` e tenuto solo tra 20 cm e 1 m da terra. Poi: un punto per cella di 5 mm (`VoxelGrid`), oggetti separati (`EuclideanClusterExtraction`), sommità di ogni oggetto come piano orizzontale (`SACSegmentation`, RANSAC), riquadro orientato della sommità dagli autovettori della covarianza delle coordinate orizzontali. L'oggetto con la sommità di 0,40 × 0,10 m a 0,355 m da terra è il muro; la posa è il centro della sommità, con la rotazione perpendicolare al lato lungo, nello stesso formato della posa ArUco. Il ciclo sui pixel usa operazioni su `float` e non prodotti di Eigen, lenti senza ottimizzazioni di compilazione, e il nodo elabora sempre l'immagine più recente (coda di un messaggio): 10 pose al secondo con 0,025 s di ritardo, sotto i 0,5 s oltre i quali il nodo di presa scarta una posa (`max_marker_age`).
- **Muro visto da lontano:** dalla posa di trasporto la telecamera vede il muro di lato, senza la sommità. Un oggetto che poggia sul pavimento (la sua parte più bassa arriva entro 4 cm dal taglio a 0,20 m), con il punto più alto alla quota del muro, abbastanza punti per la sua distanza (almeno quelli della faccia più piccola del muro sopra il taglio), l'ingombro non più grande del muro e almeno metà dei punti rossi, viene pubblicato su `/wall_detector/far` con posizione e rotazione. La portata della telecamera è 10 m, come quella del lidar. Con il muro visto solo in parte la rotazione può essere sbagliata: la correggono i segmenti della scansione (vedi *Passaggio bloccato*).
- **Colore:** i muri da rimuovere sono rossi, quelli dell'edificio no; forma e quota da sole non distinguono un oggetto fisso delle stesse dimensioni. Il nodo prende, tra le ultime immagini a colori ricevute, quella più vicina nel tempo all'immagine di profondità, entro 0,15 s (senza, non pubblica muri da lontano), e segna ogni punto come rosso se il suo pixel ha tinta entro 25° dal rosso, saturazione almeno 0,5 e luminosità almeno 0,15. Tinta e saturazione non cambiano con l'ombra; il bianco della piastra e il grigio non passano. L'informazione viaggia nell'intensità del punto (`pcl::PointXYZI`), che la `VoxelGrid` media: la media su un oggetto è la sua frazione di punti rossi (`min_red_fraction` 0,5). Il controllo dall'alto, per la presa, resta solo geometrico: da sopra si vede soprattutto la piastra bianca, e il muro è già stato confermato rosso da lontano.
- **Pinza:** una piastra magnetica di 2 cm su `arm_tool0`, come negli articoli della competizione MBZIRC 2020; il sistema `arm_grasp_point`, al centro della faccia esterna, è l'estremità della catena KDL. Un `DetachableJoint` di Gazebo fissa un modello preciso, quindi il robot ha un giunto per ogni muro, e `magnet_gripper.py` aggancia solo il muro più vicino al punto di presa, entro 3 cm in orizzontale. Usa le pose reali di Gazebo solo per fare la parte del magnete: i muri li trovano i sensori. Gli altri nodi vedono una sola pinza.

### Base e navigazione

- **Sorgenti dei comandi:** Nav2, `laser_align_node` e la tastiera comandano la base, ciascuno sul proprio topic. `twist_mux`, avviato con la simulazione, inoltra al controllore delle ruote il comando della sorgente con la priorità più alta tra quelle che hanno pubblicato negli ultimi 0,5 s: tastiera (100), allineamento (50), Nav2 (10). Prima i tre nodi pubblicavano sullo stesso topic e non si sovrapponevano solo perché il coordinatore annulla la navigazione prima dell'allineamento; ora una sorgente più importante prende il controllo da sola, e una che smette di pubblicare lo perde dopo 0,5 s. La tastiera ha la priorità più alta per poter riprendere la base a mano in qualunque momento; l'allineamento sta sopra Nav2 perché parte quando la navigazione è stata appena annullata, e una manovra di Nav2 ancora in corso non deve disturbarlo. Sostituisce il nodo che ripubblicava i comandi di Nav2 sul topic della base.
- **Controllore delle ruote:** `diff_drive_controller`, perché le due ruote di ciascun lato ricevono lo stesso comando. Il moltiplicatore della carreggiata è tarato a 1,90: con il valore di Clearpath per il robot reale (1,875) la rotazione stimata era il 5% più grande di quella vera, misurata ruotando sul posto e confrontando con la posa di Gazebo.
- **Odometria con EKF:** `robot_localization` pubblica `odom → base_link` fondendo le velocità delle ruote con la velocità di rotazione del giroscopio, come fa Clearpath, senza usare l'angolo delle ruote, che deriva per lo slittamento. È l'EKF locale della REP-105 (`map → odom → base_link`), in 2D; con le covarianze scelte la velocità di rotazione la decide il giroscopio. La posa reale (`/platform/ground_truth`) serve solo a misurare gli errori. In una prova con diverse rotazioni sul posto, errore di orientamento di 0,06° con l'EKF contro 21° con le sole ruote.
- **Mappa:** `slam_toolbox` in modalità sincrona, con il `slam.yaml` del corso. Con un lidar di 180° e pareti lunghe e senza dettagli, i valori del corso ruotavano un'intera stanza di circa 25°; `minimum_travel_distance` e `minimum_travel_heading` a 0,2 e la funzione di perdita `HuberLoss` lo evitano.
- **Localizzazione:** AMCL con i parametri del corso e posa iniziale `(0, 0, 0,087)`: la mappa salvata dell'arena è ruotata di circa 5° rispetto al mondo, e con orientamento nullo le pareti lontane apparivano spostate di circa 17 cm.
- **Nav2:** il `navigation.yaml` del corso, adattato all'Husky: ingombro di 1,00 × 0,68 m (l'Husky misura 0,99 × 0,67 m) più 3 cm di margine, `inflation_radius` di 0,55 m (tiene il percorso al centro della porta) e tolleranza sulla destinazione di 0,25 m, perché il posizionamento fine lo fa l'allineamento con il lidar. La mappa dei costi globale è una finestra mobile di 24 × 24 m centrata sul robot, perché con lo SLAM la mappa copre solo ciò che il lidar ha già visto: la destinazione deve essere entro 12 m dal robot.
- **Velocità:** 1,0 m/s e 1,0 rad/s, i limiti dell'Husky. Per non allargare le curve la curvatura dei comandi viene mantenuta: velocità scalate insieme nel filtro di velocità (`scale_velocities`), raggio minimo di rallentamento di 1,2 m ≥ v_max/ω_max, rallentamento vicino agli ostacoli. Il punto inseguito resta entro 0,9 m (`max_lookahead_dist`) e 0,6 s (`lookahead_time`): più avanti, subito dopo una porta finiva oltre lo spigolo, la base tagliava la curva e il controllo delle collisioni la fermava. L'allineamento con il lidar va a 0,25 m/s.
- **Mappe dei costi senza mappa salvata:** come in Basiri et al., contengono solo ciò che vede il lidar: lo strato statico è spento e la mappa globale segna gli ostacoli fino a 9,5 m e li libera fino a 10 m. La mappa di `slam_toolbox` si aggiorna solo quando la base si muove, quindi come strato statico avrebbe tenuto il muro nel passaggio dopo la rimozione, fatta a base ferma.
- **File di avvio:** l'argomento si chiama `use_slam` e non `slam`, perché `bringup_launch.py` di Nav2 dichiara già `slam` e gli argomenti passano ai file inclusi. Per lo stesso motivo `mission.launch.py` include la simulazione in un gruppo isolato (`GroupAction`), altrimenti il suo `params_file` arrivava anche a Nav2. La navigazione parte dopo `nav_delay` secondi, quando scansioni e trasformazioni esistono già.

### Passaggio bloccato e allineamento

- **Blocco con la mappa salvata:** `blocked_passage.py` invia la destinazione con `nav2_simple_commander`. Quando il muro chiude la porta, il pianificatore non trova un percorso e Nav2 avvia una manovra di recupero; il nodo annulla la richiesta, il che ferma la base, e cerca nella mappa dei costi globale le celle occupate che nella mappa salvata sono libere, con 15 cm di tolleranza attorno alle pareti mappate e senza le celle vicine ai muri già posati; celle sconosciute o fuori dalla mappa contano come non libere. La mappa dei costi viene riletta fino a 10 volte, ogni 0,5 s, finché le celle sono almeno 3 (`min_cells`). Il loro baricentro è l'ostacolo; se non ce ne sono, la manovra è un errore e non un blocco.
- **Segmenti della scansione:** a ogni scansione `laser_align_node` divide la scansione in tratti, separati da raggi senza eco o da salti di più di 10 cm tra punti consecutivi (come `laser_segmentation`). Ogni tratto viene poi diviso negli spigoli, come nella fase di divisione del metodo split-and-merge: se il punto più lontano dalla corda tra gli estremi dista più di 3 cm (`corner_distance`), il tratto si divide lì, ricorsivamente. Visto di lato, infatti, il muro dà un tratto a L, con la faccia lunga e l'estremità di 0,10 m, e una retta sull'intera L ha la normale sbagliata. Per ogni faccia la retta si stima con i minimi quadrati totali; le facce lunghe 0,40 ± 0,05 m vengono pubblicate su `/wall_segments` con la normale.
- **Blocco in un ambiente mai mappato** (Basiri et al.): `blocked_passage.py` porta i segmenti nel sistema `map` e li confronta con i muri visti dalla telecamera entro 8 m dalla base. Un segmento entro 0,5 m da uno di questi è il muro: il passaggio è bloccato. Il lidar da solo scambierebbe per il muro qualsiasi tratto di 40 cm; la telecamera da sola vede anche oggetti che non chiudono il passaggio. Se Nav2 avvia una manovra di recupero prima che un segmento della scansione confermi il muro, basta un muro visto dalla telecamera negli ultimi 10 s (`wall_timeout`) ed entro 8 m, e posizione e normale vengono da un segmento della scansione entro 0,5 m, se c'è: la rotazione stimata dalla telecamera su un muro visto in parte può essere sbagliata.
- **Punto davanti al muro:** oltre 2 m dal muro (`align_range`, come in Basiri et al.) Nav2 porta prima la base in un punto lungo la normale del muro. Mentre ruota sul posto la base occupa un cerchio di 0,65 m di raggio, quindi il punto è a 1,5 m dal muro (`approach_distance`) se nella mappa non ci sono celle occupate entro 0,70 m (`turn_radius`), altrimenti più vicino, a passi di 5 cm, fino a 1,0 m; se nessun punto ha spazio per girare, quello con più spazio, con un avviso. Si usa la mappa e non la mappa dei costi, che la manovra di recupero può aver appena svuotato. Poi, se il muro è a più di 0,5 rad dalla direzione della base (`face_tolerance`), la base si gira verso di esso (`Spin` di Nav2) e parte l'allineamento.
- **Allineamento con il lidar:** `laser_align_node`, a ogni scansione (10 Hz):
  - **muro:** parte dal punto più vicino alla posizione ricevuta (`wall_hint`, entro 40 cm) o, senza, dal punto più vicino in un cono di ±0,5 rad; poi dal punto più vicino al centro atteso, entro 30 cm (`track_distance`). Il tratto cresce sui due lati fino a un salto di 10 cm o a 0,45 m dal punto di partenza (`segment_radius`), così i bordi della porta restano fuori; viene diviso negli spigoli, e il muro è la faccia più lunga;
  - **faccia vista in parte:** se la faccia trovata è più corta di 0,35 m, con un'estremità fuori dal campo visivo o nascosta, il suo baricentro non è il centro del muro: il nodo usa allora il centro atteso e la normale dell'ultima faccia vista intera, salvata in `odom`. È ciò che permette di allinearsi partendo di spigolo;
  - **posa da raggiungere:** a 0,75 m dalla faccia lungo la normale, con la base rivolta verso il muro, salvata in `odom` così la base la raggiunge anche quando il muro esce dal campo visivo;
  - **controllo in tre fasi:** verso il punto girando e avanzando; rotazione sul posto entro 15 cm dal punto; correzione rettilinea finché la faccia è entro 2 cm da 0,75 m; velocità angolare fino a 0,3 rad/s;
  - **sicurezza:** distanze richieste sotto 0,75 m vengono rifiutate, e l'allineamento si interrompe se la base è a meno di 0,60 m dalla faccia (il raggio che contiene l'ingombro) o se il muro non si vede per 2 s (`lost_timeout`). Conta la distanza dalla faccia e non dalla sua retta: vista di lato, la base può essere vicina al prolungamento della faccia ma lontana dal muro.

  La tolleranza di posizione è di 15 cm perché la base non può spostarsi di lato: correggere pochi centimetri laterali richiede grandi rotazioni, che possono far uscire il muro dal campo visivo. L'errore laterale resta entro i ±27 cm che la telecamera vede dalla posa di osservazione.
- **Lato del deposito:** il muro viene posato accanto alla base, nei punti simmetrici `(-0.10, ±0.65)` di `arm_base_link`, ruotato di ±90°. Con la base allineata, il coordinatore legge `/map` (SLAM o mappa salvata) e misura per ciascun lato la distanza tra il rettangolo del muro posato e la cella occupata più vicina, contando anche i muri già posati, che il coordinatore ricorda a parte perché la mappa salvata non li contiene. Un lato va bene se la distanza è almeno `deposit_margin` (0,15 m). Un lato con celle sconosciute entro il margine viene dopo uno senza; tra due lati validi vince quello con più spazio, fino a `deposit_room` (1 m), oltre il quale vale `deposit_side` (sinistra). Se nessun lato va bene la missione si ferma, invece di posare il muro su un ostacolo. Il lato passa al passo `place` nel campo `side` di `GraspStep`. Il punto di deposito è scritto in `kdl_param.yaml` (`place_position`, `place_yaw`) e in `mission.yaml` (`deposit_position`, `deposit_yaw`): i due devono coincidere, e `aruco_grasp_node` va avviato con `kdl_param.yaml`, perché il suo valore predefinito è diverso.
- **Memoria dei muri:** un muro visto entro 0,5 m da uno già ricordato è lo stesso muro. Prima del rilascio il coordinatore legge da TF dove sta posando il muro e ignora i muri visti entro 0,5 m da lì, altrimenti tornerebbe a rimuovere il muro appena spostato. Dopo ogni rimozione gli altri muri vengono dimenticati e rivisti dalla posa di trasporto, perché da vicino, mentre il braccio lavora, parti dell'edificio possono sembrare un muro. Limite: con la mappa salvata è previsto un solo ostacolo nuovo alla volta.
- **Trasformazioni nel sistema `map`:** `slam_toolbox` pubblica `map → odom` con un certo ritardo, quindi si usa `lookup_transform_full` con `odom` come sistema fisso: `odom → base` all'istante della misura, `map → odom` all'ultimo disponibile. Le trasformazioni si fanno nel ciclo di `navigate()` e non nelle funzioni chiamate all'arrivo dei messaggi, che condividono il thread del ricevitore di TF: un'attesa lì bloccherebbe proprio l'arrivo della trasformazione.

### Azioni e missione

- **Azioni:** definite in `husky_ur_interfaces`. I server seguono il tutorial di ROS 2, ma senza un thread di esecuzione separato: in `ros2_kdl_node` e `laser_align_node` il ciclo esiste già (il passo di controllo, la funzione chiamata a ogni scansione), quindi la richiesta avvia solo il moto, e il ciclo pubblica gli aggiornamenti e chiude l'azione. Tutto gira in un unico thread. Senza richieste in corso, `laser_align_node` non pubblica comandi e non interferisce con Nav2.
- **Coordinatore:** `mission_coordinator.py` eredita da `blocked_passage.py` ed esegue la missione come una sequenza scritta in Python (Basiri et al. usano una macchina a stati, SMACH). Un passo riesce solo con stato `SUCCEEDED` e `success` vero; scaduto il tempo massimo, la richiesta viene annullata. Si ripetono solo `approach` e `grasp`. Le pose del braccio sono in `config/mission.yaml`, ciascuna con un nome. L'ostacolo si riconosce fuori dalla mappa salvata, in `check_obstacle` (`obstacle_check: map`), oppure da lidar e telecamera durante `navigate()` (`camera`, con `use_slam:=true`).
- **Giro iniziale:** in un ambiente mai mappato la base ruota di un giro sul posto prima di partire (`initial_scan`). Il lidar vede solo il semipiano anteriore: senza il giro, alla prima curva il percorso sembrava bloccato da pareti appena viste e Nav2 tornava indietro.

## Risultati

Le prove sono singole, salvo dove indicato: la verifica su 10 missioni è prevista alla fine del progetto. La configurazione consegnata usa il passo della fisica di 3 ms; le prove indicate con 1 o 2 ms sono state fatte prima e non sono state ripetute.

- **Braccio:** con la base ferma, errore sotto 0,11 mm a fine moto; con la base che parte bruscamente a 0,8 m/s girando, picco di circa 10 mm e ritorno a 0,08 mm; trasportando il muro, sotto 0,24 mm e 3·10⁻³ rad (fisica a 1 ms).
- **Visione:** posa del marcatore con errori di 0,6, 0,2 e 1,5 mm e 0,2° rispetto alla posa reale di Gazebo. La posa dalla profondità coincide con quella ArUco entro 0,1 mm nel piano, 1,2 mm in quota e 0,12°, e la sequenza di presa funziona con entrambe.
- **Colore:** nel mondo `office` il muro è stato accettato con il 91–100% di punti rossi, da 1 a 4,2 m (visto da vicino e dall'alto scende al 49–68%, ma lì conta il controllo dall'alto). In `office_test` il blocco grigio, della forma del muro, è stato scartato con lo 0% e il robot è andato verso il muro rosso.
- **Allineamento:** partendo a 2,8 m dal muro, la base arriva al punto entro 8 cm, con la faccia entro 2 cm da 0,75 m. Muro visto di spigolo, su scansioni sintetiche con la risoluzione del lidar: normale della faccia con errore di 0,001–0,009 rad tra 0° e 70° e fino a 4,5 m (0,05–0,15 rad senza la divisione negli spigoli). Con una base cinematica simulata, partendo a circa 70° dalla faccia, l'allineamento termina con 0,003 rad di errore; senza la divisione negli spigoli si interrompeva.
- **Verifica della presa,** nel mondo `wall` con i passi a mano: con il muro a terra il controllo segnala il muro ancora nella scansione; dopo `attach` lo sgancio lo libera e il braccio torna nella posa di osservazione; la presa ripetuta solleva il muro e il controllo lo conferma.
- **Lato del deposito:** su mappe sintetiche, parete a 0,80 m sulla sinistra → destra; ostacoli su entrambi i lati → missione fermata; muro già posato o celle sconosciute sulla sinistra → destra; base ruotata di 90° → lato giusto. Deposito a destra provato con la sequenza manuale nel mondo `wall`.
- **Missione nell'arena, mappa salvata:** completata in 3 prove su 3, in 34,5–35,7 s (fisica a 1 ms). I moti del braccio finiscono con meno di 0,6 mm di errore, tranne il trasporto al deposito (1,5–1,8 mm).
- **Missione nell'arena senza mappa:** completata in 52,9 s, giro iniziale compreso. Muro riconosciuto a 3,45 m.
- **Missione in `office`, due muri:** completata in 82,8 s, senza avvisi di collisione né manovre di recupero, presa al primo tentativo, errore finale del braccio sotto 0,71 mm (fisica a 2 ms).
- **Missione nel mondo `warehouse`, tre muri:** completata in 107,0 s, giro iniziale compreso, senza avvisi di collisione, presa sempre al primo tentativo (fisica a 3 ms). Allineamenti con la faccia a 0,769–0,770 m, 2,9–4,6 cm di errore di posizione e 0,001–0,003 rad di orientamento. Depositi a destra, destra e sinistra; accanto a `wall_2` la sinistra aveva 0,10 m, sotto il margine, per la cassa. Anche qui la telecamera ha stimato male la rotazione di `wall_2` (1,03 rad invece di −0,26), ma la scansione, con la divisione negli spigoli, ha riconosciuto il muro a 5,2 m e ne ha dato la normale: il punto davanti al muro è finito sulla normale giusta e la base è arrivata davanti alla faccia. Senza la divisione negli spigoli lo stesso errore aveva portato la base di spigolo e l'allineamento si era interrotto.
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
  - [x] 6.3 — Riconoscimento dei muri senza marcatore
    - [x] posa del muro dalla profondità con PCL, confrontata con ArUco
    - [x] presa senza marcatore (`wall_detection:=depth`)
    - [x] mondo con il muro senza marcatore
    - [x] riconoscimento da lontano con la telecamera rivolta in avanti (profondità), per la missione senza mappa statica
  - [x] 6.4 — Più muri
    - [x] pinza con un giunto per muro, missione ripetuta per ogni muro, memoria dei muri visti e deposti
    - [x] avvio della simulazione a controllori pronti
    - [x] soste davanti agli spigoli: punto davanti al muro con spazio per ruotare, punto inseguito più vicino
    - [x] simulazione alleggerita (fisica a 2 ms, poi 3 ms; telecamera a 320 × 240 e 10 Hz)
    - [x] muri rimovibili riconosciuti dal colore rosso (mondo di prova `office_test`, con un blocco grigio)
    - [x] muro visto di spigolo: tratti della scansione divisi negli spigoli, allineamento sulla faccia lunga (riconoscimento provato nella missione nel mondo `warehouse`; allineamento partendo di spigolo provato con una base cinematica)
    - [x] scelta del lato di deposito (provata su mappe sintetiche e nella missione nel mondo `warehouse`)
    - [x] mappa più complessa con più muri (mondo `warehouse`, tre stanze e tre muri)
  - [ ] valutazione misurata della localizzazione rispetto alla posa reale (rotazioni a più velocità, moltiplicatore non tarato, percorso chiuso, missione)
  - [ ] robot su una rampa: EKF in 3D, gravità del modello del braccio ricavata dall'orientamento della base, presa con l'orientamento completo del muro
  - [ ] localizzazione con GPS all'aperto, come in Basiri et al. (due EKF e `navsat_transform_node`)
  - [x] scelta tra più sorgenti di comando della base (`twist_mux`; provata con comandi sintetici e nella missione warehouse5: Nav2 e allineamento passano dal multiplexer)
  - [x] verifica della presa dopo il sollevamento, con il lidar, e presa ripetuta (provata nel mondo `wall`; nella missione warehouse5 il muro sollevato è stato riconosciuto, la presa ripetuta non è servita)
  - [ ] ingombro con il braccio nella posa di trasporto. Provato e tolto un naso davanti all'ingombro di Nav2 (fino a 0,67 m dal centro): l'ingombro è in 2D, e il naso, a più di 0,7 m da terra, bloccava la base accanto al muro appena posato, alto 0,35 m (20–40 s di stallo nelle missioni warehouse5 e warehouse6, circa 4 s con il rettangolo in warehouse7). Servono gli ostacoli alti in 3D (telecamera di profondità in uno strato `voxel_layer`)
  - [ ] solo i muri che chiudono un passaggio sono un blocco. Provato e tolto un controllo sul percorso di Nav2: un muro che chiude una porta non è mai sul percorso, e con SLAM il pianificatore traccia percorsi nelle zone sconosciute e fallisce tardi (missioni warehouse4 e warehouse5). Da provare un criterio geometrico: varchi ai lati del muro più stretti della base
  - [ ] contatto della pinza (sensore di contatto o coppia esterna stimata)
  - [ ] durata dei moti del braccio calcolata dalla lunghezza e da una velocità massima
  - [ ] muri che si muovono: posa aggiornata durante l'avvicinamento (controllo visivo)
  - [ ] filtro della posa del muro su più rilevamenti; carico non noto stimato dopo la presa
  - [ ] lidar con un campo visivo più ampio

L'elenco completo dei file creati e modificati in ogni fase è nella cronologia dei commit (`git log --stat`), un commit per fase.

## Crediti

- **Corso RoboticsLab2026:** script Docker (`ros2_docker_scripts`), struttura del file di avvio del robot (`iiwa.launch.py` di `ros2_sensors_and_actuators`), classi KDL e `ros2_kdl_node` con il suo file di avvio (`ros2_kdl_package`), file di SLAM e navigazione, viste RViz e `reach_goal.py` (`ros2_fra2mo`), struttura dei nodi publisher e subscriber (`ros2_package`) e del pacchetto delle interfacce (`ros2_package_interfaces`), immagine del marcatore (`arucotag` di `ros2_iiwa`).
- **Librerie:** modello dell'Husky, parametri del controllore delle ruote e dell'EKF (Clearpath: `clearpath_platform_description`, `clearpath_control`, `clearpath_sensors_description`); modello dell'UR5e (`ur_description`); `aruco_ros` (PAL Robotics); `slam_toolbox`, Nav2 e `nav2_simple_commander`; `twist_mux` (PAL Robotics); `robot_localization`; PCL, OpenCV, `cv_bridge`, `image_geometry`; `tf2`, `tf2_kdl`, `tf2_eigen`; mondo vuoto ed esempio del giunto staccabile di Gazebo.
- **Modelli di Gazebo Fuel** (OpenRobotics, https://app.gazebosim.org/OpenRobotics), in `husky_ur_description/models/`. Licenza CC-BY 4.0: `forklift`, `pallet` (Pallet_Standard), `pallet_jack`, `pallet_rack`, `picking_shelves` (Cole Biesemeyer); `storage_rack`, `metal_cabinet`, `white_cabinet`, `office_chair` (OfficeChairGrey; Wan Yi Seow); `desk`, `trash_bin` (Roselle Carmen); `large_crate`. Licenza CC0: `cardboard_box`. Modifiche: modelli statici, collisioni a scatole al posto delle mesh, texture ridotte a 1024 pixel, rosso e arancione resi gialli in `pallet_rack` e `forklift`. Ogni `model.config` riporta autore, licenza e modifiche.
- **Documentazione di ROS 2:** tutorial sulla creazione delle azioni e su server e client delle azioni (C++ e Python).
- **Articoli:** M. Basiri, J. Gonçalves, J. Rosa, A. Vale, P. Lima, *An autonomous mobile manipulator to build outdoor structures consisting of heterogeneous brick patterns*, SN Applied Sciences 3:558, 2021, https://doi.org/10.1007/s42452-021-04506-7 (citato come Basiri et al.).
- **Idee senza codice:** segmentazione a distanza di salto di `laser_segmentation` (A. J. Tudela); divisione negli spigoli dal metodo split-and-merge per l'estrazione di rette dalle scansioni; da Basiri et al.: allineamento con il laser entro 2 m dal muro, riconoscimento del muro dalla lunghezza dei segmenti della scansione, mappe dei costi dal solo lidar e coordinamento della missione; presa magnetica dalla competizione MBZIRC 2020.

## Origine del codice

**Corso:** un repository del corso RoboticsLab2026. **Libreria:** un pacchetto ROS o Gazebo esterno. **Nuovo:** scritto per questo progetto, con l'aiuto dell'assistente di intelligenza artificiale.

| File | Origine | Modifiche |
| --- | --- | --- |
| `docker_scripts/` | Corso (`ros2_docker_scripts`) | dipendenze del progetto, opzioni per la scheda grafica, comando come argomento aggiuntivo, prompt colorato |
| `start.sh`, `connect.sh` | Nuovo | semplificano l'uso degli script del corso |
| `husky_ur_description/urdf/` | Nuovo, con macro di Libreria | macro `a200` (Clearpath) e `ur_robot` (Universal Robots); IMU sul modello di `microstrain_imu`; giunto staccabile configurato come nell'esempio di Gazebo `detachable_joint.sdf` |
| `husky_ur_description/config/` | Libreria | parametri della base e dell'EKF da `clearpath_control`, moltiplicatore tarato; `twist_mux.yaml` nel formato degli esempi di `twist_mux`, con le sorgenti del progetto |
| `husky_ur_description/launch/gazebo.launch.py` | Corso (`ros2_sensors_and_actuators`) | struttura di `iiwa.launch.py`; nuovi: avvio in pausa, muri letti dal file del mondo, argomento `world`, `twist_mux`, EKF |
| `husky_ur_description/scripts/` | Nuovo, su modello del Corso | struttura dei nodi di `ros2_package`; `start_simulation.py` usa i servizi di `controller_manager` al posto dei suoi `spawner` |
| `husky_ur_description/worlds/` | Libreria | da `empty.sdf` di Gazebo Fortress; stanze e muri nuovi |
| `husky_ur_description/models/` (arredi) | Libreria (Gazebo Fuel) | vedi [Crediti](#crediti); modelli statici, collisioni a scatole, texture ridotte, colori cambiati |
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
| `husky_ur_navigation/scripts/mission_coordinator.py` | Nuovo | client delle azioni dal tutorial di ROS 2 per Python |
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

Il progetto è stato sviluppato con l'aiuto di Claude (Anthropic). L'assistente è stato usato per cercare pacchetti e repository di riferimento, leggere gli articoli suggeriti, discutere l'architettura, proporre codice e configurazioni, scrivere i nodi nuovi (indicati come **Nuovo** in [Origine del codice](#origine-del-codice)), analizzare mappe, misure e log delle prove, trovare le cause dei fallimenti e scrivere la documentazione.

- **Fasi 0–6.2:** l'autore ha inserito ogni modifica nel repository, eseguito le prove in simulazione e revisionato il codice.
- **Fase 6.3** (ambiente mai mappato, muro senza marcatore): l'assistente ha scritto le modifiche in un ramo separato e le ha verificate con prove sintetiche, simulazioni senza interfaccia grafica e la simulazione cinematica del braccio; l'autore ha eseguito le missioni complete e ha deciso l'unione nel ramo principale.
- **Fase 6.4** (più muri): l'autore ha scelto l'impostazione (un modello di muro con un indice per muro, missione ripetuta, memoria dei muri, posa di trasporto centrale, riconoscimento dal colore insieme alla forma, criterio del lato del deposito, capannone di tre stanze con muri alti e arredi da Fuel, muro visto di spigolo, passo della fisica a 3 ms) ed eseguito gran parte delle missioni. L'assistente ha scritto il codice e il mondo, ha cercato e adattato i modelli di Fuel con licenza aperta, ha analizzato log e registrazioni delle missioni, e ha provato le modifiche su mappe e scansioni sintetiche e con una base cinematica simulata; le prime missioni con più muri le ha eseguite senza interfaccia grafica.
- **Comandi della base con `twist_mux`:** l'autore ha chiesto di aggiungerlo; l'assistente ha scritto la configurazione e i collegamenti e li ha provati con comandi sintetici in una simulazione senza interfaccia grafica.
- **Verifica della presa, ingombro con il braccio:** l'autore ha scelto le estensioni e, per l'ingombro, la soluzione poi tolta; l'assistente ha scritto il codice, ha misurato la sporgenza del braccio e ha provato le modifiche con la sequenza di presa a mano e con la navigazione nell'arena, in simulazioni senza interfaccia grafica.
