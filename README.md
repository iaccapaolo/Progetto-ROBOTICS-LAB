# Contesto del progetto

Progetto finale del corso Robotics Lab (prof. Mario Selvaggio, Università di Napoli Federico II).
Rispondimi in italiano.

## Consegna

- Applicazione multi-robot cooperativa in Gazebo con ROS 2, mondo personalizzato, almeno due tipi di robot con dipendenza funzionale.
- Da consegnare: repository GitHub con README, più circa 10 slide, almeno una settimana prima dell'esame.
- L'uso di strumenti AI è permesso ma va dichiarato nel README. Devo saper spiegare ogni riga all'orale, quindi spiega le scelte e non scrivere codice che non ho chiesto.

## Stack del corso (da rispettare)

Ubuntu 22.04, ROS 2 Humble, C++ (`rclcpp`), colcon, Docker, URDF/Xacro, mondi SDF, `ros_gz_sim` e `parameter_bridge`, `ros2_control` con `gz_ros2_control`, KDL (Orocos), `aruco_ros`, Nav2, `slam_toolbox`.

## Idea

Un robot mobile deve attraversare un percorso in cui alcuni tratti sono bloccati da muri. Un manipolatore fisso sposta i muri per liberare il passaggio.

- **Robot mobile:** fra2mo (differenziale, con lidar 2D), dal repository del corso. Camera a bordo per leggere gli ArUco sui muri.
- **Manipolatore:** KUKA iiwa 14 su piedistallo (`ICube-Robotics/iiwa_ros2`, da adattare a `gz_ros2_control`), camera sul polso, presa con giunto staccabile di Gazebo (`detachable-joint-system`).
- **Muri:** leggeri (1–2 kg), più alti del piano del lidar, con maniglia in alto e marker ArUco.

## Flusso

1. Nav2 guida fra2mo verso il traguardo.
2. Se il percorso è bloccato, fra2mo identifica il muro dall'ArUco e chiama l'action `RemoveWall` del braccio.
3. Il braccio localizza il muro con la camera sul polso, lo aggancia e lo sposta in una zona di deposito.
4. Il lidar libera la costmap e fra2mo riparte.

Un nodo coordinatore (macchina a stati) gestisce la missione. Namespace separati per i robot (`/fra2mo`, `/arm1`, ...). Un solo launch configurabile avvia tutto.

## Vincoli di progetto

- I muri mobili non vanno nella mappa statica: devono essere visti solo dal lidar come ostacoli.
- Il braccio arriva a circa 0,7–0,8 m: muro e zona di deposito devono stare entro quel raggio.
- Sulle slide AMCL su fra2mo è indicato come poco affidabile: localizzazione con `slam_toolbox`.
- Obiettivi per la griglia di valutazione: action tra i robot, controllo del braccio in coppia, traiettoria cartesiana (KDL), posa da ArUco, launch configurabile.

## Fasi

1. Un corridoio, un muro, un braccio, fra2mo: catena completa da un solo launch.
2. Più muri, scelta del muro tramite l'identificativo ArUco.
3. Secondo braccio (stesso nodo, altro namespace) e labirinto.
4. Solo se avanza tempo: pulsanti a pavimento con sensore di contatto, oppure bipede a ruote Tron1 (`limxdynamics/tron1-robot-description`, `WF_TRON1A`) al posto di fra2mo.

## Da verificare

- Versione di Gazebo usata nel corso e accesso ai repository `RoboticsLab2026` (fra2mo, `ros2_kdl_package`): pubblicamente non sono raggiungibili.
- Che due `controller_manager` convivano nella stessa simulazione.
- Approvazione dell'idea da parte del prof.
