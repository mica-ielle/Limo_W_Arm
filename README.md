# Limo W Arm

Jumeau numérique Unity d’un AgileX LIMO équipé d’un bras myCobot 280. La scène reproduit les déplacements et le cap du châssis à partir de l’odométrie ROS 2. Elle affiche le scan LiDAR, le flux vidéo du robot et les articulations du bras. Les commandes de Unity vers le robot sont désactivées par défaut.

## Prérequis

- Unity Hub et Unity **6000.6.2f1**, la version indiquée dans [ProjectSettings/ProjectVersion.txt](ProjectSettings/ProjectVersion.txt).
- Git et Git LFS pour récupérer les modèles et les autres fichiers volumineux.
- Un hôte ROS 2 sur le même réseau que Unity, avec le pilote du LIMO, les pilotes des capteurs et ROS-TCP-Endpoint. ROS 2 Humble correspond à la documentation du LIMO utilisée ici.
- Pour le bras, les messages et services `mycobot_interfaces` doivent être disponibles dans l’environnement ROS 2 du pont.

## Installation et lancement

### 1. Ouvrir le projet Unity

```bash
git lfs install
git clone https://github.com/mica-ielle/Limo_W_Arm.git
cd Limo_W_Arm
git lfs pull
```

Dans Unity Hub, ajoute le dossier cloné et ouvre [GetStarted_Scene](Assets/Scenes/GetStarted_Scene.unity). Laisse Unity terminer l’import initial. Le projet utilise ROS-TCP-Connector en mode ROS 2 et embarque sa version d’URDF Importer dans `Packages/` sur le dépôt GitHub.

### 2. Démarrer ROS-TCP-Endpoint

Si le pont est déjà installé, charge simplement l’environnement de ton workspace ROS 2. Sinon, compile la branche `main-ros2` dans un workspace existant.

```bash
source /opt/ros/humble/setup.bash
cd ~/limo_ws
mkdir -p src
git clone --branch main-ros2 https://github.com/Unity-Technologies/ROS-TCP-Endpoint.git src/ROS-TCP-Endpoint
colcon build --symlink-install --packages-select ros_tcp_endpoint
source install/setup.bash
```

Démarre les pilotes du châssis et des capteurs selon l’image installée sur le LIMO. Sur l’hôte qui exécute le pont, lance ensuite cette commande. Garde le même port dans Unity.

```bash
ros2 run ros_tcp_endpoint default_server_endpoint --ros-args \
  -p ROS_IP:=0.0.0.0 -p ROS_TCP_PORT:=5000
```

### 3. Connecter Unity

Dans Unity, ouvre **Robotics > ROS Settings** et remplace l’adresse IP préconfigurée par celle de l’hôte qui exécute ROS-TCP-Endpoint. Vérifie le protocole **ROS 2** et le port **5000**, puis lance **Play**. Le premier message d’odométrie valide fixe la correspondance entre la pose réelle et la pose de départ dans la scène.

| Flux | Topic par défaut | Type ROS 2 | Composant dans la scène |
| --- | --- | --- | --- |
| Châssis | `/odom`, ou `/wheel/odom` | `nav_msgs/msg/Odometry` | `ROSManager` → `RosLimoBidirectional` |
| LiDAR | `/scan` | `sensor_msgs/msg/LaserScan` | `LidarVisualizer` → `LimoLidarVisualizer` |
| Vidéo RGB | `/camera/color/image_raw` | `sensor_msgs/msg/Image` | `CameraROSSubscriber` → `LimoCameraSubscriber` |
| Bras | `/joint_states` | `sensor_msgs/msg/JointState` | `ROSManager` → `RosLimoBidirectional` |
| Commandes du châssis, sur activation | `/cmd_vel` | `geometry_msgs/msg/Twist` | `ROSManager` → `RosLimoBidirectional` |

Si un pilote utilise un namespace, indique son topic exact dans l’Inspector et relance **Play**. Quand deux topics d’odométrie sont configurés, le jumeau suit celui qui fournit le premier message valide jusqu’à la fin de la session. Pour imposer un seul topic, vide **Fallback Odom Topic**.

## Mouvement et capteurs

### Châssis

La scène démarre en **conduite différentielle**. Le jumeau intègre les vitesses mesurées `twist.twist.linear.x` et `twist.twist.angular.z` à partir de la pose Unity initiale. L’avance et le recul suivent le cap instantané du robot, y compris après un virage. Un pivot à droite fait avancer les deux roues de gauche et reculer les deux roues de droite. À gauche, les sens s’inversent. Les très faibles vitesses parasites sont filtrées au repos.

Le réglage **Integrate Odometry Twist** est activé dans `ROSManager`. Le panneau affiche la vitesse longitudinale et la vitesse angulaire retenues. Vérifie que le topic actif fournit ces deux valeurs, en m/s et rad/s. **Wheel Track** et **Wheel Radius** correspondent à l’écartement et au rayon des roues du modèle. L’intégration des vitesses peut accumuler une dérive sur un long trajet. Le mode **Enable Mecanum Strafe** ajoute la translation latérale si le robot est en mode Mecanum.

Si le pilote fournit une pose complète et une orientation fiables, tu peux désactiver **Integrate Odometry Twist** pour retrouver la synchronisation directe à la pose ROS. Dans ce mode, **Yaw Mode = Automatic** peut utiliser la vitesse angulaire mesurée comme secours. **Imu Topic** (`/imu` par défaut) doit désigner un gyroscope dont le Z est aligné sur le Z ROS du châssis.

**Enable Unity To Robot** autorise les commandes physiques. Avec **Enable Limo Keyboard**, `Z` ou `W` fait avancer, `S` recule, `Q` ou `A` tourne à gauche et `D` à droite. En mode Mecanum, active aussi **Enable Mecanum Strafe** pour utiliser les flèches gauche et droite en translation latérale.

### LiDAR

Les points suivent le châssis et sont affichés dans le repère du capteur. Commence par placer un obstacle devant le robot, puis à sa gauche. Si le scan entier est tourné, règle **Lidar Rotation**. Si les côtés sont inversés, vérifie le sens du repère ROS et le réglage **Invert Angle**. Ajuste **Lidar Offset** si l’origine du scan est décalée. **Distance Scale** doit correspondre à **Position Scale** si tu modifies l’échelle des distances du jumeau. Le nuage disparaît après une interruption du flux.

### Caméra

La vidéo apparaît en haut à droite dans **Game**. Le flux brut accepte `rgb8`, `bgr8`, `rgba8`, `bgra8`, `mono8` et `8UC1`. Pour un flux JPEG ou PNG envoyé en `sensor_msgs/msg/CompressedImage`, coche **Compressed** et renseigne le topic correspondant, par exemple `/camera/color/image_raw/compressed`. **Flip Vertical** permet de corriger un montage qui affiche l’image à l’envers. Le panneau se masque si les images cessent d’arriver.

## Diagnostic ROS 2

Sur l’hôte ROS 2, vérifie que le châssis, le LiDAR et la caméra publient réellement pendant le test.

```bash
ros2 topic list -t
ros2 topic echo /odom --field pose.pose
ros2 topic echo /odom --field twist.twist.angular.z
ros2 topic info /scan -v
ros2 topic info /camera/color/image_raw -v
```

Remplace `/odom` par le topic choisi dans Unity si nécessaire. Pour valider le jumeau, contrôle successivement l’avance, le recul, la rotation dans les deux sens et, en Mecanum, la translation gauche et droite. Vérifie ensuite que le LiDAR suit le châssis et qu’une image apparaît quand la caméra publie.

Si ROS 2 reçoit des mesures mais que Unity affiche une alerte de flux absent, compare `Reliability` côté capteur et côté ROS-TCP-Endpoint. Le pont standard utilise une souscription fiable. Un capteur qui publie uniquement en `BEST_EFFORT` nécessite une souscription compatible. Tu peux modifier `ros_tcp_endpoint/subscriber.py` dans le workspace ROS 2 du pont. Importe `qos_profile_sensor_data` depuis `rclpy.qos` et, juste après la création du `QoSProfile` dans `RosSubscriber.__init__`, applique ce profil uniquement aux messages des capteurs.

```python
if message_class.__name__ in {"LaserScan", "Image", "CompressedImage"}:
    qos_profile = qos_profile_sensor_data
```

Reconstruis le paquet ROS-TCP-Endpoint si nécessaire, redémarre le pont, puis relance **Play**. Si les autres flux fonctionnent et que seul le bras reste immobile, vérifie le nom du topic des articulations et la disponibilité de `mycobot_interfaces` dans le workspace du pont.

## Références

- [Documentation AgileX LIMO pour ROS 2 Humble](https://github.com/agilexrobotics/limo_ros2_doc/blob/master/LIMO-ROS2-humble%28EN%29.md)
- [ROS-TCP-Endpoint pour ROS 2](https://github.com/Unity-Technologies/ROS-TCP-Endpoint/tree/main-ros2)
- [Compatibilité des politiques QoS de ROS 2](https://github.com/ros2/ros2_documentation/blob/rolling/source/ROS-Framework/interfaces/topics/About-Quality-of-Service-Settings.rst)
