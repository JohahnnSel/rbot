# rbot — AMR Industrial de Vigilancia (ROS 2 Jazzy + Gazebo Harmonic)

Robot móvil autónomo (AMR) de vigilancia para un centro logístico simulado. Detecta personas mediante visión (YOLOv11) y genera una alerta cuando la persona ingresa a una zona restringida, cruzando la detección visual con la posición real del robot (TF + profundidad).

Proyecto académico de mecatrónica — navegación autónoma, localización, percepción y fusión sensorial en un entorno industrial simulado.

---

## Tabla de contenidos

- [Estado actual del proyecto](#estado-actual-del-proyecto)
- [Requisitos](#requisitos)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Instalación](#instalación)
- [Ejecución](#ejecución)
- [Problema conocido](#problema-conocido)
- [Bugs resueltos durante el desarrollo](#bugs-resueltos-durante-el-desarrollo)
- [Pendiente](#pendiente)

---

## Estado actual del proyecto

| Fase | Descripción | Estado |
|---|---|---|
| 1 | Robot base (diff-drive, `ros2_control`, teleop) | ✅ Completa |
| 2 | SLAM (`slam_toolbox`) | ✅ Completa (mapa con cobertura parcial 
| 3 | Localización AMCL + EKF (`map→odom→base_footprint`) | ✅ Completa |
| 4 | Navegación autónoma con Nav2 (planner + controller + Goal desde RViz) | ✅ Completa |
| 5 | Mundo Gazebo personalizado (centro logístico, actor humano, zona restringida, dock) | ✅ Completa |
| 6 | Detección de personas (YOLOv11) + cruce con zona restringida | 🟡 Detección 2D funcionando; alerta de zona **no dispara** (ver problema conocido) |
| 7 | Misión autónoma end-to-end (patrulla + detección + alerta) 🟡
| — | Video demo | https://drive.google.com/file/d/1wl6B6QYJj4xujmfg6NR5XuHJDvl22S3y/view?usp=sharing|

---

## Requisitos

- Ubuntu 24.04
- ROS 2 Jazzy
- Gazebo Harmonic
- Python 3.12
- `colcon`

### Dependencias de percepción

```bash
sudo apt update
sudo apt install ros-jazzy-vision-msgs ros-jazzy-message-filters ros-jazzy-tf2-geometry-msgs ros-jazzy-cv-bridge

pip install ultralytics --break-system-packages
pip install "numpy<2" --break-system-packages   # ultralytics instala numpy 2.x, que rompe cv_bridge
```

### Dependencias de navegación y localización

```bash
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-robot-localization ros-jazzy-imu-tools
```

---

## Estructura del repositorio

```
rbot_ws/
└── src/rbot/src/
    ├── robot/rlai_description/        # URDF/xacro del robot y sensores
    ├── control/rlai_control/          # controllers.yaml (diff_drive, joint_state_broadcaster)
    ├── simulation/rlai_gazebo/        # mundos .sdf, ros_gz_bridge.yaml
    ├── mapping/rlai_mapping/          # SLAM (slam_toolbox), map_saver
    ├── localization/rlai_localization/# AMCL + EKF
    ├── navigation/rlai_navigation/    # Nav2
    ├── perception/rlai_perception/    # YOLO + monitor de zona restringida
    └── bringup/rlai_bringup/          # launch principal de simulación

rbot_ws/maps/                          # mapas generados con SLAM (.yaml + .pgm)
```

---

## Instalación

```bash
mkdir -p ~/rbot_ws/src
cd ~/rbot_ws/src
git clone <URL_DE_ESTE_REPO> rbot

cd ~/rbot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

> ⚠️ Siempre usar `source ~/rbot_ws/install/setup.bash` (ruta absoluta o desde el home). Usar `source install/setup.bash` desde un directorio distinto a `~` causa errores de paquetes no encontrados.

---

## Ejecución

Cada bloque va en una terminal separada. En **todas** las terminales:

```bash
source /opt/ros/jazzy/setup.bash
source ~/rbot_ws/install/setup.bash
```

### 1. Simulación (Gazebo + robot + EKF)

```bash
ros2 launch rlai_bringup simulation.launch.py world:=logistics_center x:=-16.0 y:=-17.5 yaw:=0.0
```

### 2. Localización (AMCL sobre mapa existente)

```bash
ros2 launch rlai_localization localization_amcl.launch.py \
  map_yaml_file:=/home/<usuario>/rbot_ws/maps/logistics_center_map.yaml
```

### 3. Navegación (Nav2)

```bash
ros2 launch rlai_navigation navigation.launch.py
```

### 4. RViz (visualización + envío de Goals)

```bash
rviz2
```
La configuración de displays ya queda guardada — no es necesario reconfigurar Displays al reabrir.

### 5. Teleop manual (opcional, control directo)

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -p frame_id:=base_link
```

> El `diff_drive_controller` en Jazzy espera `geometry_msgs/msg/TwistStamped`. El teleop debe lanzarse con `-p stamped:=true`, si no, el robot no se mueve aunque el teleop parezca funcionar (publica en un tipo de mensaje que nadie escucha).

### 6. Percepción — detección de personas

```bash
ros2 run rlai_perception person_detector_node --ros-args -p camera_topic:=/rgb_camera/image_raw
```

### 7. Percepción — monitor de zona restringida

```bash
ros2 run rlai_perception restricted_zone_monitor_node
```

### 8. Visualizar la detección en vivo

```bash
ros2 run rqt_image_view rqt_image_view /perception/annotated_image
```

### Tópicos relevantes

| Tópico | Descripción |
|---|---|
| `/perception/detections` | `vision_msgs/Detection2DArray` — salida cruda de YOLO |
| `/perception/annotated_image` | Imagen RGB con bounding boxes dibujados |
| `/perception/person_map_position` | Posición 3D de la persona en frame `map` (debug) |
| `/perception/restricted_zone_alert` | Alerta de texto cuando una persona entra a la zona restringida |

---

## Problema conocido

**La alerta de zona restringida no dispara**, aunque la detección YOLO funciona correctamente (bbox visible en `/perception/annotated_image`, confianza 0.7–0.9).

**Causa raíz identificada:** el mapa actual (`logistics_center_map.yaml`) fue generado con SLAM cubriendo solo una porción del mundo (`origin: [-3.99, -2.72]`, extensión ~40×36m), y **no cubre la zona restringida real** (`x:[11,15], y:[-19,-15]`, esquina sureste del mundo). Al entrar el robot a esa región, AMCL pierde la referencia contra el mapa y la pose diverge (se ha observado `x≈28` en vez de `x≈12`), arrastrando el mismo error a la reproyección de la posición de la persona.

**Solución en curso:** regenerar el mapa recorriendo con SLAM la totalidad del mundo `logistics_center.sdf`, incluyendo explícitamente la esquina sureste, y volver a ejecutar `map_saver_cli` antes de repetir la prueba de zona restringida.

```bash
# Regenerar mapa (Terminal aparte, con SLAM activo y tras recorrer todo el mundo)
ros2 run nav2_map_server map_saver_cli -f /home/<usuario>/rbot_ws/maps/logistics_center_map_v2
```

---

## Bugs resueltos durante el desarrollo

- **XML inválido en el mundo Gazebo**: un comentario con `------` rompía el parseo (XML no permite `--` dentro de comentarios).
- **Bridge de cámara RGB faltante**: `ros_gz_bridge.yaml` no tenía entradas para `/rgb_camera/*`; se agregaron manualmente.
- **Topic incorrecto en xacro**: el sensor `rgb_camera` apuntaba por error a `/depth_camera/image_raw` (typo de copy-paste) en `gazebo_sensors.urdf.xacro`.
- **Paquete sin ejecutables tras editar `setup.py`**: los cambios en `setup.py`/`package.xml` no toman efecto si no se hace un build limpio:
  ```bash
  rm -rf build/rlai_perception install/rlai_perception
  colcon build --packages-select rlai_perception
  ```
- **Conflicto de numpy**: `ultralytics` instala numpy 2.x, que rompe `cv_bridge`. Fijar `numpy<2`.
- **`/cmd_vel` con doble tipo de mensaje**: coexistían publicadores/suscriptores de `Twist` y `TwistStamped` en el mismo tópico sin comunicarse entre sí. Solución: lanzar teleop con `-p stamped:=true -p frame_id:=base_link`.
- **RViz "sin ruta"**: no era un bug — Global/Local Path no estaban agregados como Displays, y el Goal se borraba automáticamente al iniciar la navegación.

---

## Pendiente

- [ ] Regenerar mapa con cobertura completa del mundo (incluyendo zona restringida)
- [ ] Validar que `restricted_zone_alert` dispara correctamente con el mapa corregido
- [ ] Implementar `mission_manager` (patrulla autónoma con waypoints vía `/navigate_to_pose`, detección continua, alerta, regreso al dock)
# rbot
