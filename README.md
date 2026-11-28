# Guiado preciso de AGV en patios del Puerto Marítimo de Guayaquil (ROS 2, Python)

Simulación **100 % en terminal** (sin GUI, sin datos reales): un AGV avanza por un carril de transferencia hacia la marca
de acoplamiento bajo la grúa pórtico, con un LIDAR simulado que detecta obstáculos.

## Cómo cubre cada requisito

| Requisito | Dónde |
|---|---|
| **Nodos y tópicos**: procesamiento de nubes de puntos LIDAR | `lidar_simulator` publica `sensor_msgs/PointCloud2` en `/agv/lidar/points`; `proximity_processor` la procesa y publica `agv_interfaces_pkg/ProximityAlert` en `/agv/proximity` |
| **Colas y QoS** para no perder datos de proximidad | `agv_guidance_pkg/common.py`: `RELIABLE`, `KEEP_LAST` con profundidad acotada (5 nube / 10 proximidad), `deadline` 250 ms (con callback que avisa si se incumple) y `lifespan` 500 ms (descarta datos obsoletos). El servidor de acoplamiento además se detiene si los datos de sensores se vuelven obsoletos |
| **Parámetros**: límites de velocidad por carril | `agv_bringup_pkg/config/agv_params.yaml` (`lane_ids`, `lane_speed_limits_mps`) + argumento de launch `lane_id`. Validados y modificables en caliente con `ros2 param set` |
| **Archivos de lanzamiento** | `agv_bringup_pkg/launch/port_agv.launch.py` |
| **Acción compleja**: acoplamiento milimétrico | `agv_interfaces_pkg/action/Dock.action`, servidor en `docking_action_server.py` |
| Feedback submétrico de distancia | `distance_remaining_m` (se imprime en m y mm); tolerancia por defecto 5 mm |
| Interrupción inmediata por seguridad | Cancelación de la acción → velocidad 0 en el mismo ciclo de control. También se detiene ante obstáculo en zona de parada (y aborta tras `obstacle_timeout_s`) |

## Estructura

```
agv_ws/src/
├── agv_interfaces_pkg/   (ament_cmake)   msg/ProximityAlert.msg, action/Dock.action
├── agv_guidance_pkg/     (ament_python)  nodos: lidar_simulator, proximity_processor,
│                                     docking_action_server, docking_client, console_monitor
│                                     + logic.py (lógica pura) y test/
└── agv_bringup_pkg/      (ament_python)  launch/port_agv.launch.py, config/agv_params.yaml
```

## Compilar y ejecutar (en una máquina con ROS 2 Humble o superior)

```bash
cd agv_ws
colcon build --symlink-install
source install/setup.bash

ros2 launch agv_bringup_pkg port_agv.launch.py                         # acoplamiento normal en carril L1
ros2 launch agv_bringup_pkg port_agv.launch.py lane_id:=L3             # carril más lento (2 m/s)
ros2 launch agv_bringup_pkg port_agv.launch.py intruder:=true          # un intruso entra al carril: el AGV se detiene y reanuda
ros2 launch agv_bringup_pkg port_agv.launch.py cancel_after_s:=8.0     # cancelación a los 8 s (parada inmediata)
```

El launch termina solo cuando el cliente recibe el resultado. También se puede lanzar sin cliente
(`auto_dock:=false`) y enviar la meta a mano:

```bash
ros2 action send_goal /dock agv_interfaces_pkg/action/Dock "{target_gap_m: 0.30, tolerance_m: 0.0}" --feedback
ros2 param set /docking_action_server active_lane L2
ros2 topic echo /agv/proximity
```

## Pruebas de la lógica (no requieren ROS)

```bash
cd src/agv_guidance_pkg && python -m pytest test
```

> Nota: el código de nodos/launch se escribió sin poder ejecutarlo contra ROS 2 en esta máquina; solo la lógica
> pura (`logic.py`) está probada. Si `colcon build` o el primer launch arrojan algún error, es lo primero a revisar.
