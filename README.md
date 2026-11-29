# Guiado y acoplamiento de un AGV en un patio portuario

## Contexto del proyecto

En un patio de transferencia de un puerto marítimo, un AGV (vehículo guiado automáticamente) debe desplazarse por un carril hacia una posición de acoplamiento ubicada bajo una grúa pórtico. Para realizar la aproximación, el vehículo necesita conocer cuánto le falta para llegar a su objetivo y recibir información sobre posibles obstáculos en su corredor de movimiento.

Este proyecto desarrolla un sistema de guiado que organiza esa maniobra: observa el entorno, interpreta la proximidad, regula la velocidad del AGV y gestiona el acoplamiento hasta detenerse dentro de la tolerancia definida.

El escenario contempla filas de contenedores a ambos lados del carril y la estructura de la grúa cerca de la zona de acoplamiento. El recorrido del AGV es recto, sobre el eje X, desde una posición inicial de `x = -25 m` hasta la marca de acoplamiento en `x = 0 m`. Los perfiles `L1`, `L2` y `L3` representan configuraciones de velocidad, no rutas físicas diferentes.

El comportamiento del entorno y del LiDAR se generan mediante un simulador incluido en el proyecto. La nube de puntos, la posición del AGV y el obstáculo opcional de prueba son datos simulados; no provienen de un vehículo ni de sensores físicos.

## Tecnologías

- **ROS 2 (Jazzy recomendado)** — comunicación entre nodos, topics, parámetros, actions y lanzamiento del sistema.
- **Python 3** — nodos de guiado, simulación, procesamiento y monitoreo.
- **C++ / CMake** — generación e instalación de interfaces ROS personalizadas.

## Requisitos y dependencias

Instalar ROS 2 Jazzy y tener configurado el entorno de ROS. Los paquetes utilizados incluyen:

- `rclpy`
- `std_msgs`
- `geometry_msgs`
- `sensor_msgs`
- `rosidl_default_generators`
- `rosidl_default_runtime`
- `launch`, `launch_ros` y `ament_index_python`
- `colcon` para construir el workspace
- `pytest` para ejecutar las pruebas de lógica

Las dependencias ROS declaradas por los paquetes se resuelven al instalar ROS y sus componentes. Si se necesita instalar herramientas de compilación o pruebas que falten, hacerlo desde los repositorios del sistema/ROS.

## Compilar y ejecutar

Desde una terminal con ROS 2 Jazzy disponible:


```bash
# Entrar al workspace
cd agv_ws

# Construir todos los paquetes
colcon build --symlink-install

# Configurar el entorno de este workspace
source install/setup.bash
```

### Ejecución básica

Inicia el escenario y la maniobra de acoplamiento usando el perfil `L1`:

```bash
ros2 launch agv_bringup_pkg port_agv.launch.py
```

El launch inicia el simulador, el procesador de proximidad, el servidor de acoplamiento, el monitor y, por defecto, el cliente que solicita la maniobra. Cuando el cliente termina (éxito, aborto o cancelación), el launch apaga el conjunto de nodos.

### Variantes de ejecución

```bash
# Seleccionar el perfil de velocidad L3 (2 m/s)
ros2 launch agv_bringup_pkg port_agv.launch.py lane_id:=L3

# Activar el obstáculo/intruso virtual de prueba
ros2 launch agv_bringup_pkg port_agv.launch.py intruder:=true

# Cancelar automáticamente la maniobra luego de 8 segundos
ros2 launch agv_bringup_pkg port_agv.launch.py cancel_after_s:=8.0

# Iniciar los nodos sin que el cliente automático solicite el acoplamiento
ros2 launch agv_bringup_pkg port_agv.launch.py auto_dock:=false
```

Cuando `auto_dock:=false`, el servidor queda disponible para recibir una meta desde otra terminal:

```bash
ros2 action send_goal /dock agv_interfaces_pkg/action/Dock "{target_gap_m: 0.30, tolerance_m: 0.0}" --feedback
```

Se puede observar la información publicada o consultar/modificar parámetros durante la ejecución. Por ejemplo:

```bash
# Observar el estado de proximidad
ros2 topic echo /agv/proximity

# Consultar parámetros del servidor
ros2 param list /docking_action_server

# Cambiar el perfil activo durante la ejecución
ros2 param set /docking_action_server active_lane L2
```

> Si se usa `auto_dock:=false`, el launch no tiene un cliente automático cuya salida desencadene el apagado general. El usuario puede enviar la acción desde otra terminal y finalizar el launch manualmente cuando corresponda.

## Arquitectura y flujo de trabajo

Los nodos trabajan en un ciclo de retroalimentación. El cliente solicita la maniobra al servidor de acciones. El servidor calcula el comando de movimiento y lo publica; el simulador actualiza la posición del AGV y produce los datos del sensor. El procesador de proximidad analiza la nube LiDAR y publica su evaluación. El servidor recibe esa evaluación y la distancia restante para decidir el siguiente comando.

```mermaid
flowchart TD
    A[docking_client] -->|Goal: acción Dock| B[docking_action_server]
    B -->|/agv/cmd_vel · Twist| C[lidar_simulator]
    C -->|Actualiza posición virtual| C
    C -->|/agv/distance_to_slot · Float64| B
    C -->|/agv/lidar/points · PointCloud2| D[proximity_processor]
    D -->|/agv/proximity · ProximityAlert| B
    B -->|Feedback y resultado de Dock| A
    C -.-> E[console_monitor]
    D -.-> E
    B -.-> E
```

- **`docking_client`** solicita la meta, recibe feedback y muestra el resultado.
- **`docking_action_server`** coordina la maniobra, calcula velocidades y aplica la lógica de seguridad.
- **`lidar_simulator`** simula el movimiento del vehículo, la escena de objetos y la nube de puntos LiDAR; publica también la distancia a la marca.
- **`proximity_processor`** analiza la nube de puntos, filtra el corredor frontal y clasifica el nivel de proximidad.
- **`console_monitor`** muestra información de estado recibida de los topics; no controla el movimiento.

## Recorrido y comportamiento de la maniobra

El AGV comienza a 25 m de la marca y avanza por una trayectoria recta. El servidor de acoplamiento selecciona el límite de velocidad del perfil activo y lo adapta a la distancia restante, la zona final, las advertencias y los límites de aceleración y desaceleración.

Al entrar en los últimos 5 m, el sistema cambia a la fase de acoplamiento y limita la velocidad a `0.30 m/s`. Si se detecta un obstáculo dentro de la zona de parada, se ordena detener el vehículo. Una parada por obstáculo que se prolonga más allá del tiempo configurado puede abortar la maniobra. Si los datos de sensor se vuelven obsoletos, el servidor también aplica la condición de seguridad.

Al alcanzar el objetivo dentro de la tolerancia, el servidor envía velocidad cero y finaliza la acción con el resultado. La ejecución no incluye un recorrido de retorno.

## Parámetros de configuración

Los parámetros principales se encuentran en:


```text
agv_bringup_pkg/config/agv_params.yaml
```

Este archivo centraliza la configuración de los nodos, por ejemplo:

| Grupo | Parámetros relevantes | Propósito |
|---|---|---|
| Simulador LiDAR | `start_distance_m`, `lidar_range_m`, `lidar_rate_hz`, `noise_sigma_m`, `seed` | Posición inicial, alcance, frecuencia y ruido de las mediciones simuladas. |
| Obstáculo de prueba | `intruder_enabled`, `intruder_world_x_m`, `intruder_trigger_distance_m`, `intruder_duration_s` | Habilita y define el comportamiento del obstáculo virtual. |
| Proximidad | `corridor_half_width_m`, `max_range_m`, `warning_distance_m`, `stop_distance_m` | Define el corredor que se analiza y las distancias de advertencia/parada. |
| Guiado/acoplamiento | `lane_ids`, `lane_speed_limits_mps`, `docking_zone_m`, `docking_speed_limit_mps`, `warning_speed_factor` | Configura perfiles de velocidad y aproximación final. |
| Seguridad y control | `max_accel_mps2`, `max_decel_mps2`, `emergency_decel_mps2`, `sensor_timeout_s`, `obstacle_timeout_s`, `default_tolerance_m` | Limita cambios de velocidad y establece condiciones de parada/aborto. |
| Monitor | `period_s` | Intervalo de actualización del resumen en consola. |


Los perfiles de velocidad predeterminados son `L1 = 4.0 m/s`, `L2 = 3.0 m/s` y `L3 = 2.0 m/s`. Se seleccionan mediante el argumento `lane_id` del launch y el parámetro `active_lane` del servidor. Estos perfiles no cambian la geometría ni el recorrido del AGV.

## Topics

| Topic | Tipo de mensaje | Publicador / suscriptores | Uso |
|---|---|---|---|
| `/agv/lidar/points` | `sensor_msgs/PointCloud2` | Simulador → procesador de proximidad | Nube de puntos LiDAR simulada. |
| `/agv/proximity` | `agv_interfaces_pkg/ProximityAlert` | Procesador → servidor y monitor | Estado de obstáculo, zona, distancia mínima y puntos en el corredor. |
| `/agv/distance_to_slot` | `std_msgs/Float64` | Simulador → servidor y monitor | Distancia restante a la marca de acoplamiento. |
| `/agv/cmd_vel` | `geometry_msgs/Twist` | Servidor → simulador | Comando de velocidad para el movimiento virtual. |

## Interfaces personalizadas: mensajes y acciones

El paquete `agv_interfaces_pkg` contiene las definiciones que permiten que los nodos intercambien información con un formato acordado.

### `ProximityAlert.msg`
Es el mensaje que publica el procesador de proximidad. Incluye si hay un obstáculo, distancia mínima detectada dentro del corredor, clasificación de la zona (`ZONE_CLEAR`, `ZONE_WARNING` o `ZONE_STOP`) y cantidad de puntos analizados en el corredor.

### `Dock.action`
Define la maniobra de acoplamiento como una acción ROS 2:
- **Goal:** distancia final deseada (`target_gap_m`) y tolerancia (`tolerance_m`).
- **Feedback:** distancia restante, velocidad actual, límite efectivo y fase (`APROXIMACION`, `ACOPLAMIENTO` o `DETENIDO_SEGURIDAD`).
- **Result:** si tuvo éxito, error final respecto al objetivo y mensaje de resultado.

Una acción se utiliza porque el acoplamiento es una tarea que toma tiempo y necesita informar progreso, además de entregar un resultado final. El cliente y el servidor son nodos; `Dock.action` es la definición de la interfaz que ambos comparten.

## Estructura del repositorio

```text
agv_ws/
├── README.md
└── src/
    ├── agv_interfaces_pkg/       # Interfaces personalizadas ROS
    │   ├── msg/ProximityAlert.msg
    │   ├── action/Dock.action
    │   ├── CMakeLists.txt
    │   └── package.xml
    ├── agv_guidance_pkg/        # Nodos y lógica del sistema
    │   ├── agv_guidance_pkg/
    │   │   ├── lidar_simulator.py
    │   │   ├── proximity_processor.py
    │   │   ├── docking_action_server.py
    │   │   ├── docking_client.py
    │   │   ├── console_monitor.py
    │   │   ├── common.py
    │   │   └── logic.py
    │   ├── test/                 # Pruebas de lógica
    │   └── agv_bringup_pkg/      # Configuración y lanzamiento
        ├── config/agv_params.yaml
        └── launch/port_agv.launch.py
```

### Responsabilidad de cada paquete

- **`agv_interfaces_pkg`**: define los mensajes y la acción que comparten los demás paquetes.
- **`agv_guidance_pkg`**: contiene los nodos, funciones de cálculo reutilizables y pruebas de lógica.
- **`agv_bringup_pkg`**: contiene el archivo de launch y los parámetros de configuración centralizados.

### Archivos auxiliares

- `common.py`: nombres comunes de topics y acción, además de perfiles QoS compartidos.
- `logic.py`: cálculos reutilizables de zonas, distancia en el corredor, velocidades y manejo de puntos XYZ.
- `test/test_logic.py`: pruebas automatizadas de las funciones de lógica.
- `port_agv.launch.py`: inicia los nodos, carga la configuración y define argumentos para seleccionar perfil, habilitar el obstáculo, iniciar el cliente automático y configurar cancelación.

## Pruebas

Las pruebas de lógica se pueden ejecutar sin iniciar los nodos ROS:


```bash
cd src/agv_guidance_pkg
python3 -m pytest test
```

Las pruebas se enfocan en funciones auxiliares del archivo `logic.py`. No sustituyen una prueba de integración de todos los nodos y del sistema de lanzamiento.

## Limitaciones del modelo

- El entorno, el movimiento, las mediciones LiDAR y el obstáculo opcional son simulados.
- El movimiento es lineal sobre el eje X; no hay planificación de giros ni selección de rutas alternativas.
- `L1`, `L2` y `L3` son perfiles de velocidad, no carriles espaciales.
- El proyecto permite evaluar el flujo de comunicación, el procesamiento de proximidad, la lógica de control, la acción y las respuestas de seguridad dentro del modelo implementado. No representa validación de un AGV real ni de un sistema de seguridad industrial.
