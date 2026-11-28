"""Nombres de topicos y perfiles QoS compartidos por los nodos."""
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

try:  # Jazzy y posteriores
    from rclpy.event_handler import SubscriptionEventCallbacks
except ImportError:  # Foxy / Humble / Iron
    from rclpy.qos_event import SubscriptionEventCallbacks

TOPIC_LIDAR = '/agv/lidar/points'
TOPIC_PROXIMITY = '/agv/proximity'
TOPIC_DISTANCE = '/agv/distance_to_slot'
TOPIC_CMD_VEL = '/agv/cmd_vel'
ACTION_DOCK = 'dock'

# Los datos de proximidad no pueden perderse: RELIABLE + cola KEEP_LAST acotada (estricta) +
# deadline (detecta huecos en el flujo) + lifespan (descarta datos viejos que ya no son seguros).
LIDAR_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=5,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    deadline=Duration(seconds=0.25),
    lifespan=Duration(seconds=0.5),
)

PROXIMITY_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
    deadline=Duration(seconds=0.25),
    lifespan=Duration(seconds=0.5),
)

# Telemetria y comandos: solo importa el dato mas reciente.
CONTROL_QOS = QoSProfile(
    history=HistoryPolicy.KEEP_LAST,
    depth=2,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.VOLATILE,
)
