import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = os.path.join(get_package_share_directory('agv_bringup_pkg'), 'config', 'agv_params.yaml')

    def node(executable, name, extra=None, **kwargs):
        return Node(package='agv_guidance_pkg', executable=executable, name=name, output='screen',
                    emulate_tty=True, parameters=[config] + (extra or []), **kwargs)

    client = node('docking_client', 'docking_client',
                  [{'target_gap_m': LaunchConfiguration('target_gap_m'),
                    'cancel_after_s': LaunchConfiguration('cancel_after_s')}],
                  condition=IfCondition(LaunchConfiguration('auto_dock')))

    return LaunchDescription([
        DeclareLaunchArgument('lane_id', default_value='L1', description='Carril de transferencia (L1, L2, L3)'),
        DeclareLaunchArgument('intruder', default_value='false', description='Simular un intruso en el carril'),
        DeclareLaunchArgument('auto_dock', default_value='true', description='Lanzar el cliente de acoplamiento'),
        DeclareLaunchArgument('target_gap_m', default_value='0.30', description='Distancia final a la marca (m)'),
        DeclareLaunchArgument('cancel_after_s', default_value='0.0', description='>0: cancela la maniobra tras N s'),

        node('lidar_simulator', 'lidar_simulator', [{'intruder_enabled': LaunchConfiguration('intruder')}]),
        node('proximity_processor', 'proximity_processor'),
        node('docking_action_server', 'docking_action_server', [{'active_lane': LaunchConfiguration('lane_id')}]),
        node('console_monitor', 'console_monitor'),
        client,

        # Al terminar el cliente (exito, fallo o cancelacion) se apaga todo el sistema.
        RegisterEventHandler(OnProcessExit(target_action=client, on_exit=[EmitEvent(event=Shutdown())])),
    ])
