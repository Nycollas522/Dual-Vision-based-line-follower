"""Monitor ao vivo no RViz: modelo, cabeca, rastro da odometria e as imagens de
depuracao das duas cameras. So OLHA -- nao publica nada que o robo assine.

    ros2 launch migo_gemeo monitor.launch.py              # robo REAL (dominio 0, mesma rede)
    ros2 launch migo_gemeo monitor.launch.py real:=false  # o gemeo (depois do sim_env.sh)
    ros2 launch migo_gemeo monitor.launch.py real:=false rviz:=mapa   # mapa de juncoes, de cima

Imagens: o grupo "Imagens" pesa no Wi-Fi (640x480 cheia) e na CPU do Pi (o
debug_image so e desenhado se alguem assina). Desmarcar durante corrida medida.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _montar(context):
    share = get_package_share_directory('migo_gemeo')
    real = LaunchConfiguration('real').perform(context).lower() == 'true'
    rviz = LaunchConfiguration('rviz').perform(context)
    dominio = os.environ.get('ROS_DOMAIN_ID', '0') or '0'
    if real and dominio != '0':
        raise RuntimeError('monitor do robo real no dominio %s: o robo esta no 0. '
                           'Abra outro terminal sem o sim_env.sh (ou export ROS_DOMAIN_ID=0).'
                           % dominio)
    if not real and dominio == '0':
        raise RuntimeError('monitor do gemeo no dominio 0 (o do robo). '
                           'source Softwares/gemeo_digital/migo_gemeo/sim_env.sh')
    sim = {'use_sim_time': not real}
    nos = [Node(package='rviz2', executable='rviz2', output='log',
                arguments=['-d', os.path.join(share, 'config', '%s.rviz' % rviz)],
                parameters=[sim])]
    if real:
        # o gemeo ja publica modelo e juntas; o robo real nao
        urdf = open(os.path.join(share, 'urdf', 'migo.urdf')).read()
        nos += [
            Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': urdf}, sim]),
            Node(package='migo_gemeo', executable='espelho_juntas_node', parameters=[sim]),
        ]
    return nos


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='true',
                              description='true = robo real (dominio 0); false = gemeo'),
        DeclareLaunchArgument('rviz', default_value='monitor',
                              description='monitor | mapa (config/<rviz>.rviz; mapa = frame "mapa" '
                                          'do mapeia.py/navega.py, vista de cima e clique de destino)'),
        OpaqueFunction(function=_montar),
    ])
