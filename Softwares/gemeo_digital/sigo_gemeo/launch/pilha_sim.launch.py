"""Nos do robot_bringup rodando no gemeo (SEM camera_ros, motor_serial_node e joystick).

CONFERIDO contra launch/line_follower.launch.py (27/09/2026): mesmos
executaveis, mesmos nomes de no (as chaves do YAML), nenhum remapeamento --
so faltam camera_ros, motor_serial_node, joy_node e joy_teleop_node, que o
gemeo substitui (cameras do Gazebo, sim_bridge_node) ou dispensa. Todos com
use_sim_time: True e, depois do YAML do robo, os overlays SO do gemeo
(config/gemeo_*.yaml): geometria da camera inferior (camera:=modelo|real) e,
opcional, a superior corrigida (superior:=corrigida).

Argumento preview_steering:=true liga `preview_steering_enabled` SO NESTE
launch (sem tocar no config/line_follower.yaml do robo real). Esse parametro
esta DESLIGADO por padrao no YAML porque ja foi MEDIDO NO ROBO REAL como
pior: ligado, perdia a linha 32% do tempo (vies de curva -16mm); desligado,
0% de perda (vies +0.46mm) -- ver o comentario em
robot_bringup/robot_bringup/line_controller.py junto de
`preview_steering_enabled`. Ligar aqui e testar de novo no simulador, que
nao tem o ruido de camera real nem a folga do servo do robo -- pode se
comportar diferente, mas parte de uma hipotese ja rejeitada por medicao no
real, entao qualquer resultado bom aqui ainda precisa ser confirmado no
robo antes de virar recomendacao.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _pilha(context):
    cfg = os.path.join(get_package_share_directory('robot_bringup'), 'config', 'line_follower.yaml')
    share = get_package_share_directory('sigo_gemeo')
    camera = LaunchConfiguration('camera').perform(context)
    superior = LaunchConfiguration('superior').perform(context)
    # Overlays SO do gemeo, depois do YAML do robo (o ultimo vence).
    params = [cfg, os.path.join(share, 'config', 'gemeo_inferior_%s.yaml' % camera)]
    if superior == 'corrigida':
        params.append(os.path.join(share, 'config', 'gemeo_superior_corrigida.yaml'))
    extra = LaunchConfiguration('params_extra').perform(context)
    if extra:
        params += extra.split(',')
    sim = {'use_sim_time': True}
    steer = LaunchConfiguration('preview_steering').perform(context).lower() == 'true'
    follower_params = params + [sim] + ([{'preview_steering_enabled': True}] if steer else [])
    return [
        Node(package='robot_bringup', executable='line_perception_node', name='line_perception_bottom',
             parameters=params + [sim], output='screen'),
        Node(package='robot_bringup', executable='line_perception_node', name='line_perception_front',
             parameters=params + [sim], output='screen'),
        Node(package='robot_bringup', executable='line_follower_node', name='line_follower_node',
             parameters=follower_params, output='screen'),
        Node(package='robot_bringup', executable='head_servo_node', name='head_servo_node',
             parameters=params + [sim], output='screen'),
        Node(package='robot_bringup', executable='mode_manager_node', name='mode_manager_node',
             parameters=params + [sim], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'preview_steering', default_value='false',
            description='Liga preview_steering_enabled so nesta pilha simulada '
                        '(no real ficou DESLIGADO por medicao -- ver docstring)'),
        DeclareLaunchArgument('camera', default_value='modelo',
                              description='modelo | real -- overlay da camera inferior (casar com o modelo)'),
        DeclareLaunchArgument('superior', default_value='robo',
                              description='robo (YAML do robo, heading inflado) | corrigida'),
        DeclareLaunchArgument('params_extra', default_value='',
                              description='YAMLs extras (separados por virgula), depois dos overlays'),
        OpaqueFunction(function=_pilha),
    ])
