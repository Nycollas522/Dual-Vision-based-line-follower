"""Gemeo digital do SIGO: Gazebo + pontes + (opcional) a pilha do robot_bringup.

    ros2 launch sigo_gemeo gemeo.launch.py                 # so simulador + ponte
    ros2 launch sigo_gemeo gemeo.launch.py pilha:=true     # + percepcao/controle/cabeca/modos
    ros2 launch sigo_gemeo gemeo.launch.py modo:=cinematico  # sem atrito dos roletes (movimento ideal)
    ros2 launch sigo_gemeo gemeo.launch.py gui:=false        # sem janela (mais rapido)
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _montar(context):
    share = get_package_share_directory('sigo_gemeo')
    modo = LaunchConfiguration('modo').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    mundo = LaunchConfiguration('mundo').perform(context) or os.path.join(share, 'worlds', 'pista.sdf')
    camera = LaunchConfiguration('camera').perform(context)
    pista = LaunchConfiguration('pista').perform(context)
    base = 'pista' if pista == 'laboratorio' else pista
    if not LaunchConfiguration('mundo').perform(context):
        mundo = os.path.join(share, 'worlds', base + '.sdf')
    nome = 'sigo' + ('_camreal' if camera == 'real' else '') + ('_cinematico' if modo == 'cinematico' else '')
    modelo = os.path.join(share, 'models', nome, 'model.sdf')
    spawn = {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    sp = os.path.join(share, 'worlds', base + '_spawn.json')
    if os.path.exists(sp):
        spawn.update(json.load(open(sp)))
    # largada manual (x:=, y:=, yaw:= em metros/radianos no mundo)
    for k in ('x', 'y', 'yaw'):
        v = LaunchConfiguration(k).perform(context)
        if v:
            spawn[k] = float(v)
    urdf = open(os.path.join(share, 'urdf', 'sigo.urdf')).read()
    sim = {'use_sim_time': True}

    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        # Sem janela o servidor ainda precisa RENDERIZAR as cameras:
        # --headless-rendering usa EGL sem display (notebook sem monitor,
        # container, CI). Sem GPU, exportar LIBGL_ALWAYS_SOFTWARE=1.
        launch_arguments={'gz_args': ('-r ' if gui else '-r -s --headless-rendering ') + mundo,
                          'on_exit_shutdown': 'true'}.items())
    cria = Node(package='ros_gz_sim', executable='create', output='screen',
                arguments=['-file', modelo, '-name', 'sigo', '-x', str(spawn['x']), '-y', str(spawn['y']),
                           '-z', '0.043', '-Y', str(spawn['yaw'])])
    ponte = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                 parameters=[{'config_file': os.path.join(share, 'config', 'ponte.yaml')}, sim])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': urdf}, sim])
    sb = Node(package='sigo_gemeo', executable='sim_bridge_node', output='screen',
              parameters=[sim, {'perfil': LaunchConfiguration('perfil'),
                                'autonomia_inicial': LaunchConfiguration('autonomia')}])
    return [gz, cria, ponte, rsp, sb]


def generate_launch_description():
    # Dominio 0 e o do robo real: na mesma rede, o gemeo arma o robo e
    # manda /cmd_vel_auto nele. Ver sim_env.sh.
    if os.environ.get('ROS_DOMAIN_ID', '0') in ('', '0'):
        raise RuntimeError(
            'gemeo no dominio ROS 0 (o do robo real) -- recusado. '
            'Rode antes: source Softwares/gemeo_digital/sigo_gemeo/sim_env.sh')
    share = get_package_share_directory('sigo_gemeo')
    return LaunchDescription([
        DeclareLaunchArgument('modo', default_value='fisico', description='fisico | cinematico'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('mundo', default_value=''),
        DeclareLaunchArgument('perfil', default_value='RAPIDA'),
        DeclareLaunchArgument('autonomia', default_value='false'),
        DeclareLaunchArgument('camera', default_value='modelo',
                              description='modelo | real (camera inferior recuada para ver 0,098 -> 0,163 m)'),
        DeclareLaunchArgument('superior', default_value='robo', description='robo | corrigida (repassado)'),
        DeclareLaunchArgument('pista', default_value='laboratorio',
                              description='laboratorio | teste | teste_obst ... (worlds/<nome>.sdf)'),
        DeclareLaunchArgument('params_extra', default_value=''),
        DeclareLaunchArgument('x', default_value='', description='largada manual (mundo, m)'),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('yaw', default_value='', description='rad'),
        DeclareLaunchArgument('pilha', default_value='false', description='sobe os nos do robot_bringup (launch/pilha_sim.launch.py)'),
        DeclareLaunchArgument('preview_steering', default_value='false',
                              description='repassado a pilha_sim.launch.py -- ver docstring de la'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               os.path.dirname(share) + os.pathsep + os.environ.get('GZ_SIM_RESOURCE_PATH', '')),
        OpaqueFunction(function=_montar),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'pilha_sim.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('pilha')),
                                 launch_arguments={'preview_steering': LaunchConfiguration('preview_steering'),
                                                   'camera': LaunchConfiguration('camera'),
                                                   'superior': LaunchConfiguration('superior'),
                                                   'params_extra': LaunchConfiguration('params_extra')}.items()),
    ])
