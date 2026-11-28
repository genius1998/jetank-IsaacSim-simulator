"""SSAFY 매트 위에 JETANK 를 띄운다 (ROS 2 Humble + Gazebo Fortress).

  ros2 launch jetank_gazebo sim.launch.py                 # 매트 1.4 m x 1.4 m (사진으로 추정)
  ros2 launch jetank_gazebo sim.launch.py mat_x:=1.5 mat_y:=1.5
  ros2 launch jetank_gazebo sim.launch.py gui:=false       # Gazebo 창 없이 (카메라는 계속 렌더링)
"""
import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable, TimerAction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

PKG = 'jetank_gazebo'


def setup(context):
    share = get_package_share_directory(PKG)
    mat_x, mat_y = float(LC('mat_x').perform(context)), float(LC('mat_y').perform(context))

    # world 파일 생성 (매트 크기 반영)
    engine = LC('render_engine').perform(context)
    tpl = open(os.path.join(share, 'worlds', 'ssafy_mat.sdf.in'), encoding='utf-8').read()
    world = os.path.join(tempfile.gettempdir(), 'jetank_ssafy_mat.sdf')
    with open(world, 'w', encoding='utf-8') as f:
        f.write(tpl.replace('@MAT_X@', f'{mat_x:g}').replace('@MAT_Y@', f'{mat_y:g}')
                .replace('@RENDER_ENGINE@', engine))

    # 로봇: 메시 경로를 절대경로로 바꿔서 Gazebo/RViz 둘 다 찾게 함
    urdf = open(os.path.join(share, 'urdf', 'jetank_gazebo.urdf'), encoding='utf-8').read()
    urdf = urdf.replace(f'package://{PKG}/', f'file://{share}/')

    # 시작 위치: 기본은 매트 왼쪽 세로 선 위, 도면 위쪽(+Y)을 보도록
    sx, sy, syaw = LC('x').perform(context), LC('y').perform(context), LC('yaw').perform(context)
    sx = float(sx) if sx else (0.155 - 0.5) * mat_x
    sy = float(sy) if sy else 0.0
    syaw = float(syaw) if syaw else math.pi / 2

    gz_cmd = LC('gz_cmd').perform(context).split()
    gui = LC('gui').perform(context).lower() in ('1', 'true', 'yes')
    # WSL2(WSLg) 에서는 ogre2 가 깨지거나 검은 화면이 나와서 기본을 ogre(1.x) 로 강제한다
    gz = gz_cmd + ['-r', world, '--render-engine', engine] + ([] if gui else ['-s', '--headless-rendering'])

    actions = [
        ExecuteProcess(cmd=gz, output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': urdf, 'use_sim_time': True}], output='screen'),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'ssafy_mat', '-name', 'jetank', '-topic', 'robot_description',
                        '-x', f'{sx:.4f}', '-y', f'{sy:.4f}', '-z', '0.002', '-Y', f'{syaw:.4f}']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'), 'use_sim_time': True}]),
        Node(package=PKG, executable='fisheye_node', output='screen', parameters=[{'use_sim_time': True}]),
        TimerAction(period=5.0, actions=[
            Node(package=PKG, executable='servo_pose', output='screen',
                 parameters=[{'camera_tilt': float(LC('camera_tilt').perform(context))}])]),
    ]
    if LC('rviz').perform(context).lower() in ('1', 'true', 'yes'):
        actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'config', 'jetank.rviz')],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    res = os.path.join(share, 'models')
    old = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    return LaunchDescription([
        DeclareLaunchArgument('mat_x', default_value='1.4', description='매트 가로 (m, 도면 좌우)'),
        DeclareLaunchArgument('mat_y', default_value='1.4', description='매트 세로 (m, 도면 위아래)'),
        DeclareLaunchArgument('x', default_value='', description='시작 x (비우면 왼쪽 선 위)'),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('yaw', default_value=''),
        DeclareLaunchArgument('camera_tilt', default_value='0.35', description='카메라 틸트 rad (+ 아래)'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('gz_cmd', default_value='ign gazebo', description='Harmonic 이면 "gz sim"'),
        DeclareLaunchArgument('render_engine', default_value='ogre', description='WSL 은 ogre, 네이티브 리눅스는 ogre2 가능'),
        # WSLg: Mesa d3d12 드라이버로 NVIDIA GPU 를 강제 (기본값은 llvmpipe/내장 GPU 로 잡히는 경우가 있음)
        SetEnvironmentVariable('GALLIUM_DRIVER', os.environ.get('GALLIUM_DRIVER', 'd3d12')),
        SetEnvironmentVariable('MESA_D3D12_DEFAULT_ADAPTER_NAME', os.environ.get('MESA_D3D12_DEFAULT_ADAPTER_NAME', 'NVIDIA')),
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '0'),
        SetEnvironmentVariable('IGN_GAZEBO_RESOURCE_PATH', res + (os.pathsep + old if old else '')),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', res),
        OpaqueFunction(function=setup),
    ])
