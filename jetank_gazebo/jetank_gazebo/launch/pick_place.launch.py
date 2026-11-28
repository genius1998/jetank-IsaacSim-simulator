"""시뮬레이션 + 팔 역기구학(arm_goto) + 큐브 pick & place.

  ros2 launch jetank_gazebo pick_place.launch.py
  ros2 launch jetank_gazebo pick_place.launch.py loops:=4 place_yaw:=-1.2 x:=0.2 y:=-0.3

로봇 앞 (base_footprint 기준 x=0.20 m) 에 3 cm 큐브(마찰 mu=2.0)를 놓고 시작한다.
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

CUBE = """<?xml version="1.0"?>
<sdf version="1.8"><model name="pick_cube">
  <link name="link">
    <inertial><mass>0.02</mass>
      <inertia><ixx>3e-6</ixx><iyy>3e-6</iyy><izz>3e-6</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
    </inertial>
    <collision name="c"><geometry><box><size>{s} {s} {s}</size></box></geometry>
      <surface><friction><ode><mu>2.0</mu><mu2>2.0</mu2></ode></friction>
        <contact><ode><kp>100000</kp><kd>10</kd><min_depth>0.0005</min_depth></ode></contact></surface>
    </collision>
    <visual name="v"><geometry><box><size>{s} {s} {s}</size></box></geometry>
      <material><ambient>0.9 0.1 0.1 1</ambient><diffuse>0.9 0.1 0.1 1</diffuse></material>
    </visual>
  </link>
</model></sdf>"""


def spawn_cube(context):
    x, y, yaw = (float(LC(k).perform(context)) for k in ('x', 'y', 'yaw'))
    d, s = float(LC('cube_dist').perform(context)), float(LC('cube_size').perform(context))
    cx, cy = x + d * math.cos(yaw), y + d * math.sin(yaw)
    return [Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'ssafy_mat', '-name', 'pick_cube', '-string', CUBE.format(s=s),
                            '-x', f'{cx:.4f}', '-y', f'{cy:.4f}', '-z', f'{s / 2 + 0.002:.4f}', '-Y', f'{yaw:.4f}'])]


def generate_launch_description():
    share = get_package_share_directory('jetank_gazebo')
    args = [DeclareLaunchArgument(n, default_value=v) for n, v in [
        ('x', '0.0'), ('y', '-0.15'), ('yaw', '0.0'), ('cube_dist', '0.20'), ('cube_size', '0.03'),
        ('loops', '1'), ('place_yaw', '1.2'), ('gui', 'true'), ('render_engine', 'ogre'),
        ('camera_tilt', '0.35'), ('mat_x', '1.4'), ('mat_y', '1.4'), ('record', ''), ('record_duration', '42')]]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={k: LC(k) for k in ('x', 'y', 'yaw', 'gui', 'render_engine', 'camera_tilt',
                                              'mat_x', 'mat_y')}.items())
    arm = Node(package='jetank_gazebo', executable='arm_goto', output='screen', parameters=[{'use_sim_time': True}])
    pp = Node(package='jetank_gazebo', executable='pick_place', output='screen',
              parameters=[{'loops': LC('loops'), 'place_yaw': LC('place_yaw')}])
    # record:=<mp4 경로> 이면 로봇 옆 가까운 카메라로 녹화 (기본 위치는 x=0, y=-0.15 로봇 기준)
    rec = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'record.launch.py')),
        launch_arguments={'output': LC('record'), 'duration': LC('record_duration'),
                          'title': 'JETANK pick and place (Gazebo)', 'cam_fov': '0.8',
                          # 팔 끝(z~0.3)과 놓는 위치까지 한 화면에: (0.06,-0.10,0.10) 을 1.1 m 밖에서 바라봄
                          'cam_x': '0.85', 'cam_y': '-0.72', 'cam_z': '0.50', 'cam_pitch': '0.379',
                          'cam_yaw': '2.475'}.items(),
        condition=IfCondition(PythonExpression(["'", LC('record'), "' != ''"])))
    return LaunchDescription(args + [
        TimerAction(period=9.0, actions=[rec]),
        sim,
        TimerAction(period=4.0, actions=[OpaqueFunction(function=spawn_cube)]),
        # servo_pose(5~10 s) 가 기본 자세를 보낸 뒤 시작
        TimerAction(period=11.0, actions=[arm]),
        TimerAction(period=13.0, actions=[pp]),
    ])
