"""시뮬레이션 + 기존 Road_Following 모델로 자율주행.

  ros2 launch jetank_gazebo road_following.launch.py model_path:=$HOME/Road_Following/best_steering_model_xy_test.pth
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import PythonExpression
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('jetank_gazebo')
    args = [DeclareLaunchArgument(n, default_value=v) for n, v in [
        ('model_path', '~/Road_Following/best_steering_model_xy_test.pth'), ('speed_gain', '0.2'), ('steering_gain', '0.2'), ('steering_dgain', '0.0'),
        ('steering_bias', '0.0'), ('max_wheel_speed', '0.4'), ('mat_x', '1.4'), ('mat_y', '1.4'),
        ('camera_tilt', '0.35'), ('gui', 'true'), ('render_engine', 'ogre'),
        ('x', ''), ('y', ''), ('yaw', ''), ('record', ''), ('record_duration', '60')]]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py')),
        launch_arguments={k: LC(k) for k in ('mat_x', 'mat_y', 'camera_tilt', 'gui', 'render_engine', 'x', 'y', 'yaw')}.items())
    rf = Node(package='jetank_gazebo', executable='road_following_node', name='road_following', output='screen',
              parameters=[{'model_path': LC('model_path'), 'use_sim_time': True,
                           **{k: LC(k) for k in ('speed_gain', 'steering_gain', 'steering_dgain',
                                                 'steering_bias', 'max_wheel_speed')}}])
    # 로봇 스폰과 카메라 틸트가 끝난 뒤 출발
    # record:=<mp4 경로> 이면 매트 전체를 보는 3인칭 카메라로 녹화 (주행 시작 직전부터)
    rec = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'record.launch.py')),
        launch_arguments={'output': LC('record'), 'duration': LC('record_duration'),
                          'title': 'JETANK road following (Gazebo)'}.items(),
        condition=IfCondition(PythonExpression(["'", LC('record'), "' != ''"])))
    return LaunchDescription(args + [sim, TimerAction(period=8.0, actions=[rec]), TimerAction(period=10.0, actions=[rf])])
