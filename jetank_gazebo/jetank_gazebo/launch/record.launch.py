"""녹화용 3인칭 카메라를 월드에 놓고 video_recorder 로 MP4 저장. 다른 launch 에서 record:=<경로> 로 켠다.

  ros2 launch jetank_gazebo record.launch.py output:=$HOME/jetank_videos/test.mp4 duration:=30
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

CAM = """<?xml version="1.0"?>
<sdf version="1.8"><model name="video_cam"><static>true</static>
  <link name="link">
    <sensor name="video" type="camera">
      <always_on>1</always_on><update_rate>{fps}</update_rate><topic>/video_cam/image</topic>
      <camera><horizontal_fov>{fov}</horizontal_fov>
        <image><width>{w}</width><height>{h}</height><format>R8G8B8</format></image>
        <clip><near>0.02</near><far>30</far></clip></camera>
    </sensor>
  </link>
</model></sdf>"""


def setup(context):
    g = lambda k: LC(k).perform(context)
    sdf = CAM.format(fps=g('fps'), fov=g('cam_fov'), w=g('width'), h=g('height'))
    return [
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-world', 'ssafy_mat', '-name', 'video_cam', '-string', sdf,
                        '-x', g('cam_x'), '-y', g('cam_y'), '-z', g('cam_z'), '-P', g('cam_pitch'), '-Y', g('cam_yaw')]),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='video_bridge', output='screen',
             arguments=['/video_cam/image@sensor_msgs/msg/Image[ignition.msgs.Image']),
        Node(package='jetank_gazebo', executable='video_recorder', output='screen',
             parameters=[{'output': g('output'), 'duration': float(g('duration')), 'fps': float(g('fps')),
                          'title': g('title'), 'use_sim_time': True}]),
    ]


def generate_launch_description():
    args = [DeclareLaunchArgument(n, default_value=v) for n, v in [
        ('output', '~/jetank_videos/sim.mp4'), ('duration', '60'), ('fps', '30'), ('title', 'JETANK sim'),
        ('width', '1280'), ('height', '720'), ('cam_fov', '1.0'),
        ('cam_x', '0.0'), ('cam_y', '-1.55'), ('cam_z', '1.35'), ('cam_pitch', '0.72'), ('cam_yaw', '1.5708')]]
    return LaunchDescription(args + [OpaqueFunction(function=setup)])
