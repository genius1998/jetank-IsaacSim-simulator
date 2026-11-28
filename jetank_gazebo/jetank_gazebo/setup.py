import os
from glob import glob
from setuptools import setup

PKG = 'jetank_gazebo'


def tree(src):
    out = {}
    for path in glob(os.path.join(src, '**', '*'), recursive=True):
        if os.path.isfile(path):
            out.setdefault(os.path.join('share', PKG, os.path.dirname(path)), []).append(path)
    return list(out.items())


setup(
    name=PKG,
    version='0.1.0',
    packages=[PKG],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PKG]),
        ('share/' + PKG, ['package.xml']),
    ] + tree('launch') + tree('config') + tree('worlds') + tree('models') + tree('urdf') + tree('meshes'),
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'fisheye_node = jetank_gazebo.fisheye_node:main',
        'servo_pose = jetank_gazebo.servo_pose:main',
        'road_following_node = jetank_gazebo.road_following_node:main',
        'arm_goto = jetank_gazebo.arm_goto:main',
        'pick_place = jetank_gazebo.pick_place:main',
        'video_recorder = jetank_gazebo.video_recorder:main',
    ]},
)
