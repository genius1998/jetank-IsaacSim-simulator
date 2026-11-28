#!/usr/bin/env python3
"""jetank_sim_v1 의 jetank.urdf 에 Gazebo(Fortress) 플러그인·센서를 붙여 urdf/jetank_gazebo.urdf 를 만든다.
사용: python3 make_gazebo_urdf.py <원본 jetank.urdf> <출력 urdf>"""
import math, re, sys

SERVOS = {  # 관절 이름: (ROS 토픽 이름, P, I, D)
    'arm_yaw_joint': ('arm_yaw', 4.0, 0.2, 0.02),
    'arm_shoulder_joint': ('arm_shoulder', 4.0, 0.2, 0.02),
    'arm_elbow_joint': ('arm_elbow', 3.0, 0.1, 0.01),
    'camera_tilt_joint': ('camera_tilt', 2.0, 0.1, 0.01),
    'gripper_joint': ('gripper', 1.0, 0.05, 0.005),
    # 원래 mimic 관절. Fortress 는 mimic 을 지원하지 않아서 같은 토픽을 듣는 컨트롤러를 따로 둔다
    'gripper_left_2_joint': ('gripper', 0.5, 0.02, 0.002),
    'gripper_right_1_joint': ('gripper', 1.0, 0.05, 0.005),
    'gripper_right_2_joint': ('gripper', 0.5, 0.02, 0.002),
}
WHEEL_LINKS = ['DRIVER_WHEEL_L', 'DRIVER_WHEEL_R', 'FREE_WHEEL_L', 'FREE_WHEEL_R']

# IMX219 160도 어안: 4:3 핀홀(대각 160도)로 렌더한 뒤 fisheye_node 가 등거리 어안으로 바꾼다
PIN_W, PIN_H = 800, 600
f_pin = (math.hypot(PIN_W, PIN_H) / 2) / math.tan(math.radians(80))
HFOV = 2 * math.atan((PIN_W / 2) / f_pin)

def gazebo_block():
    g = []
    g.append(f'''
  <!-- ===================== Gazebo (Fortress / ros_gz) ===================== -->
  <!-- 차체: cmd_vel 을 평면 속도로 바로 적용 (MuJoCo 버전과 같은 단순화. 궤도 스키드 조향 접촉은 불안정) -->
  <gazebo>
    <plugin filename="ignition-gazebo-velocity-control-system" name="ignition::gazebo::systems::VelocityControl">
      <topic>/cmd_vel</topic>
    </plugin>
    <plugin filename="ignition-gazebo-odometry-publisher-system" name="ignition::gazebo::systems::OdometryPublisher">
      <odom_frame>odom</odom_frame>
      <robot_base_frame>base_footprint</robot_base_frame>
      <odom_publish_frequency>30</odom_publish_frequency>
    </plugin>
    <plugin filename="ignition-gazebo-joint-state-publisher-system" name="ignition::gazebo::systems::JointStatePublisher">
      <topic>/jetank/joint_states</topic>
    </plugin>''')
    for j, (t, p, i, d) in SERVOS.items():
        g.append(f'''    <plugin filename="ignition-gazebo-joint-position-controller-system" name="ignition::gazebo::systems::JointPositionController">
      <joint_name>{j}</joint_name>
      <topic>/jetank/servo/{t}</topic>
      <p_gain>{p}</p_gain><i_gain>{i}</i_gain><d_gain>{d}</d_gain>
      <i_max>0.5</i_max><i_min>-0.5</i_min><cmd_max>1.5</cmd_max><cmd_min>-1.5</cmd_min>
    </plugin>''')
    g.append('  </gazebo>')
    for w in WHEEL_LINKS:  # 차체는 VelocityControl 로 움직이므로 바퀴 마찰은 0
        g.append(f'  <gazebo reference="{w}"><mu1>0.0</mu1><mu2>0.0</mu2></gazebo>')
    g.append(f'''
  <!-- 온보드 카메라 (IMX219 160도). 800x600 핀홀 hfov={HFOV:.4f} rad = 대각 160도 -->
  <gazebo reference="camera_link">
    <sensor name="imx219" type="camera">
      <always_on>1</always_on>
      <update_rate>30</update_rate>
      <visualize>true</visualize>
      <topic>/jetank/camera/wide</topic>
      <camera>
        <horizontal_fov>{HFOV:.4f}</horizontal_fov>
        <image><width>{PIN_W}</width><height>{PIN_H}</height><format>R8G8B8</format></image>
        <clip><near>0.01</near><far>20</far></clip>
      </camera>
    </sensor>
  </gazebo>
''')
    return '\n'.join(g)

if __name__ == '__main__':
    src, dst = sys.argv[1], sys.argv[2]
    s = open(src, encoding='utf-8').read()
    s = s.replace('filename="meshes/', 'filename="package://jetank_gazebo/meshes/')
    # Fortress 는 mimic 태그를 무시하지만 경고가 시끄러우니 제거
    s = re.sub(r'\s*<mimic [^>]*/>', '', s)
    s = s.replace('</robot>', gazebo_block() + '</robot>')
    open(dst, 'w', encoding='utf-8').write(s)
    print('wrote', dst, 'hfov', HFOV)
