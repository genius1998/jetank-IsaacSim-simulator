# jetank_gazebo: SSAFY 물류로봇 매트 위의 JETANK (Gazebo)

ROS 2 **Humble** + **Gazebo Fortress** (Ubuntu 22.04, WSL2 권장) 용 패키지입니다.

- `worlds/` + `models/ssafy_mat/` : SSAFY IoT Data 물류로봇 매트 (사진을 원근 보정해서 다시 그린 텍스처). 기본 크기 **1.4 m × 1.4 m** (로봇 사진으로 추정)
- `urdf/jetank_gazebo.urdf` : jetank_sim_v1 의 JETANK URDF + Gazebo 플러그인 (cmd_vel 주행, 오도메트리, 서보 5개, IMX219 카메라)
- `fisheye_node` : Gazebo 광각 카메라를 실물과 같은 **160° 어안, 224×224 BGR** 이미지로 변환 (JetBot `Camera()` 와 같은 형태)
- `road_following_node` : 기존 `LiveDemo.ipynb` 의 추론·조향 계산을 그대로 옮긴 노드. 학습한 `best_steering_model_xy_test.pth` 를 그대로 사용

## 토픽

| 토픽 | 타입 | 설명 |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | 주행 (teleop 또는 road_following) |
| `/jetank/camera/image_raw` | sensor_msgs/Image (bgr8 224×224) | 실물과 같은 어안 카메라 영상 |
| `/jetank/camera/wide` | sensor_msgs/Image (rgb8 800×600) | Gazebo 원본 광각 핀홀 영상 |
| `/jetank/servo/{arm_yaw,arm_shoulder,arm_elbow,gripper,camera_tilt}` | std_msgs/Float64 (rad) | 서보 1~5번 |
| `/odom`, `/tf`, `/joint_states` | | 오도메트리, TF, 관절 상태 |
| `/road_following/debug` | sensor_msgs/Image | 모델이 찍은 목표점 표시 |

---

## 1. WSL2 + Ubuntu 22.04 준비 (Windows, RTX 4090 PC)

PowerShell(관리자):

    wsl --install -d Ubuntu-22.04
    wsl --update

- Windows 11 이면 GUI(WSLg)가 바로 됩니다. Windows 10 은 21H2 이상 + 최신 WSL 필요.
- **NVIDIA 드라이버는 Windows 쪽에만** 최신으로 설치하세요. WSL 안에 리눅스용 드라이버를 깔면 안 됩니다.
- Ubuntu 터미널에서 `nvidia-smi` 가 4090 을 보여주면 OK.

## 2. ROS 2 Humble + Gazebo Fortress 설치 (WSL Ubuntu 안에서)

    sudo apt update && sudo apt install -y software-properties-common curl
    sudo add-apt-repository universe
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu jammy main" | sudo tee /etc/apt/sources.list.d/ros2.list
    sudo apt update
    sudo apt install -y ros-humble-desktop ros-humble-ros-gz ros-humble-teleop-twist-keyboard \
                        ros-humble-rqt-image-view python3-colcon-common-extensions python3-pip python3-opencv
    echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && source ~/.bashrc

`ros-humble-ros-gz` 가 Gazebo Fortress(`ign gazebo`)까지 같이 설치합니다. 확인: `ign gazebo shapes.sdf`

자율주행 모델용 PyTorch (WSL2 에서 CUDA 그대로 사용):

    pip3 install torch torchvision "numpy<2"

(`numpy<2` 는 Ubuntu 22.04 의 OpenCV/ROS 패키지와 충돌을 막기 위해 필요합니다.)

## 3. 빌드

    mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
    # 이 레포를 clone 한 뒤 패키지 폴더를 링크 (경로는 clone 위치에 맞게)
    ln -s ~/jetank-IsaacSim-simulator/jetank_gazebo/jetank_gazebo .
    cd ~/ros2_ws && colcon build --symlink-install
    echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc && source ~/.bashrc

## 4. 실행: 키보드로 조종

터미널 1:

    ros2 launch jetank_gazebo sim.launch.py
    # 매트를 실측했다면: ros2 launch jetank_gazebo sim.launch.py mat_x:=1.5 mat_y:=1.45

터미널 2 (키보드 조종, i/j/l/, 키):

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=1.5

터미널 3 (로봇 카메라 보기):

    ros2 run rqt_image_view rqt_image_view /jetank/camera/image_raw

서보 움직이기 (rad):

    ros2 topic pub --once /jetank/servo/camera_tilt std_msgs/msg/Float64 "{data: 0.5}"   # + 가 아래쪽
    ros2 topic pub --once /jetank/servo/arm_shoulder std_msgs/msg/Float64 "{data: -0.8}"

## 5. 실행: 기존 Road_Following 모델로 자율주행

    # .pth 는 레포 루트의 jetank_models/README.md 참고
    ros2 launch jetank_gazebo road_following.launch.py \
        model_path:=$HOME/jetank-IsaacSim-simulator/jetank_models/best_steering_model_xy_test.pth speed_gain:=0.2 steering_gain:=0.2

- 10초 뒤(스폰·카메라 틸트 완료 후) 출발합니다. 노트북의 슬라이더 대신 파라미터로 조정:
  `ros2 param set /road_following speed_gain 0.25`, `ros2 param set /road_following enabled false` (정지)
- 모터값(0~1) → 속도 변환: 모터 1.0 = 0.4 m/s 로 가정 (`max_wheel_speed`). 실물과 다르면 이 값만 바꾸면 됩니다.
- 모델 입력은 학습 때와 같게 BGR 224×224, 정규화도 LiveDemo 와 동일합니다.

## 6. 문제 해결

- **Gazebo 창이 너무 느림 / 검은 화면**: `glxinfo -B | grep renderer` 가 `D3D12 (NVIDIA GeForce RTX 4090)` 이어야 GPU 가속입니다.
  `llvmpipe` 로 나오면 `export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` 후 다시 실행. 그래도 창이 깨지면 `export QT_QPA_PLATFORM=xcb`.
- **매트가 안 보이고 초록 바닥만 보임**: 다시 `colcon build` 후 `source install/setup.bash`. launch 가 `IGN_GAZEBO_RESOURCE_PATH` 를 패키지 models 폴더로 잡습니다.
- **매트가 좌우/상하 뒤집혀 보임**: 가운데 SSAFY 글자가 거울처럼 보이면 알려주세요 (`models/ssafy_mat/ssafy_mat.obj` 의 `vt` 순서를 바꾸면 됩니다).
- **Gazebo Harmonic 을 쓰는 경우**: `gz_cmd:="gz sim"` 인자를 주면 됩니다 (Harmonic 은 ignition 플러그인 이름도 읽어줍니다). 단 ros_gz 도 Harmonic 용(`ros-humble-ros-gzharmonic`)이어야 합니다.

## 단순화·가정 (알아두세요)

- 차체 이동은 cmd_vel 을 평면 속도로 바로 적용합니다 (MuJoCo 버전과 같은 방식). 궤도 미끄러짐·관성은 근사입니다.
- 매트 크기 1.4 m 는 사진 추정값(±10%). 선 폭 약 2.2 cm.
- 카메라: 4:3 IMX219, 대각 160° 등거리 어안을 224×224 로 찌그러뜨린 것으로 가정 (JetBot Camera 방식).
- 카메라 틸트 기본 0.35 rad. 실물 DataCollection 의 서보5 = -30° 와 정확히 같은 각도인지는 실물 사진과 비교해서 맞춰야 합니다.
- 서보 PID 게인은 추정값입니다. 팔이 떨리면 알려주세요.

## 도구

- `tools/make_gazebo_urdf.py` : jetank_sim_v1 의 URDF 에서 `urdf/jetank_gazebo.urdf` 재생성
- `tools/make_mat_texture.py` : 매트 텍스처 생성 (선·사각형 좌표는 파일 안 `PATHS`, `SQ` 에 0~1000 단위로 있음)
- `models/ssafy_mat/mat_layout.json` : 같은 좌표 (스테이션 위치를 코드에서 쓸 때)

---

## 7. 추가 기능 (2026-11 업데이트)

### WSL2 보정 (자동 적용)
- 렌더 엔진을 **ogre (1.x)** 로 강제: `render_engine:=ogre` (기본). WSLg 에서 ogre2 는 검은 화면/크래시가 잦음. 네이티브 리눅스면 `render_engine:=ogre2`.
- **NVIDIA GPU 강제**: launch 가 `GALLIUM_DRIVER=d3d12`, `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` 를 설정. (이 PC 는 기본값이 AMD 내장 GPU 로 잡힘. `glxinfo -B` 로 확인)
- colcon 빌드 경고/오류 방지: `pip3 install setuptools==58.2.0`

### 팔 역기구학: `arm_goto`
URDF 를 그대로 읽어 수치 IK(감쇠 최소제곱)로 그리퍼 끝점을 목표 위치로 보낸다.

    ros2 run jetank_gazebo arm_goto
    ros2 topic pub --once /arm_goto geometry_msgs/msg/Point "{x: 0.22, y: 0.0, z: 0.08}"   # base_footprint 기준 m
    ros2 topic pub --once /arm_goto/gripper std_msgs/msg/Float64 "{data: 1.0}"             # 0 닫힘 ~ 1 열림
    ros2 topic echo /arm_goto/tool                                                          # 현재 끝점

- 작업 공간: 바닥 높이(z≈0.03)는 x 0.12~0.22 m. elbow 상한(1.0 rad) 때문에 바로 위에서 수직 하강은 안 되고, 바깥 위 → 안쪽 아래로 비스듬히 접근.

### Pick & Place: `pick_place.launch.py`

    ros2 launch jetank_gazebo pick_place.launch.py                  # 로봇 앞 0.20 m 에 3 cm 큐브
    ros2 launch jetank_gazebo pick_place.launch.py loops:=4 place_yaw:=-1.2

- 그리퍼 손가락(GRIPPER_L2/R2)에 박스형 **마찰 패드(mu=2.0)** 추가, 큐브도 mu=2.0.

### 영상 녹화 (아이폰 재생 가능 MP4)
`record:=<경로>` 를 주면 3인칭 카메라 + 온보드 카메라(오른쪽 위) 합성 영상을 H.264/yuv420p 로 저장.

    ros2 launch jetank_gazebo road_following.launch.py record:=$HOME/jetank_videos/gazebo_road.mp4 record_duration:=60
    ros2 launch jetank_gazebo pick_place.launch.py record:=$HOME/jetank_videos/gazebo_pick.mp4

### .pth 가 없을 때
`road_following_node` 는 모델 파일이 없으면 OpenCV 검은 선 추종으로 대체해서 달린다 (로그에 경고). `.pth` 를 넣고 `model_path:=...` 로 실행하면 학습 모델을 그대로 사용.