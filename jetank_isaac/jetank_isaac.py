"""JETANK on the SSAFY mat in NVIDIA Isaac Sim 5.1 (Windows, pip 설치판).

Gazebo 패키지(jetank_gazebo)의 URDF, 메시, 매트 텍스처, 그리고 파이썬 로직(urdf_kin IK, fisheye 변환,
road_following 추론/조향)을 그대로 가져와서 같은 시나리오를 Isaac 에서 돌린다.

  python jetank_isaac.py --scenario road --record videos/isaac_road.mp4
  python jetank_isaac.py --scenario pick --record videos/isaac_pick.mp4
  python jetank_isaac.py --scenario road --model jetank_models/best_steering_model_xy_test.pth
  python jetank_isaac.py --scenario road --route 1 --heads ms --split jetank_models/cone_avoidance/main_v2.pth,jetank_models/cone_avoidance/side_v1.pth,jetank_models/cone_avoidance/block_near.pth --cone_cfg cycle   # 트래픽콘 회피
  python jetank_isaac.py --scenario road --model jetank_models/best_steering_model_xy_test.pth --speed_gain 0.15 --look real --fish_fov 120 --camera_tilt 0.35 --real 1 --real_noise 0 --view real   # 실물과 비슷한 화면·물리
  python jetank_isaac.py --scenario road --linemask jetank_models/lighting/lineseg_v3.pth,jetank_models/lighting/maskangle_v3.pth --light dim   # 선 검출 + 조향 (조명 강건)
  python jetank_isaac.py --scenario road --linemask jetank_models/lighting/lineseg_v3.pth,jetank_models/lighting/maskangle_v3.pth --disturb all --video_layout side   # 실제 환경 방해 요소
venv 의 python 으로 실행: %USERPROFILE%\\isaacsim_venv\\Scripts\\python.exe
"""
import argparse
import math
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PKG_DEFAULT = os.path.join(os.path.dirname(HERE), 'jetank_gazebo', 'jetank_gazebo')

ap = argparse.ArgumentParser()
ap.add_argument('--scenario', choices=['road', 'pick', 'teleop'], default='road')
ap.add_argument('--port', type=int, default=8899, help='teleop 웹 UI 포트 (127.0.0.1 전용)')
ap.add_argument('--main_res', type=int, nargs=2, default=[1280, 720], help='3인칭 카메라 렌더 해상도 (낮추면 GPU 부담 감소)')
ap.add_argument('--no_onboard', type=int, default=0, help='1 = 로봇 카메라 렌더 끔 (teleop 전용, GPU 부담 감소)')
ap.add_argument('--stream_w', type=int, default=960, help='teleop 스트림 가로 해상도')
ap.add_argument('--pkg', default=PKG_DEFAULT, help='jetank_gazebo 패키지 폴더')
ap.add_argument('--model', default='', help='best_steering_model_xy_test.pth (없으면 OpenCV 선 추종으로 대체)')
ap.add_argument('--record', default='', help='MP4 저장 경로 (H.264 yuv420p)')
ap.add_argument('--duration', type=float, default=0.0, help='시뮬레이션 초 (0 = 시나리오 기본값)')
ap.add_argument('--headless', action='store_true')
ap.add_argument('--speed_gain', type=float, default=0.2)
ap.add_argument('--steering_gain', type=float, default=0.2)
ap.add_argument('--steering_dgain', type=float, default=0.0)
ap.add_argument('--steering_bias', type=float, default=0.0)
ap.add_argument('--max_wheel_speed', type=float, default=0.4)
ap.add_argument('--camera_tilt', type=float, default=0.35, help='rad, + 가 아래 (0.35 = 실제 약 30도 아래)')
ap.add_argument('--mat', type=float, default=1.4)
ap.add_argument('--kp_arm', type=float, default=200.0)
ap.add_argument('--max_effort', type=float, default=20.0)
ap.add_argument('--loops', type=int, default=1)
ap.add_argument('--kd_arm', type=float, default=5.0)
ap.add_argument('--kp_grip', type=float, default=60.0)
ap.add_argument('--kd_grip', type=float, default=1.0)
ap.add_argument('--collision', choices=['decomp', 'hull'], default='decomp',
                help='팔/그리퍼 STL 충돌: decomp = 볼록 분해(실물 형상에 가까움), hull = 예전 방식(볼록 껍질 1개)')
ap.add_argument('--pads', choices=['none', 'urdf'], default='none',
                help='손가락 끝 마찰 패드 상자: none = 끄고 손가락 메시 자체에 마찰 2.0, urdf = 예전 30x6x48mm 패드')
ap.add_argument('--cube_size', type=float, default=0.03)
ap.add_argument('--cube_dx', type=float, default=0.0, help='큐브를 기본 집기 위치에서 x 로 옮김 (m)')
ap.add_argument('--cube_dy', type=float, default=0.0)
ap.add_argument('--grasp_z', type=float, default=0.033, help='집을 때 그리퍼 목표 높이 (m)')
ap.add_argument('--walls_gap', type=float, default=0.0, help='>0 이면 큐브 앞뒤로 고정 벽 (안쪽 간격 m)')
ap.add_argument('--walls_h', type=float, default=0.012, help='벽 높이 (m)')
ap.add_argument('--cam', choices=['default', 'closeup'], default='default')
ap.add_argument('--cam_off', type=float, nargs=3, default=[0.11, -0.13, 0.05])
ap.add_argument('--show_pads', type=int, default=0, help='1 = 패드 충돌 상자를 빨간 반투명 없이 보이게 (검증 영상용)')
ap.add_argument('--label', default='', help='영상 제목 뒤에 붙일 글')
ap.add_argument('--mass_fix', type=int, default=1, help='1 = 관성 없는 더미 링크 기본 1 kg 을 1 g 으로 (총 ~2.1 kg)')
ap.add_argument('--decomp_hulls', type=int, default=32, help='볼록 분해 최대 조각 수')
ap.add_argument('--dump_collision', default='', help='폴더: 충돌 형상 표/이미지만 저장하고 종료 (시뮬 동작 변화 없음)')
# ---- 도로 주행 학습용 (road 시나리오)
ap.add_argument('--expert', type=int, default=0, help='1 = 모델 대신 도면 선을 따라가는 전문가 조향 (데이터 수집용)')
ap.add_argument('--collect', default='', help='폴더: 전문가 주행 중 로봇 카메라 이미지 + 목표점 라벨 저장 (xy_XXX_YYY_uuid.jpg)')
ap.add_argument('--collect_every', type=int, default=3, help='몇 프레임마다 저장 (30 fps 기준 3 = 10 장/초)')
ap.add_argument('--label_ahead', type=float, default=0.20, help='라벨 목표점: 선 위 앞쪽 거리 (m)')
ap.add_argument('--pp_ahead', type=float, default=0.12, help='전문가 pure pursuit 앞보기 거리 (m)')
ap.add_argument('--episode', type=float, default=6.0, help='수집: 한 구간 길이 (s). 끝나면 선 위 임의 위치로 옮김')
ap.add_argument('--perturb', type=float, nargs=2, default=[0.06, 30.0], help='수집: 시작 옆 어긋남 (m), 방향 어긋남 (deg) 최대')
ap.add_argument('--steer_noise', type=float, default=0.8, help='수집: 조향 잡음 (rad/s, OU 과정)')
ap.add_argument('--track_log', default='', help='CSV: 매 프레임 t,x,y,yaw,cte (선 이탈 평가)')
ap.add_argument('--overlay_check', default='', help='폴더: 라벨 점을 그린 확인용 이미지 몇 장 저장')
ap.add_argument('--seed', type=int, default=0)
ap.add_argument('--route', type=int, default=0, help='1 = 갈림길 + 트래픽콘 회피 모드 (L/R 두 조향 + 막힘 판단)')
ap.add_argument('--cone_cfg', default='random', help='콘 배치: random 또는 "red=L,blue=R,green=none" 형식')
ap.add_argument('--fork_bias', type=float, default=0.0, help='수집: 갈림 앞에서 시작하는 비율 (0~1)')
ap.add_argument('--avoid_bias', type=float, default=0.0, help='회피 중 막힌 쪽 반대로 더 붙는 조향 오프셋')
ap.add_argument('--real', type=int, default=0, help='1 = 실물 JETANK 프로필 (제어 주기·지연·모터·미끄러짐·카메라 노이즈, sim_realism.py)')
ap.add_argument('--real_hz', type=float, default=21.0, help='실물: 추론/제어 주기 (jetbot Camera 21 fps)')
ap.add_argument('--real_latency', type=float, default=0.12, help='실물: 카메라 영상 → 모터 반영 지연 (s)')
ap.add_argument('--real_deadband', type=float, default=0.06, help='실물: 이 모터값 이하는 안 돎')
ap.add_argument('--real_v015', type=float, default=0.067, help='실물: 모터값 0.15 일 때 속도 (m/s, 실물 영상에서 추정)')
ap.add_argument('--real_tau', type=float, default=0.12, help='실물: 모터 응답 1차 지연 (s)')
ap.add_argument('--real_turn_eff', type=float, default=0.75, help='실물: 궤도 미끄러짐 때문에 실제로 도는 비율')
ap.add_argument('--real_asym', type=float, default=0.03, help='실물: 좌우 모터 편차 최대 비율 (실행마다 무작위)')
ap.add_argument('--real_noise', type=float, default=4.0, help='실물: 카메라 노이즈 σ (0~255), 0 = 끔')
ap.add_argument('--near_junction', type=float, default=0.12, help='충돌 감지 정답: 갈림 입구까지 이 거리 안이고 본선에 콘이 있으면 막힘')
ap.add_argument('--split', default='', help='분리형: "직진.pth,샛길.pth,충돌감지.pth" (heads ms 와 같이)')
ap.add_argument('--heads', choices=['lr', 'ms'], default='lr', help='ms = 본선/샛길 (본선 앞에 콘이 있을 때만 샛길)')
ap.add_argument('--avoid_margin', type=float, default=0.0, help='모범 주행: 콘 옆 가지를 지날 때 콘 반대쪽으로 비켜 달리는 거리 (m)')
ap.add_argument('--avoid_time', type=float, default=1.5, help='avoid_bias 를 주는 시간 (판단 직후, s)')
ap.add_argument('--arm_pose', default='', help='road: 팔 관절 rad "yaw,shoulder,elbow" (예 0,-0.9,1.0 = 접기)')
ap.add_argument('--decide', choices=['block', 'cone'], default='cone', help='갈림 선택: block = 막힘 출력, cone = 콘 위치 + 규칙')
ap.add_argument('--fork_div', type=float, default=0.04, help='두 조향점 x 차이가 이보다 크면 갈림 안으로 봄')
ap.add_argument('--cone_vmin', type=float, default=-0.6, help='콘이 이보다 화면 아래(가까이)일 때만 판단')
ap.add_argument('--cone_hold', type=float, default=6.0, help='막힘 판단으로 바꾼 갈림 방향을 유지하는 시간 (s)')
ap.add_argument('--label_mode', choices=['point', 'steer'], default='point',
                help='point = 선 위 앞쪽 점 그대로 / steer = 같은 높이에서 전문가 조향과 같아지는 겨냥점')
ap.add_argument('--slick_body', type=int, default=1, help='road: 1 = 차체 전체 마찰 0 (지시한 조향이 그대로 나오게)')
ap.add_argument('--fish_fov', type=float, default=160.0, help='어안 대각 화각 (deg). 실물 사진과 맞춘 값은 sim_look.py 참고')
ap.add_argument('--dump_pin', default='', help='폴더: 원본 핀홀 프레임 + 카메라 자세 저장 (실물 화각 맞추기용)')
ap.add_argument('--save_mask', type=int, default=0, help='road 수집: 1 = 정답 선 마스크(112x112)를 이미지 옆에 <이름>_m.png 로 저장')
ap.add_argument('--mask_lag', type=int, default=1, help='정답 마스크를 직전 프레임 카메라 자세로 계산 (영상 렌더 시점과 맞춤)')
ap.add_argument('--steer_offscreen', type=int, default=0, help='steer 라벨: 1 = 목표점이 화면 밖이어도 저장, y 는 0.3 이하로 제한 (급커브 장면 포함)')
ap.add_argument('--hot_xy', default='-0.24,-0.48', help='수집: 어려운 지점 (월드 x,y)')
ap.add_argument('--hot_bias', type=float, default=0.0, help='수집: 그 지점 앞에서 시작하는 비율')
ap.add_argument('--cc_filter', type=int, default=0, help='선 마스크: 화면 아래에 닿는 덩어리만 남김 (그림자 조각 제거)')
ap.add_argument('--clip_y', type=float, default=1.0, help='도로 모델 추론: 목표점 y 상한 (0.3 권장, 1 = 제한 없음)')
ap.add_argument('--rule_row', type=float, default=0.0, help='규칙 조향: 겨냥 높이 (화면 y, -1 위 ~ 1 아래)')
ap.add_argument('--linemask', default='', help='선 검출 + 조향 분리 모델: "seg.pth,steer.pth" (sim_linemask.py)')
ap.add_argument('--video_layout', choices=['overlay', 'side'], default='overlay', help='녹화: side = 로봇 카메라·선 검출을 주행 화면 오른쪽 패널로 분리')
ap.add_argument('--disturb', default='', help='방해 요소: glare,fold,wrinkle,dirt,objects,person 또는 all (sim_disturb.py)')
ap.add_argument('--light', choices=['normal', 'bright', 'dim', 'warm', 'cool', 'low_sun', 'spot', 'random'], default='normal', help='조명 프리셋 (조명 변화 평가용). random = 수집 구간마다 무작위 (도메인 랜덤화)')
ap.add_argument('--hold_mode', choices=['refresh', 'rise'], default='refresh', help='heads ms: 샛길 유지 시간을 막힘이 보일 때마다 연장(refresh) / 처음 본 순간부터만(rise)')
ap.add_argument('--label_real', type=int, default=0, help='route 수집: 1 = 조향 라벨을 실물 프로필 모터(--real_*) 기준으로 역산')
ap.add_argument('--view', choices=['top', 'real', 'follow'], default='top', help='road 녹화 관찰 카메라: real = 실물 영상과 비슷한 각도')
ap.add_argument('--look', choices=['sim', 'real'], default='sim', help='real = 실물 카메라처럼 (방 배경, 노출/색, 노이즈) sim_look.py')
ap.add_argument('--sort', type=int, default=0, help='1 = 색상 큐브 분류 미션 (선 추종 + 색 검출 + 팔로 집어 같은 색 수거함에, sim_sort_mode.py)')
ap.add_argument('--sort_cfg', default='random', help='random 또는 "cubes=red,green,blue;bins=blue,red,green" (큐브 자리 left,top,bottom / 수거함 진행 순서)')
ap.add_argument('--sort_log', default='', help='CSV: 분류 미션 이벤트 (추정 위치 vs 실제 위치 오차 포함)')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

# NVIDIA 드라이버 610.x + Isaac Sim 5.1 은 Vulkan RTX 백엔드(rtx.scenedb)에서 시작하자마자 죽는다
# (isaac-sim/IsaacSim#912). D3D12 백엔드로 강제하면 정상 동작.
app = SimulationApp({'headless': args.headless, 'width': 1280, 'height': 720, 'anti_aliasing': 3,
                     'extra_args': ['--/app/vulkan=false']})

import numpy as np  # noqa: E402
import omni.kit.commands  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.api import World  # noqa: E402
from isaacsim.core.api.materials import PhysicsMaterial  # noqa: E402
from isaacsim.core.api.objects import DynamicCuboid, GroundPlane  # noqa: E402
from isaacsim.core.prims import SingleArticulation  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from isaacsim.core.utils.types import ArticulationAction  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade  # noqa: E402

enable_extension('isaacsim.asset.importer.urdf')
enable_extension('isaacsim.sensors.camera')
app.update()
from isaacsim.sensors.camera import Camera  # noqa: E402

sys.path.insert(0, args.pkg)
from jetank_gazebo.fisheye import apply_map, build_map  # noqa: E402
from jetank_gazebo.urdf_kin import ArmIK, Urdf  # noqa: E402

PIN_W, PIN_H, HFOV = 800, 600, 2.7077  # Gazebo 와 같은 광각 핀홀 -> fisheye.py 로 160도 어안
FPS = 30.0
GRIP_JOINTS = ['gripper_joint', 'gripper_right_1_joint', 'gripper_left_2_joint', 'gripper_right_2_joint']
GRIPPER_OPEN = 0.785
YAW_AXIS_X = 0.0445


# ---------------------------------------------------------------- 장면
def make_urdf():
    src = open(os.path.join(args.pkg, 'urdf', 'jetank_gazebo.urdf'), encoding='utf-8').read()
    mesh_dir = os.path.join(args.pkg, 'meshes').replace('\\', '/')
    out = src.replace('package://jetank_gazebo/meshes/', mesh_dir + '/')
    d = os.path.join(tempfile.gettempdir(), f'jetank_isaac_{os.getpid()}')  # 동시 실행 시 메시 변환 폴더 충돌 방지
    os.makedirs(d, exist_ok=True)
    path = os.path.join(d, 'jetank_isaac.urdf')
    open(path, 'w', encoding='utf-8').write(out)
    return path, src


def import_robot(urdf_path):
    _, cfg = omni.kit.commands.execute('URDFCreateImportConfig')
    cfg.merge_fixed_joints = False
    cfg.convex_decomp = False
    cfg.fix_base = False
    cfg.import_inertia_tensor = True
    cfg.self_collision = False
    cfg.create_physics_scene = False
    cfg.make_default_prim = False
    cfg.distance_scale = 1.0
    cfg.density = 0.0
    try:
        from isaacsim.asset.importer.urdf._urdf import UrdfJointTargetType
        cfg.default_drive_type = UrdfJointTargetType.JOINT_DRIVE_POSITION
    except Exception:
        pass
    ok, prim_path = omni.kit.commands.execute('URDFParseAndImportFile', urdf_path=urdf_path, import_config=cfg,
                                              get_articulation_root=True)
    if not ok:
        raise RuntimeError('URDF import 실패')
    return prim_path


DECOMP_LINKS = ('ARM_LOWER', 'ARM_MIDDLE', 'ARM_UPPER', 'SERVO_LOWER', 'SERVO_UPPER', 'CAM_HOLDER', 'BEARING',
                'GRIPPER_BASE', 'GRIPPER_L1', 'GRIPPER_R1', 'GRIPPER_L2', 'GRIPPER_R2')
DUMMY_LINKS = ('base_footprint', 'base_link', 'camera_link', 'camera_optical_frame')


def tune_collision_and_mass(stage, root):
    """--collision decomp: 팔/그리퍼 STL 충돌을 볼록 분해로 (패드 상자는 그대로).
    --mass_fix 1: URDF 에 inertial 이 없어 Isaac 이 1 kg 씩 넣은 더미 링크를 1 g 으로."""
    from pxr import Usd, PhysxSchema
    if args.collision == 'decomp':
        # 충돌 메시가 instanceable 프로토타입 안에 있어 직접 못 고치므로 인스턴싱을 푼다
        for p in list(Usd.PrimRange(stage.GetPrimAtPath(root))):
            if p.IsInstance():
                p.SetInstanceable(False)
        n = 0
        for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if not p.HasAPI(UsdPhysics.MeshCollisionAPI):
                continue
            anc, link = p.GetParent(), None
            while anc and not anc.IsPseudoRoot():
                if anc.GetName() in DECOMP_LINKS:
                    link = anc.GetName()
                    break
                anc = anc.GetParent()
            if link is None:
                continue
            UsdPhysics.MeshCollisionAPI(p).GetApproximationAttr().Set('convexDecomposition')
            d = PhysxSchema.PhysxConvexDecompositionCollisionAPI.Apply(p)
            d.CreateMaxConvexHullsAttr().Set(args.decomp_hulls)
            d.CreateHullVertexLimitAttr().Set(64)
            d.CreateVoxelResolutionAttr().Set(500000)
            d.CreateMinThicknessAttr().Set(0.001)
            d.CreateErrorPercentageAttr().Set(2.0)
            d.CreateShrinkWrapAttr().Set(True)
            n += 1
        print(f'[isaac] collision=convexDecomposition on {n} meshes (max {args.decomp_hulls} hulls)', flush=True)
    else:
        print('[isaac] collision=convexHull (old)', flush=True)
    if args.pads == 'none':
        n = 0
        for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if p.GetTypeName() == 'Cube' and p.HasAPI(UsdPhysics.CollisionAPI):
                anc = p.GetParent()
                while anc and not anc.IsPseudoRoot() and anc.GetName() not in ('GRIPPER_L2', 'GRIPPER_R2'):
                    anc = anc.GetParent()
                if anc and anc.GetName() in ('GRIPPER_L2', 'GRIPPER_R2'):
                    UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Set(False)
                    UsdGeom.Imageable(p).MakeInvisible()
                    n += 1
        print(f'[isaac] finger pads off ({n} boxes), friction on finger mesh', flush=True)
    elif args.show_pads:
        for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if p.GetTypeName() == 'Cube' and p.HasAPI(UsdPhysics.CollisionAPI) and 'GRIPPER' in p.GetPath().pathString:
                # 충돌 prim 자체는 숨김(guide) 계층 아래라 렌더 안 됨 -> 링크 바로 아래 같은 위치·크기의 빨간 시각용 상자를 만든다
                link = p.GetParent()
                while link and not link.HasAPI(UsdPhysics.RigidBodyAPI):
                    link = link.GetParent()
                tc = Usd.TimeCode.Default()
                rel = UsdGeom.Xformable(p).ComputeLocalToWorldTransform(tc) * \
                    UsdGeom.Xformable(link).ComputeLocalToWorldTransform(tc).GetInverse()
                vis = UsdGeom.Cube.Define(stage, link.GetPath().AppendChild('pad_vis'))
                vis.CreateSizeAttr().Set(UsdGeom.Cube(p).GetSizeAttr().Get())
                vis.AddTransformOp().Set(rel)
                vis.CreateDisplayColorAttr().Set([Gf.Vec3f(0.95, 0.12, 0.08)])
                print('[isaac] pad shown', p.GetPath(), flush=True)
    if args.mass_fix:
        for p in Usd.PrimRange(stage.GetPrimAtPath(root)):
            if p.GetName() in DUMMY_LINKS and p.HasAPI(UsdPhysics.RigidBodyAPI):
                m = UsdPhysics.MassAPI.Apply(p)
                m.CreateMassAttr().Set(0.001)
                m.CreateDiagonalInertiaAttr().Set(Gf.Vec3f(1e-7, 1e-7, 1e-7))
        print('[isaac] dummy link mass 1 kg -> 1 g', flush=True)


def find_prim(stage, root, name):
    for p in stage.Traverse():
        sp = p.GetPath().pathString
        if sp.startswith(root) and p.GetName() == name:
            return sp
    return None


def textured_mat(stage, size):
    path = '/World/ssafy_mat'
    mesh = UsdGeom.Mesh.Define(stage, path)
    h = size / 2
    mesh.CreatePointsAttr([(-h, -h, 0.0008), (h, -h, 0.0008), (h, h, 0.0008), (-h, h, 0.0008)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([(0, 0, 1)] * 4)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    mat = UsdShade.Material.Define(stage, path + '_material')
    sh = UsdShade.Shader.Define(stage, path + '_material/shader')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.8)
    tex = UsdShade.Shader.Define(stage, path + '_material/tex')
    tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(
        os.path.join(args.pkg, 'models', 'ssafy_mat', 'materials', 'ssafy_mat.png').replace('\\', '/'))
    reader = UsdShade.Shader.Define(stage, path + '_material/st')
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)


def bind_physics_material(stage, prim_path, mat):
    from pxr import Usd
    for q in Usd.PrimRange(stage.GetPrimAtPath(prim_path)):  # 링크 아래 모든 충돌 prim (깊이 무관)
            if q.HasAPI(UsdPhysics.CollisionAPI) and not q.IsInstanceProxy():
                UsdShade.MaterialBindingAPI.Apply(q).Bind(
                    UsdShade.Material(stage.GetPrimAtPath(mat.prim_path)), UsdShade.Tokens.weakerThanDescendants, 'physics')


def look_at_quat(eye, target):
    """USD 카메라(-Z 가 앞, +Y 가 위) 가 eye 에서 target 을 보게 하는 world 쿼터니언 (w,x,y,z)."""
    f = np.asarray(target, float) - np.asarray(eye, float)
    f /= np.linalg.norm(f)
    r = np.cross(f, [0, 0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    R = np.stack([r, u, -f], axis=1)
    return mat_to_quat(R)


def mat_to_quat(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    return np.array([w, x, y, z])


def usd_camera(stage, path, pos, quat_wxyz):
    """USD 규약(-Z 앞, +Y 위) 카메라 prim 을 부모 기준 pos/quat 로 만든다."""
    cam = UsdGeom.Camera.Define(stage, path)
    x = UsdGeom.Xformable(cam.GetPrim())
    x.ClearXformOpOrder()
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    w, qx, qy, qz = map(float, quat_wxyz)
    x.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(w, qx, qy, qz))
    return cam


def set_pinhole(cam_prim, hfov, w, h, near=0.01, far=30.0):
    c = UsdGeom.Camera(cam_prim)
    ap_h = 20.955
    c.GetHorizontalApertureAttr().Set(ap_h)
    c.GetVerticalApertureAttr().Set(ap_h * h / w)
    c.GetFocalLengthAttr().Set(ap_h / (2 * math.tan(hfov / 2)))
    c.GetClippingRangeAttr().Set(Gf.Vec2f(near, far))


# ---------------------------------------------------------------- 녹화
class Mp4Writer:
    def __init__(self, path, w, h, fps):
        ff = shutil.which('ffmpeg')
        if ff is None:
            try:
                import imageio_ffmpeg
                ff = imageio_ffmpeg.get_ffmpeg_exe()
            except ImportError:
                raise RuntimeError('ffmpeg 가 없습니다: pip install imageio-ffmpeg')
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        self.w, self.h = w - w % 2, h - h % 2
        self.p = subprocess.Popen([ff, '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'bgr24',
                                   '-s', f'{self.w}x{self.h}', '-r', f'{fps:g}', '-i', '-', '-c:v', 'libx264',
                                   '-preset', 'medium', '-crf', '26', '-pix_fmt', 'yuv420p', '-profile:v', 'high',
                                   '-level', '4.1', '-movflags', '+faststart', path], stdin=subprocess.PIPE)
        self.path, self.n = path, 0

    def write(self, bgr):
        self.p.stdin.write(np.ascontiguousarray(bgr[:self.h, :self.w]).tobytes())
        self.n += 1

    def close(self):
        self.p.stdin.close()
        self.p.wait()
        print(f'[record] {self.path}: {self.n} frames, {os.path.getsize(self.path) / 1e6:.1f} MB', flush=True)


PANEL_W = 350


def compose_side(main_bgr, inset_bgr, title, t, mask=None):
    """주행 화면은 가리지 않고, 오른쪽 패널에 로봇 카메라(위)와 선 검출 결과(아래)."""
    import cv2
    f = compose(main_bgr, None, title, t)
    h = f.shape[0]
    pnl = np.full((h, PANEL_W, 3), 32, np.uint8)
    s, m = 310, 20
    items = [('robot camera (224x224 fisheye)', inset_bgr)]
    if mask is not None:
        items.append(('detected line (stage 1)', mask if mask.ndim == 3 else cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)))
    y = 14
    for label, im in items:
        cv2.putText(pnl, label, (m, y + 18), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (230, 230, 230), 1, cv2.LINE_AA)
        y += 28
        if im is not None:
            pnl[y:y + s, m:m + s] = cv2.resize(im, (s, s))
        cv2.rectangle(pnl, (m - 1, y - 1), (m + s, y + s), (200, 200, 200), 1)
        y += s + 14
    return np.hstack([f, pnl])


def compose(main_bgr, inset_bgr, title, t, mask=None):
    import cv2
    f = main_bgr.copy()
    h, w = f.shape[:2]
    if mask is not None:  # 선 검출 결과 (1단계 출력) 를 카메라 화면 왼쪽에 같이
        s, m = int(h * 0.42), 12
        x0 = w - 2 * s - 2 * m - 4
        mk = cv2.resize(mask, (s, s))
        f[m:m + s, x0:x0 + s] = mk if mk.ndim == 3 else cv2.cvtColor(mk, cv2.COLOR_GRAY2BGR)
        cv2.rectangle(f, (x0 - 2, m - 2), (x0 + s + 1, m + s + 1), (255, 255, 255), 2)
        for c, th in (((20, 20, 20), 4), ((255, 255, 255), 2)):
            cv2.putText(f, 'detected line mask', (x0, m + s + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6, c, th, cv2.LINE_AA)
    if inset_bgr is not None:
        s, m = int(h * 0.42), 12
        f[m:m + s, w - s - m:w - m] = cv2.resize(inset_bgr, (s, s))
        cv2.rectangle(f, (w - s - m - 2, m - 2), (w - m + 1, m + s + 1), (255, 255, 255), 2)
        cv2.putText(f, 'onboard camera 224x224 BGR', (w - s - m, m + s + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (20, 20, 20), 4, cv2.LINE_AA)
        cv2.putText(f, 'onboard camera 224x224 BGR', (w - s - m, m + s + 24), cv2.FONT_HERSHEY_SIMPLEX, 0.6,
                    (255, 255, 255), 2, cv2.LINE_AA)
    txt = f'{title}   t={t:5.1f}s'
    cv2.putText(f, txt, (16, h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (20, 20, 20), 4, cv2.LINE_AA)
    cv2.putText(f, txt, (16, h - 18), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2, cv2.LINE_AA)
    return f


def rgba_to_bgr(a):
    if a is None or a.size == 0:
        return None
    return np.ascontiguousarray(a[:, :, :3][:, :, ::-1])


# ---------------------------------------------------------------- 메인
def main():
    world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 240.0, rendering_dt=1.0 / FPS)
    stage = omni.usd.get_context().get_stage()
    GroundPlane('/World/ground', size=20.0, color=np.array([0.17, 0.3, 0.2]),
                physics_material=PhysicsMaterial('/World/pm_floor', static_friction=0.8, dynamic_friction=0.8))
    textured_mat(stage, args.mat)
    if args.look == 'real':  # 실물 사진처럼 매트 둘레에 방 (인조잔디, 벽, 의자·책상)
        from sim_look import build_room
        build_room(stage, args.mat, np.random.default_rng(args.seed + 1000))
    # 조명
    from pxr import UsdLux
    # --light 프리셋: (dome 세기, dome 색, sun 세기, sun 색, sun 회전 XYZ deg, 스포트라이트)
    LIGHTS = {
        'normal':  (900, (1, 1, 1), 2500, (1, 1, 1), (-35, 15, 0), None),
        'bright':  (2000, (1, 1, 1), 6000, (1, 1, 1), (-35, 15, 0), None),
        'dim':     (220, (1, 1, 1), 500, (1, 1, 1), (-35, 15, 0), None),
        'warm':    (700, (1.0, 0.72, 0.45), 2500, (1.0, 0.65, 0.35), (-35, 15, 0), None),   # 백열등·노을빛
        'cool':    (900, (0.65, 0.78, 1.0), 2200, (0.7, 0.82, 1.0), (-35, 15, 0), None),   # 형광등·흐린 날
        'low_sun': (150, (1, 1, 1), 5000, (1.0, 0.9, 0.8), (-78, 40, 0), None),          # 낮은 해: 길고 진한 그림자
        'spot':    (80, (1, 1, 1), 0, (1, 1, 1), (-35, 15, 0), ((0.35, 0.30, 0.9), 60000.0, 0.10)),  # 한쪽만 밝은 스포트라이트
    }
    li = LIGHTS['normal' if args.light == 'random' else args.light]
    dome = UsdLux.DomeLight.Define(stage, '/World/dome')
    dome.CreateIntensityAttr(li[0])
    dome.CreateColorAttr(Gf.Vec3f(*li[1]))
    sun = UsdLux.DistantLight.Define(stage, '/World/sun')
    sun.CreateIntensityAttr(li[2])
    sun.CreateColorAttr(Gf.Vec3f(*li[3]))
    UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(*li[4]))
    if li[5] is not None:
        sp = UsdLux.SphereLight.Define(stage, '/World/spot')
        sp.CreateIntensityAttr(li[5][1])
        sp.CreateRadiusAttr(li[5][2])
        UsdGeom.Xformable(sp.GetPrim()).AddTranslateOp().Set(Gf.Vec3d(*li[5][0]))
    print(f'[isaac] light preset {args.light}: dome {li[0]} sun {li[2]}', flush=True)
    disturb = None
    if args.disturb:  # 실제 환경 방해 요소 (매트 반사·접힘·주름·먼지·얼룩, 주변 물체·그림자, 지나가는 사람)
        import tempfile
        from sim_disturb import Disturb
        disturb = Disturb(stage, args, np.random.default_rng(args.seed + 3000), sun, dome,
                          os.path.join(args.pkg, 'models', 'ssafy_mat', 'materials', 'ssafy_mat.png'),
                          os.path.join(tempfile.gettempdir(), f'jetank_mat_disturb_{os.getpid()}.png'))
    sun_rot = UsdGeom.Xformable(sun.GetPrim()).GetOrderedXformOps()[0]
    spot_l = UsdLux.SphereLight.Get(stage, '/World/spot')
    if args.light == 'random' and not spot_l:
        spot_l = UsdLux.SphereLight.Define(stage, '/World/spot')
        spot_l.CreateIntensityAttr(0.0)
        spot_l.CreateRadiusAttr(0.10)
        spot_op = UsdGeom.Xformable(spot_l.GetPrim()).AddTranslateOp()
        spot_op.Set(Gf.Vec3d(0, 0, 0.9))

    def randomize_lights(r):
        """도메인 랜덤화: 밝기(어두움~밝음), 색온도(노란빛~푸른빛), 해 각도(그림자 길이·방향), 가끔 한쪽 스포트라이트."""
        warmth = r.uniform(-1, 1)  # -1 푸른빛, +1 노란빛
        tint = (1.0, 1.0 - 0.28 * max(warmth, 0) - 0.05 * max(-warmth, 0), 1.0 - 0.55 * max(warmth, 0)) if warmth > 0             else (1.0 - 0.35 * -warmth, 1.0 - 0.22 * -warmth, 1.0)
        dome.GetIntensityAttr().Set(float(np.exp(r.uniform(np.log(70), np.log(2200)))))
        dome.GetColorAttr().Set(Gf.Vec3f(*tint))
        sun.GetIntensityAttr().Set(float(r.choice([0.0, r.uniform(300, 6500)], p=[0.15, 0.85])))
        sun.GetColorAttr().Set(Gf.Vec3f(*tint))
        sun_rot.Set(Gf.Vec3f(float(r.uniform(-82, -20)), float(r.uniform(-180, 180)), 0.0))
        if spot_l:
            on = r.random() < 0.25
            spot_l.GetIntensityAttr().Set(float(r.uniform(20000, 70000)) if on else 0.0)
            UsdGeom.Xformable(spot_l.GetPrim()).GetOrderedXformOps()[0].Set(
                Gf.Vec3d(float(r.uniform(-0.6, 0.6)), float(r.uniform(-0.6, 0.6)), float(r.uniform(0.5, 1.0))))

    urdf_path, urdf_text = make_urdf()
    robot_path = import_robot(urdf_path)
    print('[isaac] robot prim', robot_path, flush=True)
    root = '/' + robot_path.strip('/').split('/')[0] if robot_path.count('/') > 1 else robot_path

    tune_collision_and_mass(stage, root)

    # 시작 자세 (Gazebo launch 와 같은 기본값)
    if args.scenario == 'road':
        sx, sy, syaw = (0.155 - 0.5) * args.mat, (-0.25 if args.sort else 0.0), math.pi / 2
    else:
        sx, sy, syaw = 0.0, -0.15, 0.0
    robot = world.scene.add(SingleArticulation(robot_path, name='jetank',
                                               position=np.array([sx, sy, 0.002]),
                                               orientation=np.array([math.cos(syaw / 2), 0, 0, math.sin(syaw / 2)])))

    # 마찰: 바퀴 0 (차체는 Gazebo 처럼 평면 속도로 직접 움직임), 그리퍼 패드 2.0
    slick = PhysicsMaterial('/World/pm_slick', static_friction=0.0, dynamic_friction=0.0)
    pad = PhysicsMaterial('/World/pm_pad', static_friction=2.0, dynamic_friction=2.0)
    for ln in (('DRIVER_WHEEL_L', 'DRIVER_WHEEL_R', 'FREE_WHEEL_L', 'FREE_WHEEL_R') if args.scenario in ('road', 'teleop') else ()):  # 차체는 속도로 직접 움직이므로 바퀴 마찰 0 (마찰이 있으면 회전 시 바퀴가 걸려 넘어짐)
        p = find_prim(stage, root, ln)
        if p:
            bind_physics_material(stage, p, slick)
    if args.scenario == 'road' and args.slick_body:
        # 도로 주행: 차체 바닥(상자 충돌)이 매트와 마찰하면 지시한 회전 속도의 일부만 나와 조향이 둔해진다.
        # Gazebo VelocityControl 처럼 지시 속도 = 실제 속도가 되도록 차체 전체를 마찰 0 으로.
        bind_physics_material(stage, root, slick)
    # PhysX 기본 마찰 결합은 평균(0 과 바닥 0.8 → 0.4) 이라 바퀴가 옆으로 미끄러지지 못해 지시한 회전의 약 1/4 만 나왔다
    # (모델 조향이 둔해져 커브에서 이탈). 'min' 으로 하면 실제 마찰 0 → 지시한 각속도가 그대로 나온다.
    from pxr import PhysxSchema as _PS
    _PS.PhysxMaterialAPI.Apply(stage.GetPrimAtPath(slick.prim_path)).CreateFrictionCombineModeAttr().Set('min')
    for ln in ('GRIPPER_L1', 'GRIPPER_R1', 'GRIPPER_L2', 'GRIPPER_R2'):
        p = find_prim(stage, root, ln)
        if p:
            bind_physics_material(stage, p, pad)

    # 온보드 카메라: camera_link 의 +X 방향 (Gazebo 센서와 같음)
    cam_link = find_prim(stage, root, 'camera_link')
    if cam_link is None:
        raise RuntimeError('camera_link prim 을 찾지 못함')
    R = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)  # USD cam 축(x,y,z) 을 link 좌표로: -Y, +Z, -X
    # Camera() 의 position/orientation 은 'world' 축 규약이라 헷갈리므로 USD 카메라 prim 을 직접 만들고 감싼다
    usd_camera(stage, cam_link + '/imx219', (0, 0, 0), mat_to_quat(R))
    set_pinhole(stage.GetPrimAtPath(cam_link + '/imx219'), HFOV, PIN_W, PIN_H)
    if args.no_onboard and args.scenario == 'teleop':
        class _NoCam:
            def initialize(self):
                pass

            def get_rgba(self):
                return None
        onboard = _NoCam()
    else:
        onboard = Camera(prim_path=cam_link + '/imx219', resolution=(PIN_W, PIN_H))

    # 3인칭 녹화 카메라 (Gazebo record.launch 와 같은 위치)
    if args.scenario == 'road':
        eye, target, vfov = (0.0, -1.55, 1.35), (0.0, 0.0, 0.0), 1.0
        if args.view == 'real':  # 실물 영상(휴대폰)과 비슷한 관찰 각도: 매트 -x 쪽 (보라·파랑·빨강 변) 에서 비스듬히
            eye, target, vfov = (-1.30, -0.30, 1.05), (0.08, 0.02, 0.0), 1.05
    else:
        eye, target, vfov = (0.85, -0.72, 0.50), (0.06, -0.10, 0.10), 0.8  # (hfov) Gazebo pick 카메라와 같음
        if args.cam == 'closeup':  # 집는 순간 손가락 끝 근접 (큐브 기준)
            c = np.array([sx + 0.20 + args.cube_dx, sy + args.cube_dy, 0.035])
            eye, target, vfov = tuple(c + np.array(args.cam_off)), tuple(c), 0.75
    usd_camera(stage, '/World/video_cam', eye, look_at_quat(eye, target))
    MW, MH = args.main_res
    set_pinhole(stage.GetPrimAtPath('/World/video_cam'), vfov, MW, MH)
    video_cam = Camera(prim_path='/World/video_cam', resolution=(MW, MH))

    cube = None
    if args.scenario in ('pick', 'teleop'):
        cs = args.cube_size
        cx, cy = sx + 0.20 + args.cube_dx, sy + args.cube_dy
        cube = world.scene.add(DynamicCuboid('/World/pick_cube', name='pick_cube', size=cs, mass=0.02,
                                             position=np.array([cx, cy, cs / 2 + 0.002]),
                                             color=np.array([0.9, 0.1, 0.1]),
                                             physics_material=PhysicsMaterial('/World/pm_cube', static_friction=2.0,
                                                                              dynamic_friction=2.0)))
        if args.walls_gap > 0:  # 큐브 앞뒤(x)로 고정 벽 2개: 안쪽 면 사이 간격 = walls_gap
            from isaacsim.core.api.objects import FixedCuboid
            for k, sgn in enumerate((-1, 1)):
                world.scene.add(FixedCuboid(f'/World/wall{k}', name=f'wall{k}',
                                            position=np.array([cx + sgn * (args.walls_gap / 2 + 0.005), cy, args.walls_h / 2 + 0.001]),
                                            scale=np.array([0.01, 0.09, args.walls_h]), size=1.0,
                                            color=np.array([0.25, 0.45, 0.85])))
            print(f'[isaac] walls gap {args.walls_gap * 1000:.1f} mm', flush=True)

    sort_objs = None
    if args.scenario == 'road' and args.sort:
        from sim_road_tools import LoopPath as _LP
        from sim_sort_mode import build_scene
        sort_objs = build_scene(world, _LP(os.path.join(args.pkg, 'models', 'ssafy_mat', 'mat_layout.json'), args.mat),
                                args.sort_cfg, np.random.default_rng(args.seed + 3000), (sx, sy, syaw))

    cones = []  # 갈림 3곳에 하나씩 (red, blue, green). 안 쓸 때는 매트 밖 멀리
    if args.scenario == 'road' and args.route:
        from sim_cone import make_cone
        from isaacsim.core.prims import SingleRigidPrim
        for k, fk in enumerate(('red', 'blue', 'green')):
            make_cone(stage, f'/World/cone_{fk}')
            cones.append(world.scene.add(SingleRigidPrim(f'/World/cone_{fk}', name=f'cone_{fk}',
                                                         position=np.array([3.0 + k * 0.2, 3.0, 0.0]))))
        print('[isaac] traffic cones x3', flush=True)

    from pxr import PhysxSchema
    # 관절 드라이브를 USD 에 직접 설정 (각도 드라이브 단위: stiffness Nm/deg, damping Nm·s/deg)
    d2r = math.pi / 180.0
    for p in stage.Traverse():
        if not p.GetPath().pathString.startswith(root) or not p.IsA(UsdPhysics.RevoluteJoint):
            continue
        jn = p.GetName()
        drive = UsdPhysics.DriveAPI.Apply(p, 'angular')
        if 'wheel' in jn:
            kp, kd, eff = 0.0, 0.0, 1.0
        elif jn.startswith('gripper'):
            kp, kd, eff = args.kp_grip, args.kd_grip, args.max_effort / 4
        else:
            kp, kd, eff = args.kp_arm, args.kd_arm, args.max_effort
        drive.CreateTypeAttr('force')
        drive.CreateStiffnessAttr().Set(kp * d2r)
        drive.CreateDampingAttr().Set(kd * d2r)
        drive.CreateMaxForceAttr().Set(eff)
    for p in stage.Traverse():
        if p.GetPath().pathString.startswith(root) and p.HasAPI(UsdPhysics.ArticulationRootAPI):
            PhysxSchema.PhysxArticulationAPI.Apply(p).CreateEnabledSelfCollisionsAttr(False)
            print('[isaac] self collision off at', p.GetPath(), flush=True)

    world.reset()
    onboard.initialize()
    video_cam.initialize()
    robot.initialize()

    # Gazebo(self_collide=false) 와 같게: 팔 링크끼리/카메라 홀더와 부딪혀 관절이 막히는 것 방지
    try:
        robot.set_enabled_self_collisions(False)
    except Exception as e:  # pragma: no cover
        print('[isaac] self collision off 실패', e, flush=True)
    names = list(robot.dof_names)
    print('[isaac] dofs', names, flush=True)
    idx = {n: i for i, n in enumerate(names)}
    view = robot._articulation_view
    g = view.get_gains()
    print('[isaac] gains (kp, kd) after USD drive setup', {n: (round(float(np.array(g[0]).reshape(-1)[idx[n]]), 3), round(float(np.array(g[1]).reshape(-1)[idx[n]]), 3)) for n in names}, flush=True)
    print('[isaac] max efforts', np.round(np.array(view.get_max_efforts()).reshape(-1), 2).tolist(), flush=True)

    ik = ArmIK(Urdf(urdf_text))
    targets = {n: 0.0 for n in names if 'wheel' not in n}
    targets['camera_tilt_joint'] = args.camera_tilt
    if args.arm_pose and args.scenario == 'road':  # 주행 중 팔 자세 (앞으로 뻗으면 갈림 입구에서 옆 가지 콘을 침)
        for jn, val in zip(('arm_yaw_joint', 'arm_shoulder_joint', 'arm_elbow_joint'), map(float, args.arm_pose.split(','))):
            targets[jn] = val

    def send():
        ji = np.array([idx[n] for n in targets])
        robot.apply_action(ArticulationAction(joint_positions=np.array([targets[n] for n in targets]), joint_indices=ji))

    if args.dump_collision:
        from collision_dump import dump_collision
        dump_collision(args.dump_collision, stage, root, world, robot, targets, send, idx, GRIP_JOINTS,
                       GRIPPER_OPEN, Camera, usd_camera, look_at_quat, set_pinhole, rgba_to_bgr, urdf_text,
                       dec_hulls=args.decomp_hulls)
        app.close()
        return

    def drive(v, w):
        pos, quat = robot.get_world_pose()
        yaw = 2 * math.atan2(quat[3], quat[0])
        lv = robot.get_linear_velocity()
        robot.set_linear_velocity(np.array([v * math.cos(yaw), v * math.sin(yaw), lv[2]]))
        av = robot.get_angular_velocity()
        robot.set_angular_velocity(np.array([av[0], av[1], w]))

    maps = build_map(PIN_W, PIN_H, 224, 224, args.fish_fov)
    look = None
    if args.look == 'real':
        from sim_look import RealLook
        look = RealLook(np.random.default_rng(args.seed + 2000))

    def onboard_fish(bgr):
        f = np.ascontiguousarray(apply_map(bgr, maps))
        return look(f) if look is not None else f
    writer = Mp4Writer(args.record, 1280 + (PANEL_W if args.video_layout == 'side' else 0), 720, FPS) if args.record else None
    title = ('JETANK color cube sorting (Isaac Sim)' if args.sort else 'JETANK road following (Isaac Sim)') if args.scenario == 'road' else 'JETANK pick and place (Isaac Sim)'
    if args.label:
        title = args.label
    duration = args.duration or {'road': 60.0, 'pick': 75.0, 'teleop': 1e9}[args.scenario]
    srv = None
    if args.scenario == 'teleop':
        import time as _time
        import cv2
        from teleop_server import TeleopServer, servo_to_joints, SIGN as SERVO_SIGN
        from jetank_gazebo.road_following import motors_to_twist
        srv = TeleopServer('127.0.0.1', args.port)
        from teleop_data import Dataset, DataRoutes
        dataset = Dataset(srv.frames)
        srv.routes.append(DataRoutes(dataset))
        from teleop_learn import TrainManager, Inferencer, LearnRoutes
        inferencer = Inferencer(srv.frames)
        srv.routes.append(LearnRoutes(TrainManager(), inferencer, srv.ctl))
        from teleop_arm import ArmRoutes
        arm_cache = np.zeros(3)  # 메인 루프가 갱신하는 팔 관절각 (HTTP 스레드에서 읽음)
        from teleop_scene import SceneTools, SceneRoutes

        def tool_world():
            p, qq = robot.get_world_pose()
            w_, x_, y_, z_ = map(float, qq)
            yw = math.atan2(2 * (w_ * z_ + x_ * y_), 1 - 2 * (y_ * y_ + z_ * z_))
            tb = ik.tool(arm_cache)
            return np.array([p[0] + tb[0] * math.cos(yw) - tb[1] * math.sin(yw),
                             p[1] + tb[0] * math.sin(yw) + tb[1] * math.cos(yw), p[2] + tb[2]])
        mat_png = os.path.join(args.pkg, 'models', 'ssafy_mat', 'materials', 'ssafy_mat.png')
        scene = SceneTools(stage, world, robot, usd_camera, look_at_quat, mat_png, cam_link, tool_world)
        srv.routes.append(SceneRoutes(scene))
        fixed_eye, fixed_target = eye, target
        last_view = 'fixed'
        srv.routes.append(ArmRoutes(ik, srv.ctl, SERVO_SIGN, YAW_AXIS_X, lambda: arm_cache.copy()))

        class OnboardRoutes:
            """웹 버튼으로 로봇 카메라 렌더링 켜기/끄기 (GET/POST /onboard {on}). 실제 전환은 메인 루프에서."""
            def __init__(self, available):
                self.available, self.want = available, available

            def get(self, h):
                if h.path.startswith('/onboard'):
                    h._json({'on': self.want, 'available': self.available})
                    return True
                return False

            def post(self, h, b):
                if h.path == '/onboard' and isinstance(b, dict):
                    if self.available:
                        self.want = bool(b.get('on'))
                    h._json({'on': self.want, 'available': self.available})
                    return True
                return False

        onboard_rt = OnboardRoutes(not args.no_onboard)  # --no_onboard 1 로 시작하면 카메라 자체가 없어 켤 수 없음
        onboard_on = onboard_rt.want
        srv.routes.append(onboard_rt)

        def set_onboard(on):
            # 렌더 프로덕트 자체를 멈춰야 GPU 부담이 줄어든다 (pause() 는 데이터 수집만 멈춤)
            rp = getattr(onboard, '_render_product', None)
            ht = getattr(rp, 'hydra_texture', None)
            if ht is not None:
                ht.set_updates_enabled(on)
            (onboard.resume if on else onboard.pause)()
            if not on:
                srv.frames.raw['onboard'] = None
            print(f'[teleop] onboard camera {"ON" if on else "OFF"} (render product updates={ht is not None})', flush=True)
        DRIVE_KEYS = {'w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright'}
        srv.start()
        targets['camera_tilt_joint'] = 0.0  # HOME = 모든 서보 0°
        wall0, ctl_t, fps_n, fps_t = _time.time(), -1.0, 0, _time.time()
        tv, tw, cv, cw = 0.0, 0.0, 0.0, 0.0  # 목표/현재 속도 (모터처럼 가감속 제한)
        start_pos = np.array([sx, sy, 0.002])
        start_quat = np.array([math.cos(syaw / 2), 0, 0, math.sin(syaw / 2)])

    follower = None
    road_tools = None
    if args.scenario == 'road':
        from jetank_gazebo import road_following as rfm
        from sim_road_tools import LoopPath, pure_pursuit, FisheyeProjector
        import cv2
        import uuid
        rng = np.random.default_rng(args.seed)
        path = LoopPath(os.path.join(args.pkg, 'models', 'ssafy_mat', 'mat_layout.json'), args.mat)
        proj = FisheyeProjector(maps, PIN_W, PIN_H, HFOV)
        mask_r = None
        if args.save_mask:
            from sim_linemask import MaskRenderer
            mask_r = MaskRenderer(maps, PIN_W, PIN_H, HFOV, os.path.join(args.pkg, 'models', 'ssafy_mat', 'materials', 'ssafy_mat.png'), args.mat)
        road_tools = {'hint': None, 'ou': 0.0, 'ep_t': 0.0, 'skip': 10, 'saved': 0, 'checks': 0, 'log': None}
        if args.collect:
            os.makedirs(args.collect, exist_ok=True)
        if args.overlay_check:
            os.makedirs(args.overlay_check, exist_ok=True)
        if args.track_log and not args.route:
            os.makedirs(os.path.dirname(os.path.abspath(args.track_log)), exist_ok=True)
            road_tools['log'] = open(args.track_log, 'w', encoding='utf-8')
            road_tools['log'].write('t,x,y,yaw,cte,px,py,w,gx,gy\n')

        def teleport_random():
            i = int(rng.integers(len(path.p)))
            if args.hot_bias > 0 and rng.random() < args.hot_bias:  # 어려운 지점(--hot_xy) 0.15~0.8 m 앞에서 시작
                P = np.asarray(path.p, float)[:, :2]
                hx, hy_ = map(float, args.hot_xy.split(','))
                hi = int(np.argmin(np.hypot(P[:, 0] - hx, P[:, 1] - hy_)))
                seg = np.hypot(*np.diff(P, axis=0).T).mean()
                i = (hi - int(rng.uniform(0.15, 0.8) / max(seg, 1e-4))) % len(P)
            p0, h0 = path.pose_at(i)
            off = rng.uniform(-args.perturb[0], args.perturb[0])
            hy = h0 + math.radians(rng.uniform(-args.perturb[1], args.perturb[1]))
            nx, ny = p0[0] - math.sin(h0) * off, p0[1] + math.cos(h0) * off
            robot.set_world_pose(np.array([nx, ny, 0.004]), np.array([math.cos(hy / 2), 0, 0, math.sin(hy / 2)]))
            robot.set_linear_velocity(np.zeros(3))
            robot.set_angular_velocity(np.zeros(3))
            road_tools.update(hint=None, ou=0.0, ep_t=0.0, skip=6)
            if args.light == 'random':
                randomize_lights(rng)

    real = None
    if args.scenario == 'road' and args.real and not args.route and (not args.expert or args.sort):
        from sim_realism import RealProfile
        real = RealProfile(args, rng)
    route = None
    if args.scenario == 'road' and args.route:
        from sim_route_mode import RouteMode
        route = RouteMode(args, robot, onboard, drive, proj, cones, rng, FPS, cv2, rfm,
                          os.path.join(args.pkg, 'models', 'ssafy_mat', 'mat_layout.json'))
        print(f'[isaac] route mode expert={args.expert} cones={route.cone_cfg}', flush=True)
    if args.scenario == 'road' and not args.route:
        g = (args.speed_gain, args.steering_gain, args.steering_dgain, args.steering_bias)
        if args.expert == 3 and args.linemask:  # DAgger (선 검출 + 조향 모델이 운전)
            from sim_linemask import LineMaskFollower
            follower = LineMaskFollower(*args.linemask.split(','), *g)
            print('[isaac] DAgger: line-mask model drives, expert labels', args.linemask, flush=True)
        elif args.expert == 3:  # DAgger: 모델이 운전, 전문가가 정답만 붙임
            follower = rfm.RoadFollower(args.model, *g)
            print('[isaac] DAgger: model drives, expert labels', args.model, flush=True)
        elif args.expert:
            print('[isaac] expert driving (pure pursuit on mat loop)', flush=True)
        elif args.linemask:
            from sim_linemask import LineMaskFollower, LineRuleFollower
            lm_parts = args.linemask.split(',')
            if len(lm_parts) == 1 or lm_parts[1] == 'rule':  # 2단계 = OpenCV 규칙 조향
                follower = LineRuleFollower(lm_parts[0], *g, row_target=args.rule_row)
            else:
                follower = LineMaskFollower(*lm_parts, *g)
                follower.cc_filter = bool(args.cc_filter)
            print('[isaac] line-mask follower (seg + steer)', args.linemask, flush=True)
        elif args.model and os.path.isfile(args.model):
            follower = rfm.RoadFollower(args.model, *g)
            if args.clip_y < 1.0:  # 목표점 y 가 0.5 를 넘으면 조향식 분모가 음수 → 방향이 뒤집힘. 추론에서 y 상한
                _pred = follower.predict_xy
                follower.predict_xy = lambda bgr, _p=_pred: (lambda xy: (xy[0], min(xy[1], args.clip_y)))(_p(bgr))
                print(f'[isaac] clip target y <= {args.clip_y}', flush=True)
            print('[isaac] road following model', args.model, follower.device, flush=True)
        else:
            follower = rfm.CvLineFollower(*g)
            print('[isaac] .pth 없음 -> OpenCV 선 추종으로 대체', flush=True)

    sort = None
    if sort_objs is not None:
        from sim_sort_mode import SortMission
        sort = SortMission(args, robot, onboard, real, follower, ik, targets, GRIP_JOINTS, GRIPPER_OPEN, idx, *sort_objs,
                           maps, (PIN_W, PIN_H, HFOV), cv2, FPS, path, args.sort_log)
        if args.sort_log:
            os.makedirs(os.path.dirname(os.path.abspath(args.sort_log)), exist_ok=True)

    # pick & place 웨이포인트 (jetank_gazebo/pick_place.py 와 같은 값)
    plan = []
    if args.scenario == 'pick':
        r, dr, gz, az, cz = 0.1555, 0.025, args.grasp_z, 0.085, 0.09
        for i in range(args.loops):
            a, b = (0.0, 1.2) if i % 2 == 0 else (1.2, 0.0)
            plan += [('grip', 1.0, 1.0), ('move', (r + dr, a, az)), ('move', (r, a, gz)), ('grip', 0.0, 1.5),
                     ('move', (r + dr, a, cz)), ('move', (r + dr, b, cz)), ('move', (r, b, gz + 0.004)),
                     ('grip', 1.0, 1.0), ('move', (r + dr, b, az))]
        plan += [('move', (0.20, 0.0, 0.20))]
    arm_q = np.zeros(3)
    goal_q, step_i, wait_until = None, 0, 0.0
    joint_speed = 1.2

    # 렌더러 워밍업 (첫 프레임 노이즈 방지)
    for _ in range(int(FPS)):
        send()
        drive(0.0, 0.0)
        world.step(render=True)
    t, frame_i = 0.0, 0
    fcam = fyaw = None
    hold = None
    while app.is_running() and t < duration:
        if disturb is not None:
            disturb.step(t)
        # ---- 제어
        send()
        if sort is not None and t > 3.0:
            bgr = rgba_to_bgr(onboard.get_rgba())
            if bgr is not None and bgr.shape[0] == PIN_H:
                v_, w_ = sort.step(t, frame_i, onboard_fish(bgr))
                if sort.reset_hold:  # 평가: 로봇을 출발점으로 옮겼으면 붙잡을 위치도 새로
                    hold, sort.reset_hold = None, False
                if sort.state != 'DRIVE' and abs(v_) < 1e-3 and abs(w_) < 1e-3:
                    # 멈춰서 팔을 움직이는 동안: 실물 궤도는 바닥 마찰로 버티지만 이 시뮬은 차체 마찰 0 (slick_body)
                    # 이라 팔 반동에 차체가 밀린다 (실측 2~3 cm) → 멈춘 자리를 붙잡는다 (= 궤도 정지 마찰)
                    hp_, hq_ = robot.get_world_pose()
                    hyaw = math.atan2(2 * (hq_[0] * hq_[3] + hq_[1] * hq_[2]), 1 - 2 * (hq_[2] ** 2 + hq_[3] ** 2))
                    if hold is None:
                        hold = (np.array(hp_[:2], float), hyaw)
                    e_ = (hold[0] - np.array(hp_[:2], float)) * 8.0
                    lv_ = robot.get_linear_velocity()
                    robot.set_linear_velocity(np.array([e_[0], e_[1], lv_[2]]))
                    av_ = robot.get_angular_velocity()
                    robot.set_angular_velocity(np.array([av_[0], av_[1], math.atan2(math.sin(hold[1] - hyaw), math.cos(hold[1] - hyaw)) * 8.0]))
                else:
                    hold = None
                    drive(v_, w_)
            if sort.finished_t is not None and t > sort.finished_t + 3.0:
                break
        elif route is not None and t > 3.0:
            bgr = rgba_to_bgr(onboard.get_rgba())
            if bgr is not None and bgr.shape[0] == PIN_H:
                route.step(t, frame_i, onboard_fish(bgr))
        elif args.scenario == 'road' and t > 3.0:
            bgr = rgba_to_bgr(onboard.get_rgba())
            rpos, rq = robot.get_world_pose()
            ryaw = math.atan2(2 * (rq[0] * rq[3] + rq[1] * rq[2]), 1 - 2 * (rq[2] ** 2 + rq[3] ** 2))
            ri, cte = path.closest(rpos, road_tools['hint'])
            road_tools['hint'] = ri
            if road_tools['log'] is not None:
                pr = road_tools.get('pred', (0.0, 0.0, 0.0, 0.0, 0.0))  # 직전 프레임의 모델 출력 / 정답 라벨
                road_tools['log'].write(f'{t:.3f},{rpos[0]:.4f},{rpos[1]:.4f},{ryaw:.4f},{cte:.4f},' + ','.join(f'{v:.4f}' for v in pr) + '\n')
            if bgr is not None and bgr.shape[0] == PIN_H:
                fish = onboard_fish(bgr)
                if mask_r is not None:  # 마스크용: 이번 프레임 자세를 저장 (다음 프레임에서 '직전 자세' 로 씀)
                    _pc = road_tools.get('ncam')
                    road_tools['pcam'] = _pc
                    road_tools['ncam'] = onboard.get_world_pose(camera_axes='usd')
                if args.dump_pin and frame_i % 15 == 0:
                    os.makedirs(args.dump_pin, exist_ok=True)
                    cpd, cqd = onboard.get_world_pose(camera_axes='usd')
                    cv2.imwrite(os.path.join(args.dump_pin, f'pin_{frame_i:05d}.png'), bgr)
                    with open(os.path.join(args.dump_pin, 'poses.csv'), 'a', encoding='utf-8') as fpd:
                        fpd.write(f'pin_{frame_i:05d}.png,' + ','.join(f'{v:.5f}' for v in list(cpd) + list(cqd)) + f',{cte:.4f}\n')
                if args.expert:
                    v0 = args.speed_gain * args.max_wheel_speed
                    v, w = pure_pursuit(rpos, ryaw, path.ahead(ri, args.pp_ahead), v0)
                    if args.expert == 2:
                        # '완벽한 모델' 흉내: 정답 라벨 (x, y) 를 실제 추론과 똑같은 조향식(LiveDemo)에 넣는다.
                        # 이렇게 모은 데이터는 배포 때와 같은 주행 분포가 된다.
                        cpos2, cq2 = onboard.get_world_pose(camera_axes='usd')
                        for la in (args.label_ahead, args.label_ahead * 0.8, args.label_ahead * 0.6):
                            q2 = path.ahead(ri, la)
                            pp2 = proj.project(cpos2, cq2, (q2[0], q2[1], 0.001))
                            if pp2 is not None:
                                break
                        if pp2 is not None:
                            gx2, gy2 = proj.to_xy(*pp2)
                            ang = math.atan2(gx2, (0.5 - gy2) / 2.0)
                            st = ang * args.steering_gain + (ang - road_tools.get('alast', 0.0)) * args.steering_dgain + args.steering_bias
                            road_tools['alast'] = ang
                            lm = max(min(args.speed_gain + st, 1.0), 0.0)
                            rm = max(min(args.speed_gain - st, 1.0), 0.0)
                            v, w = rfm.motors_to_twist(lm, rm, args.max_wheel_speed, 0.12)
                    w_clean = w  # 잡음 넣기 전 전문가 조향 (label_mode steer 의 정답)
                    if args.expert == 3:  # DAgger: 실제 운전은 모델, 라벨은 위의 전문가 조향
                        _, _, lm3, rm3 = follower.step(fish)
                        v, w = rfm.motors_to_twist(lm3, rm3, args.max_wheel_speed, 0.12)
                    elif args.collect:  # 조향 잡음 (OU) 으로 선에서 벗어났다 돌아오는 장면도 모음
                        road_tools['ou'] += -road_tools['ou'] * (2.0 / FPS) + args.steer_noise * math.sqrt(2.0 / FPS) * rng.normal()
                        w += road_tools['ou']
                    w = max(-3.0, min(3.0, w))
                    drive(v, w)
                    if frame_i % 15 == 0 and not args.collect:
                        print(f'[expert] t={t:.2f} cmd v={v:.3f} w={w:+.3f} | actual lin={np.linalg.norm(robot.get_linear_velocity()[:2]):.3f} ang={float(robot.get_angular_velocity()[2]):+.3f} yaw={ryaw:+.3f} q={np.round(np.asarray(rq, float), 3).tolist()} cte={cte*100:+.1f}cm', flush=True)
                    if road_tools['skip'] > 0:
                        road_tools['skip'] -= 1
                    elif (args.collect or args.overlay_check) and frame_i % args.collect_every == 0:
                        cpos, cq = onboard.get_world_pose(camera_axes='usd')
                        pp = None
                        for la in (args.label_ahead, args.label_ahead * 0.8, args.label_ahead * 0.6):  # 급커브로 화면 밖이면 조금 가까운 점
                            tgt = path.ahead(ri, la)
                            pp = proj.project(cpos, cq, (tgt[0], tgt[1], 0.001))
                            if pp is not None:
                                break
                        if pp is None and args.label_mode == 'steer' and args.steer_offscreen:
                            pp = (None, None)  # 급커브로 목표점이 화면 밖: 조향 라벨은 전문가 회전량으로 만들 수 있으니 버리지 않음
                        if pp is not None:
                            lx, ly = proj.to_xy(*pp) if pp[0] is not None else (0.0, 0.3)
                            if args.label_mode == 'steer':
                                # y 가 0.5 를 넘으면 조향식 atan2(x, (0.5-y)/2) 의 분모가 음수가 되어 x 의 뜻이 뒤집힌다 (route 모드와 같은 버그)
                                ly = min(ly, 0.3) if args.steer_offscreen else ly
                                # 목표점 높이(y)는 선 위 앞쪽 점 그대로, 가로(x)는 LiveDemo 조향식에 넣었을 때
                                # 전문가(pure pursuit)와 같은 회전이 나오도록 역산한 '겨냥점'.
                                # w = -2*0.4*gain*angle/0.12 (모터 포화 전)  →  angle = -w*0.12/(0.8*gain)
                                ang_t = -w_clean * 0.12 / (2 * args.max_wheel_speed * args.steering_gain)
                                ang_t = max(-1.3, min(1.3, ang_t))
                                lx = max(-1.0, min(1.0, (0.5 - ly) / 2.0 * math.tan(ang_t)))
                            if args.collect and -1 <= lx <= 1 and -1 <= ly <= 1:
                                name = 'xy_%03d_%03d_%s.jpg' % (lx * 50 + 50, ly * 50 + 50, uuid.uuid1())
                                cv2.imwrite(os.path.join(args.collect, name), fish)
                                if mask_r is not None:
                                    pc_ = road_tools.get('pcam') if args.mask_lag else None  # 영상은 직전 스텝 자세로 렌더됨
                                    cv2.imwrite(os.path.join(args.collect, name[:-4] + '_m.png'), mask_r.render(*(pc_ or (cpos, cq))))
                                road_tools['saved'] += 1
                                if args.label_mode == 'steer':  # 조향 각도 정답 (반올림 없이): LiveDemo 조향식의 angle
                                    with open(os.path.join(args.collect, 'angles.csv'), 'a', encoding='utf-8') as fa:
                                        fa.write(f'{name},{ang_t:.5f},{ly:.4f}\n')
                                # 다른 앞보기 거리 라벨도 같이 기록 (다시 수집하지 않고 라벨만 바꿔 학습 가능)
                                if 'lab' not in road_tools:
                                    road_tools['lab'] = open(os.path.join(args.collect, 'labels.csv'), 'a', encoding='utf-8')
                                cols = []
                                for la in (0.10, 0.12, 0.15, 0.18, 0.20, 0.25, 0.30):
                                    q = path.ahead(ri, la)
                                    qq = proj.project(cpos, cq, (q[0], q[1], 0.001))
                                    cols += [f'{v:.4f}' for v in (proj.to_xy(*qq) if qq else (float('nan'), float('nan')))]
                                road_tools['lab'].write(f'{name},{cte:.4f},' + ','.join(cols) + '\n')
                            if args.overlay_check and road_tools['checks'] < 40 and frame_i % (args.collect_every * 10) == 0:
                                o = fish.copy()
                                if pp[0] is not None:
                                    cv2.circle(o, (int(pp[0]), int(pp[1])), 6, (0, 255, 0), 2)
                                for dd in np.arange(0.04, 0.5, 0.03):  # 선 위 점들 (투영 확인)
                                    q = path.ahead(ri, dd)
                                    qq = proj.project(cpos, cq, (q[0], q[1], 0.001))
                                    if qq is not None:
                                        cv2.circle(o, (int(qq[0]), int(qq[1])), 2, (0, 0, 255), -1)
                                cv2.imwrite(os.path.join(args.overlay_check, f'check_{road_tools["checks"]:02d}_cte{cte*100:+.1f}cm.jpg'), o)
                                road_tools['checks'] += 1
                    if args.collect:
                        road_tools['ep_t'] += 1.0 / FPS
                        if road_tools['ep_t'] > args.episode or abs(cte) > (0.07 if args.expert == 3 else 0.10):
                            teleport_random()
                elif real is not None:  # 실물 프로필: 21 Hz 판단, 지연·노이즈 영상, 모터 특성
                    rf_ = real.frame(t, fish)
                    if rf_ is not None and real.due(t):
                        px_, py_, left, right = follower.step(rf_)
                        real.set_motors(left, right)
                        road_tools['pred'] = (px_, py_, 0.0, float('nan'), float('nan'))
                    v, w = real.twist(1.0 / FPS)
                    drive(v, w)
                else:
                    px_, py_, left, right = follower.step(fish)
                    v, w = rfm.motors_to_twist(left, right, args.max_wheel_speed, 0.12)
                    drive(v, w)
                    gx = gy = float('nan')
                    if road_tools['log'] is not None:  # 같은 순간의 정답 라벨 (모델 오차 확인용)
                        cpos, cq = onboard.get_world_pose(camera_axes='usd')
                        tg = path.ahead(ri, args.label_ahead)
                        pp = proj.project(cpos, cq, (tg[0], tg[1], 0.001))
                        if pp is not None:
                            gx, gy = proj.to_xy(*pp)
                    road_tools['pred'] = (px_, py_, w, gx, gy)
                    if args.overlay_check and frame_i % 30 == 0 and road_tools['checks'] < 60:
                        cv2.imwrite(os.path.join(args.overlay_check, f'f{frame_i:05d}_p{px_:+.3f}_{py_:+.3f}_g{gx:+.3f}_{gy:+.3f}_cte{cte*100:+.1f}.png'),
                                    fish if getattr(follower, 'last_mask', None) is None else
                                    np.hstack([fish, (lambda q: q if q.ndim == 3 else cv2.cvtColor(q, cv2.COLOR_GRAY2BGR))(cv2.resize(follower.last_mask, (224, 224)))]))
                        road_tools['checks'] += 1
        elif args.scenario == 'teleop':
            if t - ctl_t >= 0.05 - 1e-6:  # 20 Hz 컨트롤러 (실제 로봇과 같음)
                cmd, (left, right) = srv.ctl.step(0.05 if ctl_t < 0 else t - ctl_t)
                im = inferencer.motors()  # 추론 주행 중이면 모델 출력 (주행 키를 누르면 수동이 우선)
                if im is not None and not (srv.ctl.keys & DRIVE_KEYS):
                    left, right = im
                    with srv.ctl.lock:
                        srv.ctl.motor = [left, right]
                ctl_t = t
                jt = servo_to_joints(cmd, GRIPPER_OPEN)
                for k in ('arm_yaw_joint', 'arm_shoulder_joint', 'arm_elbow_joint', 'camera_tilt_joint'):
                    targets[k] = jt[k]
                for j in GRIP_JOINTS:
                    targets[j] = jt['grip']
                tv, tw = motors_to_twist(left, right, args.max_wheel_speed, 0.12)
            # 가감속 제한: 0.6 m/s², 6 rad/s² (실물 DC 모터처럼 서서히)
            dv, dw = 0.6 / FPS, 6.0 / FPS
            cv += max(-dv, min(dv, tv - cv))
            cw += max(-dw, min(dw, tw - cw))
            with srv.ctl.lock:
                req, srv.ctl.reset_req = srv.ctl.reset_req, None
            if req:
                pos, quat = robot.get_world_pose()
                if req == 'here':  # 그 자리(x, y, 방향 유지)에서 똑바로 세움
                    q = np.array(quat, float)
                    yaw_now = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
                    newp = np.array([pos[0], pos[1], 0.01])
                    newq = np.array([math.cos(yaw_now / 2), 0, 0, math.sin(yaw_now / 2)])
                else:
                    newp, newq = start_pos + np.array([0, 0, 0.008]), start_quat
                robot.set_world_pose(newp, newq)
                robot.set_linear_velocity(np.zeros(3))
                robot.set_angular_velocity(np.zeros(3))
                robot.set_joint_velocities(np.zeros(len(names)))
                robot.set_joint_positions(np.zeros(len(names)))
                if req == 'start' and cube is not None:
                    cube.set_world_pose(np.array([cx, cy, cs / 2 + 0.002]), np.array([1.0, 0, 0, 0]))
                    cube.set_linear_velocity(np.zeros(3))
                    cube.set_angular_velocity(np.zeros(3))
                cv = cw = tv = tw = 0.0
                print(f'[teleop] reset {req}', flush=True)
            drive(cv, cw)
            scene.process()  # 장면 도구 명령 (메인 스레드에서만 USD 변경)
            cp = scene.camera_pose()
            vmode = scene.view['mode']
            if cp is not None:
                usd_camera(stage, '/World/video_cam', cp[0], look_at_quat(cp[0], cp[1]))
            elif vmode == 'fixed' and last_view != 'fixed':
                usd_camera(stage, '/World/video_cam', fixed_eye, look_at_quat(fixed_eye, fixed_target))
            last_view = vmode
        else:
            drive(0.0, 0.0)
        if args.scenario == 'pick' and step_i >= len(plan) and goal_q is None:
            # 동작이 끝나면 1.5 초만 더 찍고 종료 (정지 화면 꼬리 방지)
            if t >= wait_until + 1.5:
                break
        if args.scenario == 'pick' and t > 1.0 and step_i < len(plan) and t >= wait_until:
            kind = plan[step_i][0]
            if kind == 'grip':
                for j in GRIP_JOINTS:
                    targets[j] = plan[step_i][1] * GRIPPER_OPEN
                wait_until = t + plan[step_i][2]
                print(f'[pick] t={t:.1f} gripper {plan[step_i][1]}', flush=True)
                step_i += 1
            else:
                if goal_q is None:
                    rr, yy, zz = plan[step_i][1]
                    goal_q, err = ik.solve([YAW_AXIS_X + rr * math.cos(yy), rr * math.sin(yy), zz], q0=arm_q)
                    print(f'[pick] t={t:.1f} move r={rr} yaw={yy} z={zz} err={err * 1000:.1f}mm', flush=True)
                d = goal_q - arm_q
                n = np.max(np.abs(d))
                st = joint_speed / FPS
                arm_q = goal_q.copy() if n <= st else arm_q + d * st / n
                if n <= st:
                    goal_q = None
                    wait_until = t + 0.8
                    step_i += 1
                    if cube is not None:
                        cp, _ = cube.get_world_pose()
                        print(f'[pick] step {step_i} done t={t:.1f} cube={np.round(cp, 4).tolist()}', flush=True)
            for j, q in zip(ArmIK.JOINTS, arm_q):
                targets[j] = float(q)

        if args.view == 'follow' and args.scenario == 'road':
            rp_, rq_ = robot.get_world_pose()
            yw_ = math.atan2(2 * (rq_[0] * rq_[3] + rq_[1] * rq_[2]), 1 - 2 * (rq_[2] ** 2 + rq_[3] ** 2))
            fc = np.array([rp_[0] + 0.05 * math.cos(yw_), rp_[1] + 0.05 * math.sin(yw_), 0.03])
            if fcam is None:
                fcam, fyaw = fc.copy(), yw_
            fcam = fcam + (fc - fcam) * 0.08  # 부드럽게 따라감
            fyaw += math.atan2(math.sin(yw_ - fyaw), math.cos(yw_ - fyaw)) * 0.04
            off = np.array([-0.42 * math.cos(fyaw - 0.6), -0.42 * math.sin(fyaw - 0.6), 0.38])
            e_ = tuple(fcam + off)
            usd_camera(stage, '/World/video_cam', e_, look_at_quat(e_, tuple(fcam)))
        world.step(render=True)
        t += 1.0 / FPS
        frame_i += 1

        # ---- teleop: 실시간 속도 맞추기 + 스트림 프레임
        if srv is not None:
            tc = _time.time()
            jp = robot.get_joint_positions()
            arm_cache[:] = [float(jp[idx[j]]) for j in ArmIK.JOINTS]
            with srv.ctl.lock:
                for sid, jn in ((1, 'arm_yaw_joint'), (2, 'arm_shoulder_joint'), (3, 'arm_elbow_joint'),
                                (5, 'camera_tilt_joint')):
                    srv.ctl.actual[sid] = SERVO_SIGN.get(sid, 1.0) * math.degrees(float(jp[idx[jn]]))
                srv.ctl.actual[4] = float(jp[idx['gripper_joint']]) / GRIPPER_OPEN * 90.0 - 90.0
                pos, q = robot.get_world_pose()
                srv.ctl.stats['pos'] = [round(float(pos[0]), 3), round(float(pos[1]), 3)]
                up_z = 1 - 2 * (float(q[1]) ** 2 + float(q[2]) ** 2)  # 차체 z 축의 세계 z 성분
                srv.ctl.stats['tilt'] = round(math.degrees(math.acos(max(-1.0, min(1.0, up_z)))), 1)
            if onboard_rt.want != onboard_on:
                onboard_on = onboard_rt.want
                set_onboard(onboard_on)
            srv.ctl.stats['onboard'] = onboard_on
            main_bgr = rgba_to_bgr(video_cam.get_rgba())
            on = rgba_to_bgr(onboard.get_rgba()) if onboard_on else None
            if scene.view['mode'] == 'onboard' and srv.frames.raw.get('onboard') is not None:
                main_bgr = cv2.resize(srv.frames.raw['onboard'], (MH, MH), interpolation=cv2.INTER_LINEAR)
                main_bgr = cv2.copyMakeBorder(main_bgr, 0, 0, (MW - MH) // 2, MW - MH - (MW - MH) // 2,
                                              cv2.BORDER_CONSTANT, value=(0, 0, 0))
            if main_bgr is not None and main_bgr.shape[0] == MH:
                sw = min(args.stream_w, MW)
                small = cv2.resize(main_bgr, (sw, sw * 9 // 16), interpolation=cv2.INTER_AREA)
                srv.frames.push('main', cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes(), tc)
            if on is not None and on.shape[0] == PIN_H:
                fish = np.ascontiguousarray(apply_map(on, maps))
                srv.frames.raw['onboard'] = fish
                srv.frames.push('onboard', cv2.imencode('.jpg', fish, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes(), tc)
            fps_n += 1
            if tc - fps_t >= 1.0:
                srv.ctl.stats['fps'] = round(fps_n / (tc - fps_t), 1)
                fps_n, fps_t = 0, tc
            lag = (wall0 + t) - _time.time()  # 시뮬이 벽시계보다 빠르면 기다림
            if lag > 0:
                _time.sleep(lag)
            elif lag < -0.5:
                wall0 -= lag  # 느리면 따라잡지 않고 기준 재설정

        # ---- 녹화
        if writer is not None:
            main_bgr = rgba_to_bgr(video_cam.get_rgba())
            on = rgba_to_bgr(onboard.get_rgba())
            if main_bgr is not None and main_bgr.shape[0] == 720:
                inset = onboard_fish(on) if on is not None and on.shape[0] == PIN_H else None
                tt = title
                if sort is not None:
                    tt = f'{title} | {sort.status()}'
                    inset = sort.inset(inset) if inset is not None else None
                if route is not None and route.model is not None:  # 지금 어떤 모델로 달리는지 표시
                    tt = f'{title} | {"SIDE model (cone on main)" if route.hold > 0 else "MAIN model"} | block p={getattr(route, "last_pM", 0):.2f}'
                writer.write((compose_side if args.video_layout == 'side' else compose)(main_bgr, inset, tt, t, getattr(follower, 'last_mask', None)))
        if frame_i % 150 == 0:
            pos, _ = robot.get_world_pose()
            extra = ''
            if cube is not None:
                cp, _ = cube.get_world_pose()
                extra = f' cube={np.round(cp, 3).tolist()}'
            jp = robot.get_joint_positions()
            dbg = {n: (round(float(jp[idx[n]]), 3), round(targets[n], 3)) for n in ('arm_yaw_joint', 'arm_shoulder_joint', 'arm_elbow_joint', 'camera_tilt_joint', 'gripper_joint')}
            print(f'[isaac] t={t:.1f} robot={np.round(pos, 3).tolist()}{extra} joints(actual,target)={dbg}', flush=True)

    if writer is not None:
        writer.close()
    if route is not None:
        route.close()
    if sort is not None:
        sort.close()
    if road_tools is not None:
        if road_tools['log'] is not None:
            road_tools['log'].close()
        if 'lab' in road_tools:
            road_tools['lab'].close()
        print(f'[road] saved {road_tools["saved"]} images, checks {road_tools["checks"]}', flush=True)
    app.close()


if __name__ == '__main__':
    main()
