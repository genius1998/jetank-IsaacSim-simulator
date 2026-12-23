"""agv/agv_client.py + common/protocol.py -> jetank_upload/agv_client_jetank.py (단일 파일)"""
import os
R = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
p = open(os.path.join(R, "common", "protocol.py"), encoding="utf-8").read().split('"""', 2)[2]
a = open(os.path.join(R, "agv", "agv_client.py"), encoding="utf-8").read()
a = a.replace("import protocol as P  # noqa: E402\n", "")
js = open(os.path.join(R, "agv", "jetson_sensors.py"), encoding="utf-8").read().split('"""', 2)[2].split('if __name__ == "__main__":')[0]
a = a.replace("from jetson_sensors import JetsonSensors  # noqa: E402\n", "")
ad = open(os.path.join(R, "agv", "auto_drive.py"), encoding="utf-8").read().split('"""', 2)[2]
ca = open(os.path.join(R, "agv", "cone_avoid.py"), encoding="utf-8").read().split('"""', 2)[2]
dr = open(os.path.join(R, "agv", "diag_route.py"), encoding="utf-8").read().split('"""', 2)[2]
dr = dr.replace("from cone_avoid import Localizer, ConeFinder, cam_rays, CAM_FWD, V_K  # noqa: E402\n", "")
ad = ad.replace("from diag_route import DiagDriver  # noqa: E402\n", "")
a = a.replace("from auto_drive import AutoDriver, STEER_GAIN, STEER_TRIM  # noqa: E402\n", "")
ns = ('\nimport types\nP = types.SimpleNamespace(**{k: v for k, v in dict(globals()).items() '
      'if not k.startswith("__")})\n')
a = a.replace("\nPUBLISH_PERIOD = 1.0", "\n# ---- protocol (common/protocol.py 내장) ----" + p + ns + "\n# ---- jetson_sensors.py 내장 ----" + js + "\n# ---- cone_avoid.py 내장 ----" + ca + "\n# ---- diag_route.py 내장 ----" + dr + "\n# ---- auto_drive.py 내장 ----" + ad + "\nPUBLISH_PERIOD = 1.0", 1)
open(os.path.join(R, "jetank_upload", "agv_client_jetank.py"), "w", encoding="utf-8").write(a)
print("ok")
