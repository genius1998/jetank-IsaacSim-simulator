# -*- coding: utf-8 -*-
"""주행 프로그램을 다시 켜지 않고 집기만 시험 (JETANK 도커 안에서 실행). 화면은 agv/camera 로 받고, GUI 정지를 누르면 팔도 멈춘다.
python3 bench_pick.py aim|pick|home [dx_cm dz_cm]"""
import sys, os, io, time, glob, json
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", line_buffering=True)
sys.path[:0] = ["/workspace/pjt16/bench/pick", "/workspace"] + glob.glob("/workspace/pjt16/_vendor/paho-mqtt-*/src")
import cv2, numpy as np, paho.mqtt.client as mqtt, pick_place as PP
job = sys.argv[1]; dx = float(sys.argv[2]) if len(sys.argv) > 2 else 0; dz = float(sys.argv[3]) if len(sys.argv) > 3 else 0
F = [None, 0]
def msg(c, u, m):
    if m.topic == "agv/camera":
        F[0] = cv2.imdecode(np.frombuffer(m.payload, np.uint8), 1); F[1] += 1
    elif json.loads(m.payload.decode()).get("cmd_string") in ("stop", "mode_manual", "mode_auto"):
        print("GUI 명령으로 정지"); p.stop()
c = mqtt.Client(client_id="pick-bench"); c.on_message = msg
c.on_connect = lambda c, u, f, rc: c.subscribe([("agv/camera", 0), ("agv/command", 1)])
c.on_disconnect = lambda *a: p.stop()
t0 = time.time(); S = {}
def log(s):
    print("%5.1f %s" % (time.time() - t0, s))
    try: print("      서보", {i: round(p._bus.read(i), 1) for i in range(1, 6)})
    except Exception: pass
p = PP.PickPlace(lambda: F[0], lambda: None, lambda ok, m: S.update(ok=ok, msg=m), log=log)
c.connect("172.20.10.7", 1883, 10); c.loop_start()
while job != "home" and F[0] is None and time.time() - t0 < 8: time.sleep(.1)
if job != "home" and F[0] is None: sys.exit("화면이 안 옴")
_go = p._look
p._look = lambda kind, color=None, near=None, n=4: _look(kind, color, near)
def _look(kind, color, near):
    time.sleep(1.0); r = _go(kind, color, near, 3); print("      본 결과", r)      # 화면이 1초에 2장이라 옛 화면을 피해 더 기다림
    if p.view: cv2.imwrite("/workspace/pjt16/bench/pick/look.png", p.view[0])
    return r
print(p.home() if job == "home" else p.start(.03, dx / 100, dz / 100, job == "aim"))
while p.busy: time.sleep(.05)
print("결과", S)
c.loop_stop()
