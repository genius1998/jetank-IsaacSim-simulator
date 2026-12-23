# -*- coding: utf-8 -*-
"""그리퍼만 0 -> -45 -> 0 도로 천천히 움직여 따라오는지 본다 (다른 서보는 안 움직임)"""
import sys, io, time
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", line_buffering=True)
sys.path[:0] = ["/workspace/pjt16", "/workspace"]
from SCSCtrl import TTLServo
import pick_place as PP
b = PP.ServoBus(TTLServo)
print("시작", {i: round(b.read(i), 1) for i in range(1, 6)})
for g in (0, -20, -45, 0):
    b.move({4: g}, {4: 100}); last = None; t = time.time()
    while time.time() - t < 3:
        time.sleep(.15); a = b.read(4)
        if last is not None and abs(a - last) < .4 and time.time() - t > .6: break
        last = a
    print("목표", g, "실제", round(a, 1), "%.1f초" % (time.time() - t))
    if abs(a - g) > 8:
        b.move({4: a}, {4: 60}); print("못 따라옴, 중단"); break
