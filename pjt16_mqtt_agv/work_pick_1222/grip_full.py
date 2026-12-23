# -*- coding: utf-8 -*-
"""그리퍼만 5도씩 닫으며 어디서 걸리는지 본다. 막히면 바로 5도 풀고 연다"""
import sys, io, time
sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding="utf-8", line_buffering=True)
sys.path[:0] = ["/workspace/pjt16", "/workspace"]
from SCSCtrl import TTLServo as T
import pick_place as PP
b = PP.ServoBus(T)
def st():
    r = [T.packetHandler.read1ByteTxRx(T.portHandler, 4, a)[0] for a in (60, 61, 62, 63)]
    l = (r[0] << 8) | r[1]; return "부하 %d%s 전압 %.1f 온도 %d" % (l & 1023, "-" if l & 1024 else "+", r[2] / 10., r[3])
b.move({4: 0}, {4: 100}); time.sleep(1.5); print("열림", round(b.read(4), 1), st())
bad = 0; g = 0
while g > -90 and bad < 2:
    g -= 5; b.move({4: g}, {4: 80}); time.sleep(.45); a = b.read(4); print("목표", g, "실제 %.1f" % a, st())
    bad = bad + 1 if a - g > 6 else 0
if bad: b.move({4: a}, {4: 60}); print("걸림: %.1f" % a)
time.sleep(1.5); b.move({4: 0}, {4: 100}); time.sleep(2); print("다시 열림", round(b.read(4), 1), st())
b.move({4: -26}, {4: 100})
