"""서보 각도 읽기만 (움직이지 않음)"""
import sys
sys.path[:0] = ["/workspace", "/workspace/JETANK"]
from SCSCtrl import TTLServo as T
for i in (1, 2, 3, 4, 5):
    raw, res, err = T.packetHandler.read2ByteTxRx(T.portHandler, i, T.ADDR_SCS_PRESENT_POSITION)
    print(i, raw, round((raw - 512) / 4.7222, 1), res, err)
