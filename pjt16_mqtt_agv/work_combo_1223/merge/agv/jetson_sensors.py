# -*- coding: utf-8 -*-
"""JETANK(Jetson Nano) 실제 센서 값 읽기

더미 num1/num2 대신 보드에서 실제로 측정되는 값을 보낸다. 값마다 독립적으로 읽어서
하나가 실패해도 나머지는 그대로 보내고, 실패한 값은 None 으로 둔다.

  cpu_temp   (℃)  : /sys/devices/virtual/thermal  CPU-therm
  gpu_temp   (℃)  : 같은 곳 GPU-therm
  wifi_dbm   (dBm): /proc/net/wireless  신호 세기 (-30 강함 ~ -90 약함)
  wifi_link  (%)  : /proc/net/wireless  링크 품질 (0~70 -> 0~100%)
  cpu_load   (%)  : /proc/stat  1초 구간 CPU 사용률
  mem_used   (%)  : /proc/meminfo
  battery_v  (V)  : INA219 전력 측정 칩 (I2C 0x41, Waveshare JetBot/JETANK 확장보드)
Python 3.6 호환.
"""
import os
import glob

INA219_ADDR = 0x41


def _read(path):
    with open(path) as f:
        return f.read()


class JetsonSensors(object):
    def __init__(self):
        self.zones = {}
        for z in glob.glob("/sys/devices/virtual/thermal/thermal_zone*"):
            try:
                self.zones[_read(os.path.join(z, "type")).strip()] = os.path.join(z, "temp")
            except Exception:
                pass
        self._prev_cpu = None
        self.bus = None
        try:
            import smbus
            self.bus = smbus.SMBus(1)
            self.bus.read_byte(INA219_ADDR)      # 칩이 있는지 확인
        except Exception:
            self.bus = None

    def describe(self):
        return "온도센서 %s, INA219 %s" % (sorted(self.zones) or "없음", "있음" if self.bus else "없음")

    # ---------------------------------------------------------------- 개별 센서
    def temp(self, name):
        p = self.zones.get(name)
        if not p:
            return None
        return round(int(_read(p).strip()) / 1000.0, 1)

    @staticmethod
    def wifi():
        # Inter-| sta-|   Quality        |   Discarded packets
        #  face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22
        # wlan0: 0000   54.  -56.  -256        0      0      0      0     88        0
        for line in _read("/proc/net/wireless").splitlines()[2:]:
            parts = line.split()
            if len(parts) >= 4:
                link = float(parts[2].rstrip("."))
                level = float(parts[3].rstrip("."))
                return round(level, 1), round(min(100.0, link / 70.0 * 100.0), 1)
        return None, None

    def cpu_load(self):
        vals = [int(v) for v in _read("/proc/stat").splitlines()[0].split()[1:]]
        idle, total = vals[3] + vals[4], sum(vals)
        prev, self._prev_cpu = self._prev_cpu, (idle, total)
        if not prev or total == prev[1]:
            return None
        return round(100.0 * (1 - float(idle - prev[0]) / (total - prev[1])), 1)

    @staticmethod
    def mem_used():
        info = {}
        for line in _read("/proc/meminfo").splitlines():
            k, v = line.split(":", 1)
            info[k] = int(v.split()[0])
        return round(100.0 * (1 - float(info["MemAvailable"]) / info["MemTotal"]), 1)

    def battery_v(self):
        if not self.bus:
            return None
        raw = self.bus.read_word_data(INA219_ADDR, 0x02)    # Bus Voltage 레지스터
        raw = ((raw & 0xFF) << 8) | (raw >> 8)               # 빅엔디언으로 변환
        return round((raw >> 3) * 0.004, 2)                  # LSB 4mV

    # ---------------------------------------------------------------- 한 번에
    def read(self):
        out = {}

        def put(key, fn):
            try:
                out[key] = fn()
            except Exception:
                out[key] = None
        put("cpu_temp", lambda: self.temp("CPU-therm"))
        put("gpu_temp", lambda: self.temp("GPU-therm"))
        try:
            out["wifi_dbm"], out["wifi_link"] = self.wifi()
        except Exception:
            out["wifi_dbm"], out["wifi_link"] = None, None
        put("cpu_load", self.cpu_load)
        put("mem_used", self.mem_used)
        put("battery_v", self.battery_v)
        return out


if __name__ == "__main__":
    import time
    s = JetsonSensors()
    print(s.describe())
    for _ in range(3):
        print(s.read())
        time.sleep(1)
