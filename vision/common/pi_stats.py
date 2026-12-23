"""Raspberry Pi health: CPU temperature, throttling, load and clock.

Cheap to read (a few /sys and /proc files plus one vcgencmd call), so it can be
sampled about once a second during a test or a flight:

    stats = PiStats()
    print(stats.read())   # {'cpu_temp_c': 44.5, 'throttled': '0x0', 'cpu_pct': 37, 'arm_mhz': 1000}

Keys are left out when they can't be read (e.g. on a laptop). `throttled` is
vcgencmd's bit field: 0x0 = fine; bit 0 under-voltage, bit 2 throttled now,
bits 16-18 = the same events at any point since boot.
"""

import shutil
import subprocess


class PiStats:
    def __init__(self):
        self.last_cpu = self._cpu_times()
        self.has_vcgencmd = shutil.which("vcgencmd") is not None

    @staticmethod
    def _cpu_times():
        try:
            with open("/proc/stat") as f:
                v = [int(x) for x in f.readline().split()[1:]]
            return sum(v), v[3] + v[4]  # total, idle + iowait
        except (OSError, ValueError, IndexError):
            return None

    @staticmethod
    def _read_int(path):
        try:
            with open(path) as f:
                return int(f.read().strip())
        except (OSError, ValueError):
            return None

    def read(self) -> dict:
        s = {}
        temp = self._read_int("/sys/class/thermal/thermal_zone0/temp")
        if temp is not None:
            s["cpu_temp_c"] = round(temp / 1000, 1)
        if self.has_vcgencmd:
            try:
                out = subprocess.run(  # noqa: PLW1510
                    ["vcgencmd", "get_throttled"], capture_output=True, text=True, timeout=1
                ).stdout
                s["throttled"] = out.strip().split("=")[-1]  # "throttled=0x0" -> "0x0"
            except (OSError, subprocess.SubprocessError):
                pass
        cpu = self._cpu_times()
        if cpu and self.last_cpu and cpu[0] > self.last_cpu[0]:
            total, idle = cpu[0] - self.last_cpu[0], cpu[1] - self.last_cpu[1]
            s["cpu_pct"] = round(100 * (1 - idle / total))
        self.last_cpu = cpu
        khz = self._read_int("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq")
        if khz is not None:
            s["arm_mhz"] = khz // 1000
        return s
