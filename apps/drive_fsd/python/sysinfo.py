"""Board health for the dashboard System tab: temperatures, CPU, RAM, disk, Wi-Fi, link rates.

Everything is read from /proc and /sys. Any value the App Lab container cannot see comes back
as None and the dashboard shows "n/a" instead of failing.
Thermal zones on the Ventuno Q are grouped by name: cpu-*, gpuss-*, nsp-* (NPU), ddrss-* (memory).
"""
import os
import shutil
import socket
import time

GROUPS = {"cpu": ("cpu-", "cpuss-"), "gpu": ("gpuss-",), "npu": ("nsp-",), "mem": ("ddrss-",)}


def _read(path):
    try:
        with open(path) as f:
            return f.read()
    except OSError:
        return None


class SysMonitor:
    def __init__(self, root="/"):
        self.root = root
        self.prev_cpu = None
        self.prev_t = None
        self.prev_counts = None
        self.cache = None
        self.cache_t = 0.0

    def _p(self, path):
        return os.path.join(self.root, path.lstrip("/"))

    def temps(self):
        """Hottest zone in each group, in deg C."""
        base = self._p("/sys/class/thermal")
        out = {k: None for k in GROUPS}
        try:
            zones = sorted(os.listdir(base))
        except OSError:
            return out
        for z in zones:
            if not z.startswith("thermal_zone"):
                continue
            typ = (_read(os.path.join(base, z, "type")) or "").strip()
            raw = (_read(os.path.join(base, z, "temp")) or "").strip()
            try:
                c = int(raw) / 1000.0
            except ValueError:
                continue
            for g, prefixes in GROUPS.items():
                if typ.startswith(prefixes):
                    out[g] = c if out[g] is None else max(out[g], c)
        return {k: (None if v is None else round(v, 1)) for k, v in out.items()}

    def cpu(self):
        """Overall and per-core busy % since the last call (first call returns None)."""
        txt = _read(self._p("/proc/stat"))
        if not txt:
            return None, []
        cur = {}
        for line in txt.splitlines():
            if not line.startswith("cpu"):
                continue
            parts = line.split()
            vals = [int(x) for x in parts[1:9]]
            idle = vals[3] + vals[4]          # idle + iowait
            cur[parts[0]] = (sum(vals), idle)
        prev, self.prev_cpu = self.prev_cpu, cur
        if not prev:
            return None, []

        def busy(name):
            if name not in prev or name not in cur:
                return None
            dt = cur[name][0] - prev[name][0]
            di = cur[name][1] - prev[name][1]
            return None if dt <= 0 else round(100.0 * (1 - di / dt), 1)

        cores = sorted((k for k in cur if k != "cpu"), key=lambda k: int(k[3:]))
        return busy("cpu"), [busy(c) for c in cores]

    def memory(self):
        txt = _read(self._p("/proc/meminfo"))
        if not txt:
            return None
        info = {}
        for line in txt.splitlines():
            k, _, v = line.partition(":")
            try:
                info[k] = int(v.split()[0])     # kB
            except (ValueError, IndexError):
                pass
        if "MemTotal" not in info or "MemAvailable" not in info:
            return None
        total, avail = info["MemTotal"] / 1048576, info["MemAvailable"] / 1048576
        return {"used_gb": round(total - avail, 2), "total_gb": round(total, 2)}

    def disk(self, path="/"):
        try:
            u = shutil.disk_usage(self._p(path))
        except OSError:
            return None
        return {"used_gb": round(u.used / 1e9, 1), "total_gb": round(u.total / 1e9, 1)}

    def wifi(self):
        txt = _read(self._p("/proc/net/wireless"))
        if not txt:
            return None
        for line in txt.splitlines()[2:]:
            name, _, rest = line.partition(":")
            f = rest.split()
            if len(f) < 3:
                continue
            try:
                return {"iface": name.strip(), "quality": float(f[1].rstrip(".")),
                        "signal_dbm": float(f[2].rstrip("."))}
            except ValueError:
                continue
        return None

    def ip(self):
        host = os.getenv("HOST_IP")
        if host:
            return host
        try:   # no packet is sent: this only asks the OS which address it would use
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("10.255.255.255", 1))
            ip = s.getsockname()[0]
            s.close()
            return ip
        except OSError:
            return None

    def uptime(self):
        txt = _read(self._p("/proc/uptime"))
        try:
            return int(float(txt.split()[0]))
        except (AttributeError, ValueError, IndexError):
            return None

    def loadavg(self):
        txt = _read(self._p("/proc/loadavg"))
        try:
            return [float(x) for x in txt.split()[:3]]
        except (AttributeError, ValueError):
            return None

    def snapshot(self, counts=None, now=None):
        """counts: {"stm": n_status_msgs, "loop": n_loop_runs} totals, turned into rates here.
        Cached for 0.8 s so several browser tabs do not multiply the work."""
        now = time.monotonic() if now is None else now
        if self.cache and now - self.cache_t < 0.8:
            return self.cache
        rates = {}
        if counts and self.prev_counts and self.prev_t and now > self.prev_t:
            dt = now - self.prev_t
            rates = {k: round((counts[k] - self.prev_counts.get(k, 0)) / dt, 1) for k in counts}
        self.prev_counts, self.prev_t = (dict(counts) if counts else None), now
        total, cores = self.cpu()
        self.cache = {
            "host": socket.gethostname(),
            "ip": self.ip(),
            "uptime_s": self.uptime(),
            "temps": self.temps(),
            "cpu": {"total": total, "cores": cores, "load": self.loadavg()},
            "mem": self.memory(),
            "disk": self.disk(),
            "wifi": self.wifi(),
            "rates": rates,
        }
        self.cache_t = now
        return self.cache
