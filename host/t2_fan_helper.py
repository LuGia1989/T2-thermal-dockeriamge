#!/usr/bin/env python3
"""t2-fan-helper: lets the soak console (soak_ui.py, in the ros2-thermal container) set the fan
speed by hand, with fail-safes. It runs as root on the host, as the systemd unit t2-fan-helper.

The console cannot do this itself: the container sees /sys read-only, and nvfancontrol, NVIDIA's
fan daemon on the host, owns the fan. The two talk through files in workspace/.fan:

  request.json  written by the console: {"mode": "auto"} or {"mode": "manual", "pct": 45}, with
                "seq" (one more for every change asked for) and "time" (renewed every 10 s)
  status.json   written here every second: who has the fan, its PWM and RPM, recent events

Manual: stop nvfancontrol (which puts tj-thermal back on the kernel's step_wise governor), set
tj-thermal to user_space so the kernel leaves the fan alone too, and hold pwm1 at the share of 255
asked for. Automatic: start nvfancontrol again; it takes the fan and tj-thermal back itself.

Back to automatic, whatever the request says, when
  - the hottest thermal zone reaches FAILSAFE_C (the fan goes to full speed first),
  - the console has not renewed the request for LEASE_S (soak_ui.py stopped),
  - nvfancontrol is started, or tj-thermal's policy changed, outside this helper,
  - the temperatures or the request cannot be read,
  - this helper stops (on SIGTERM; the unit's ExecStopPost starts nvfancontrol after any exit),
  - nv-spi-server runs: the safety microcontroller has the fan, so this helper never touches it.
A seq ended that way stays ended: the console has to ask again. If nvfancontrol does not start,
tj-thermal goes back on step_wise, so the kernel's own fan curve drives the fan until it does.

    t2-fan-helper --dir /path/to/T2-thermal/workspace/.fan
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
import traceback

FAILSAFE_C = 105.0  # back to automatic, fan at full speed first, when any zone reaches this (throttling: 109 C)
REENTER_C = 100.0   # manual is refused while the hottest zone is at or above this
LEASE_S = 60.0      # back to automatic when the console has not renewed its request for this long
MIN_SWITCH_S = 12.0  # between switches asked for: systemd starts nvfancontrol at most 5 times a minute
POLL_S = 1.0
CHECK_S = 5.0       # how often automatic mode checks that nvfancontrol still runs
RETRY_S = 30.0      # how often to try starting nvfancontrol again while the kernel's curve has the fan
BAD_READS = 3       # seconds in a row the request may be unreadable before manual ends
UNIT = "nvfancontrol.service"
SMCU = "nv-spi-server.service"  # NVIDIA's safety microcontroller service: when up, it has the fan (and
                                # nvfancontrol's unit conflicts with it), so this helper stays out
SYS = os.environ.get("T2FAN_SYS", "/sys")            # the tests point these at a fake tree
SYSTEMCTL = os.environ.get("T2FAN_SYSTEMCTL", "systemctl")
CONF = os.environ.get("T2FAN_CONF", "/etc/nvfancontrol.conf")


def log(msg):
    print(time.strftime("%Y-%m-%d %H:%M:%S ") + msg, flush=True)


def read(path):
    with open(path) as f:
        return f.read().strip()


def write(path, value):
    with open(path, "w") as f:
        f.write(f"{value}\n")


def find_hwmon(name):
    base = f"{SYS}/class/hwmon"
    for d in sorted(os.listdir(base)):
        try:
            if read(f"{base}/{d}/name") == name:
                return f"{base}/{d}"
        except OSError:
            continue
    return None


def find_zone(kind):
    base = f"{SYS}/class/thermal"
    for d in sorted(os.listdir(base)):
        if d.startswith("thermal_zone"):
            try:
                if read(f"{base}/{d}/type") == kind:
                    return f"{base}/{d}"
            except OSError:
                continue
    return None


def zone_temps():
    base, out = f"{SYS}/class/thermal", {}
    for d in os.listdir(base):
        if d.startswith("thermal_zone"):
            try:
                out[read(f"{base}/{d}/type")] = int(read(f"{base}/{d}/temp")) / 1000
            except (OSError, ValueError):
                continue
    return out


def systemctl(*args):
    try:
        r = subprocess.run([SYSTEMCTL, *args], capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.TimeoutExpired) as e:
        return 1, str(e)
    return r.returncode, " ".join((r.stdout + r.stderr).split())


def unit_state(unit=UNIT):
    _, out = systemctl("is-active", unit)
    return out.split()[-1] if out else "unknown"


def smcu_has_fan():
    return unit_state(SMCU) in ("active", "activating", "reloading")


def read_profile():
    """nvfancontrol's default profile from its conf, for the console's "aims for" line: points
    [temp C, rpm, pwm] from cold to hot, the zones it averages with their weights, and so on."""
    try:
        with open(CONF) as f:
            lines = [line.split("#")[0].split() for line in f]
    except OSError:
        return None
    profiles, cur, group, zones = {}, None, False, {}
    tmargin, max_temp, defaults, tolerance = False, None, {}, None
    for p in lines:
        if not p:
            continue
        key = p[0]
        if key == "}":
            cur, group = None, False
        elif key == "TMARGIN":
            tmargin = p[1:2] == ["ENABLED"]
        elif key == "FAN_PROFILE" and len(p) >= 2:
            cur = p[1]
            profiles[cur] = []
        elif key == "THERMAL_GROUP":
            group = True
        elif key == "GROUP_MAX_TEMP" and len(p) >= 2:
            max_temp = float(p[1])
        elif key == "RPM_TOLERANCE" and len(p) >= 2 and p[1].isdigit():
            tolerance = int(p[1])
        elif key.startswith("FAN_DEFAULT_") and len(p) >= 2:
            defaults[key[len("FAN_DEFAULT_"):].lower()] = p[1]
        elif cur and len(p) == 4 and all(x.lstrip("-").isdigit() for x in p):
            profiles[cur].append([int(x) for x in p])        # temp (or margin), hysteresis, pwm, rpm
        elif group and len(p) >= 2 and "," in p[1]:
            try:
                zones[key] = float(p[1].split(",")[0])
            except ValueError:
                pass
    name = defaults.get("profile") or next(iter(profiles), None)
    rows = profiles.get(name) or []
    if not rows or (tmargin and max_temp is None):
        return None
    total = sum(zones.values())
    points = sorted([max_temp - t if tmargin else t, rpm, pwm] for t, _hyst, pwm, rpm in rows)
    return {"name": name, "control": defaults.get("control"), "governor": defaults.get("governor"),
            "rpm_tolerance": tolerance, "max_temp": max_temp, "points": points,
            "zones": {z: w / total for z, w in zones.items()} if total else {}}


class Helper:
    def __init__(self, folder):
        self.folder = folder
        os.makedirs(folder, mode=0o755, exist_ok=True)
        if os.geteuid() == 0:                # only root may write requests: the folder stays root's
            os.chown(folder, 0, 0)
            os.chmod(folder, 0o755)
        self.req_path = os.path.join(folder, "request.json")
        self.status_path = os.path.join(folder, "status.json")
        self.pwm_dir, self.tach_dir, self.tj = find_hwmon("pwmfan"), find_hwmon("pwm_tach"), find_zone("tj-thermal")
        if not self.pwm_dir or not self.tj:
            raise SystemExit("t2-fan-helper: this machine has no pwmfan hwmon or no tj-thermal zone")
        self.profile = read_profile()
        self.events = []
        self.mode = "auto"         # auto: nvfancontrol has the fan (or the kernel's curve, see self.kernel)
        self.seq = self.pct = None  # the manual request being held
        self.pending = None
        self.kernel = False        # nvfancontrol would not start: the kernel's curve has the fan
        self.last_switch = 0.0
        self.next_check = 0.0
        self.bad_reads = 0
        self.stop = False
        self.unit = "unknown"
        self.ended = self.previous_ended()

    # ---------------------------------------------------------------- inputs
    def request(self):
        """The console's request, checked, or None if there is none or it does not make sense."""
        try:
            with open(self.req_path) as f:
                d = json.loads(f.read(4096))
        except (OSError, ValueError):
            return None
        if not isinstance(d, dict):
            return None
        mode, seq, t, pct = d.get("mode"), d.get("seq"), d.get("time"), d.get("pct")
        number = (int, float)
        if mode not in ("auto", "manual") or type(seq) is not int or not isinstance(t, number) or isinstance(t, bool):
            return None
        if t > time.time() + 30:
            return None
        if mode == "manual" and (not isinstance(pct, number) or isinstance(pct, bool) or not 0 <= pct <= 100):
            return None
        return {"mode": mode, "seq": seq, "time": float(t), "pct": float(pct) if mode == "manual" else None}

    def previous_ended(self):
        """The last seq ended, from the last status, so a restart does not bring it back. A manual
        request still in the file ends too: after a restart the console has to ask again."""
        ended = -1
        try:
            with open(self.status_path) as f:
                ended = int(json.load(f).get("ended_seq", -1))
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        req = self.request()
        if req and req["mode"] == "manual" and req["seq"] > ended:
            ended = req["seq"]
            self.note("info", "The fan helper started, so the manual setting asked for before it ended. Set it again.")
        return ended

    def note(self, kind, text):
        self.events = (self.events + [{"time": time.time(), "kind": kind, "text": text}])[-6:]
        log(f"{kind}: {text}")

    # ---------------------------------------------------------------- the fan
    def pwm_target(self):
        return int(self.pct * 255 / 100 + 0.5)

    def hold_pwm(self):
        enable = f"{self.pwm_dir}/pwm1_enable"
        if os.path.exists(enable) and read(enable) != "1":
            write(enable, 1)
        if read(f"{self.pwm_dir}/pwm1") != str(self.pwm_target()):
            write(f"{self.pwm_dir}/pwm1", self.pwm_target())

    def start_manual(self, req):
        self.last_switch = time.time()
        _, out = systemctl("stop", UNIT)
        if unit_state() in ("active", "activating", "reloading"):
            self.ended = req["seq"]
            return self.note("error", f"Manual failed: nvfancontrol did not stop ({out[:160] or 'no message'}).")
        self.mode, self.seq, self.pct, self.kernel = "manual", req["seq"], req["pct"], False
        self.unit = unit_state()
        try:
            write(f"{self.tj}/policy", "user_space")
            self.hold_pwm()
        except OSError as e:
            return self.end_manual(f"Back to automatic: manual failed ({e}).", "error")
        self.note("info", f"Manual {self.pct:g}%, as asked from the console. nvfancontrol is paused.")

    def end_manual(self, text, kind, full=False):
        if full:
            try:
                write(f"{self.pwm_dir}/pwm1", 255)
            except OSError:
                pass
        self.ended = max(self.ended, self.seq if self.seq is not None else -1)
        self.mode, self.seq, self.pct = "auto", None, None
        self.last_switch = time.time()
        self.note(kind, text)
        self.start_auto()

    def start_auto(self):
        """Hand the fan to nvfancontrol; if it will not start, to the kernel's own curve."""
        was = self.kernel
        if smcu_has_fan():
            self.kernel, self.unit = False, unit_state()
            return True
        _, out = systemctl("start", UNIT)
        if unit_state() != "active":
            systemctl("reset-failed", UNIT)          # past the start limit, systemd refuses until this
            _, out = systemctl("start", UNIT)
        self.unit = unit_state()
        if self.unit == "active":
            self.kernel = False
            if was:
                self.note("info", "nvfancontrol is running again and has the fan.")
            return True
        try:
            write(f"{self.tj}/policy", "step_wise")
        except OSError:
            pass
        if not was:
            self.note("error", f"nvfancontrol did not start ({out[:160] or 'no message'}). The kernel's own fan "
                               f"curve has the fan; trying again every {RETRY_S:.0f} s.")
        self.kernel = True
        self.next_check = time.time() + RETRY_S
        return False

    # ---------------------------------------------------------------- each second
    def tick(self):
        now = time.time()
        temps = zone_temps()
        hot_zone, hot = max(temps.items(), key=lambda kv: kv[1]) if temps else (None, None)
        req = self.request()
        self.bad_reads = self.bad_reads + 1 if req is None and os.path.exists(self.req_path) else 0
        if self.mode == "manual":
            self.unit = unit_state()
            if smcu_has_fan():
                self.ended, self.mode, self.seq, self.pct = self.seq, "auto", None, None
                self.last_switch = now
                return self.note("failsafe", "Manual ended: the safety microcontroller (nv-spi-server) has the fan.")
            if hot is None:
                return self.end_manual("Back to automatic: the temperatures could not be read.", "failsafe", full=True)
            if hot >= FAILSAFE_C:
                return self.end_manual(f"Back to automatic: {hot_zone} reached {hot:.1f} °C "
                                       f"(the fail-safe is at {FAILSAFE_C:g} °C).", "failsafe", full=True)
            if self.unit in ("active", "activating", "reloading"):
                self.ended, self.mode, self.seq, self.pct = self.seq, "auto", None, None
                self.last_switch = now
                return self.note("failsafe", "Back to automatic: nvfancontrol was started outside the console.")
            if read(f"{self.tj}/policy") != "user_space":
                return self.end_manual("Back to automatic: tj-thermal's policy was changed outside the console.",
                                       "failsafe")
            if req is None:
                if self.bad_reads >= BAD_READS or not os.path.exists(self.req_path):
                    return self.end_manual("Back to automatic: the console's request is missing or unreadable.",
                                           "failsafe")
                return self.hold_pwm()
            if req["seq"] < self.seq:
                return self.end_manual("Back to automatic: the console's request went back to an older one.",
                                       "failsafe")
            if req["mode"] == "auto":
                return self.end_manual("Automatic, as asked from the console.", "info")
            if now - req["time"] > LEASE_S:
                return self.end_manual(f"Back to automatic: soak_ui.py stopped renewing the manual setting "
                                       f"for {LEASE_S:.0f} s.", "failsafe")
            if req["seq"] != self.seq:
                self.seq, self.pct = req["seq"], req["pct"]
                self.note("info", f"Manual {self.pct:g}%, as asked from the console.")
            return self.hold_pwm()
        # automatic
        if req and req["mode"] == "manual" and req["seq"] > self.ended and now - req["time"] <= LEASE_S:
            if smcu_has_fan():
                self.ended, self.pending = req["seq"], None
                return self.note("failsafe", "Manual refused: the safety microcontroller (nv-spi-server) has the fan.")
            if hot is None or hot >= REENTER_C:
                self.ended, self.pending = req["seq"], None
                if hot is None:
                    return self.note("failsafe", "Manual refused: the temperatures could not be read.")
                return self.note("failsafe", f"Manual refused: {hot_zone} is at {hot:.1f} °C; manual needs "
                                             f"every zone under {REENTER_C:g} °C.")
            wait = self.last_switch + MIN_SWITCH_S - now
            if wait > 0:
                self.pending = {"seq": req["seq"], "pct": req["pct"], "in_s": int(wait + 0.999)}
                return
            self.pending = None
            return self.start_manual(req)
        self.pending = None
        if now >= self.next_check:
            self.next_check = now + (RETRY_S if self.kernel else CHECK_S)
            self.unit = unit_state()
            if self.unit != "active" and not smcu_has_fan():
                if not self.kernel:
                    self.note("info", f"nvfancontrol was {self.unit}; starting it again.")
                if self.start_auto():
                    self.unit = "active"

    def write_status(self, stopped=False):
        def value(path):
            try:
                return int(read(path))
            except (OSError, ValueError):
                return None
        temps = zone_temps()
        hot = max(temps.items(), key=lambda kv: kv[1]) if temps else None
        pwm = value(f"{self.pwm_dir}/pwm1")
        try:
            policy = read(f"{self.tj}/policy")
        except OSError:
            policy = None
        st = {"helper": 1, "time": time.time(), "pid": os.getpid(), "stopped": stopped,
              "mode": "kernel" if self.mode == "auto" and self.kernel else self.mode,
              "seq": self.seq, "pct": self.pct, "ended_seq": self.ended, "pending": self.pending,
              "pwm": pwm, "pwm_pct": round(pwm * 100 / 255, 1) if pwm is not None else None,
              "rpm": value(f"{self.tach_dir}/rpm") if self.tach_dir else None,
              "nvfancontrol": self.unit, "tj_policy": policy, "smcu": smcu_has_fan(),
              "hottest": {"zone": hot[0], "c": hot[1]} if hot else None,
              "failsafe_c": FAILSAFE_C, "reenter_c": REENTER_C, "lease_s": LEASE_S, "min_switch_s": MIN_SWITCH_S,
              "events": self.events, "profile": self.profile}
        tmp = self.status_path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(st, f)
        os.chmod(tmp, 0o644)
        os.replace(tmp, self.status_path)

    def run(self):
        log(f"t2-fan-helper: requests from {self.req_path}; fan {self.pwm_dir}, tach {self.tach_dir}, {self.tj}")
        self.unit = unit_state()
        while not self.stop:
            try:
                self.tick()
            except Exception as e:       # never leave the fan held after a surprise
                traceback.print_exc()
                if self.mode == "manual":
                    try:
                        self.end_manual(f"Back to automatic: the fan helper hit an error ({e}).", "error")
                    except Exception:
                        traceback.print_exc()
            try:
                self.write_status()
            except OSError as e:
                log(f"cannot write {self.status_path}: {e}")
            time.sleep(POLL_S)
        if self.mode == "manual":
            self.end_manual("Back to automatic: the fan helper stopped.", "info")
        try:
            self.write_status(stopped=True)
        except OSError:
            pass
        log("t2-fan-helper: stopped")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dir", required=True, help="the folder soak_ui.py sees as /workspace/.fan")
    args = ap.parse_args()
    if os.geteuid() != 0 and SYS == "/sys":
        sys.exit("t2-fan-helper has to run as root")
    helper = Helper(args.dir)

    def stop(*_):
        helper.stop = True
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    helper.run()


if __name__ == "__main__":
    main()
