#!/usr/bin/env python3
"""Precision speed control for the ODrive S1 + M8325s.  Speed only.

    .venv/bin/python s1_speed.py [--profile NAME]

Calibration lives in s1_calibrate.py. This GUI picks a load profile, makes
sure the drive holds that profile's anticogging map, applies the profile's
speed-scheduled gains, and controls speed.

Actual speed is measured from the raw encoder angle, unwrapped in float64,
so the displayed average is exact (it does not drift with turn count).
"""
import argparse, collections, queue, statistics, threading, time, traceback
import tkinter as tk
from tkinter import ttk

from s1_common import (connect, list_profiles, load_profile, interp_gains, map_checksum,
                       AxisState, FET_PAUSE)

WATCHDOG_S = 0.5


def speed_stats(hist, target):
    """Speed figures from the drive's history [(t, setpoint_rpm, turns), ...].

    a1 / a10: average speed over the last 1 s / 10 s (from the encoder angle).
    s100: [(t, speed over 100 ms, setpoint)] for the last 10 s.
    ripple: std of the 100 ms speeds over the last 2 s.
    settled: the ramp has finished (setpoint == target for 2 s).
    locked: settled and the 1 s average is on target.
    Returns None until there is enough history.
    """
    h = list(hist)
    if len(h) < 20:
        return None
    now = h[-1][0]

    def avg(w):
        j = next((k for k in range(len(h)) if h[k][0] >= now - w), None)
        if j is None or now - h[j][0] < 0.8 * w:
            return None
        return (h[-1][2] - h[j][2]) / (now - h[j][0]) * 60
    a1, a10 = avg(1.0), avg(10.0)
    pts = [x for x in h if now - x[0] < 10]
    s100, j = [], 0
    for x in pts:
        while pts[j][0] < x[0] - 0.1:
            j += 1
        if x[0] - pts[j][0] > 0.09:
            s100.append((x[0], (x[2] - pts[j][2]) / (x[0] - pts[j][0]) * 60, x[1]))
    recent = [s for s in s100 if now - s[0] < 2]
    settled = bool(recent) and all(abs(s[2] - target) < 1e-3 for s in recent) and target > 0
    ripple = statistics.pstdev([s[1] for s in recent]) if len(recent) > 1 else 0.0
    e1 = (a1 - target) if a1 is not None else float("nan")
    e10 = (a10 - target) if (a10 is not None and settled) else float("nan")
    locked = settled and a1 is not None and abs(e1) < max(0.02, target * 2e-4) * 5
    return dict(now=now, a1=a1, a10=a10, e1=e1, e10=e10, s100=s100, recent=recent,
                ripple=ripple, settled=settled, locked=locked)


class Drive(threading.Thread):
    def __init__(self, log):
        super().__init__(daemon=True)
        self.q = queue.Queue()
        self.log = log
        self.rig = None
        self.prof = None
        self.target = 0.0
        self.running = False
        self.tel = {}
        self.hist = collections.deque(maxlen=6000)    # (t, setpoint_rpm, unwrapped_turns)
        self._raw = None
        self.applied = None
        self.busy = None
        self.mode = "velocity"        # or "position" below the profile's crossover speed

    def cmd(self, *a):
        self.q.put(a)

    def run(self):
        while True:
            try:
                name, *args = self.q.get(timeout=0.003)
                getattr(self, "do_" + name)(*args)
            except queue.Empty:
                pass
            except Exception as e:
                self.log(f"error: {e}")
                traceback.print_exc()
                self.busy = None
            try:
                self.poll()
            except Exception as e:
                if self.rig is not None:
                    self.log(f"lost connection: {e}")
                    self.rig = None

    # ------------------------------------------------------------ polling
    def poll(self, n=[0]):
        r = self.rig
        if r is None or self.busy:
            return
        ax = r.ax
        r.feed()
        raw = r.enc.raw
        t = time.time()
        vel = ax.vel_estimate
        sp = ax.controller.vel_setpoint * 60
        if self._raw is None:
            self._raw, self._t, self._ang = raw, t, 0.0
        else:
            d = raw - self._raw
            d += round(vel * (t - self._t) - d)
            self._ang += d
            self._raw, self._t = raw, t
        self.hist.append((t, sp, self._ang))
        if self.mode == "position":
            if self.target > 0 and n[0] % 50 == 0 and r.cruise_refresh_due():
                r.cruise(self.target)           # keep the far-away target ahead
        elif self.prof:
            vg, vig = interp_gains(self.prof["gain_schedule"], max(abs(sp), 0.0))
            if self.applied is None or abs(vg - self.applied[0]) > 0.001 or abs(vig - self.applied[1]) > 0.005:
                r.c.vel_gain, r.c.vel_integrator_gain = vg, vig
                self.applied = (vg, vig)
        n[0] += 1
        if n[0] % 20 == 0:
            self.tel = dict(vbus=r.vbus, fet=r.fet(), state=int(ax.current_state),
                            err=ax.active_errors, disarm=ax.disarm_reason, gains=self.applied,
                            mode=self.mode)
            if self.running and not r.armed():
                self.running = False
                self.log(f"DRIVE DISARMED: {r.errors()}")
            if self.tel["fet"] > FET_PAUSE + 10 and self.target > 0:
                self.log(f"FET {self.tel['fet']:.0f} C - stopping")
                self.do_stop()

    # ------------------------------------------------------------ commands
    def do_connect(self, profile):
        self.busy = "connecting"
        self.log("connecting...")
        self.rig = connect(timeout=10)
        r = self.rig
        self._raw = None
        self.hist.clear()
        r.idle()
        self.log(f"ODrive {r.o.serial_number:X}, {r.vbus:.1f} V")
        self.busy = None
        if not profile:
            self.log("NO LOAD PROFILE - run:  .venv/bin/python s1_calibrate.py --profile <name>")
            return
        self.do_profile(profile)

    def do_profile(self, name):
        r = self.rig
        if r is None or not name:
            return
        if self.running:
            self.log("stop the motor before changing profile"); return
        self.busy = "loading profile"
        prof = load_profile(name)
        if prof.get("serial") and prof["serial"] != f"{r.o.serial_number:X}":
            self.log(f"! profile was made on drive {prof['serial']}")
        dh = r.harmonics()["harmonic_compensation"]
        ph = prof["harmonics"]["harmonic_compensation"]
        if any(abs(x - y) > 1e-5 for x, y in zip(dh, ph)):
            self.log("! encoder calibration changed since this profile was made - its anticogging "
                     "map no longer lines up. Re-run s1_calibrate.py for this profile.")
        pm = prof["anticogging"]["map"]
        if map_checksum(r.read_map(len(pm))) != prof["anticogging"]["checksum"]:
            self.log(f"uploading anticogging map for '{name}' ({len(pm)} entries)...")
            r.ac.max_torque = prof["anticogging"]["max_torque"]
            r.write_map(pm)
        r.ac.enabled = True
        r.base_config()
        r.c.vel_ramp_rate = prof.get("ramp_rpm_s", 300.0) / 60
        r.set_abs_frame()
        r.ax.config.watchdog_timeout = WATCHDOG_S
        r.feed()
        r.ax.config.enable_watchdog = True
        self.prof = prof
        self.applied = None
        self.busy = None
        self.log(f"profile '{name}' ready: 0-{prof['max_rpm']:.0f} RPM"
                 + (f"  ({prof['note']})" if prof.get("note") else ""))

    def do_set(self, rpm):
        r = self.rig
        if r is None or self.prof is None:
            self.log("not ready: " + ("not connected" if r is None else "no profile loaded"))
            return
        rpm = max(0.0, min(float(rpm), self.prof["max_rpm"]))
        self.target = rpm
        low = self.prof.get("lowspeed")
        want = "position" if (low and 0 < rpm <= low.get("crossover_rpm", 0)) else "velocity"
        if not r.armed():
            if rpm <= 0:
                return
            if want == "position":
                ok = r.arm_position(low["pos_gain"], low["vel_gain"], low["vel_int"],
                                    self.prof.get("ramp_rpm_s", 300.0))
            else:
                ok = r.arm()
                self.applied = None
            if not ok:
                self.log(f"cannot start: {r.errors()}"); return
            self.mode = want
            self.running = True
            self.log(f"armed ({want} control)")
        elif want != self.mode and rpm > 0:
            if want == "position":
                r.switch_to_position(low["pos_gain"], low["vel_gain"], low["vel_int"])
            else:
                vg, vig = interp_gains(self.prof["gain_schedule"], rpm)
                r.switch_to_velocity(vg, vig)
                self.applied = None
            self.mode = want
            self.log(f"switched to {want} control")
        if self.mode == "position":
            r.cruise(rpm)
        else:
            r.ax.controller.input_vel = rpm / 60

    def do_stop(self):
        self.target = 0.0
        if self.rig is None:
            return
        self.busy = "stopping"
        try:
            self.rig.stop()
        finally:
            self.running = False
            self.mode = "velocity"
            self.busy = None
        self.log("stopped")

    def do_estop(self):
        self.target = 0.0
        self.running = False
        self.mode = "velocity"
        if self.rig is not None:
            self.rig.idle()
        self.log("E-STOP: disarmed, coasting")

    def do_shutdown(self):
        if self.rig is not None:
            self.do_stop()
            self.rig.ax.config.enable_watchdog = False
        self.rig = None


class App:
    def __init__(self, root, profile, drive_cls=None, title="ODrive S1 - speed"):
        self.root = root
        root.title(title)
        self.logq = queue.Queue()
        self.drv = (drive_cls or Drive)(self.logq.put)
        self._shown_target = 0.0
        self.drv.start()
        self.build(profile)
        self.drv.cmd("connect", self.prof_var.get())
        root.after(100, self.tick)
        root.protocol("WM_DELETE_WINDOW", self.close)

    def build(self, profile):
        r = self.root
        pad = dict(padx=8, pady=4)
        top = ttk.Frame(r); top.pack(fill="x", **pad)
        ttk.Label(top, text="Load profile").pack(side="left")
        profs = list_profiles()
        self.prof_var = tk.StringVar(value=profile or (profs[0] if profs else ""))
        cb = self.cb = ttk.Combobox(top, textvariable=self.prof_var, values=profs, state="readonly", width=22)
        cb.pack(side="left", padx=6)
        cb.bind("<<ComboboxSelected>>", lambda e: self.drv.cmd("profile", self.prof_var.get()))
        self.status = ttk.Label(top, text="", width=48); self.status.pack(side="left", padx=8)

        f = ttk.Frame(r); f.pack(fill="x", **pad)
        ttk.Label(f, text="Target RPM", font=("", 12)).pack(side="left")
        self.entry = tk.StringVar(value="0")
        e = ttk.Entry(f, textvariable=self.entry, width=10, font=("monospace", 16))
        e.pack(side="left", padx=6)
        e.bind("<Return>", lambda ev: self.set(self.entry.get()))
        tk.Button(f, text="START / SET", width=11, bg="#2e7d32", fg="white", font=("", 10, "bold"),
                  command=lambda: self.set(self.entry.get())).pack(side="left")
        for d in (-10, -1, -0.1, 0.1, 1, 10):
            tk.Button(f, text=f"{d:+g}", width=4,
                      command=lambda d=d: self.set(self.drv.target + d)).pack(side="left", padx=1)
        tk.Button(f, text="STOP", width=7, command=lambda: self.drv.cmd("stop")).pack(side="left", padx=(12, 2))
        tk.Button(f, text="E-STOP", bg="#c62828", fg="white", width=8, font=("", 10, "bold"),
                  command=lambda: self.drv.cmd("estop")).pack(side="right")

        ttk.Label(r, text="Type a speed and press Enter or START / SET - the motor arms and ramps to it. "
                          "STOP ramps down and disarms.", foreground="#555").pack(anchor="w", padx=8)
        self.scale = tk.Scale(r, from_=0, to=100, orient="horizontal", resolution=1,
                              length=760, showvalue=False)
        self.scale.pack(fill="x", padx=8)
        self.scale.bind("<ButtonRelease-1>", lambda e: self.set(self.scale.get()))

        big = ttk.Frame(r); big.pack(fill="x", **pad)
        self.actual = tk.Label(big, text="---", font=("monospace", 40, "bold"), width=14, anchor="e")
        self.actual.pack(side="left")
        tk.Label(big, text="RPM", font=("", 18)).pack(side="left", anchor="s", pady=10)
        self.lock = tk.Label(big, text="", font=("", 16, "bold"), width=10)
        self.lock.pack(side="right", padx=10)
        self.stats = ttk.Label(r, text="", font=("monospace", 11)); self.stats.pack(**pad)
        self.plot = tk.Canvas(r, width=760, height=180, bg="#111"); self.plot.pack(**pad)
        self.logbox = tk.Text(r, height=5, font=("monospace", 9)); self.logbox.pack(fill="x", **pad)

    def set(self, v):
        try:
            v = float(v)
        except ValueError:
            return
        mx = self.drv.prof["max_rpm"] if self.drv.prof else 0
        v = max(0.0, min(v, mx))
        self.entry.set(f"{v:g}")
        self.scale.set(v)
        self._shown_target = v
        self.drv.cmd("set", v)

    def tick(self):
        while not self.logq.empty():
            self.logbox.insert("end", time.strftime("%H:%M:%S ") + self.logq.get() + "\n")
            self.logbox.see("end")
        d, tel = self.drv, self.drv.tel
        if d.prof:
            self.scale.configure(to=d.prof["max_rpm"])
        if d.prof and d.prof.get("name") and self.prof_var.get() != d.prof["name"]:
            self.prof_var.set(d.prof["name"])           # profile changed elsewhere (e.g. over OSC)
        if d.target != self._shown_target:          # changed elsewhere (e.g. over OSC)
            self._shown_target = d.target
            self.entry.set(f"{d.target:g}")
            self.scale.set(d.target)
        if tel:
            try:
                st = AxisState(tel["state"]).name
            except Exception:
                st = str(tel["state"])
            g = tel.get("gains") or (0, 0)
            ctl = ("POSITION ctl" if tel.get("mode") == "position"
                   else f"velocity ctl {g[0]:.3f}/{g[1]:.2f}")
            self.status.configure(text=f"{d.busy or st}   {tel['vbus']:.1f} V   FET {tel['fet']:.0f} C   "
                                       f"{ctl}"
                                       + (f"   ERR 0x{tel['err']:x}" if tel["err"] else ""))
        self.draw()
        self.root.after(100, self.tick)

    def draw(self):
        tgt = self.drv.target
        st = speed_stats(self.drv.hist, tgt)
        if st is None:
            return
        now, a1, s100, recent = st["now"], st["a1"], st["s100"], st["recent"]
        if a1 is not None:
            self.actual.configure(text=f"{a1:,.3f}", fg="#1b5e20" if st["settled"] else "#555")
        if recent and tgt > 0:
            sd = st["ripple"]
            self.stats.configure(text=f"target {tgt:,.2f}   1 s avg err {st['e1']:+.3f}   "
                                      f"10 s avg err {st['e10']:+.4f}   "
                                      f"100 ms ripple {sd:.3f} RPM ({sd/tgt*100:.2f} %)")
            self.lock.configure(text="LOCKED" if st["locked"] else "settling",
                                fg="#1b5e20" if st["locked"] else "#e65100")
        else:
            self.stats.configure(text="")
            self.lock.configure(text="")
        # plot: 100 ms speed relative to setpoint
        c = self.plot; c.delete("all")
        W, H = 760, 180
        if not s100:
            return
        errs = [s[1] - s[2] for s in s100]
        span = max(0.05, max(abs(e) for e in errs) * 1.1)
        c.create_line(0, H / 2, W, H / 2, fill="#444")
        c.create_text(5, 5, anchor="nw", fill="#aaa",
                      text=f"speed - setpoint (100 ms windows), ±{span:.3f} RPM, last 10 s")
        xy = []
        for (t, _, _), e in zip(s100, errs):
            xy += [W - (now - t) / 10 * W, H / 2 - e / span * (H / 2 - 10)]
        if len(xy) >= 4:
            c.create_line(*xy, fill="#4fc3f7")

    def close(self):
        self.drv.cmd("shutdown")
        t0 = time.time()

        def check():
            if (self.drv.rig is None and self.drv.q.empty()) or time.time() - t0 > 30:
                self.root.destroy()
            else:
                self.root.after(200, check)
        self.root.after(300, check)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--profile", default=None)
    args = ap.parse_args()
    root = tk.Tk()
    App(root, args.profile)
    root.mainloop()
