"""Shared code for the ODrive S1 + M8325s precision speed rig.

Used by s1_calibrate.py (makes load profiles) and s1_speed.py (speed GUI).
A *profile* (profiles/<name>.json) holds what depends on the load:
the anticogging map, the speed-scheduled gains, the low-speed position-control
gains with the crossover speed, and the highest speed reached.

Two control regimes:
  below the crossover  POSITION control following a firmware trapezoidal
                       trajectory (TRAP_TRAJ) cruising at the target speed.
                       Stiff against cogging; uses the clean encoder angle,
                       not the noisy velocity estimate.
  above the crossover  VELOCITY control (VEL_RAMP) with speed-scheduled gains.
                       Position mode is not used here: pos_estimate is
                       float32 and loses resolution after many turns.
The motor/encoder calibration does not depend on the load and is shared.
"""
import json, math, statistics, time
from pathlib import Path

import odrive
from odrive.enums import AxisState, ControlMode, InputMode, MotorType, EncoderId

HERE = Path(__file__).resolve().parent
PROFILE_DIR = HERE / "profiles"

POLE_PAIRS = 20
KV = 100.0                     # RPM/V
KT = 8.27 / KV                 # Nm/A
CURRENT_MAX = 15.0             # A, soft limit (ripple headroom)
DC_MAX = 14.0                  # A from the supply
DC_REGEN = 3.0                 # A back into the supply
FET_PAUSE, FET_LIMIT = 65.0, 80.0
FAR_TURNS = 1000.0             # position-mode cruise target distance (refreshed while running)


def connect(timeout=15):
    o = odrive.find_any(timeout=timeout)
    return Rig(o)


def interp_gains(table, rpm):
    """table: [[rpm, vel_gain, vel_int], ...] sorted. Log-RPM interpolation."""
    rpm = max(abs(rpm), table[0][0])
    if rpm >= table[-1][0]:
        return tuple(table[-1][1:3])
    for (r0, g0, i0), (r1, g1, i1) in zip(table, table[1:]):
        if r0 <= rpm <= r1:
            f = (math.log(rpm) - math.log(r0)) / (math.log(r1) - math.log(r0))
            return g0 + f * (g1 - g0), i0 + f * (i1 - i0)


# ------------------------------------------------------------------ profiles
def profile_path(name):
    return PROFILE_DIR / f"{name}.json"


def list_profiles():
    if not PROFILE_DIR.exists():
        return []
    return sorted(p.stem for p in PROFILE_DIR.glob("*.json"))


def load_profile(name):
    return json.loads(profile_path(name).read_text())


def save_profile(name, prof):
    PROFILE_DIR.mkdir(exist_ok=True)
    profile_path(name).write_text(json.dumps(prof, indent=1))


def map_checksum(vals):
    return round(sum(v * (i % 97 + 1) for i, v in enumerate(vals)), 6)


class Rig:
    def __init__(self, o):
        self.o = o
        self.ax = o.axis0
        self.c = self.ax.controller.config
        self.ac = self.ax.config.anticogging
        self.enc = o.onboard_encoder0
        self.log = print

    # ----------------------------------------------------------- basics
    @property
    def vbus(self):
        return self.o.vbus_voltage

    def theoretical_max_rpm(self):
        return self.vbus * KV

    def fet(self):
        return self.ax.motor.fet_thermistor.temperature

    def feed(self):
        try:
            self.ax.watchdog_feed()
        except Exception:
            pass

    def state(self):
        return self.ax.current_state

    def armed(self):
        return self.ax.current_state == AxisState.CLOSED_LOOP_CONTROL

    def idle(self):
        self.ax.requested_state = AxisState.IDLE
        time.sleep(0.2)

    def errors(self):
        ax = self.ax
        return f"errors 0x{ax.active_errors:x} disarm 0x{ax.disarm_reason:x} result {ax.procedure_result}"

    def set_abs_frame(self):
        """Anticogging needs a position frame that is the same after every boot."""
        self.ax.pos_estimate = self.enc.raw

    def harmonics(self):
        out = {}
        for k in ("harmonic_compensation", "harmonic_compensation_commutation"):
            h = getattr(self.ax.config, k)
            out[k] = [h.sinx_coef, h.cosx_coef, h.sin2x_coef, h.cos2x_coef]
        return out

    # ----------------------------------------------------------- config
    def base_config(self, vel_limit_rpm=None):
        ax, o, c = self.ax, self.o, self.c
        m = ax.config.motor
        m.motor_type = MotorType.PMSM_CURRENT_CONTROL
        m.pole_pairs = POLE_PAIRS
        m.torque_constant = KT
        m.current_soft_max = CURRENT_MAX
        ax.config.load_encoder = EncoderId.ONBOARD_ENCODER0
        ax.config.commutation_encoder = EncoderId.ONBOARD_ENCODER0
        tq = CURRENT_MAX * KT
        ax.config.torque_soft_max = tq
        ax.config.torque_soft_min = -tq
        o.config.dc_max_positive_current = DC_MAX
        o.config.dc_max_negative_current = -DC_REGEN
        vb = self.vbus
        o.config.dc_bus_undervoltage_trip_level = max(10.5, vb * 0.75)
        o.config.dc_bus_overvoltage_trip_level = min(53.0, vb * 1.2)
        c.control_mode = ControlMode.VELOCITY_CONTROL
        c.input_mode = InputMode.VEL_RAMP
        c.vel_limit = (vel_limit_rpm or self.theoretical_max_rpm()) / 60 * 1.15
        c.vel_limit_tolerance = 1.5
        c.vel_ramp_rate = 300 / 60
        c.vel_integrator_limit = tq
        c.circular_setpoint_range = 1.0
        ax.config.enable_watchdog = False

    def run_feedforward(self):
        m = self.ax.config.motor
        m.current_control_bandwidth = 3000.0
        m.ff_pm_flux_linkage = KT / (1.5 * POLE_PAIRS)
        m.bEMF_FF_enable = True
        m.wL_FF_enable = True

    # ----------------------------------------------------------- procedures
    def run_state(self, state, label, timeout, progress=None):
        """Run an axis procedure until IDLE. Returns True on success."""
        self.o.clear_errors()
        self.ax.requested_state = state
        t0 = time.time()
        time.sleep(0.3)
        while self.ax.current_state != AxisState.IDLE:
            el = time.time() - t0
            if progress:
                progress(el)
            if el > timeout:
                self.idle()
                self.log(f"  {label}: TIMEOUT")
                return False
            time.sleep(0.05)
        ok = self.ax.active_errors == 0 and self.ax.procedure_result == 0
        self.log(f"  {label}: {'OK' if ok else 'FAILED'} ({time.time()-t0:.0f}s)"
                 + ("" if ok else "  " + self.errors()))
        return ok

    def arm(self, vg=None, vig=None):
        self.o.clear_errors()
        if vg is not None:
            self.c.vel_gain, self.c.vel_integrator_gain = vg, vig
        self.c.control_mode = ControlMode.VELOCITY_CONTROL
        self.c.input_mode = InputMode.VEL_RAMP
        self.ax.controller.input_vel = 0
        self.ax.requested_state = AxisState.CLOSED_LOOP_CONTROL
        time.sleep(0.3)
        return self.armed()

    def goto(self, rpm, timeout=20):
        """Command a speed and wait until the firmware ramp reaches it."""
        self.ax.controller.input_vel = rpm / 60
        t0 = time.time()
        while abs(self.ax.controller.vel_setpoint * 60 - rpm) > 0.01:
            self.feed()
            if not self.armed() or time.time() - t0 > timeout:
                return False
            time.sleep(0.02)
        return True

    def stop(self, timeout=20):
        """Ramp to zero (in whichever regime is active), then disarm."""
        try:
            if self.armed() and self.c.control_mode == ControlMode.POSITION_CONTROL:
                self.cruise(0)
            else:
                self.ax.controller.input_vel = 0
            t0 = time.time()
            while self.armed() and abs(self.ax.vel_estimate) > 0.05 and time.time() - t0 < timeout:
                self.feed()
                time.sleep(0.05)
        finally:
            self.idle()

    # ----------------------------------------------------------- position regime
    def in_position_mode(self):
        return self.c.control_mode == ControlMode.POSITION_CONTROL

    def set_position_gains(self, pg, vg, vig):
        self.c.pos_gain, self.c.vel_gain, self.c.vel_integrator_gain = pg, vg, vig

    def arm_position(self, pg, vg, vig, accel_rpm_s=300.0):
        """Arm at standstill in position mode, holding the current angle."""
        ax, c = self.ax, self.c
        self.o.clear_errors()
        self.set_position_gains(pg, vg, vig)
        tt = ax.trap_traj.config
        tt.accel_limit = tt.decel_limit = accel_rpm_s / 60
        tt.vel_limit = 1e-3
        c.control_mode = ControlMode.POSITION_CONTROL
        c.input_mode = InputMode.TRAP_TRAJ
        ax.controller.input_pos = ax.pos_estimate
        ax.requested_state = AxisState.CLOSED_LOOP_CONTROL
        time.sleep(0.3)
        return self.armed()

    def cruise(self, rpm):
        """Position mode: cruise forward at rpm (0 = decelerate and hold).

        The firmware re-plans the trajectory from the current setpoint, so
        speed changes are smooth. Call again every so often to keep the
        far-away target ahead (see cruise_refresh_due)."""
        ax = self.ax
        tt = ax.trap_traj.config
        if rpm <= 0:
            v = max(ax.controller.vel_setpoint, 0.0)
            tt.vel_limit = max(v, 1e-3)
            ax.controller.input_pos = ax.controller.pos_setpoint + v * v / (2 * tt.decel_limit)
        else:
            tt.vel_limit = rpm / 60
            ax.controller.input_pos = ax.controller.pos_setpoint + FAR_TURNS

    def cruise_refresh_due(self):
        return self.ax.controller.input_pos - self.ax.controller.pos_setpoint < FAR_TURNS / 2

    def goto_position_speed(self, rpm, timeout=30):
        self.cruise(rpm)
        t0 = time.time()
        while abs(self.ax.controller.vel_setpoint * 60 - rpm) > 0.005:
            self.feed()
            if not self.armed() or time.time() - t0 > timeout:
                return False
            time.sleep(0.02)
        return True

    def switch_to_position(self, pg, vg, vig):
        """While running in velocity mode: hand over to position mode at the
        current speed without a jump (setpoint := estimate, speed kept)."""
        ax, c = self.ax, self.c
        v = ax.controller.vel_setpoint
        tt = ax.trap_traj.config
        tt.accel_limit = tt.decel_limit = max(c.vel_ramp_rate, 1.0)
        ax.controller.input_vel = v
        c.input_mode = InputMode.PASSTHROUGH
        ax.controller.input_pos = ax.pos_estimate
        self.set_position_gains(pg, vg, vig)
        c.control_mode = ControlMode.POSITION_CONTROL
        c.input_mode = InputMode.TRAP_TRAJ
        tt.vel_limit = max(v, 1e-3)
        ax.controller.input_pos = ax.controller.pos_setpoint + FAR_TURNS

    def switch_to_velocity(self, vg, vig):
        """While running in position mode: hand over to velocity mode at the
        current speed (the VEL_RAMP starts from the present setpoint)."""
        ax, c = self.ax, self.c
        ax.controller.input_vel = ax.controller.vel_setpoint
        c.vel_gain, c.vel_integrator_gain = vg, vig
        c.control_mode = ControlMode.VELOCITY_CONTROL
        c.input_mode = InputMode.VEL_RAMP

    # ----------------------------------------------------------- measurement
    def measure(self, rpm, secs):
        """Real speed from the raw encoder angle, unwrapped in float64.

        Returns dict or None if the axis disarmed. pos_estimate is float32 and
        loses resolution after many turns, so it is not used here.
        """
        enc, ax = self.enc, self.ax
        ts, ang, cur, mod, vel = [], [], [], [], []
        last = None
        acc = 0.0
        t0 = time.time()
        i = 0
        while time.time() - t0 < secs:
            r = enc.raw
            t = time.time()
            if last is not None:
                d = r - last
                d += round(rpm / 60 * (t - ts[-1]) - d)   # predicted step resolves wraps
                acc += d
            last = r
            ts.append(t)
            ang.append(acc)
            i += 1
            if i % 4 == 0:
                vel.append(ax.vel_estimate * 60)
            if i % 25 == 0:
                self.feed()
                if not self.armed():
                    return None
                f = ax.motor.foc
                cur.append(math.hypot(f.Id_measured, f.Iq_measured))
                mod.append(math.sqrt(max(f.mod_magn_sqr, 0.0)))
        dt = ts[-1] - ts[0]
        mean = (ang[-1] - ang[0]) / dt * 60

        def window(w):
            out, j = [], 0
            for k in range(len(ts)):
                while ts[j] < ts[k] - w:
                    j += 1
                if ts[k] - ts[j] > 0.9 * w:
                    out.append((ang[k] - ang[j]) / (ts[k] - ts[j]) * 60)
            return out
        s100 = window(0.1)
        s20 = window(0.02)
        s250 = window(0.25) or s100
        # vel_estimate is timed inside the drive, so USB timing jitter does
        # not reach it; its mean says whether the speed is really held.
        vmean = statistics.fmean(vel)
        return dict(mean=mean, err=mean - rpm, vel_mean=vmean, vel_err=vmean - rpm,
                    vel_std=statistics.pstdev(vel), std100=statistics.pstdev(s100),
                    pp100=max(s100) - min(s100), std20=statistics.pstdev(s20),
                    std250=statistics.pstdev(s250), min250=min(s250), max250=max(s250),
                    cur=statistics.fmean(cur) if cur else 0.0,
                    mod=max(mod) if mod else 0.0, hz=len(ts) / dt, fet=self.fet())

    def cool_down(self, below=50.0):
        if self.fet() <= FET_PAUSE:
            return
        self.log(f"  FET {self.fet():.0f} C - cooling (motor idle) until {below:.0f} C...")
        self.stop()
        while self.fet() > below:
            time.sleep(2)

    # ----------------------------------------------------------- anticogging map
    def map_size(self):
        """Firmware map length: entries past the end read back as 0."""
        for n in (1024, 2048, 4096, 8192):
            try:
                tail = [self.ac.get_map(i) for i in range(n, min(n + 64, 8192))]
            except Exception:
                return n
            if not tail or all(v == 0 for v in tail):
                return n
        return 8192

    def read_map(self, n=None):
        n = n or self.map_size()
        return [self.ac.get_map(i) for i in range(n)]

    def write_map(self, vals):
        for i, v in enumerate(vals):
            self.ac.set_map(i, v)

    def refine_map(self, pos_gains, rpm=2.0, turns=1.15, log=print):
        """One pass of crawl-speed anticogging learning (writes the map to RAM).

        Crawls forward and back in position control. At each map angle the
        torque the drive had to produce, averaged over both directions
        (friction cancels), is the cogging torque to cancel; it becomes the
        new map. Measured 2026-12-15: halves 1 RPM ripple, converges in one pass.
        Map index = fractional pos_estimate x map size; map units = torque in
        the position direction = -Iq_setpoint x Kt (verified: corr 0.97, no shift).
        Returns rms of the change in Nm.
        """
        ax = self.ax
        n = self.map_size()
        cur = self.read_map(n)

        def sweep(direction):
            self.arm_position(*pos_gains, 30.0)
            tt = ax.trap_traj.config
            tt.vel_limit = rpm / 60
            ax.controller.input_pos = ax.controller.pos_setpoint + direction * (turns + 0.2)
            time.sleep(2.0)
            acc, cnt = [0.0] * n, [0] * n
            t0 = time.time()
            while time.time() - t0 < turns * 60 / rpm:
                p = ax.pos_estimate
                iq = ax.motor.foc.Iq_setpoint
                i = int((p % 1.0) * n) % n
                acc[i] += -iq * KT
                cnt[i] += 1
                if not self.armed():
                    raise RuntimeError("disarmed during map learning: " + self.errors())
            self.idle()
            return [acc[i] / cnt[i] if cnt[i] else None for i in range(n)]

        f, r = sweep(+1), sweep(-1)
        need = [(x + y) / 2 if x is not None and y is not None else cur[i]
                for i, (x, y) in enumerate(zip(f, r))]
        mu = sum(need) / n
        need = [x - mu for x in need]
        new = [0.25 * need[i - 1] + 0.5 * need[i] + 0.25 * need[(i + 1) % n] for i in range(n)]
        self.write_map(new)
        change = statistics.pstdev([a - b for a, b in zip(new, cur)])
        log(f"  map refined: change rms {change*1e3:.1f} mNm, new map rms {statistics.pstdev(new)*1e3:.1f} mNm")
        return change
