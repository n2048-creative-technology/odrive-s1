#!/usr/bin/env python3
"""Automated calibration for the ODrive S1 + M8325s precision speed rig.

Makes a load profile (profiles/<name>.json) and saves it to the drive's flash.

    .venv/bin/python s1_calibrate.py --profile bare_shaft
    .venv/bin/python s1_calibrate.py --profile flywheel --max-rpm 1500
    .venv/bin/python s1_calibrate.py --profile flywheel --full    # also redo motor/encoder cal

Steps
  1. motor + encoder calibration    only on first run, or with --full. Shared by all profiles.
  2. stiffness search               velocity gains for the anticogging run (30 RPM)
  3. anticogging calibration        ~6+ min, both directions, with the load attached
  4. low-speed position tuning      stiffest stable position-control gains (at 1 RPM),
                                    then crawl-speed map refinement (2 RPM, both directions)
  5. low-speed sweep                0.5 .. 30 RPM: position vs velocity control at each
                                    speed -> crossover speed between the two regimes
  6. velocity sweep                 50 RPM .. top speed, best gains at each speed
  7. save                           profile file + drive flash, reboot, verify

An itemised time estimate is printed before anything moves.
"""
import argparse, datetime, math, statistics, sys, time

from s1_common import (connect, save_profile, interp_gains, map_checksum,
                       AxisState, ControlMode, InputMode, FET_LIMIT)

CAL_RETRIES = 6
LOW_SPEEDS = [0.5, 1, 2, 3, 5, 7, 10, 15, 20, 30]
HIGH_SPEEDS = [50, 75, 100, 150, 200, 300, 500, 750, 1000, 1250, 1500, 1750, 2000, 2250]
POS_GRID = [(pg, vg) for pg in (50, 100, 200, 300, 450) for vg in (0.15, 0.3, 0.45)]
POS_TUNE_RPM = 1.0
POS_BACKOFF = 0.75          # stability margin on the best position gain
VEL_RAMP_RPM_S = 500.0
POS_ACCEL_RPM_S = 30.0      # gentle trajectory accel for low-speed tests


def low_secs(rpm, base):
    """Measure at least two cogging periods (36 per rev), at most 8 s."""
    return max(base, min(8.0, 2 * 60.0 / rpm / 36))


def estimate(a, need_full, coarse, low, high):
    """Seconds per step, mirroring the loops below."""
    t = {}
    t["1 motor + encoder"] = 75 if need_full else 0
    t["2 stiffness search"] = 4 * (a.secs + 2.0) + 3
    t["3 anticogging"] = 2 * (coarse + a.ac_fine + 1) + 15
    s = low_secs(POS_TUNE_RPM, a.secs)
    t["4 position tuning"] = len(POS_GRID) * (1.5 + 0.3 + s) + 5
    t["4b map refinement"] = a.refine_passes * (2 * (2.5 + 1.15 * 30) + 6)
    t["5 low-speed sweep"] = sum((1.5 + low_secs(r, a.secs)) + 3 * (1.2 + low_secs(r, a.secs)) + 1.0
                                 for r in low) + 10
    prev = low[-1] if low else 0
    tot = 0.0
    for r in high:
        tot += (r - prev) / VEL_RAMP_RPM_S + 6 * (1.2 + a.secs) + 0.5
        prev = r
    t["6 velocity sweep"] = tot + prev / VEL_RAMP_RPM_S + 3
    t["7 save + verify"] = 0 if a.no_save else 20
    return t


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--profile", required=True, help="name for this load, e.g. bare_shaft")
    p.add_argument("--note", default="", help="free text describing the load")
    p.add_argument("--max-rpm", type=float, default=None, help="cap for the sweep (default: 95%% of vbus x KV)")
    p.add_argument("--min-rpm", type=float, default=0.5, help="lowest speed to calibrate (default 0.5)")
    p.add_argument("--full", action="store_true", help="redo motor + encoder calibration")
    p.add_argument("--ac-max-torque", type=float, default=0.3, help="Nm; raise for loads with strong position-dependent torque")
    p.add_argument("--ac-fine", type=float, default=120.0, help="anticogging fine-tuning seconds per direction")
    p.add_argument("--ac-start", type=float, default=0.5, help="anticogging start speed, turns/s")
    p.add_argument("--ac-end", type=float, default=0.1, help="anticogging end speed, turns/s")
    p.add_argument("--refine-passes", type=int, default=1,
                   help="crawl-speed anticogging map refinement passes (0 = skip; 1 is usually enough)")
    p.add_argument("--secs", type=float, default=3.0, help="measurement time per point (low speeds use longer)")
    p.add_argument("--no-save", action="store_true", help="write the profile file but do not save to the drive")
    p.add_argument("--yes", action="store_true", help="do not ask before spinning")
    a = p.parse_args()

    rig = connect()
    o, ax, c, ac = rig.o, rig.ax, rig.c, rig.ac
    vmax = rig.theoretical_max_rpm()
    cap = min(a.max_rpm or vmax * 0.95, vmax * 0.95)
    low = [s for s in LOW_SPEEDS if a.min_rpm <= s <= cap]
    high = [s for s in HIGH_SPEEDS if s <= cap]
    if high and high[-1] < cap * 0.98 and cap - high[-1] > 50:
        high.append(round(cap))
    harm = rig.harmonics()["harmonic_compensation"]
    need_full = a.full or all(v == 0 for v in harm)

    print(f"ODrive {o.serial_number:X}  fw {o.fw_version_major}.{o.fw_version_minor}.{o.fw_version_revision}  "
          f"vbus {rig.vbus:.1f} V  theoretical max {vmax:.0f} RPM  FET {rig.fet():.0f} C")
    print(f"profile '{a.profile}'")
    print(f"  low speeds  {low} RPM (position vs velocity control)")
    print(f"  high speeds {high} RPM (velocity control; stops where the supply runs out)")

    est = estimate(a, need_full, ac.calib_coarse_tuning_duration, low, high)
    total = sum(est.values())
    print("\nEstimated time:")
    for k, v in est.items():
        if v:
            print(f"  {k:<22} {v/60:5.1f} min")
    print(f"  {'TOTAL':<22} {total/60:5.1f} min   (+ cooling pauses if the drive passes 65 C; "
          "the high sweep may end early at the voltage ceiling)")

    if not a.yes:
        print("\nThe shaft will turn in BOTH directions and up to "
              f"{(high or low)[-1]:.0f} RPM. Attach the load exactly as it will be used.\n"
              "Do NOT touch the shaft until it says Done - every push is learned as cogging.\n"
              "Ctrl+C aborts safely (drive goes idle, nothing is saved).")
        if input("Type 'go' to start: ").strip().lower() != "go":
            return 1

    rig.idle()
    rig.base_config(vel_limit_rpm=vmax)
    t_start = time.time()
    t_step = [time.time()]

    def step(title):
        now = time.time()
        print(f"\n{title}   (elapsed {(now - t_start)/60:.1f} of ~{total/60:.0f} min)", flush=True)
        t_step[0] = now

    try:
        # ------------------------------------------------ 1. motor + encoder
        if need_full:
            step("[1/7] motor + encoder calibration")
            ax.config.motor.current_control_bandwidth = 1000.0
            ax.config.motor.calibration_current = 5.0
            ax.config.motor.resistance_calib_max_voltage = 2.0
            for i in range(CAL_RETRIES):
                if rig.run_state(AxisState.FULL_CALIBRATION_SEQUENCE, f"motor+offset #{i+1}", 60):
                    break
            else:
                print("motor calibration failed every attempt"); return 1
            for st, lbl in ((AxisState.HARMONIC_CALIBRATION, "encoder harmonics"),
                            (AxisState.HARMONIC_CALIBRATION_COMMUTATION, "commutation harmonics"),
                            (AxisState.ENCODER_OFFSET_CALIBRATION, "encoder offset (redo)")):
                if not rig.run_state(st, lbl, 60):
                    return 1
            m = ax.config.motor
            print(f"  R {m.phase_resistance*1e3:.2f} mOhm  L {m.phase_inductance*1e6:.2f} uH")
        else:
            step("[1/7] motor + encoder calibration: already done, shared by all profiles (--full to redo)")
        rig.run_feedforward()
        rig.set_abs_frame()

        # ------------------------------------------------ 2. stiffness search
        step("[2/7] stiffness search (30 RPM, velocity control, anticogging off)")
        ac.enabled = False
        best = None
        if not rig.arm(0.15, 1.5):
            print("cannot arm: " + rig.errors()); return 1
        for vg in (0.075, 0.15, 0.3, 0.6):
            if not rig.armed():
                rig.arm()
            c.vel_gain, c.vel_integrator_gain = vg, vg * 10
            if not rig.goto(30):
                print(f"  vel_gain {vg}: lost closed loop ({rig.errors()})"); continue
            time.sleep(1.0)
            r = rig.measure(30, a.secs)
            if r is None:
                print(f"  vel_gain {vg}: DISARMED"); continue
            print(f"  vel_gain {vg:.3f}: 100ms-speed std {r['std100']:.3f} RPM  |I| {r['cur']:.2f} A")
            if best is None or r["std100"] < best[1]:
                best = (vg, r["std100"])
        rig.stop()
        if best is None:
            print("no stable gain found"); return 1
        ac_gain = best[0]
        print(f"  -> {ac_gain} / {ac_gain*10}")

        # ------------------------------------------------ 3. anticogging
        step(f"[3/7] anticogging calibration (~{est['3 anticogging']/60:.0f} min, both directions)")
        ac.max_torque = a.ac_max_torque
        ac.calib_start_vel = a.ac_start
        ac.calib_end_vel = a.ac_end
        ac.calib_fine_tuning_duration = a.ac_fine
        ac.calib_bidirectional = True
        c.control_mode = ControlMode.VELOCITY_CONTROL
        c.input_mode = InputMode.PASSTHROUGH
        c.vel_gain, c.vel_integrator_gain = ac_gain, ac_gain * 10
        rig.set_abs_frame()
        last = [0]

        def prog(el):
            if el - last[0] >= 30:
                last[0] = el
                print(f"    {el:4.0f}s  {ax.vel_estimate*60:7.2f} RPM  FET {rig.fet():.0f} C", flush=True)
        if not rig.run_state(AxisState.ANTICOGGING_CALIBRATION, "anticogging", 3600, prog):
            return 1
        c.input_mode = InputMode.VEL_RAMP
        n = rig.map_size()
        vals = rig.read_map(n)
        rms = statistics.pstdev(vals)
        peak = max(map(abs, vals))
        sat = sum(1 for v in vals if abs(v) >= ac.max_torque * 0.98)
        print(f"  map: {n} entries, rms {rms*1e3:.1f} mNm, peak {peak*1e3:.1f} mNm, at limit {sat}")
        if sat > n * 0.02:
            print(f"  ! {sat} entries hit max_torque - rerun with --ac-max-torque {a.ac_max_torque*2:g}")
        ac.enabled = True

        def keep(r):
            return {k: r[k] for k in ("mean", "err", "vel_err", "vel_std", "std100", "std250",
                                      "min250", "max250", "pp100", "std20", "cur", "mod", "fet")}

        # ------------------------------------------------ 4. position tuning
        lowspeed = None
        if low:
            step(f"[4/7] low-speed position tuning ({POS_TUNE_RPM:g} RPM, {len(POS_GRID)} settings)")
            s = low_secs(POS_TUNE_RPM, a.secs)
            rows = []
            if not rig.arm_position(*POS_GRID[0], POS_GRID[0][1] * 5, POS_ACCEL_RPM_S):
                print("cannot arm in position mode: " + rig.errors()); return 1
            rig.goto_position_speed(POS_TUNE_RPM)
            for pg, vg in POS_GRID:
                if not rig.armed():
                    rig.arm_position(pg, vg, vg * 5, POS_ACCEL_RPM_S)
                    rig.goto_position_speed(POS_TUNE_RPM)
                rig.set_position_gains(pg, vg, vg * 5)
                time.sleep(1.5)
                r = rig.measure(POS_TUNE_RPM, s)
                if r is None:
                    print(f"  pos {pg:>3} / vel {vg:.2f}: DISARMED ({rig.errors()}) - unstable")
                    continue
                r.update(pg=pg, vg=vg)
                rows.append(r)
                flag = "  (unstable)" if r["min250"] < 0 else ""
                print(f"  pos {pg:>3} / vel {vg:.2f}: speed {r['min250']:6.3f} .. {r['max250']:6.3f} RPM  "
                      f"std {r['std250']:.3f}{flag}", flush=True)
            # hand back a calm setting before stopping
            rig.set_position_gains(POS_GRID[0][0], POS_GRID[0][1], POS_GRID[0][1] * 5)
            rig.stop()
            ok = [r for r in rows if r["min250"] >= 0]
            if ok:
                b = min(ok, key=lambda r: r["std250"])
                pg = b["pg"] * POS_BACKOFF
                lowspeed = dict(pos_gain=pg, vel_gain=b["vg"], vel_int=b["vg"] * 5,
                                tuned_at_rpm=POS_TUNE_RPM, best=keep(b))
                print(f"  -> best pos {b['pg']} / vel {b['vg']}; using pos {pg:g} "
                      f"({POS_BACKOFF:.0%} for stability margin)")
            else:
                print("  ! no stable position setting found - low speeds will use velocity control")
            if lowspeed and a.refine_passes > 0:
                g = (lowspeed["pos_gain"], lowspeed["vel_gain"], lowspeed["vel_int"])
                for k in range(a.refine_passes):
                    print(f"  map refinement pass {k+1}/{a.refine_passes} (2 RPM, ~1.2 turns each way)", flush=True)
                    rig.refine_map(g)
                vals = rig.read_map(n)
                rms, peak = statistics.pstdev(vals), max(map(abs, vals))

        # ------------------------------------------------ 5. low-speed sweep
        table, stats, reached = [], {}, 0
        g_prev, r_prev = ac_gain, ac_gain * 10
        crossover = 0.0
        if low:
            step(f"[5/7] low-speed sweep {low} RPM: position vs velocity control")
            pos_res = {}
            if lowspeed:
                rig.arm_position(lowspeed["pos_gain"], lowspeed["vel_gain"], lowspeed["vel_int"], POS_ACCEL_RPM_S)
                for rpm in low:
                    if not rig.armed():
                        rig.arm_position(lowspeed["pos_gain"], lowspeed["vel_gain"], lowspeed["vel_int"],
                                         POS_ACCEL_RPM_S)
                    rig.goto_position_speed(rpm)
                    time.sleep(1.5)
                    r = rig.measure(rpm, low_secs(rpm, a.secs))
                    pos_res[rpm] = r
                rig.stop()
            if not rig.arm(g_prev, r_prev):
                print("cannot arm: " + rig.errors()); return 1
            c.vel_ramp_rate = 60 / 60
            for rpm in low:
                rig.goto(rpm, timeout=30)
                vrows = []
                for k in (0.5, 1.0, 2.0):
                    if not rig.armed():
                        rig.arm(g_prev, r_prev); rig.goto(rpm, timeout=30)
                    vg, vig = g_prev * k, g_prev * k * 10
                    c.vel_gain, c.vel_integrator_gain = vg, vig
                    time.sleep(1.2)
                    r = rig.measure(rpm, low_secs(rpm, a.secs))
                    if r:
                        r.update(vg=vg, vig=vig)
                        vrows.append(r)
                vb = min(vrows, key=lambda r: r["std250"]) if vrows else None
                pb = pos_res.get(rpm)
                if vb:
                    table.append([rpm, vb["vg"], vb["vig"]])
                    stats[str(rpm)] = keep(vb)
                    g_prev, r_prev = vb["vg"], vb["vig"]
                pos_wins = pb is not None and (vb is None or pb["std250"] < vb["std250"])
                if pos_wins and crossover == (low[low.index(rpm) - 1] if low.index(rpm) else 0.0):
                    crossover = rpm           # contiguous from the bottom
                if pb:
                    stats[f"pos_{rpm}"] = keep(pb)
                fmt = lambda r: (f"{r['min250']:7.3f} .. {r['max250']:7.3f} (std {r['std250']:.3f})"
                                 if r else "      -")
                print(f"  {rpm:5g} RPM   position {fmt(pb)}   velocity {fmt(vb)}   "
                      f"-> {'POSITION' if pos_wins else 'velocity'}", flush=True)
            if lowspeed:
                lowspeed["crossover_rpm"] = crossover
                print(f"  -> position control up to {crossover:g} RPM, velocity control above")
            c.vel_ramp_rate = VEL_RAMP_RPM_S / 60

        # ------------------------------------------------ 6. velocity sweep
        step(f"[6/7] velocity sweep {high} RPM")
        if not rig.armed() and not rig.arm(g_prev, r_prev):
            print("cannot arm: " + rig.errors()); return 1
        c.vel_ramp_rate = VEL_RAMP_RPM_S / 60
        reached = low[-1] if low else 0
        for rpm in high:
            rig.cool_down()
            if not rig.armed():
                rig.arm(g_prev, r_prev)
            c.vel_gain, c.vel_integrator_gain = g_prev, r_prev
            if not rig.goto(rpm, timeout=30):
                print(f"  {rpm} RPM not reachable ({rig.errors()}) - stopping sweep here")
                break
            rows = []
            for vg, vig in [(g_prev * k, g_prev * k * r) for k in (0.5, 1.0, 2.0) for r in (5.0, 10.0)]:
                if not rig.armed():
                    rig.arm(g_prev, r_prev); rig.goto(rpm, timeout=30)
                c.vel_gain, c.vel_integrator_gain = vg, vig
                time.sleep(1.2)
                r = rig.measure(rpm, a.secs)
                if r is None:
                    print(f"    {vg:.4f}/{vig:.3f}: DISARMED ({rig.errors()})")
                    continue
                r.update(vg=vg, vig=vig)
                rows.append(r)
                if r["fet"] > FET_LIMIT:
                    raise RuntimeError(f"FET {r['fet']:.0f} C over limit")
            if not rows:
                print(f"  {rpm} RPM: every gain disarmed - stopping sweep here")
                break
            # Below ~300 RPM the host-timed speed resolves real ripple; above it
            # USB timing jitter dominates, so rank by the drive-timed estimate.
            key = "std100" if rpm < 300 else "vel_std"
            bstd = min(r[key] for r in rows)
            b = min([r for r in rows if r[key] <= bstd * 1.10 + 0.005], key=lambda r: r["cur"])
            if abs(b["vel_err"]) > max(0.5, rpm * 0.005):
                top = b["vel_mean"]
                print(f"  {rpm} RPM: only reaches {top:.0f} RPM (modulation {b['mod']:.2f}) - "
                      "out of voltage headroom")
                safe = math.floor(top * 0.96 / 10) * 10
                if table and safe > table[-1][0]:
                    c.vel_gain, c.vel_integrator_gain = g_prev, r_prev
                    rig.goto(safe, timeout=30)
                    time.sleep(1.2)
                    v = rig.measure(safe, a.secs)
                    if v and abs(v["vel_err"]) <= max(0.5, safe * 0.005):
                        table.append([safe, g_prev, r_prev])
                        stats[str(safe)] = keep(v)
                        reached = safe
                        print(f"  {safe:6.0f} RPM: holds (avg err {v['vel_err']:+.3f}) - this is the top speed")
                break
            table.append([rpm, b["vg"], b["vig"]])
            stats[str(rpm)] = keep(b)
            reached = rpm
            g_prev, r_prev = b["vg"], b["vig"]
            print(f"  {rpm:6.0f} RPM: gains {b['vg']:.4f}/{b['vig']:.3f}  avg err {b['vel_err']:+.3f}  "
                  f"ripple {b[key]:.3f} RPM  |I| {b['cur']:.2f} A  mod {b['mod']:.2f}  "
                  f"FET {b['fet']:.0f} C", flush=True)
        rig.stop()
        if not table:
            print("sweep produced nothing"); return 1

        # ------------------------------------------------ 7. save
        step("[7/7] saving")
        prof = dict(
            name=a.profile, note=a.note,
            created=datetime.datetime.now().isoformat(timespec="seconds"),
            serial=f"{o.serial_number:X}", vbus=rig.vbus,
            max_rpm=reached, gain_schedule=table, ramp_rpm_s=300.0,
            lowspeed=lowspeed, stats=stats, harmonics=rig.harmonics(),
            anticogging=dict(max_torque=ac.max_torque, map=vals, checksum=map_checksum(vals),
                             rms=rms, peak=peak,
                             refined=dict(rpm=2.0, passes=a.refine_passes) if (lowspeed and a.refine_passes) else None),
        )
        save_profile(a.profile, prof)
        print(f"  wrote profiles/{a.profile}.json")
        ok_map = ok_arm = True
        if a.no_save:
            print("  --no-save: drive flash untouched")
        else:
            rig.base_config(vel_limit_rpm=vmax)
            c.vel_gain, c.vel_integrator_gain = interp_gains(table, 0)
            ac.enabled = True
            try:
                o.save_configuration()
            except Exception:
                pass
            print("  drive rebooting...")
            time.sleep(5)
            rig = connect(timeout=20)
            ok_map = map_checksum(rig.read_map(len(vals))) == prof["anticogging"]["checksum"]
            rig.set_abs_frame()
            ok_arm = rig.arm()
            rig.idle()
            print(f"  verified after reboot: map {'OK' if ok_map else 'MISMATCH'}, "
                  f"anticogging {'on' if rig.ac.enabled else 'OFF'}, arms {'OK' if ok_arm else 'FAILED'}")
        took = time.time() - t_start
        print(f"\nDone in {took/60:.1f} min (estimate was {total/60:.1f}). Profile '{a.profile}': "
              f"0-{reached:g} RPM"
              + (f", position control up to {lowspeed['crossover_rpm']:g} RPM" if lowspeed else "")
              + ".\nRun:  .venv/bin/python s1_speed.py --profile " + a.profile)
        return 0 if ok_map and ok_arm else 1
    except KeyboardInterrupt:
        print("\naborted - drive going idle, nothing saved")
        return 1
    finally:
        try:
            rig.stop()
        except Exception:
            pass


if __name__ == "__main__":
    sys.exit(main())
