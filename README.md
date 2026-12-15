# ODrive S1 + M8325s — precision speed control

Precise, repeatable RPM from an **ODrive S1** (fw 0.6.12) driving an **M8325s 100KV** motor
on a **24 V** supply, with anticogging so it runs smoothly down to 10 RPM.

There is one tool per job:

| file | what it does |
|---|---|
| `s1_calibrate.py` | calibrates the drive **for one load**, writes `profiles/<name>.json`, saves to the drive |
| `s1_speed.py` | speed control only: pick a load profile, type an RPM |
| `s1_osc.py` | the same speed control, plus OSC: command the motor from TouchDesigner, Pure Data, Max… (see [OSC control](#osc-control)) |
| `s1_osc_test.pd` | minimal Pure Data patch to test `s1_osc.py` |
| `s1_common.py` | shared code used by both (not run directly) |
| `INSTALL.md` | installation on Linux, Windows and macOS |
| `requirements.txt` | Python dependency (`odrive` 0.6.11) |
| `profiles/` | one JSON per load (see [Profiles](#profiles)), created by `s1_calibrate.py` |

> **Status (2026-12-15):** the measurements below were taken on the motor with test scripts.
> The low-speed position-control steps of `s1_calibrate.py` and the `s1_speed.py` regime switch
> have **not yet been run on the motor**. Watch the first calibration run closely.

---

## Setup

See **[INSTALL.md](INSTALL.md)** for installation on Linux, Windows and macOS, including the
ODrive-specific USB setup for each (udev rules on Linux, no driver on Windows unless an old Zadig
driver is present, nothing on macOS).

Short version (Linux / macOS):

```bash
git clone https://github.com/n2048-creative-technology/odrive-s1.git && cd odrive-s1
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt
.venv/bin/python s1_speed.py --profile no-load
```

The commands in this document use `.venv/bin/python`; on **Windows** use `.venv\Scripts\python`.

Only **one program** can talk to the drive at a time. Close `s1_speed.py` before calibrating,
and close the ODrive web GUI or `odrivetool` before using either tool.

---

## Profiles

Some calibration belongs to the motor and some belongs to the load:

| part | depends on the load? | where it lives |
|---|---|---|
| motor R/L, encoder offset, encoder harmonics | **no**: motor + encoder only | drive flash, done once |
| anticogging map (torque correction for each shaft angle) | **yes**, if the load has position-dependent torque (gears, cams, couplings, unbalance) | profile |
| speed-loop gains for each speed | **yes**: mostly the load's inertia and friction | profile |
| top speed | slightly (friction, voltage headroom) | profile |

So there is **one profile per load**, and all profiles share one motor/encoder calibration.
`s1_speed.py` uploads the selected profile's anticogging map to the drive when needed.

Profiles in the repository (made on drive `3970344B3331`, 24 V):

| profile | what it is |
|---|---|
| `no-load` | **bare shaft, full calibration** (2026-12-15) with crawl-speed map refinement. Position control up to 10 RPM, velocity control to 1750 RPM. Use this one. |
| `drive_initial` | earlier stopgap built from the first calibration and gain sweep, velocity control only. Superseded by `no-load`; kept for reference. |

A profile belongs to one drive and one load. On a different drive or with a different load,
run `s1_calibrate.py` to make a new one: the GUI warns when a profile was made on another drive.

---

## Calibrating a load

### Before you start

1. **Mount the load exactly as it will run**: same coupling, alignment, belt/gear tension.
   The calibration learns this exact setup, so a map made with a loose coupling won't fit a tight one.
2. **Make sure it can spin freely** in **both directions** and up to ~1700 RPM for ~15 minutes.
   Keep hands and cables clear.
3. **Close `s1_speed.py`.**
4. **Let the drive cool** below ~50 °C if it has been running (the script prints the temperature).

### Run it

```bash
.venv/bin/python s1_calibrate.py --profile flywheel --note "2 kg flywheel, jaw coupling"
```

- `--profile` is the name you pick in the speed GUI. Use a new name for each load.
- `--note` is optional, a reminder of what the load was.

It prints the drive, the supply voltage, the speeds it will test and an **itemised time estimate**
(about 18–19 minutes with the defaults, 20 with `--full`), then asks you to type **`go`**.
Each step header shows the time elapsed so far against the estimate.

### What happens (≈ 19 min, unattended)

| step | time | what you'll see |
|---|---|---|
| 1. Motor + encoder | ~1 min | **First run only** (or `--full`). The motor beeps, turns a little, briefly spins at ~480 RPM. |
| 2. Stiffness search | ~30 s | Spins at 30 RPM with four stiffness settings, picks the steadiest for this load's inertia. |
| 3. Anticogging | ~6 min | Slow rotation that gradually slows down, then the same in reverse. Prints the speed every 30 s. **The shaft must never stop.** |
| 4. Position tuning | ~1.5 min | Crawls at 1 RPM trying 15 position-control stiffness settings. Some are *meant* to buzz or shake: that is how the stability limit is found. It then backs off 25 % for margin. |
| 4b. Map refinement | ~1.3 min | Crawls at 2 RPM, a little over one turn forward and one back, recording the torque needed at every angle, and makes that the anticogging map. Fixes what the step-3 map (learned at 6–30 RPM) gets wrong at crawling speed. |
| 5. Low-speed sweep | ~3.5 min | 0.5, 1, 2, 3, 5, 7, 10, 15, 20, 30 RPM, each with position control and with velocity control, and prints the winner. The **crossover** is the highest speed up to which position control wins. |
| 6. Velocity sweep | ~4–5 min | 50, 75, 100, 150, 200, 300, 500, 750, 1000, 1250, 1500, 1750 … RPM, six gain sets at each; stops at the voltage ceiling. |
| 7. Save | ~20 s | Writes `profiles/<name>.json`, saves to the drive, reboots it, checks everything survived. |

It ends with `Done in X min (estimate was Y)` and the profile's speed range and crossover.

**Do not touch the shaft until it says Done.** Moving it during step 1 makes the calibration fail
(red LED). During step 3, any push is learned as cogging and spoils the map even if the run
completes. To abort, press **Ctrl+C**: the drive goes idle and nothing is saved.

### Warnings to act on

| if you see | it means | rerun with |
|---|---|---|
| `entries hit max_torque` | the load's torque ripple is bigger than the correction can cover | `--ac-max-torque 0.6` |
| step-3 speed printouts near **0 RPM** | the load stuck during anticogging, so the map is unreliable | `--ac-start 0.8 --ac-end 0.2` |
| `out of voltage headroom` | normal: that's where the 24 V supply runs out | nothing; the profile stops at that speed |
| `FET ... cooling` | the drive got hot; it pauses at standstill | nothing; it continues by itself |
| `motor calibration failed every attempt` | wiring, supply or encoder problem | check connections, then `--full` |

### Options

| option | effect |
|---|---|
| `--max-rpm 1000` | only test up to this speed (the GUI is then capped there too) |
| `--min-rpm 2` | skip the speeds below this one in the low-speed sweep (default 0.5) |
| `--ac-fine 240` | finer anticogging map, about 4 more minutes |
| `--ac-max-torque N` | anticogging correction limit in Nm (default 0.3) |
| `--ac-start V` / `--ac-end V` | anticogging start/end speed in turns/s (default 0.5 / 0.1) |
| `--refine-passes N` | crawl-speed map refinement passes (default 1; 0 skips; a 2nd pass measured no further gain) |
| `--secs N` | measurement time per point (default 3 s; the lowest speeds automatically use longer, up to 8 s, to cover two cogging periods) |
| `--no-save` | create the profile file but leave the drive's saved settings alone |
| `--full` | redo motor + encoder calibration. **Afterwards rerun every other profile**: their maps were built on the old encoder calibration and no longer line up |
| `--yes` | don't ask before spinning |

---

## Running speed control

```bash
.venv/bin/python s1_speed.py --profile flywheel
```

(or choose the profile in the dropdown)

![Speed window running the no-load profile at 5 RPM: 4.994 RPM measured, LOCKED, in position control](docs/img/s1_osc_gui.png)

*The speed window at 5 RPM (no-load profile, position control). The 1 s average reads 4.994 RPM,
the 10 s average error is −0.007 RPM, and the 100 ms ripple is 0.21 RPM. The spike on the left
of the graph is the switch from velocity to position control. `s1_osc.py` shows the same window.*

- **Start:** type a speed and press **Enter** or **START / SET**. The motor arms and ramps to it.
  Use the ±0.1 / ±1 / ±10 buttons or the slider for adjustments.
- **STOP** ramps down to zero and disarms. **E-STOP** cuts power immediately and the motor coasts.
- The **big number** is the speed averaged over 1 s, measured from the encoder angle, so it
  doesn't drift over long runs.
- **LOCKED** appears once the ramp has finished and the average is on target.
- The second line shows the 1 s and 10 s average error and the ripple over 100 ms windows.
- The **graph** shows speed minus setpoint over the last 10 s. Cogging would show as a regular ripple.
- The status line shows drive state, bus voltage, transistor (FET) temperature and the gains in use.

Behind the scenes the GUI:

- **below the profile's crossover speed** (status line shows `POSITION ctl`), runs **position
  control**: the drive generates a target angle that advances at exactly the set speed, and holds
  the rotor to it. This is what makes 0.5–20 RPM smooth: it uses the clean encoder angle instead
  of the speed estimate, which is noisier than the speed itself down there
- **above the crossover** (`velocity ctl`), runs velocity control and changes the speed-loop gains
  with speed, following the profile
- switches between the two without stopping when the target crosses the crossover
- caps speed at the profile's tested top speed
- stops the motor if the drive gets too hot
- arms the drive's **watchdog**: if the GUI freezes or is killed, the drive disarms within 0.5 s

Switching profile uploads that load's anticogging map (~1 s). The motor must be stopped first.

If the motor stutters or drifts at low speed after the load changes, calibrate that load again.

---

## OSC control

`s1_osc.py` is `s1_speed.py` with an OSC server added. The drive control is the same code:
profile, anticogging map, position control at low speed, thermal stop and watchdog. The window
stays usable alongside OSC.

```bash
.venv/bin/python s1_osc.py --profile no-load              # window + OSC
.venv/bin/python s1_osc.py --profile no-load --headless   # OSC only, Ctrl+C ramps down and quits
```

### Messages to `s1_osc.py` (UDP port 9000)

| address | argument | effect |
|---|---|---|
| `/rpm` | float or int | target speed, 0 … the profile's max (clamped). Above 0 arms the motor; `0` holds the shaft still, still armed |
| `/stop` | – | ramp down to 0 and disarm |
| `/estop` | – | disarm immediately; the motor coasts |
| `/profile` | string | load another profile (only while stopped) |
| `/query` | – | reply at once with `/status`, `/profile`, `/max_rpm`, `/tel` |
| `/ping` | – | heartbeat, only needed with `--osc-timeout` (any message counts) |

A fader can send `/rpm` as fast as it likes: only the latest value is applied, and the drive
ramps or replans smoothly between values.

### Messages from `s1_osc.py` (to the sender's IP, port 9001)

| address | arguments | when |
|---|---|---|
| `/tel` | target, actual, ripple, fet_c, vbus, armed, position_mode (7 floats) | 10 times a second |
| `/status` | string, e.g. `IDLE`, `CLOSED_LOOP_CONTROL`, `connecting`, `stopping` | on change |
| `/profile` | string | on change and on `/query` |
| `/max_rpm` | float | on change and on `/query` |
| `/profiles` | strings: names of all profiles in `profiles/` | at start, on `/query`, and when a profile is added or removed |

`actual` is the 1 s average measured from the encoder angle, and `ripple` is the spread of the
speed over 100 ms windows (last 2 s). `armed` is 1 when the motor is powered. `position_mode` is
1 below the profile's crossover speed.

### Options

| option | default | |
|---|---|---|
| `--port` | 9000 | UDP port to receive on |
| `--reply-port` | 9001 | UDP port telemetry is sent to |
| `--reply-host` | the sender | fixed IP for telemetry (e.g. when the sender's replies go to another machine) |
| `--osc-timeout` | 0 (off) | stop the motor if no OSC arrives for this many seconds while running. With it on, send `/ping` regularly |
| `--headless` | off | no window |

**Safety:** by default, if the OSC application crashes or the network drops, the motor keeps
its last speed. For unattended use run with `--osc-timeout 3` and have the application send
`/ping` every second (the Pd patch has a toggle for this). If `s1_osc.py` itself crashes or is
killed, the drive's watchdog disarms the motor within 0.5 s.

### Pure Data

![s1_osc.py window (left) and the Pd test patch (right), running at 5 RPM over OSC](docs/img/s1_osc_pd.png)

*`s1_osc.py` (left) and `s1_osc_test.pd` (right) on the motor at 5 RPM. The patch's telemetry
matches the window: target 5, actual 4.94, ripple 0.26 RPM, 24.2 V, armed, position control.*

Open `s1_osc_test.pd` (Pd vanilla 0.51 or newer, no externals) while `s1_osc.py` runs. It
connects to `localhost:9000` on load and asks for the current status. It has a speed number box
with presets, STOP, E-STOP, query, a ping toggle, the telemetry unpacked into number boxes, and
the **current profile**. Profiles are chosen in the `s1_osc.py` window; the patch only shows the
one in use. (Other OSC apps can still switch profiles with `/profile <name>`, using the names
from `/profiles`.) The sending chain is
`[oscformat rpm]` → `[list prepend send]` → `[list trim]` → `[netsend -u -b]`; receiving is
`[netreceive -u -b 9001]` → `[oscparse]` → `[list trim]` → `[route tel status profile max_rpm]`.

### TouchDesigner

- **OSC Out CHOP or DAT** → network address `127.0.0.1` (or the computer running `s1_osc.py`),
  port `9000`. Send a channel named `rpm`, or from Python `op('oscout1').sendOSC('/rpm', [12.5])`.
- **OSC In CHOP or DAT** on port `9001` receives `/tel` and `/status`.

Running on another computer: start `s1_osc.py` on the machine connected to the ODrive, point
the OSC app at that machine's IP on port 9000, and allow UDP 9000/9001 through its firewall.

---

## Measured performance (bare shaft, 2026-12-15, 24 V)

| | |
|---|---|
| top speed | **≈ 1770 RPM** (profile caps at 1690). Not 2400 (= 24 V × 100 KV): the S1's output voltage tops out at modulation 0.68. A higher-voltage supply (S1 accepts up to 48 V) raises it proportionally |
| 10 RPM before calibration | stop-start: stalled 60 % of the time, average 9.85 RPM |
| 10 RPM after calibration | average 10.001 RPM, never stalls, ripple ±0.63 RPM over 100 ms / ±0.27 RPM over 250 ms |
| what's left at low speed | repeats 36×/rev: slot cogging the map doesn't fully cancel. `--ac-fine 240` may reduce it |
| above ~300 RPM | the computer can't resolve ripple finer than ~0.4 % of speed (USB timing jitter); the drive's own speed estimate is used there |

### Very low speed: velocity vs position control (bare shaft, 20 s runs)

Speed range over 250 ms windows:

| | velocity control (0.3 / 3.0) | position control (300 / 0.3) |
|---|---|---|
| 1 RPM | 0.11 – 2.51 RPM, 4.6° off track | **0.69 – 1.33 RPM, 0.6°** |
| 0.5 RPM | 0.00 – 2.11 (**stops**), 4.5° | **0.17 – 0.96 RPM, 0.8°** |

Twice that stiffness oscillates, which is why calibration backs off 25 %.

### Crawl-speed map refinement (`no-load` profile, position control 150 / 0.45, 20 s runs)

| | firmware anticogging map | after refinement (step 4b) |
|---|---|---|
| 1 RPM | 0.72 – 1.30 RPM (std 0.099) | **0.80 – 1.20 RPM (std 0.055)** |
| 0.5 RPM | 0.32 – 0.72 RPM (std 0.059) | **0.37 – 0.63 RPM (std 0.035)** |

The leftover cogging was very repeatable (forward and reverse correlate 0.96), and the
firmware's map matched its shape (0.97) but was off by about a quarter of its size at crawling
speed. One learning pass fixes that; a second changes nothing measurable. What remains (about
±20 % at 1 RPM) is no longer the map: encoder angle error, measurement noise near single encoder
steps, and friction (~44 mNm) are the candidates. Further gains likely need mechanics: a 10:1 belt
or gearbox, or a higher-resolution encoder.

### What made the difference

1. **Encoder harmonic calibration.** The S1's onboard magnetic encoder misreads the angle slightly,
   once and twice per revolution. Until this was calibrated, the anticogging map was built on
   skewed angles.
2. **Stiff low-speed gains** (≈ 0.15–0.3 at 10–30 RPM, down to ≈ 0.04 above 1500 RPM). With soft
   gains (0.06 / 0.3) the motor sticks in each cogging notch and then lurches: stop-start.
3. **An absolute position frame.** Anticogging needs the position reference set from the
   encoder's absolute angle on every start. The tools do this automatically.

---

## Troubleshooting

| symptom | cause / fix |
|---|---|
| `LIBUSB_ERROR_ACCESS` | udev rule missing: see [INSTALL.md](INSTALL.md#2-usb-permissions-odrive-specific-required) |
| `device is in use by another program` | another tool holds the drive: close `s1_speed.py`, the web GUI or `odrivetool` |
| GUI says `NO LOAD PROFILE` | `profiles/` is empty: run `s1_calibrate.py` |
| GUI warns `encoder calibration changed since this profile was made` | a `--full` calibration happened after this profile: rerun `s1_calibrate.py` for it |
| motor stutters at low speed | the profile is for a different load, or anticogging stalled during calibration: recalibrate |
| speed won't go past ~1700 RPM | 24 V voltage ceiling, see above |
| `DISARMED` with `0x1000000` in another tool | the GUI's watchdog was still on: arm again, or power-cycle (the GUI turns it off on a clean exit) |

All settings that the tools change outside a save are **RAM only**: a power cycle returns the drive
to the last saved calibration.
