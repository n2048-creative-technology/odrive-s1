# Installation

How to set up `s1_calibrate.py` and `s1_speed.py` on Linux, Windows or macOS.

> **Tested so far:** Linux x86_64 (Arch-based), Python 3.14, `odrive` 0.6.11.post1, ODrive S1
> firmware 0.6.12. The Windows and macOS steps follow ODrive's official instructions but have
> **not been tried with these tools yet**.

## What you need

| | |
|---|---|
| ODrive | S1 (also Pro / Micro) on **firmware 0.6.x**. The calibration uses encoder harmonic calibration, which needs 0.6.x |
| Python | **3.8 or newer** (the `odrive` package accepts 3.7, but these tools need 3.8) |
| Tk | the GUI uses `tkinter`, which some Python installs leave out (see your platform) |
| `odrive` package | pinned in `requirements.txt`: `odrive==0.6.11.post1` |
| USB | a data-capable USB cable to the ODrive. The drive itself is powered by its DC supply, not USB |

Platforms the `odrive` package supports (it ships a native library for each):

| OS | minimum | CPU |
|---|---|---|
| Linux | glibc 2.28 (Ubuntu ≥ 18.10, Debian ≥ 10), libusb ≥ 1.0.20 | x86_64, ARM64 (incl. Raspberry Pi 64-bit) |
| Windows | Windows 10 | x64 |
| macOS | macOS 11 Big Sur | Intel, Apple Silicon |

**Only one program can talk to the ODrive at a time.** Close the ODrive web GUI, `odrivetool` and
any other script before running these tools, and run either `s1_calibrate.py` or `s1_speed.py`,
not both.

---

## Linux

### 1. Python, venv and Tk

| distribution | command |
|---|---|
| Debian / Ubuntu / Raspberry Pi OS | `sudo apt install python3 python3-venv python3-tk git` |
| Fedora | `sudo dnf install python3 python3-tkinter git` |
| Arch / Manjaro | `sudo pacman -S python tk git` |

### 2. USB permissions (ODrive-specific, required)

Without this you get `LIBUSB_ERROR_ACCESS`, or the device is found but cannot be opened. Install
ODrive's udev rules (the official command):

```bash
sudo bash -c "curl https://cdn.odriverobotics.com/files/odrive-udev-rules.rules > /etc/udev/rules.d/91-odrive.rules && udevadm control --reload-rules && udevadm trigger"
```

Then **unplug and replug** the ODrive's USB cable.

If you prefer not to download the rules, this equivalent file works too (it is what this rig was
set up with):

```bash
sudo tee /etc/udev/rules.d/91-odrive.rules >/dev/null <<'EOF'
SUBSYSTEM=="usb", ATTR{idVendor}=="1209", ATTR{idProduct}=="0d3[0-9]", MODE="0666", ENV{ID_MM_DEVICE_IGNORE}="1"
SUBSYSTEM=="usb", ATTR{idVendor}=="0483", ATTR{idProduct}=="df11", MODE="0666"
EOF
sudo udevadm control --reload-rules && sudo udevadm trigger
```

The first line covers ODrive devices (and tells ModemManager to leave them alone); the second
covers the STM32 bootloader used for firmware updates.

### 3. Get the code and install

```bash
git clone https://github.com/n2048-creative-technology/odrive-s1.git
cd odrive-s1
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

### 4. Run

```bash
.venv/bin/python s1_speed.py --profile no-load
```

---

## Windows

### 1. Python

Install Python 3 from **python.org** ("Latest Python 3 Release"). In the installer:

- tick **"Add python.exe to PATH"**
- keep **"tcl/tk and IDLE"** ticked (that is `tkinter`, needed by the GUI)

The Microsoft Store Python is not covered by ODrive's instructions. The python.org installer is
the safe choice.

If `python` or `py` is "not recognized as an internal or external command", Python is not on
PATH. Re-run the installer and tick the PATH option, or run `win_add2path.py` from the Python
install folder.

### 2. USB driver (ODrive-specific)

**No driver install is needed** for S1 / Pro / Micro: Windows recognises them automatically.

**Exception:** if this PC was previously used with an **ODrive v3.x** and you installed drivers
with **Zadig**, remove those drivers first, or the S1 may not be found. ODrive's troubleshooting
guide has the exact steps ("Uninstall Zadig Drivers (Windows Only)"):
<https://docs.odriverobotics.com/v/latest/troubleshooting/troubleshooting.html>.
Skip this if you have never used Zadig.

### 3. Get the code and install

In **Command Prompt** (or PowerShell):

```bat
git clone https://github.com/n2048-creative-technology/odrive-s1.git
cd odrive-s1
py -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

(No git? Download the repository as a ZIP from GitHub and unpack it instead.)

### 4. Run

Windows uses `.venv\Scripts\python` where this documentation says `.venv/bin/python`:

```bat
.venv\Scripts\python s1_speed.py --profile no-load
.venv\Scripts\python s1_calibrate.py --profile my_load
```

---

## macOS

### 1. Python with Tk

Either of these works:

- **python.org installer** (simplest): includes Tk. Install "Latest Python 3 Release" from
  python.org.
- **Homebrew**: Homebrew's Python does *not* include Tk by default. Install both:

  ```bash
  brew install python python-tk
  ```

  If `import tkinter` still fails, install the versioned formula that matches your Python, e.g.
  `brew install python-tk@3.13`.

Check: `python3 -c "import tkinter; print(tkinter.TkVersion)"` should print a version number.

### 2. USB (ODrive-specific)

**Nothing to install** for normal use: no driver and no permission setup.
`libusb` (`brew install libusb`) is only needed for *legacy* firmware updates, not for these tools.

### 3. Get the code and install

```bash
git clone https://github.com/n2048-creative-technology/odrive-s1.git
cd odrive-s1
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

### 4. Run

```bash
.venv/bin/python s1_speed.py --profile no-load
```

---

## Check the installation (all platforms)

With the ODrive powered and connected by USB (use `.venv\Scripts\python` on Windows):

```bash
.venv/bin/python -c "import odrive; d = odrive.find_any(timeout=10); print('ODrive %X, fw %d.%d.%d, %.1f V' % (d.serial_number, d.fw_version_major, d.fw_version_minor, d.fw_version_revision, d.vbus_voltage))"
```

Expected output: something like `ODrive 3970344B3331, fw 0.6.12, 24.2 V`.

| problem | fix |
|---|---|
| `ModuleNotFoundError: No module named 'odrive'` | you ran the system Python: use `.venv/bin/python` (`.venv\Scripts\python` on Windows) |
| `No module named '_tkinter'` / `tkinter` | install Tk for your platform (step 1) and recreate `.venv` |
| `LIBUSB_ERROR_ACCESS` (Linux) | udev rules missing: Linux step 2, then replug |
| `device is in use by another program` | close the ODrive web GUI, `odrivetool`, `s1_speed.py` or any other script using the drive |
| times out, no device found | check the USB cable carries data, the drive has DC power, and (Windows) no old Zadig driver is installed |
| firmware is not 0.6.x | update it (ODrive web GUI or `odrivetool`), see ODrive's documentation |

## Calibration profiles

The repository includes calibration profiles for the original rig (`profiles/no-load.json`),
made on drive `3970344B3331`. On **a different drive, motor or load**, run the calibration
before using the GUI (see [README.md](README.md#calibrating-a-load)):

```bash
.venv/bin/python s1_calibrate.py --profile my_load
```

## Updating

```bash
git pull
.venv/bin/pip install -r requirements.txt
```

To move to a newer `odrive` package, change the version in `requirements.txt`, reinstall, and run
a calibration to confirm everything still works before relying on it.

## Reference

- ODrive `odrivetool` / Python package installation:
  <https://docs.odriverobotics.com/v/latest/interfaces/odrivetool.html>
- ODrive Python package requirements:
  <https://docs.odriverobotics.com/v/latest/guides/python-package.html>
- ODrive troubleshooting (USB, Zadig removal):
  <https://docs.odriverobotics.com/v/latest/troubleshooting/troubleshooting.html>
