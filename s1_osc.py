#!/usr/bin/env python3
"""OSC control for the ODrive S1 + M8325s: s1_speed.py plus an OSC server.

Same drive control as s1_speed.py: the profile's anticogging map, position
control below the crossover speed, speed-scheduled velocity control above,
thermal stop and drive watchdog. Speed can be set from the window or over OSC
(TouchDesigner, Pure Data, Max, any OSC app).

    .venv/bin/python s1_osc.py --profile no-load              # window + OSC
    .venv/bin/python s1_osc.py --profile no-load --headless   # OSC only, no window

OSC in (UDP, default port 9000). Numbers may be float or int.
    /rpm <f>        target speed in RPM, 0 .. the profile's max. Above 0 arms the motor.
                    0 holds the shaft still (still armed).
    /stop           ramp down to 0 and disarm
    /estop          disarm immediately (the motor coasts)
    /profile <s>    load another profile (only while stopped)
    /query          reply at once with /status, /profile, /max_rpm and /tel
    /ping           heartbeat. Only needed with --osc-timeout; any message counts.

OSC out (to the sender's IP, default port 9001; --reply-host to fix it):
    /tel <target> <actual> <ripple> <fet_c> <vbus> <armed> <position_mode>   10 times a second
        target          commanded RPM
        actual          measured RPM, 1 s average from the encoder angle
        ripple          std of the speed over 100 ms windows, last 2 s (RPM)
        fet_c           drive temperature
        vbus            supply voltage
        armed           1 = motor powered, 0 = idle
        position_mode   1 = position control (low speed), 0 = velocity control
    /status <s>     on change: e.g. IDLE, CLOSED_LOOP_CONTROL, connecting, stopping, disconnected
    /profile <s>    on change and on /query
    /max_rpm <f>    on change and on /query
    /profiles <s> <s> ...   names of the available profiles (the files in profiles/),
                    at start, on /query and when the folder changes
"""
import argparse, socket, struct, threading, time

from s1_speed import Drive, App, speed_stats
from s1_common import AxisState, list_profiles

TEL_HZ = 10.0


# ---------------------------------------------------------------- OSC 1.0 codec
# Strings are null-terminated and padded to 4 bytes, then a ',' type-tag
# string, then big-endian arguments. Pd vanilla's [oscformat]/[oscparse],
# TouchDesigner and Max all speak this, so no dependency is needed.
def _pad(raw):
    return raw + b"\0" * (4 - len(raw) % 4)


def osc_encode(address, *args):
    tags, body = ",", b""
    for a in args:
        if isinstance(a, str):
            tags += "s"; body += _pad(a.encode("utf-8"))
        elif isinstance(a, bool):
            tags += "T" if a else "F"
        elif isinstance(a, int):
            tags += "i"; body += struct.pack(">i", a)
        else:
            tags += "f"; body += struct.pack(">f", float(a))
    return _pad(address.encode("utf-8")) + _pad(tags.encode("ascii")) + body


def _read_string(buf, i):
    end = buf.index(b"\0", i)
    return buf[i:end].decode("utf-8", "replace"), (end + 4) - (end % 4)


def osc_decode(data):
    """[(address, [args]), ...]; bundles are flattened, bad packets ignored."""
    out = []
    try:
        if data[:8] == b"#bundle\0":
            i = 16
            while i + 4 <= len(data):
                size = struct.unpack_from(">i", data, i)[0]
                out.extend(osc_decode(data[i + 4:i + 4 + size]))
                i += 4 + size
            return out
        addr, i = _read_string(data, 0)
        if not addr or not addr.isprintable():
            return out
        if not addr.startswith("/"):
            addr = "/" + addr          # e.g. a TouchDesigner channel named "rpm"
        tags, i = _read_string(data, i) if i < len(data) else (",", i)
        args = []
        for t in tags[1:]:
            if t == "i":
                args.append(struct.unpack_from(">i", data, i)[0]); i += 4
            elif t == "f":
                args.append(struct.unpack_from(">f", data, i)[0]); i += 4
            elif t == "d":
                args.append(struct.unpack_from(">d", data, i)[0]); i += 8
            elif t == "h":
                args.append(struct.unpack_from(">q", data, i)[0]); i += 8
            elif t in "sS":
                s, i = _read_string(data, i); args.append(s)
            elif t in "TF":
                args.append(t == "T")
            elif t in "NI":
                args.append(None)
            else:
                break
        out.append((addr, args))
    except Exception:
        pass
    return out


# ---------------------------------------------------------------- drive
class OscDrive(Drive):
    """Drive with coalesced speed commands: a fader sending 60 messages a
    second queues at most one pending speed change, always the latest."""

    def __init__(self, log):
        super().__init__(log)
        self._lock = threading.Lock()
        self._osc_rpm = 0.0
        self._osc_pending = False

    def osc_set(self, rpm):
        with self._lock:
            self._osc_rpm = rpm
            if self._osc_pending:
                return
            self._osc_pending = True
        self.cmd("osc_rpm")

    def do_osc_rpm(self):
        with self._lock:
            rpm, self._osc_pending = self._osc_rpm, False
        self.do_set(rpm)


class OscServer(threading.Thread):
    def __init__(self, drv, log, port, reply_port, reply_host=None, timeout=0.0):
        super().__init__(daemon=True)
        self.drv, self.log = drv, log
        self.reply_port, self.reply_host = reply_port, reply_host
        self.timeout = timeout
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("0.0.0.0", port))
        self.sock.settimeout(1.0 / TEL_HZ)
        self.peer = reply_host
        self.last_rx = None
        self.sent = {}
        self._profiles, self._profiles_t = (), 0.0
        self.running = True
        log(f"OSC: listening on UDP {port}, replying to "
            f"{reply_host or 'the sender'}:{reply_port}"
            + (f", stop after {timeout:g} s without messages" if timeout else ""))

    def send(self, addr, *args):
        if self.peer:
            try:
                self.sock.sendto(osc_encode(addr, *args), (self.peer, self.reply_port))
            except OSError:
                pass

    def status(self):
        d = self.drv
        if d.rig is None:
            return d.busy or "disconnected"
        if d.busy:
            return d.busy
        st = d.tel.get("state")
        try:
            return AxisState(st).name
        except Exception:
            return str(st)

    def profiles(self):
        if time.time() - self._profiles_t > 1.0:        # re-read the folder once a second
            self._profiles, self._profiles_t = tuple(list_profiles()), time.time()
        return self._profiles

    def send_info(self, force=False):
        d = self.drv
        info = {"/status": (self.status(),),
                "/profile": (d.prof["name"] if d.prof else "",),
                "/max_rpm": (float(d.prof["max_rpm"]) if d.prof else 0.0,),
                "/profiles": self.profiles()}
        for k, v in info.items():
            if force or self.sent.get(k) != v:
                self.sent[k] = v
                self.send(k, *v)

    def send_tel(self):
        d = self.drv
        st = speed_stats(d.hist, d.target)
        armed = d.tel.get("state") == int(AxisState.CLOSED_LOOP_CONTROL) and d.rig is not None
        self.send("/tel", float(d.target),
                  float(st["a1"]) if st and st["a1"] is not None else 0.0,
                  float(st["ripple"]) if st else 0.0,
                  float(d.tel.get("fet", 0.0)), float(d.tel.get("vbus", 0.0)),
                  1.0 if armed else 0.0, 1.0 if d.mode == "position" else 0.0)

    def handle(self, addr, args):
        d = self.drv
        num = next((float(a) for a in args if isinstance(a, (int, float)) and not isinstance(a, bool)), None)
        if addr == "/rpm" and num is not None:
            d.osc_set(max(0.0, num))
        elif addr == "/stop":
            d.cmd("stop")
        elif addr == "/estop":
            d.cmd("estop")
        elif addr == "/profile" and args and isinstance(args[0], str):
            if args[0] in list_profiles():
                d.cmd("profile", args[0])
            else:
                self.log(f"OSC: unknown profile '{args[0]}'")
        elif addr == "/query":
            self.send_info(force=True)
            self.send_tel()
        elif addr != "/ping":
            self.log(f"OSC: ignored {addr} {args}")

    def run(self):
        next_tel = time.time()
        while self.running:
            try:
                data, src = self.sock.recvfrom(8192)
                if not self.reply_host:
                    self.peer = src[0]
                self.last_rx = time.time()
                for addr, args in osc_decode(data):
                    self.handle(addr, args)
            except socket.timeout:
                pass
            except OSError:
                if not self.running:
                    break
            now = time.time()
            if (self.timeout and self.last_rx and now - self.last_rx > self.timeout
                    and self.drv.target > 0):
                self.log(f"OSC: nothing received for {self.timeout:g} s - stopping the motor")
                self.drv.cmd("stop")
                self.last_rx = None
            if now >= next_tel:
                next_tel = now + 1.0 / TEL_HZ
                self.send_info()
                self.send_tel()

    def close(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--profile", default=None, help="load profile (default: first in profiles/)")
    ap.add_argument("--port", type=int, default=9000, help="UDP port to receive OSC on")
    ap.add_argument("--reply-port", type=int, default=9001, help="UDP port to send /tel and /status to")
    ap.add_argument("--reply-host", default=None, help="send replies here instead of to the last sender")
    ap.add_argument("--osc-timeout", type=float, default=0.0,
                    help="stop the motor if no OSC arrives for this many seconds while running "
                         "(0 = off; with it on, send /ping regularly)")
    ap.add_argument("--headless", action="store_true", help="no window, OSC only (Ctrl+C stops)")
    a = ap.parse_args()

    if a.headless:
        profile = a.profile or (list_profiles() or [""])[0]
        log = lambda m: print(time.strftime("%H:%M:%S ") + m, flush=True)
        drv = OscDrive(log)
        drv.start()
        srv = OscServer(drv, log, a.port, a.reply_port, a.reply_host, a.osc_timeout)
        srv.start()
        drv.cmd("connect", profile)
        try:
            while True:
                time.sleep(0.5)
        except KeyboardInterrupt:
            log("shutting down: ramping the motor down")
            drv.cmd("shutdown")
            t0 = time.time()
            while (drv.rig is not None or not drv.q.empty()) and time.time() - t0 < 30:
                time.sleep(0.2)
            srv.close()
        return

    import tkinter as tk
    root = tk.Tk()
    app = App(root, a.profile, drive_cls=OscDrive, title=f"ODrive S1 - speed + OSC :{a.port}")
    srv = OscServer(app.drv, app.logq.put, a.port, a.reply_port, a.reply_host, a.osc_timeout)
    srv.start()
    root.mainloop()
    srv.close()


if __name__ == "__main__":
    main()
