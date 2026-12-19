"""Compare a USB u-blox 7 GPS with the NZ Measurement Standards Laboratory (MSL)
time server, and show a single weighted time from the two.

    python gps_msl_time.py                  live display, MSL sync every 5 min
    python gps_msl_time.py --calibrate      learn the GPS USB delay (needs GPS time)
    python gps_msl_time.py --weights 70 30  fixed GPS / MSL weights
    python gps_msl_time.py --once           one comparison, then exit
    python gps_msl_time.py --update-sats    refresh the satellite names, then exit

Internally everything is timed on the PC's monotonic counter, so Windows adjusting
its clock does not disturb the measurements. Each source gives an "anchor":
    UTC = monotonic counter + anchor
This program never changes the Windows clock.
"""
import argparse, csv, io, json, math, os, re, socket, statistics, struct, sys, threading, time
import urllib.request
from collections import deque
from datetime import datetime, timezone
from pathlib import Path

import serial
from serial.tools import list_ports

HERE = Path(__file__).resolve().parent
LOG, CONFIG = HERE / "comparison_log.csv", HERE / "calibration.json"
SAT_LOG, SAT_FILE = HERE / "satellite_log.csv", HERE / "gps_satellites.json"
SAT_URL = "https://celestrak.org/NORAD/elements/gp.php?GROUP=gps-ops&FORMAT=csv"
NTP_EPOCH = 2208988800          # seconds from 1900 to 1970
DRIFT = 20e-6                   # assumed PC oscillator error, s per s
MAX_DISAGREE = 0.5              # beyond this GPS is treated as faulty
mono = time.perf_counter


def ubx(cls, mid, payload=b""):
    body = bytes([cls, mid]) + struct.pack("<H", len(payload)) + payload
    return b"\xb5b" + body + checksum(body)


def update_sats():
    """Download which satellite currently transmits each PRN number."""
    req = urllib.request.Request(SAT_URL, headers={"User-Agent": "python-urllib"})
    with urllib.request.urlopen(req, timeout=30) as resp:
        rows = csv.DictReader(io.StringIO(resp.read().decode("utf-8")))
        sats = {}
        for row in rows:
            m = re.match(r"GPS (\S+)\s+\(PRN (\d+)\)", row["OBJECT_NAME"])
            if m:
                sats[str(int(m[2]))] = [m[1], int(row["OBJECT_ID"][:4])]
    if len(sats) < 20:
        raise ValueError("unexpected satellite list; keeping the old one")
    SAT_FILE.write_text(json.dumps({"updated": time.strftime("%Y-%m-%d"), "sats": sats}))
    return len(sats)


def load_sats():
    try:
        return json.loads(SAT_FILE.read_text())["sats"]
    except (OSError, ValueError, KeyError):
        return {}


def sat_name(key, names):
    """Describe a satellite from its NMEA talker and number, e.g. GP22."""
    n = int(key[2:])
    if key[:2] == "GL" or 65 <= n <= 96:
        return f"GLONASS slot {n - 64}"
    if 33 <= n <= 64:
        return f"SBAS PRN {n + 87}"
    if n >= 193:
        return f"QZSS PRN {n}"
    if str(n) in names:
        return "GPS {} ({})".format(*names[str(n)])
    return f"GPS PRN {n}"


def checksum(body):
    a = b = 0
    for x in body:
        a = (a + x) & 255
        b = (b + a) & 255
    return bytes([a, b])


class Gps(threading.Thread):
    """Reads NMEA (signal details) and UBX NAV-TIMEUTC (time and its validity)."""

    def __init__(self, port, delay, floor):
        super().__init__(daemon=True)
        self.want_port, self.delay, self.floor = port, delay, floor
        self.lock = threading.Lock()
        self.reset("starting")

    def reset(self, error):
        self.port, self.error = None, error
        self.last_rx = 0
        self.valid, self.tacc = 0, None
        self.fix, self.used, self.hdop = 0, 0, None
        self.sats, self.partial = {}, {}
        self.sky = {}                      # satellite: (elevation, azimuth) in degrees
        self.in_fix, self.gsa = set(), set()
        self.raw = deque(maxlen=60)        # (mono, anchor before delay correction)

    def run(self):
        while True:
            try:
                port = self.want_port or next(
                    (p.device for p in list_ports.comports() if p.vid == 0x1546), None)
                if not port:
                    raise OSError("no u-blox receiver found on USB")
                with serial.Serial(port, 9600, timeout=0.5, write_timeout=2) as s:
                    # NAV-TIMEUTC once per second. RAM only: lost when unplugged.
                    s.write(ubx(6, 1, bytes([1, 0x21, 1])))
                    with self.lock:
                        self.port, self.error = port, None
                    self.read_loop(s)
            except (OSError, serial.SerialException) as e:
                with self.lock:
                    self.reset(str(e))
                time.sleep(3)

    def read_loop(self, s):
        buf, last, burst = b"", 0, 0
        while True:
            data = s.read(1)
            now = mono()
            if not data:
                continue
            data += s.read(s.in_waiting)
            if now - last > 0.2:           # quiet gap: a new once-per-second burst
                burst = now
            last = now
            with self.lock:
                self.last_rx = now
                buf = self.parse(buf + data, burst)

    def parse(self, buf, burst):
        """Consume complete messages and return the unfinished remainder."""
        while buf:
            if buf[:1] == b"$":
                end = buf.find(b"\n")
                if end < 0:
                    return buf if len(buf) < 200 else b""
                self.nmea(buf[:end].strip())
                buf = buf[end + 1:]
            elif buf[:2] == b"\xb5b":
                if len(buf) < 6:
                    return buf
                size = struct.unpack_from("<H", buf, 4)[0]
                if size > 1024:
                    buf = buf[2:]
                    continue
                if len(buf) < size + 8:
                    return buf
                if checksum(buf[2:6 + size]) == buf[6 + size:8 + size]:
                    if buf[2:4] == b"\x01\x21" and size == 20:
                        self.timeutc(buf[6:26], burst)
                    buf = buf[size + 8:]
                else:
                    buf = buf[2:]
            elif buf == b"\xb5":
                return buf
            else:
                buf = buf[1:]
        return buf

    def timeutc(self, p, burst):
        _, tacc, nano, y, mo, d, h, mi, sec, valid = struct.unpack("<IIiHBBBBBB", p)
        self.valid, self.tacc = valid & 7, tacc * 1e-9
        # Need time-of-week, week number AND leap seconds confirmed.
        if self.valid != 7 or self.tacc > 0.01:
            self.raw.clear()
            return
        try:
            base = datetime(y, mo, d, h, mi, min(sec, 59), tzinfo=timezone.utc).timestamp()
        except ValueError:
            return
        self.raw.append((burst, base + max(sec - 59, 0) + nano * 1e-9 - burst))

    def nmea(self, line):
        body, _, cs = line[1:].partition(b"*")
        x = 0
        for c in body:
            x ^= c
        try:
            if int(cs, 16) != x:
                return
            f = body.decode("ascii").split(",")
            kind, talker = f[0][2:], f[0][:2]
            if kind == "GGA":
                self.fix, self.used = int(f[6] or 0), int(f[7] or 0)
                self.hdop = float(f[8]) if f[8] else None
                self.gsa = set()
            elif kind == "GSA":
                self.gsa |= {int(x) for x in f[3:15] if x}
            elif kind == "GSV":
                total, n = int(f[1]), int(f[2])
                if n == 1:
                    self.in_fix = self.gsa
                    self.partial[talker] = {}
                part = self.partial.setdefault(talker, {})
                for i in range(4, len(f) - 3, 4):
                    if f[i]:
                        part[talker + f[i]] = int(f[i + 3] or 0)
                        self.sky[talker + f[i]] = (f[i + 1], f[i + 2])
                if n == total:
                    self.sats[talker] = part
        except (ValueError, IndexError, UnicodeDecodeError):
            pass

    def estimate(self):
        """(anchor, sigma) or None when GPS time cannot be trusted."""
        now = mono()
        with self.lock:
            v = [a for t, a in self.raw if now - t < 30]
            if len(v) < 5 or now - self.raw[-1][0] > 5:
                return None
            jitter = statistics.stdev(v)
            return (statistics.median(v) + self.delay,
                    math.sqrt(self.floor ** 2 + jitter ** 2 + self.tacc ** 2))

    def status(self):
        with self.lock:
            levels = {k: v for s in self.sats.values() for k, v in s.items()}
            if not self.port:
                text = f"NOT CONNECTED ({self.error})"
            elif mono() - self.last_rx > 5:
                text = "CONNECTED, NO DATA"
            elif self.valid == 7 and self.fix:
                text = "LOCKED: position fix and valid UTC"
            elif self.valid == 7:
                text = "TIME ONLY: valid UTC, no position fix"
            elif self.valid & 3 == 3:
                text = "ALMOST: waiting for leap-second data (up to 12.5 min)"
            elif any(levels.values()):
                text = "SEARCHING: satellites heard, no valid time yet"
            else:
                text = "NO SIGNAL"
            return text, self.port, self.used, self.hdop, levels


def sat_rows(gps, names):
    """(id, name, dB-Hz, elevation, azimuth, used in fix), strongest first."""
    levels = gps.status()[4]
    with gps.lock:
        rows = [(k, sat_name(k, names), v, *gps.sky.get(k, ("", "")), int(k[2:]) in gps.in_fix)
                for k, v in levels.items()]
    return sorted(rows, key=lambda x: (-x[2], x[0]))


def compass(az):
    return ["N", "NE", "E", "SE", "S", "SW", "W", "NW"][round(int(az) / 45) % 8]


def ntp_query(host):
    """One NTP exchange: (anchor, round trip, sigma, stratum)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(3)
        s.connect((host, 123))
        cookie = os.urandom(8)             # echoed back, so stale replies are rejected
        t1 = mono()
        s.send(b"\x23" + bytes(39) + cookie)
        r = s.recv(512)
        t4 = mono()
    if len(r) < 48 or r[24:32] != cookie or r[0] & 7 != 4:
        raise OSError("invalid NTP reply")
    if r[0] >> 6 == 3 or not 1 <= r[1] <= 15:
        raise OSError("server is unsynchronised or refusing requests")
    root_delay, root_disp = (x / 65536 for x in struct.unpack("!II", r[4:12]))
    t2, t3 = (hi - NTP_EPOCH + lo / 2 ** 32
              for hi, lo in (struct.unpack("!II", r[i:i + 8]) for i in (32, 40)))
    rtt = max((t4 - t1) - (t3 - t2), 0)
    # rtt/2 is the worst case for an uneven path; rtt/4 is a fair one-sigma guess.
    sigma = math.sqrt(((rtt + root_delay) / 4) ** 2 + root_disp ** 2 + 0.0005 ** 2)
    return (t2 + t3) / 2 - (t1 + t4) / 2, rtt, sigma, r[1]


class Msl(threading.Thread):
    def __init__(self, host, interval):
        super().__init__(daemon=True)
        self.host, self.interval = host, interval
        self.result = self.error = None    # result = (mono, anchor, rtt, sigma, stratum)
        self.next, self.count = mono(), 0

    def run(self):
        while True:
            samples, error = [], None
            for i in range(4):
                if i:
                    time.sleep(1)
                try:
                    samples.append(ntp_query(self.host))
                except OSError as e:
                    error = str(e)
            if samples:                    # the quickest round trip is the most accurate
                best = min(samples, key=lambda x: x[1])
                self.result, self.error = (mono(), *best), None
            else:
                self.error = error
            self.next = mono() + self.interval
            self.count += 1
            time.sleep(self.interval)

    def estimate(self):
        r = self.result
        if not r or mono() - r[0] > 3 * self.interval + 30:
            return None
        return r[1], r[3] + DRIFT * (mono() - r[0])


def combine(gps, msl, manual=None):
    """Return (anchor, gps weight, msl weight, sigma, note)."""
    if gps and msl and abs(gps[0] - msl[0]) > MAX_DISAGREE:
        return msl[0], 0.0, 1.0, msl[1], "GPS and MSL disagree by over 0.5 s: GPS ignored"
    if gps and msl:
        g, m = manual or (gps[1] ** -2, msl[1] ** -2)
        wg = g / (g + m)
        wm = 1 - wg
        return (msl[0] + wg * (gps[0] - msl[0]), wg, wm,
                math.hypot(wg * gps[1], wm * msl[1]), "")
    if msl:
        return msl[0], 0.0, 1.0, msl[1], "MSL only: GPS time not available"
    if gps:
        return gps[0], 1.0, 0.0, gps[1], "GPS only: MSL not available"
    return None


def ms(x):
    return "--" if x is None else f"{x * 1000:+.1f} ms"


def clock(anchor, now, local=True):
    if anchor is None:
        return "--"
    d = datetime.fromtimestamp(now + anchor, timezone.utc)
    return (d.astimezone() if local else d).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]


def render(gps, msl, args, calibrated, names):
    g, m = gps.estimate(), msl.estimate()
    c = combine(g, m, args.weights)
    text, port, used, hdop, levels = gps.status()
    now, pc = mono(), time.time()
    out = ["GPS / NZ MSL TIME COMPARISON", "=" * 66, "",
           f"USB GPS   {text}",
           f"  Port {port or '--'}   satellites heard {sum(v > 0 for v in levels.values())}"
           f"   used in fix {used}   HDOP {hdop if hdop is not None else '--'}"]
    rows = sat_rows(gps, names)
    if rows:
        out += ["", f"  {'ID':<6}{'Satellite (launched)':<22}{'Signal':<24}{'Sky position':<15}In fix"]
    for k, name, v, el, az, fixed in rows[:16]:
        word = "good" if v >= 35 else "fair" if v >= 25 else "weak"
        signal = f"{v:>2} dB-Hz {'#' * (v // 6):<8} {word}" if v else "not heard"
        sky = f"{int(el)} deg up, {compass(az)}" if el and az else "not known yet"
        out.append(f"  {k:<6}{name:<22}{signal:<24}{sky:<15}{'yes' if fixed else 'no'}")
    r = msl.result
    out += ["", f"NZ MSL    {'OK' if m and not msl.error else msl.error or 'waiting for first reply'}",
            f"  {args.server}   next sync in {max(0, int(msl.next - now))} s"]
    if r:
        out.append(f"  stratum {r[4]}   round trip {r[2] * 1000:.1f} ms   last sync {int(now - r[0])} s ago")
    out += ["", f"{'Source':<10}{'Local time':<26}{'Uncertainty':<14}Weight", "-" * 66]
    for name, e, w in (("GPS", g, c[1] if c else 0), ("NZ MSL", m, c[2] if c else 0)):
        out.append(f"{name:<10}{clock(e and e[0], now):<26}"
                   f"{f'+/-{e[1] * 1000:.1f} ms' if e else '--':<14}{w:.1%}")
    if c:
        out += [f"{'COMBINED':<10}{clock(c[0], now):<26}{f'+/-{c[3] * 1000:.1f} ms'}",
                f"{'':<10}{clock(c[0], now, False)} UTC"]
    out += ["", f"GPS minus MSL        {ms(g[0] - m[0] if g and m else None)}",
            f"PC minus combined    {ms(pc - now - c[0] if c else None)}",
            f"GPS USB delay used   {gps.delay * 1000:.1f} ms "
            f"({'calibrated against MSL' if calibrated else 'estimate, not calibrated'})"]
    if c and c[4]:
        out += ["", "NOTE: " + c[4]]
    return out


def log_sats(gps, names):
    stamp = datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%S")
    new = not SAT_LOG.exists()
    try:
        with SAT_LOG.open("a", newline="", encoding="utf-8") as fh:
            w = csv.writer(fh)
            if new:
                w.writerow(["utc", "id", "satellite", "signal_dbhz", "elevation_deg",
                            "azimuth_deg", "in_fix"])
            w.writerows([stamp, *row] for row in sat_rows(gps, names))
    except OSError as e:
        return f"Could not write satellite log: {e}"
    return ""


def log_row(gps, msl, args):
    g, m = gps.estimate(), msl.estimate()
    c = combine(g, m, args.weights)
    now, pc = mono(), time.time()
    text, _, used, _, levels = gps.status()
    f = lambda x: "" if x is None else f"{x * 1000:.3f}"
    row = {"utc": clock(c[0], now, False) if c else "",
           "gps_status": text, "sats_heard": sum(v > 0 for v in levels.values()),
           "sats_used": used, "gps_minus_msl_ms": f(g[0] - m[0] if g and m else None),
           "pc_minus_combined_ms": f(pc - now - c[0] if c else None),
           "gps_weight": f"{c[1]:.4f}" if c else "", "msl_weight": f"{c[2]:.4f}" if c else "",
           "msl_round_trip_ms": f(msl.result[2]) if m else "",
           "msl_error": msl.error or ""}
    new = not LOG.exists()
    try:
        with LOG.open("a", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, row)
            if new:
                w.writeheader()
            w.writerow(row)
    except OSError as e:                   # e.g. the file is open in Excel
        return f"Could not write log: {e}"
    return ""


def main():
    ap = argparse.ArgumentParser(description="Compare USB GPS time with NZ MSL time")
    ap.add_argument("--port", help="GPS port, e.g. COM4 (default: find it)")
    ap.add_argument("--server", default="msltime.measurement.govt.nz")
    ap.add_argument("--interval", type=int, default=300, help="seconds between MSL syncs")
    ap.add_argument("--weights", type=float, nargs=2, metavar=("GPS", "MSL"))
    ap.add_argument("--gps-delay-ms", type=float, help="override the GPS USB delay")
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--update-sats", action="store_true")
    args = ap.parse_args()
    if args.update_sats:
        try:
            print(f"Saved names for {update_sats()} GPS satellites.")
        except (OSError, ValueError) as e:
            sys.exit(f"Could not update satellite names: {e}")
        return
    names = load_sats()
    if args.interval < 64:
        ap.error("--interval must be at least 64 s, to be fair to the public server")
    if args.weights and (min(args.weights) < 0 or sum(args.weights) <= 0):
        ap.error("weights must not be negative or both zero")

    # Uncalibrated, the receiver-to-PC delay is only a guess, hence the 40 ms floor.
    delay, calibrated = 0.060, False
    if args.gps_delay_ms is not None:
        delay = args.gps_delay_ms / 1000
    elif CONFIG.exists():
        delay, calibrated = json.loads(CONFIG.read_text())["gps_delay_s"], True
    gps = Gps(args.port, delay, 0.005 if calibrated else 0.040)
    msl = Msl(args.server, args.interval)
    gps.start()
    msl.start()
    os.system("")                          # turns on ANSI codes in the Windows console
    logged, message = 0, ""
    try:
        while True:
            # First sync: give the GPS a few seconds to produce an estimate.
            if msl.count > logged:
                if args.calibrate and gps.estimate() and msl.estimate() and len(gps.raw) >= 30:
                    new = gps.delay + msl.estimate()[0] - gps.estimate()[0]
                    if abs(new) < MAX_DISAGREE:
                        CONFIG.write_text(json.dumps({"gps_delay_s": new}))
                        gps.delay, gps.floor, calibrated = new, 0.005, True
                        args.calibrate, message = False, "Calibration saved."
                    else:
                        args.calibrate, message = False, "Calibration rejected: over 0.5 s apart."
                message = log_row(gps, msl, args) or log_sats(gps, names) or message
                logged = msl.count
            lines = render(gps, msl, args, calibrated, names)
            if args.calibrate:
                lines.append("Calibration happens at the next MSL sync with 30 s of GPS time.")
            if message:
                lines.append(message)
            if args.once:
                if logged:
                    print("\n".join(lines))
                    return
            else:
                lines += ["", f"Log: {LOG}", "Ctrl+C to stop"]
                sys.stdout.write("\x1b[H" + "".join(x + "\x1b[K\n" for x in lines) + "\x1b[J")
                sys.stdout.flush()
            time.sleep(0.2)
    except KeyboardInterrupt:
        print("\nStopped.")


if __name__ == "__main__":
    main()
