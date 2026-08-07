#!/usr/bin/env python3
"""
Offline analyser for the CSV files written by telemetry_monitor.py.

Where the files live:
    telemetry/          recordings (telemetry_monitor.py writes here) and the
                        generated page. The current directory is searched too,
                        so CSVs from before this layout keep working in place.

Run:
    python3 telemetry_analyze.py telemetry/telemetry_20260807_164922.csv
    python3 telemetry_analyze.py                # newest recording found

Look at it in the browser:
    python3 telemetry_analyze.py --serve        # opens a tab, ALL recordings selectable
    python3 telemetry_analyze.py --serve --port 8000

    Builds the page, serves it on 127.0.0.1 and opens a tab. Ctrl-C stops it.
    Every recording is offered in the page's picker; the one analysed on the
    command line is embedded, the rest are fetched when picked, so startup
    stays quick no matter how many recordings have piled up. Server and
    recordings live in a temporary directory that is removed on exit -- the
    project itself is never exposed.

Or just write the file:
    python3 telemetry_analyze.py --html                    # -> telemetry_view.html
    python3 telemetry_analyze.py --html --out ~/rit.html

    A single self-contained HTML file with every channel on one shared time
    axis. The recordings named on the command line are baked in so the file
    works offline with no server; the page can also load any other CSV by
    drag-and-drop, so it does not need rebuilding for each new recording.

What it does:
    Reads a recording and checks it against the reference values documented in
    the DEV_MODE telemetry block of remlicht_v1.ino -- flat and still should
    read ax~0, ay~0, az~1.00, lx~0.00, wx/wy/wz~0, trust~1.00 and frozen 0.
    Anything that deviates is reported as a FAIL or WARN with the measurement
    that triggered it, so a recording can be judged without eyeballing 100+
    rows of JSON.

    The stationary checks only run when the recording actually looks
    stationary (accel magnitude barely moves). During a real ride lx and
    frozen are supposed to move, so flagging them there would be noise.

Exit code is 1 when any check fails, so this can gate a test run.
"""

import csv
import json
import math
import shutil
import signal
import statistics as st
import sys
import tempfile
import threading
import webbrowser
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

# The browser view is this template with the recordings substituted in.
TEMPLATE = Path(__file__).with_name("telemetry_view_template.html")

# Recordings and generated pages live here rather than in the project root.
# The current directory is still searched, so CSVs recorded before this layout
# existed keep working where they are.
DATA_DIR = Path("telemetry")
DEFAULT_HTML_OUT = DATA_DIR / "view.html"


def find_recordings():
    """Every telemetry_*.csv we know about, oldest first, no duplicates."""
    seen, out = set(), []
    for d in (DATA_DIR, Path(".")):
        for p in sorted(d.glob("telemetry_*.csv")):
            key = p.resolve()
            if key not in seen:
                seen.add(key)
                out.append(p)
    return sorted(out, key=lambda p: p.stat().st_mtime)

# Must stay in sync with CSV_FIELDS in telemetry_monitor.py.
NUMERIC = ("t_mono", "g", "ax", "ay", "az", "lx", "wx", "wy", "wz",
           "trust", "frozen", "heapk", "speed", "lat", "lon", "gacc",
           "pax", "pay", "paz", "pgx", "pgy", "pgz", "phead")

# Reference values for a stationary, flat unit, from remlicht_v1.ino.
GRAVITY_TOL = 0.05      # |accel| must be 1.00 +/- this, in g
GYRO_BIAS_TOL = 3.0     # per-axis mean rate while still, in deg/s
TRUST_MIN = 0.5         # mean complementary-filter trust while still
FROZEN_MAX_FRAC = 0.5   # fraction of still samples allowed to have frozen > 0
STILL_ACCEL_SD = 0.03   # |accel| stdev below this counts as "not moving", in g
MAX_BRAKE_RUN_S = 15.0  # longest plausible continuous brake, in seconds
GATE_HI = 0.12          # must match GATE_HI in remlicht_v1.ino

# --- travel-axis fit against GPS ------------------------------------------
G0 = 9.80665            # m/s^2 per g
AXIS_YAW_MAX = 20.0     # deg/s; above this the module is leaning, not tracking
AXIS_MIN_SAMPLES = 60   # below this the fit is fitting noise
AXIS_MIN_SPREAD = 0.08  # g; needs real acceleration events, not a steady roll
AXIS_LAG_RANGE = 2.0    # s of GPS lag to search either way
AXIS_LAG_STEP = 0.1

SPARK = "▁▂▃▄▅▆▇█"


def load(path):
    rows = list(csv.DictReader(open(path)))
    samples = []
    for r in rows:
        if r.get("kind") != "sample":
            continue
        out = dict(r)
        for k in NUMERIC:
            v = r.get(k, "")
            out[k] = float(v) if v not in ("", None) else None
        out["braking"] = r.get("braking") == "True"
        out["demo"] = r.get("demo") == "True"
        out["gyro"] = r.get("gyro") == "True"
        samples.append(out)
    events = [r for r in rows if r.get("kind") != "sample"]
    return samples, events


def col(samples, name):
    return [s[name] for s in samples if s.get(name) is not None]


def has(samples, *names):
    """True when every named column exists and carries data.

    Recordings made before the DEV_MODE telemetry block existed use a
    different schema (gx,gy,gz = gravity vector, no lx/trust/frozen). Running
    the stationary checks on those produces confident nonsense, so callers
    gate on this instead of assuming the columns are there.
    """
    return all(col(samples, n) for n in names)


def _solve(A, b):
    """Gauss-Jordan with partial pivoting. Returns None for a singular system.

    Small and hand-rolled on purpose: this project's only dependency is bleak,
    and pulling in numpy for one 4x4 solve would make the analyser refuse to
    run on a machine where the recording is perfectly readable.
    """
    n = len(b)
    M = [row[:] + [b[i]] for i, row in enumerate(A)]
    for c in range(n):
        p = max(range(c, n), key=lambda r: abs(M[r][c]))
        if abs(M[p][c]) < 1e-12:
            return None
        M[c], M[p] = M[p], M[c]
        pv = M[c][c]
        M[c] = [v / pv for v in M[c]]
        for r in range(n):
            if r != c and M[r][c]:
                f = M[r][c]
                M[r] = [v - f * w for v, w in zip(M[r], M[c])]
    return [M[i][n] for i in range(n)]


def fit_axis(rows):
    """Least-squares direction of travel in the sensor frame.

    Model:  target_i ~= a_i . f + c,  over the RAW accel vector a.

    Fitting against raw accel rather than the gravity-free vector looks wrong
    until you notice that gravity is what makes it work. The firmware keeps its
    travel axis perpendicular to gravity by construction (travel is horizontal),
    so the gravity component of a projects onto f as very nearly zero, and
    whatever constant leaks through is absorbed by the intercept c. That buys a
    fit that needs no reconstruction of the firmware's internal gravity
    estimate -- which cannot be reproduced faithfully from 10 Hz telemetry
    anyway, since the filter ran at 100 Hz.

    The assumption it does carry: the module's attitude relative to gravity is
    roughly constant across the samples used. Callers enforce that by feeding
    only low-yaw samples, i.e. straight-line riding.

    Returns (unit vector, |f| before normalising, r-squared) or None.
    """
    if len(rows) < AXIS_MIN_SAMPLES:
        return None
    # Design matrix for the normal equations of [fx, fy, fz, c].
    A = [[0.0] * 4 for _ in range(4)]
    b = [0.0] * 4
    for (ax, ay, az), y in rows:
        v = (ax, ay, az, 1.0)
        for i in range(4):
            for j in range(4):
                A[i][j] += v[i] * v[j]
            b[i] += v[i] * y
    sol = _solve(A, b)
    if sol is None:
        return None
    f = sol[:3]
    norm = math.sqrt(sum(c * c for c in f))
    if norm < 1e-6:
        return None

    ys = [y for _, y in rows]
    ybar = sum(ys) / len(ys)
    ss_tot = sum((y - ybar) ** 2 for y in ys)
    ss_res = sum((y - (a[0] * f[0] + a[1] * f[1] + a[2] * f[2] + sol[3])) ** 2
                 for a, y in rows)
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0
    return [c / norm for c in f], norm, r2


def gps_series(events):
    """(t, speed) fixes from the phone, in m/s, oldest first."""
    out = []
    for e in events:
        if e.get("kind") != "gps":
            continue
        t, v = e.get("t_mono", ""), e.get("speed", "")
        if t in ("", None) or v in ("", None):
            continue
        try:
            out.append((float(t), float(v)))
        except ValueError:
            continue
    return out


def gps_accel(fixes):
    """dv/dt in g at each fix, by central difference.

    Central rather than backward: a backward difference puts the derivative
    half a sample late, and at 1 Hz that is 500 ms of avoidable lag stacked on
    top of the lag the fix already carries.
    """
    out = []
    for i in range(1, len(fixes) - 1):
        (t0, v0), (t1, _), (t2, v2) = fixes[i - 1], fixes[i], fixes[i + 1]
        if t2 - t0 <= 0:
            continue
        out.append((t1, ((v2 - v0) / (t2 - t0)) / G0))
    return out


def interp(series, t):
    """Linear interpolation into a (t, value) series; None outside its span."""
    if not series or t < series[0][0] or t > series[-1][0]:
        return None
    lo, hi = 0, len(series) - 1
    while hi - lo > 1:
        mid = (lo + hi) // 2
        if series[mid][0] <= t:
            lo = mid
        else:
            hi = mid
    (t0, v0), (t1, v1) = series[lo], series[hi]
    if t1 == t0:
        return v0
    return v0 + (v1 - v0) * (t - t0) / (t1 - t0)


def travel_axis(samples, events, rep):
    """Check the learned travel axis against GPS, the one independent sensor.

    Everything else in a recording descends from the same accelerometer, so no
    internal check can catch a travel axis that points the wrong way: lx, g and
    trust all agree with each other by construction. GPS speed does not, and
    the angle between the axis the firmware is using and the axis GPS says it
    should be using is the whole point of recording GPS at all.
    """
    fixes = gps_series(events)
    if len(fixes) < 5:
        return
    accel = gps_accel(fixes)
    if len(accel) < 3:
        return

    print("\nTravel axis (GPS cross-check)")
    span = fixes[-1][0] - fixes[0][0]
    vmax = max(v for _, v in fixes)
    print(f"  {len(fixes)} GPS fixes over {span:.0f}s, top speed {vmax * 3.6:.1f} km/h")

    # Straight-line samples only: the fit assumes the module holds one attitude
    # relative to gravity, which a lean through a corner breaks.
    straight = [s for s in samples
                if s.get("wx") is not None
                and max(abs(s["wx"]), abs(s["wy"]), abs(s["wz"])) < AXIS_YAW_MAX
                and s.get("ax") is not None]

    # The device's own axis, recovered exactly: lx IS the projection the
    # firmware computed, so fitting the accel against it reads back the vector
    # that produced it -- no guessing about what the device thinks.
    dev_rows = [((s["ax"], s["ay"], s["az"]), s["lx"])
                for s in straight if s.get("lx") is not None]
    # What fitting lx against the accel actually recovers, which is not the
    # firmware's axis. On a straight line all linear acceleration lies along
    # ONE direction, so the data has rank 1 there and cannot separate "the axis
    # is 40 degrees off" from "the axis is right but every reading is 77% of
    # true" -- they produce identical lx. The direction that comes out is
    # therefore the direction of travel, not the firmware's axis.
    #
    # The LENGTH is the useful half. With lx = a_lon * (fwd_true . fwd_dev),
    # the fitted vector comes out as cos(error) * fwd_true, so its norm is
    # |cos(error)| directly: the fraction of real braking the firmware sees.
    # That needs no GPS at all -- GPS is what supplies the true direction to
    # write back, and the sign that tells a reversed axis from a correct one.
    dev = fit_axis(dev_rows)
    gain = None
    if dev:
        f, gain, r2 = dev
        print(f"  firmware meet     : {gain * 100:.0f}% van de echte versnelling  (R2 {r2:.3f})")
    elif dev_rows:
        lxs = [y for _, y in dev_rows]
        if max(lxs) - min(lxs) < 0.02:
            gain = 0.0
            print("  firmware meet     : niets -- lx staat de hele rit vlak")

    # GPS lag is real and variable -- the fix describes where you were, not
    # where you are. Scanning for it costs nothing and leaving it uncorrected
    # would smear every brake event across the fit.
    best = None
    for i in range(int(-AXIS_LAG_RANGE / AXIS_LAG_STEP), int(AXIS_LAG_RANGE / AXIS_LAG_STEP) + 1):
        lag = i * AXIS_LAG_STEP
        rows = []
        for s in straight:
            y = interp(accel, s["t_mono"] + lag)
            if y is not None:
                rows.append(((s["ax"], s["ay"], s["az"]), y))
        fit = fit_axis(rows)
        if fit and (best is None or fit[2] > best[1][2]):
            best = (lag, fit, len(rows))

    if best is None:
        rep.warn("not enough overlapping GPS and IMU data to fit a travel axis")
        return
    lag, (f, norm, r2), n = best

    ys = [y for y in (interp(accel, s["t_mono"] + lag) for s in straight) if y is not None]
    spread = (max(ys) - min(ys)) if ys else 0.0

    print(f"  GPS zegt          : [{f[0]:+.2f}, {f[1]:+.2f}, {f[2]:+.2f}]  "
          f"(R2 {r2:.3f}, lag {lag:+.1f}s, {n} samples)")

    if spread < AXIS_MIN_SPREAD:
        rep.warn("GPS shows almost no acceleration in this ride",
                 f"dv/dt spans only {spread:.03f} g -- brake and accelerate harder")
        return
    if r2 < 0.3:
        rep.warn("GPS and accelerometer barely agree", f"R2 {r2:.2f}; treat the axis below as a guess")

    if gain is None:
        rep.warn("could not measure how much of the acceleration the firmware sees")
    else:
        angle = math.degrees(math.acos(max(0.0, min(1.0, abs(gain)))))
        # Sign, which the norm cannot carry: if the fitted lx direction opposes
        # the direction GPS says the bike is going, the axis is not merely off
        # by some angle, it is pointing backwards -- and then every brake is
        # read as acceleration and every sprint as a brake.
        reversed_axis = bool(dev) and sum(a * b for a, b in zip(dev[0], f)) < 0

        if reversed_axis:
            rep.fail("travel axis points BACKWARDS",
                     "braking and accelerating are swapped")
        elif gain < 0.05:
            rep.fail("firmware measures none of the acceleration GPS can see",
                     f"lx flat while GPS spans {spread:.2f} g -- axis is perpendicular to travel")
        elif angle < 15:
            rep.ok("travel axis agrees with GPS",
                   f"{angle:.0f} graden off, {gain * 100:.0f}% of real braking measured")
        else:
            rep.fail("travel axis is off",
                     f"{angle:.0f} graden off -- braking reads as {gain * 100:.0f}% of its true size")
    print(f"  Zet hem goed met  : FWD {f[0]:.3f},{f[1]:.3f},{f[2]:.3f}")


def spark(values, width=60):
    """One-line sparkline; returns '' for an empty or flat-empty series."""
    if not values:
        return ""
    step = max(1, len(values) // width)
    buckets = [values[i:i + step] for i in range(0, len(values), step)][:width]
    lo, hi = min(values), max(values)
    if hi - lo < 1e-9:
        return SPARK[0] * len(buckets)
    scale = (len(SPARK) - 1) / (hi - lo)
    return "".join(SPARK[int((st.mean(b) - lo) * scale)] for b in buckets)


class Report:
    def __init__(self):
        self.failed = False

    def line(self, status, text, detail=""):
        if status == "FAIL":
            self.failed = True
        pad = f"  ({detail})" if detail else ""
        print(f"  [{status:4}] {text}{pad}")

    def ok(self, text, detail=""):
        self.line("ok", text, detail)

    def warn(self, text, detail=""):
        self.line("WARN", text, detail)

    def fail(self, text, detail=""):
        self.line("FAIL", text, detail)


def analyse(path):
    samples, events = load(path)
    rep = Report()

    print(f"\n=== {Path(path).name} ===")
    if not samples:
        rep.fail("no sample rows in this file")
        return rep

    span = samples[-1]["t_mono"] - samples[0]["t_mono"] if len(samples) > 1 else 0.0
    rate = (len(samples) - 1) / span if span > 0 else 0.0
    print(f"{len(samples)} samples over {span:.1f}s ({rate:.1f} Hz), "
          f"{len(events)} events")

    # --- recording validity -------------------------------------------------
    print("\nRecording")
    if any(s["demo"] for s in samples):
        rep.fail("DEMO MODE: no IMU was found, 'g' is a synthetic wave",
                 "nothing below is a measurement")
        return rep
    rep.ok("real IMU data (demo=false)")

    modern = has(samples, "lx", "trust", "frozen")
    if not modern:
        rep.warn("old CSV schema: no lx/trust/frozen columns",
                 "pre-DEV_MODE recording, stationary checks skipped")

    n_nogyro = sum(1 for s in samples if not s["gyro"])
    if n_nogyro == len(samples):
        rep.warn("gyro flag never set", "no gyro data in this recording")
    elif n_nogyro:
        rep.warn("gyro not available in some samples", f"{n_nogyro}/{len(samples)}")
    if rate and not (5 <= rate <= 15):
        rep.warn("sample rate is not the expected 10 Hz", f"{rate:.1f} Hz")

    heap = col(samples, "heapk")
    if heap and min(heap) < 40:
        rep.warn("free heap got low", f"min {min(heap):.0f} KiB")

    # --- orientation --------------------------------------------------------
    mag = [(s["ax"] ** 2 + s["ay"] ** 2 + s["az"] ** 2) ** 0.5 for s in samples
           if None not in (s["ax"], s["ay"], s["az"])]
    # Only claim stationarity on the schema whose accel columns are known to
    # carry raw, un-filtered readings. On the old schema a constant az=1.00
    # looks stationary even during a ride.
    still = modern and bool(mag) and st.pstdev(mag) < STILL_ACCEL_SD

    # GPS overrides the guess in both directions, and it is right when they
    # disagree. |accel| barely moves during braking that is perpendicular to
    # gravity -- a 0.34 g brake only lifts a 1.037 g magnitude to 1.09 -- so a
    # real ride can slip under the stdev threshold and get judged against
    # standing-still expectations. A speed reading settles it outright.
    fixes = gps_series(events)
    if fixes:
        moving = [v for _, v in fixes if v > 1.0]        # m/s; walking pace
        if len(moving) > max(3, len(fixes) // 10):
            still = False

    print("\nOrientation")
    if mag:
        m = st.mean(mag)
        if abs(m - 1.0) <= GRAVITY_TOL:
            rep.ok("accelerometer scale looks right", f"|accel| {m:.3f} g")
        else:
            rep.fail("|accel| is not 1 g -- wrong range setting or a dead axis",
                     f"{m:.3f} g")

        # The magnitude gate feeds |a| through linMag = sqrt(2*(|a|-1)) and
        # shuts completely above GATE_HI. A resting |a| past this bound makes
        # the firmware read a permanent phantom acceleration, so the gate can
        # never open and the tilt reference runs on the gyro forever.
        #
        # v0.5.1 divides |a| by the measured resting magnitude before that
        # comparison, which is exactly what stops this from happening -- so the
        # check only applies to firmware that does not. Deciding which is which
        # from a CSV alone is not possible (accelScale is not in the telemetry
        # frame), so a recording that is otherwise healthy is taken as evidence
        # the normalisation is in place: a firmware without it cannot hold
        # trust near 1 while carrying this much scale error, since the very
        # same number is what forces trust to zero.
        jam = 1.0 + GATE_HI ** 2 / 2
        trust_ok = has(samples, "trust") and st.mean(col(samples, "trust")) > TRUST_MIN
        if m > jam and not trust_ok:
            rep.fail("|accel| at rest jams the tilt-rejection gate shut",
                     f"{m:.3f} g > {jam:.4f} g, phantom "
                     f"{(2 * (m - 1)) ** 0.5:.2f} g vs GATE_HI {GATE_HI}")
        elif m > jam:
            rep.ok("scale error is being normalised out (v0.5.1+)",
                   f"|accel| {m:.3f} g would jam the gate untreated, trust holds at "
                   f"{st.mean(col(samples, 'trust')):.2f}")

        means = {a: st.mean(col(samples, a)) for a in ("ax", "ay", "az")}
        up = max(means, key=lambda a: abs(means[a]))
        if up != "az":
            rep.warn(f"gravity mostly on {up}, not az",
                     ", ".join(f"{a} {v:+.2f}" for a, v in means.items()))
        else:
            # Z-down is supported: runCalibration() seeds gravX/Y/Z from the
            # measured mean rather than assuming (0,0,+1).
            side = "z-up" if means["az"] > 0 else "z-down (upside down, supported)"
            rep.ok(f"mounted {side}", f"az {means['az']:+.2f} g")

    # --- stationary checks --------------------------------------------------
    if not modern:
        state = "cannot tell from this schema"
    elif still:
        state = "looks stationary"
    else:
        state = "moving -- stationary checks skipped"
    print(f"\nMotion  ({state})")
    if mag:
        rep.ok("accel magnitude spread", f"sd {st.pstdev(mag):.3f} g")

    if still:
        for axis in ("wx", "wy", "wz"):
            v = col(samples, axis)
            if not v:
                continue
            bias = st.mean(v)
            if abs(bias) <= GYRO_BIAS_TOL:
                rep.ok(f"{axis} bias within tolerance", f"{bias:+.1f} deg/s")
            else:
                rep.fail(f"{axis} reads {bias:+.1f} deg/s while standing still",
                         "gyro bias is not calibrated out")

        trust = col(samples, "trust")
        if trust:
            m = st.mean(trust)
            if m >= TRUST_MIN:
                rep.ok("filter trusts the accelerometer", f"mean trust {m:.2f}")
            else:
                rep.fail("filter distrusts the accelerometer while still",
                         f"mean trust {m:.2f}, expected ~1.00")

        frozen = col(samples, "frozen")
        if frozen:
            frac = sum(1 for f in frozen if f > 0) / len(frozen)
            if frac <= FROZEN_MAX_FRAC:
                rep.ok("gravity estimate keeps updating",
                       f"frozen in {frac:.0%} of samples")
            else:
                rep.fail("gravity estimate is frozen while still",
                         f"{frac:.0%} of samples, up to {max(frozen):.0f} ms")

        lx = col(samples, "lx")
        if lx:
            worst = max(lx, key=abs)
            if abs(worst) < 0.1:
                rep.ok("no phantom longitudinal accel", f"|lx| max {abs(worst):.2f} g")
            else:
                rep.fail("phantom longitudinal accel while still",
                         f"lx swings to {worst:+.2f} g, expected ~0.00")

    # --- brake decision -----------------------------------------------------
    print("\nBrake decision")
    on = sum(1 for s in samples if s["braking"])
    edges = [e for e in events if e.get("kind", "").startswith("edge_")]
    g = col(samples, "g")
    if g:
        print(f"         g    {spark(g)}  0..{max(g):.2f}")
    lx = col(samples, "lx")
    if lx:
        print(f"         lx   {spark(lx)}  {min(lx):+.2f}..{max(lx):+.2f}")

    detail = f"{on}/{len(samples)} samples, {len(edges)} edges"
    if still and on:
        rep.fail("brake light fires while standing still", detail)
    elif still:
        rep.ok("brake light stays off while standing still", detail)
    else:
        rep.ok("braking active", detail)

    # A brake light that stays on for a long stretch is stuck, not braking:
    # even a hard stop from 30 km/h is over in a few seconds.
    longest, t_run = 0.0, 0.0
    for a, b in zip(samples, samples[1:]):
        if a["braking"]:
            t_run += b["t_mono"] - a["t_mono"]
            longest = max(longest, t_run)
        else:
            t_run = 0.0
    if longest > MAX_BRAKE_RUN_S:
        rep.fail("brake light stays on far longer than any real brake",
                 f"{longest:.0f}s continuously")

    # Ground-truth marks, from the terminal or the phone's hold-to-mark buttons.
    marks = [e for e in events if e.get("kind", "").startswith("mark_")]
    coast = [e for e in events if e.get("kind", "").startswith("coast_")]
    if marks:
        print(f"\n{len(marks)} ground-truth marks -- see telemetry_monitor.py "
              "for the live latency report")
    if coast:
        print(f"{len(coast)} coasting marks")

    # The only check here that does not descend from the accelerometer under
    # test. Runs last because it is the one worth reading first.
    travel_axis(samples, events, rep)

    print()
    return rep


def _js(obj):
    """JSON for a <script> block. json.dumps leaves "</" alone, which would
    close the tag early, so that sequence is split."""
    return json.dumps(obj).replace("</", "<\\/")


def build_html(paths, out, announce=True, manifest=()):
    """Bake the given recordings into a standalone copy of the browser view.

    `paths` are embedded in the file itself, so it works with no server.
    `manifest` entries are only named; the page fetches them on demand, which
    is what --serve uses so every recording is selectable without embedding
    megabytes of CSV in one page.

    announce=False when serving: the file lands in a temp directory the reader
    is never meant to open by hand, so naming that path would only mislead.
    """
    if not TEMPLATE.exists():
        sys.exit(f"template missing: {TEMPLATE}")
    template = TEMPLATE.read_text()
    for token in ("__BUILTIN__", "__MANIFEST__"):
        if token not in template:
            sys.exit(f"template has no {token} placeholder: {TEMPLATE}")
    html = template.replace(
        "__BUILTIN__", _js([{"name": p.name, "csv": p.read_text()} for p in paths]))
    html = html.replace("__MANIFEST__", _js(list(manifest)))
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html)
    if announce:
        kb = out.stat().st_size / 1024
        print(f"\nWrote {out} ({kb:.0f} KiB) with {len(paths)} recording(s) built in.")
        print("Open it in a browser; drag any other telemetry_*.csv onto the page.\n")


class QuietHandler(SimpleHTTPRequestHandler):
    """Same as the stdlib handler, minus a log line per request.

    It also declares UTF-8 on text responses. Without that header a browser
    falls back to windows-1252 and every degree sign and em dash in the page
    renders as mojibake -- which does not happen when the same file is opened
    over file://, so it only shows up once you serve it.
    """

    def log_message(self, *_args):
        pass

    def guess_type(self, path):
        ctype = super().guess_type(path)
        if ctype.startswith("text/") and "charset=" not in ctype:
            return ctype + "; charset=utf-8"
        return ctype


def serve(analysed, others, port):
    """Serve the page plus every recording, in its own directory.

    `analysed` is embedded so the first view needs no round-trip; `others` are
    copied in and offered by name, fetched only when the reader picks one.
    """
    tmp = Path(tempfile.mkdtemp(prefix="remlicht-telemetry-"))
    csv_dir = tmp / "csv"
    csv_dir.mkdir()
    manifest = []
    for p in others:
        shutil.copy2(p, csv_dir / p.name)
        manifest.append({"name": p.name, "url": "csv/" + p.name})
    build_html(analysed, tmp / "index.html", announce=False, manifest=manifest)

    handler = partial(QuietHandler, directory=str(tmp))
    # Bound to loopback on purpose: this is a local viewer, not something that
    # should answer to the rest of the network.
    httpd = ThreadingHTTPServer(("127.0.0.1", port), handler)
    url = f"http://127.0.0.1:{httpd.server_address[1]}/"

    total = len(analysed) + len(manifest)
    print(f"Serving {total} recording(s) on {url}")
    print("Pick one in the page, or drag any other telemetry_*.csv onto it.")
    print("Ctrl-C to stop.")
    webbrowser.open(url)

    # serve_forever() must be stopped from another thread, and relying on
    # KeyboardInterrupt alone leaves the process alive under a plain SIGINT.
    def stop(*_):
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    try:
        httpd.serve_forever()
    finally:
        httpd.server_close()
        shutil.rmtree(tmp, ignore_errors=True)
        print("\nStopped.")


def main():
    args = sys.argv[1:]
    want_html = "--html" in args
    want_serve = "--serve" in args
    out = DEFAULT_HTML_OUT
    port = 0  # 0 = let the OS pick a free port
    if "--out" in args:
        i = args.index("--out")
        if i + 1 >= len(args):
            sys.exit("--out needs a path")
        out = Path(args[i + 1])
        del args[i:i + 2]
    if "--port" in args:
        i = args.index("--port")
        if i + 1 >= len(args):
            sys.exit("--port needs a number")
        try:
            port = int(args[i + 1])
        except ValueError:
            sys.exit(f"--port needs a number, got {args[i + 1]!r}")
        del args[i:i + 2]
    args = [a for a in args if a not in ("--html", "--serve")]

    known = find_recordings()
    if args:
        paths = [Path(p) for p in args]
    elif known:
        # Newest, because that is almost always the run you just made.
        paths = [known[-1]]
    else:
        sys.exit(f"no telemetry_*.csv found in {DATA_DIR}/ or the current directory")

    failed = False
    for p in paths:
        if not p.exists():
            sys.exit(f"no such file: {p}")
        failed |= analyse(p).failed

    if want_html:
        build_html(paths, out)

    # The verdict goes out before serving, because serve() blocks until Ctrl-C.
    if failed:
        print("Verdict: this recording has problems (see FAIL above).\n")
    else:
        print("Verdict: nothing wrong found.\n")

    if want_serve:
        chosen = {p.resolve() for p in paths}
        serve(paths, [p for p in known if p.resolve() not in chosen], port)

    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
