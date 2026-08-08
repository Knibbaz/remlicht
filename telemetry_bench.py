#!/usr/bin/env python3
"""
Test brake-detection strategies against recorded rides, before flashing any.

Run:
    python3 telemetry_bench.py                       # every recording found
    python3 telemetry_bench.py telemetry/rit.csv
    python3 telemetry_bench.py --fwd -0.966,0.043,0.256

Why this exists
    A detection rule can only be judged against what the vehicle was actually
    doing, and the vehicle is the one thing the accelerometer cannot tell you.
    GPS can: speed gives braking, and the rate the heading turns gives
    cornering. So every moment of a ride gets labelled from GPS alone --
    BRAKING, ACCELERATING, CORNERING or STEADY -- and a candidate rule is
    scored on how its output lines up with labels it never saw.

    That makes the two failure modes measurable separately, which matters
    because they trade off against each other:
      - a rule that misses real braking is a brake light that does not work
      - a rule that fires while cornering hard is worse than useless: it
        teaches the traffic behind you that the light means nothing

The honest limits
    - Telemetry is ~8 Hz; the firmware filters at 100 Hz. Slow verdicts (which
      events fire) are robust, exact edge timing is not.
    - WHICH RESULTS TO TRUST. The output filter here has the firmware's time
      constant, so it is right in continuous time -- but the INPUT is not. The
      firmware averages 100 Hz samples, while a recording holds instantaneous
      snapshots at 8 Hz with everything above 4 Hz aliased into them. Road
      buzz and pothole ring therefore arrive here unattenuated and unrepeatable.
      So:
        cornering  TRUSTWORTHY. A corner is a sustained, low-frequency force
                   that survives decimation intact.
        braking    TRUSTWORTHY, same reason.
        bumps      NOT TRUSTWORTHY in absolute terms. The KUIL column counts
                   real events but its magnitude is inflated by aliasing, and
                   the vibration-heavy recordings are where the counts inflate
                   most. Use it to compare strategies against each other on
                   equal footing, never as a prediction of how often the light
                   will flicker on a rough road.
    - GPS heading is noise below roughly 3 m/s, so slow corners are dropped
      rather than guessed at. The recordings so far hold only a handful of
      hard corners, which is enough to catch a rule that fires on every one of
      them and not enough to separate two rules that each fire on one.
    - Labels come from GPS with its own ~0.5 s lag, estimated per recording and
      corrected for.

Adding a strategy
    Write a function taking (samples, ctx) and returning [(t, brakeG)], then
    add it to STRATEGIES. Everything else -- labelling, alignment, scoring --
    is shared, so two rules are compared on identical ground.
"""

import argparse
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import telemetry_analyze as A

G0 = 9.80665
GATE_LO, GATE_HI = 0.05, 0.12          # remlicht_v1.ino
FILTER_MS = 180.0
FREEZE_MS = 8000.0

# --- labelling thresholds --------------------------------------------------
BRAKE_G = -0.08         # dv/dt below this is a real brake
PULL_G = 0.08           # above this is real acceleration
CORNER_G = 0.15         # lateral acceleration above this is a hard corner
CORNER_MIN_SPEED = 3.0  # m/s; below this GPS heading is noise, not a heading
BUMP_G = 0.25           # vertical spike above this is a pothole, not braking
LABEL_PAD = 1.5         # s of slack around a labelled event


# ===========================================================================
# Ground truth from GPS
# ===========================================================================

def gps_track(events):
    out = []
    for e in events:
        if e.get("kind") != "gps":
            continue
        try:
            out.append((float(e["t_mono"]), float(e["lat"]), float(e["lon"]), float(e["speed"])))
        except (TypeError, ValueError, KeyError):
            continue
    return out


def bearing(p, q):
    la1, lo1, la2, lo2 = map(math.radians, (p[1], p[2], q[1], q[2]))
    dl = lo2 - lo1
    y = math.sin(dl) * math.cos(la2)
    x = math.cos(la1) * math.sin(la2) - math.sin(la1) * math.cos(la2) * math.cos(dl)
    return math.degrees(math.atan2(y, x)) % 360


def lateral_series(track):
    """Lateral acceleration in g, as v * (heading rate).

    Over three fixes rather than two: at 1 Hz a two-point heading rate is
    mostly quantisation. Dropped below CORNER_MIN_SPEED, where the heading
    between two fixes a few metres apart says nothing about where the vehicle
    was pointing.
    """
    out = []
    for i in range(1, len(track) - 1):
        p, c, q = track[i - 1], track[i], track[i + 1]
        dt = q[0] - p[0]
        if dt <= 0 or c[3] < CORNER_MIN_SPEED:
            continue
        turn = (bearing(c, q) - bearing(p, c) + 540) % 360 - 180
        out.append((c[0], c[3] * math.radians(turn / dt) / G0))
    return out


def bump_spans(steps):
    """Potholes and expansion joints, which GPS cannot see at all.

    A corner is a sustained sideways force and shows up in the heading; a bump
    is a short spike ALONG GRAVITY and shows up nowhere in GPS -- the vehicle
    keeps going in the same direction at the same speed. So this label has to
    come from the accelerometer, which makes it weaker evidence than the
    others: it is the sensor under test labelling its own input. Kept anyway,
    because a rule that fires on every pothole is worth spotting even if the
    labelling is imperfect.

    The test is the vertical component of the gravity-free acceleration, which
    a longitudinal brake barely touches.
    """
    out = []
    for st in steps:
        grav, d = st["grav"], st["d"]
        gn = math.sqrt(sum(c * c for c in grav))
        if gn < 1e-6:
            continue
        vert = sum(a * b for a, b in zip(d, grav)) / gn
        if abs(vert) > BUMP_G:
            out.append((st["t"] - 0.4, st["t"] + 0.4))
    return merge(out)


def label_spans(accel, lateral, lag):
    """Time spans where the vehicle was doing something worth naming.

    Shifted by -lag so the labels sit where the ACCELEROMETER saw the event,
    not where the GPS fix reported it.
    """
    spans = {"brake": [], "pull": [], "corner": []}
    for series, key, test in ((accel, "brake", lambda v: v < BRAKE_G),
                              (accel, "pull", lambda v: v > PULL_G),
                              (lateral, "corner", lambda v: abs(v) > CORNER_G)):
        for t, v in series:
            if test(v):
                spans[key].append((t - lag - LABEL_PAD, t - lag + LABEL_PAD))
    return {k: merge(v) for k, v in spans.items()}


def merge(spans):
    if not spans:
        return []
    spans = sorted(spans)
    out = [list(spans[0])]
    for a, b in spans[1:]:
        if a <= out[-1][1]:
            out[-1][1] = max(out[-1][1], b)
        else:
            out.append([a, b])
    return [tuple(x) for x in out]


def inside(spans, t):
    return any(a <= t <= b for a, b in spans)


# ===========================================================================
# Shared front end: gravity estimate, which every strategy needs
# ===========================================================================

def gravity_track(samples, ascale):
    """The firmware's complementary filter, run over the recording.

    Shared rather than repeated inside each strategy, so a comparison measures
    the DECISION RULE and not two slightly different reconstructions of the
    same tilt reference.
    """
    out = []
    grav = None
    frozen = None
    prev_t = None
    for s in samples:
        if s.get("ax") is None:
            continue
        t = s["t_mono"]
        if prev_t is None or grav is None:
            prev_t, grav = t, [s["ax"], s["ay"], s["az"]]
            continue
        dt = t - prev_t
        prev_t = t
        if dt <= 0 or dt > 1.0:
            continue
        ax, ay, az = s["ax"], s["ay"], s["az"]
        mag = math.sqrt(ax * ax + ay * ay + az * az)
        magN = mag / ascale
        wx, wy, wz = (s.get(k) or 0.0 for k in ("wx", "wy", "wz"))
        rx, ry, rz = (math.radians(w) for w in (wx, wy, wz))
        n0 = math.sqrt(sum(v * v for v in grav))
        p = [grav[0] - (ry * grav[2] - rz * grav[1]) * dt,
             grav[1] - (rz * grav[0] - rx * grav[2]) * dt,
             grav[2] - (rx * grav[1] - ry * grav[0]) * dt]
        n1 = math.sqrt(sum(v * v for v in p))
        if n1 > 1e-6:
            p = [v * n0 / n1 for v in p]
        grav = p
        d = [ax - grav[0], ay - grav[1], az - grav[2]]
        lin = max(math.sqrt(sum(v * v for v in d)), math.sqrt(2.0 * max(0.0, magN - 1.0)))
        trust = min(1.0, max(0.0, 1.0 - (lin - GATE_LO) / (GATE_HI - GATE_LO)))
        now_ms = t * 1000.0
        if trust < 0.05:
            frozen = now_ms if frozen is None else frozen
            trust = max(trust, min(1.0, max(0.0, (now_ms - frozen - FREEZE_MS) / FREEZE_MS)))
        else:
            frozen = None
        aG = min(1.0, dt / 2.0) * trust
        for k in range(3):
            grav[k] += ([ax, ay, az][k] - grav[k]) * aG
        out.append({"t": t, "dt": dt, "a": (ax, ay, az), "grav": tuple(grav),
                    "d": tuple(d), "mag": mag, "magN": magN,
                    "w": (wx, wy, wz), "trust": trust})
    return out


def ema(points, tau_ms=FILTER_MS):
    """The firmware's output filter, applied to a [(t, raw)] series."""
    out, v, prev = [], 0.0, None
    for t, raw in points:
        dt = 0.1 if prev is None else max(0.0, t - prev)
        prev = t
        v += (raw - v) * min(1.0, dt * 1000.0 / tau_ms)
        out.append((t, v))
    return out


def split(step, fwd):
    """Longitudinal and lateral components of the gravity-free acceleration."""
    d, grav = step["d"], step["grav"]
    lon = sum(a * b for a, b in zip(d, fwd))
    gn2 = sum(c * c for c in grav)
    k = sum(a * b for a, b in zip(d, grav)) / gn2 if gn2 > 1e-6 else 0.0
    h = [d[i] - grav[i] * k for i in range(3)]          # horizontal part
    side = [h[i] - lon * fwd[i] for i in range(3)]      # minus the longitudinal
    return lon, math.sqrt(sum(v * v for v in side))


def yaw_rate(step):
    """Angular rate about the gravity axis, in deg/s -- i.e. cornering."""
    grav, w = step["grav"], step["w"]
    gn = math.sqrt(sum(c * c for c in grav))
    return sum(a * b for a, b in zip(w, grav)) / gn if gn > 1e-6 else 0.0


# ===========================================================================
# Strategies
# ===========================================================================

def s_current(steps, ctx):
    """v0.5.1 as it stands: project, then scale by the magnitude gate."""
    raw = []
    for st in steps:
        lon, _ = split(st, ctx["fwd"])
        r = max(0.0, -lon)
        conf = min(1.0, max(0.0, max(0.0, st["magN"] - 1.0) / max(1e-4, 0.5 * lon * lon)))
        raw.append((st["t"], r * conf))
    return ema(raw)


def s_plain(steps, ctx):
    """Projection only. The baseline the gate is supposed to improve on."""
    return ema([(st["t"], max(0.0, -split(st, ctx["fwd"])[0])) for st in steps])


def s_yaw(steps, ctx):
    """Projection, suppressed while the unit is yawing.

    A corner is a rotation, and the gyro measures rotation directly -- so
    unlike the magnitude gate this does not have to infer cornering from the
    very signal it is trying to clean. Fades out between 10 and 30 deg/s
    rather than switching, so a gentle bend does not chop the signal in half.
    """
    raw = []
    for st in steps:
        lon, _ = split(st, ctx["fwd"])
        y = abs(yaw_rate(st))
        w = min(1.0, max(0.0, (30.0 - y) / 20.0))
        raw.append((st["t"], max(0.0, -lon) * w))
    return ema(raw)


def s_lateral(steps, ctx):
    """Projection, suppressed when the horizontal force is mostly sideways.

    Needs no gyro at all: in a corner the horizontal acceleration points across
    the direction of travel, and in a brake it points along it. The ratio says
    which without measuring rotation.
    """
    raw = []
    for st in steps:
        lon, side = split(st, ctx["fwd"])
        r = max(0.0, -lon)
        w = min(1.0, max(0.0, (abs(lon) - 0.5 * side) / max(abs(lon), 1e-3))) if r > 0 else 0.0
        raw.append((st["t"], r * w))
    return ema(raw)


def s_yaw_and_mag(steps, ctx):
    """Both gates: the magnitude confidence AND the yaw fade."""
    raw = []
    for st in steps:
        lon, _ = split(st, ctx["fwd"])
        r = max(0.0, -lon)
        conf = min(1.0, max(0.0, max(0.0, st["magN"] - 1.0) / max(1e-4, 0.5 * lon * lon)))
        y = abs(yaw_rate(st))
        w = min(1.0, max(0.0, (30.0 - y) / 20.0))
        raw.append((st["t"], r * conf * w))
    return ema(raw)


STRATEGIES = {
    "current (v0.5.1)": s_current,
    "projectie alleen": s_plain,
    "+ yaw-onderdrukking": s_yaw,
    "+ lateraal-ratio": s_lateral,
    "yaw + magnitude": s_yaw_and_mag,
}


# ===========================================================================
# Scoring
# ===========================================================================

def runs_above(series, threshold):
    out, start, prev = [], None, False
    for t, v in series:
        on = v > threshold
        if on and not prev:
            start = t
        elif prev and not on and start is not None:
            out.append((start, t))
            start = None
        prev = on
    if start is not None and series:
        out.append((start, series[-1][0]))
    return out


def score(series, labels, threshold):
    """How a strategy's output lines up with labels it never saw."""
    fired = runs_above(series, threshold)
    hit = sum(1 for a, b in labels["brake"]
              if any(x < b and y > a for x, y in fired))
    corner_fp = sum(1 for a, b in fired
                    if inside(labels["corner"], (a + b) / 2)
                    and not inside(labels["brake"], (a + b) / 2))
    pull_fp = sum(1 for a, b in fired
                  if inside(labels["pull"], (a + b) / 2)
                  and not inside(labels["brake"], (a + b) / 2))
    bump_fp = sum(1 for a, b in fired
                  if inside(labels.get("bump", []), (a + b) / 2)
                  and not inside(labels["brake"], (a + b) / 2))
    clean = sum(1 for a, b in fired if inside(labels["brake"], (a + b) / 2))
    return {"fired": len(fired), "hit": hit, "brakes": len(labels["brake"]),
            "corner_fp": corner_fp, "pull_fp": pull_fp, "bump_fp": bump_fp,
            "clean": clean, "corners": len(labels["corner"])}


def bench(path, fwd, threshold):
    samples, events = A.load(path)
    samples = [s for s in samples if s.get("ax") is not None]
    track = gps_track(events)
    accel = A.gps_accel(A.gps_series(events))
    if len(accel) < 5 or len(track) < 5:
        print(f"\n=== {Path(path).name}: te weinig GPS om tegen te toetsen")
        return
    fit = A.fit_vs_gps(samples, accel)
    lag = fit[3] if fit else 0.6
    use_fwd = fwd or (fit[0] if fit else (1.0, 0.0, 0.0))
    mags = sorted(math.sqrt(s["ax"] ** 2 + s["ay"] ** 2 + s["az"] ** 2) for s in samples)
    ascale = mags[len(mags) // 2]

    steps = gravity_track(samples, ascale)
    labels = label_spans(accel, lateral_series(track), lag)
    labels["bump"] = bump_spans(steps)
    ctx = {"fwd": use_fwd}

    print(f"\n=== {Path(path).name}")
    print(f"    as [{use_fwd[0]:+.3f},{use_fwd[1]:+.3f},{use_fwd[2]:+.3f}]  "
          f"gps-lag {lag:+.1f}s  drempel {threshold:.2f} g")
    print(f"    GPS ziet {len(labels['brake'])} remacties, {len(labels['corner'])} harde bochten, "
          f"{len(labels['pull'])} keer optrekken; accel ziet {len(labels['bump'])} klappen")
    print(f"    {'strategie':22s} {'gevonden':>9} {'gemist':>7} {'BOCHT':>6} {'KUIL':>5} {'gas':>4} {'schoon':>8}")
    for name, fn in STRATEGIES.items():
        r = score(fn(steps, ctx), labels, threshold)
        print(f"    {name:22s} {r['hit']:4d}/{r['brakes']:<4d} "
              f"{r['brakes'] - r['hit']:7d} {r['corner_fp']:6d} {r['bump_fp']:5d} "
              f"{r['pull_fp']:4d} {r['clean']:4d}/{r['fired']:<3d}")


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("paths", nargs="*", help="recordings (default: all found)")
    p.add_argument("--fwd", help="travel axis x,y,z (default: fitted from each ride's GPS)")
    p.add_argument("--threshold", type=float, default=0.12, help="thresholdLight in g")
    args = p.parse_args()

    fwd = None
    if args.fwd:
        fwd = tuple(float(x) for x in args.fwd.split(","))
        n = math.sqrt(sum(c * c for c in fwd))
        fwd = tuple(c / n for c in fwd)

    paths = args.paths or [str(x) for x in A.find_recordings()]
    if not paths:
        print("geen opnames gevonden")
        return 1
    print("BOCHT-FP is de kolom die telt: hoe vaak het licht aanging in een harde")
    print("bocht zonder dat er geremd werd. schoon = van alle keren dat het licht")
    print("aanging, hoeveel er remmen bevatten.")
    for path in paths:
        bench(path, fwd, args.threshold)
    return 0


if __name__ == "__main__":
    sys.exit(main())
