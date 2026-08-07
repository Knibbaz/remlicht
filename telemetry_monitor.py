#!/usr/bin/env python3
"""
Live telemetry monitor AND controller for the smart brake light.

Setup (once):
    pip3 install bleak

Run:
    python3 telemetry_monitor.py

Logging & latency check:
    Every telemetry sample is appended to a timestamped CSV file
    (telemetry_YYYYmmdd_HHMMSS.csv) in the current directory, including the
    raw accel (ax,ay,az), the gravity-free lx, the gyro rates (wx,wy,wz) and
    the complementary-filter state (gyro, trust, frozen) when the firmware
    runs in DEV_MODE.

    A device with no IMU is rejected before logging starts: the firmware
    reports "demo":true in its DEVINFO characteristic, and recording a
    synthetic wave produces a file that is indistinguishable from a real
    session while containing no measurement at all.

    While it's running, mark what you actually did with your hand/foot:
        Type: B  + Enter   -> "I am braking NOW" (ground truth ON)
        Type: N  + Enter   -> "I stopped braking NOW" (ground truth OFF)
    Each mark is written to the CSV too, and the script prints how long it
    took the firmware to notice (or how early it fired, negative = the
    firmware detected braking BEFORE you pressed B, i.e. a false positive
    from e.g. tilting the housing).

Live view on your phone (--serve):
    Starts an HTTPS server and prints a URL to open on the phone. That page
    shows the live chart, sends GPS speed back, and offers press-and-hold
    marking -- none of which a terminal on a bike can do. See
    telemetry_server.py for the hotspot and certificate setup, which you want
    to have read BEFORE you are standing outside with a bike.

    GPS matters more than it looks. Everything else recorded here is derived
    from the one accelerometer under test, so nothing in a recording can
    contradict anything else in it. GPS speed is independent, and dv/dt from
    it is what the measured brake force can finally be checked against.

    If your phone can run Web Bluetooth (Bluefy or WebBLE on iOS, Chrome on
    Android) the same page connects to the ESP32 directly and records the CSV
    itself -- then you do not need this script, or the Mac, at all.
"""

import argparse
import asyncio
import csv
import json
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from bleak import BleakClient, BleakScanner

# UUIDs uit je ESP32 firmware
UUID_SERVICE   = "8f1d0001-4b3a-4e6f-9c2d-7a5e1b8c3d40"
UUID_TELEMETRY = "8f1d0002-4b3a-4e6f-9c2d-7a5e1b8c3d40"
UUID_CONFIG    = "8f1d0003-4b3a-4e6f-9c2d-7a5e1b8c3d40"
UUID_COMMAND   = "8f1d0004-4b3a-4e6f-9c2d-7a5e1b8c3d40" # <-- Toegevoegd voor commando's
UUID_DEVINFO   = "8f1d0005-4b3a-4e6f-9c2d-7a5e1b8c3d40"

NAME_PREFIX = "Remlicht"

# Recordings go in their own directory rather than the project root; created
# on demand so a fresh checkout needs no setup. telemetry_analyze.py reads
# from here and, for older recordings, from the current directory too.
DATA_DIR = Path("telemetry")
LOG_PATH = str(DATA_DIR / f"telemetry_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv")
# Must stay in sync with the DEV_MODE telemetry frame in remlicht_v1.ino.
# Anything the firmware sends that is not listed here is silently dropped from
# the CSV -- which is how a recording made entirely in demo mode once looked
# like a real one. "demo" in particular must never be dropped again.
# The GPS columns at the end come from the phone, not the firmware, and are
# only ever filled on "gps" rows -- see the note about independence in the
# module docstring. telemetry_live.html writes this exact column order so a
# recording made by the page and one made here are interchangeable.
CSV_FIELDS = ["t_mono", "t_wall", "kind", "g", "braking", "demo",
              "ax", "ay", "az", "lx", "wx", "wy", "wz",
              "gyro", "trust", "frozen", "heapk", "raw",
              "speed", "lat", "lon", "gacc",
              "pax", "pay", "paz", "pgx", "pgy", "pgz", "phead"]

# Columns that never come from the firmware: the phone fills these, on "gps"
# and "phone" rows respectively. Listed so the sample writer cannot pick them
# up from a telemetry frame that happens to share a name.
PHONE_FIELDS = ("speed", "lat", "lon", "gacc",
                "pax", "pay", "paz", "pgx", "pgy", "pgz", "phead")

# Fields copied straight from the parsed telemetry JSON into the CSV row.
SAMPLE_FIELDS = [f for f in CSV_FIELDS if f not in
                 ("t_mono", "t_wall", "kind", "raw") + PHONE_FIELDS]

# The CSV writer is reached from two places that are not on the same thread:
# the bleak notification callback (asyncio loop) and the HTTP handler threads
# that serve the phone. csv.DictWriter is not thread-safe and interleaved
# writerow calls produce corrupted lines, so every write goes through this.
write_lock = threading.Lock()

# Backstop for firmware whose DEVINFO we could not parse: if a telemetry sample
# says demo, stop just as hard as the pre-flight check would have.
demo_detected = False
# Number of samples that were actually measurements, used to decide whether the
# log file is worth keeping.
real_samples = 0
# Set by the telemetry callback to unblock main() from outside the input loop.
stop_event: "asyncio.Event | None" = None

# Last known firmware "braking" edge state.
last_braking_state = None
# A ground-truth mark (True/False) waiting to be matched against a firmware edge
# in either order: (state, t_mono), or None once resolved.
pending_mark = None


def report_latency(direction: str, mark_t: float, edge_t: float):
    latency = edge_t - mark_t
    label = "BRAKE" if direction else "RELEASE"
    if latency >= 0:
        print(f"\n[LATENCY] {label}: firmware detecteerde dit {latency*1000:.0f} ms NA je markering.\n")
    else:
        print(f"\n[LATENCY] {label}: firmware detecteerde dit {-latency*1000:.0f} ms VOOR je markering "
              f"(te vroeg / mogelijk false positive, bv. door kantelen).\n")


def log_row(writer, kind, t_mono, parsed=None, raw=None, extra=None):
    row = {"t_mono": f"{t_mono:.3f}", "t_wall": datetime.now().isoformat(timespec="milliseconds"), "kind": kind}
    if parsed is not None:
        for k in SAMPLE_FIELDS:
            if k in parsed:
                row[k] = parsed[k]
    if raw is not None:
        row["raw"] = raw
    if extra:
        row.update(extra)
    with write_lock:
        writer.writerow(row)


def on_telemetry(writer, server=None):
    def _handler(_, data: bytearray):
        global last_braking_state, pending_mark, demo_detected, real_samples
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        t_mono = time.monotonic()
        text = data.decode("utf-8", errors="replace")
        try:
            parsed = json.loads(text)

            # Only reachable when the pre-flight DEVINFO check could not run.
            # Same verdict: a synthetic wave is not data, so stop instead of
            # filling a CSV that will later be mistaken for a real recording.
            if parsed.get("demo"):
                if not demo_detected:
                    demo_detected = True
                    print("\n" + "!" * 72)
                    print("!! DEMO MODE: de firmware heeft GEEN IMU gevonden.")
                    print("!! De 'g'-waarde is een synthetische golf die elke 4 seconden")
                    print("!! pulst, ongeacht wat je met het voertuig doet. Opname gestopt.")
                    print("!" * 72 + "\n")
                    if stop_event is not None:
                        stop_event.set()
                return

            real_samples += 1
            bar = "#" * min(30, int(parsed.get("g", 0) * 60))
            print(f"[{ts}] {text}  {bar}")
            log_row(writer, "sample", t_mono, parsed=parsed)
            if server is not None:
                server.publish({"kind": "sample", "t": t_mono, "data": parsed})

            braking = parsed.get("braking")
            if isinstance(braking, bool) and braking != last_braking_state:
                last_braking_state = braking
                edge = "ON " if braking else "OFF"
                print(f"    >> firmware braking edge: {edge} at t={t_mono:.3f}")
                log_row(writer, f"edge_{'on' if braking else 'off'}", t_mono)

                if pending_mark is not None and pending_mark[0] == braking:
                    report_latency(braking, pending_mark[1], t_mono)
                    pending_mark = None
        except json.JSONDecodeError:
            print(f"[{ts}] (raw) {text}")
            log_row(writer, "raw", t_mono, raw=text)
    return _handler


def make_web_handler(writer):
    """Marks and GPS fixes arriving from the phone.

    Runs on an HTTP handler thread, so it touches nothing that is not either
    guarded by write_lock or written only here.

    Timestamps: the page sends its own monotonic clock, which shares no origin
    with ours. We stamp on arrival instead. Over a hotspot that costs a few
    milliseconds -- far below the ~0.5 s a GPS fix is already behind reality,
    and below the resolution of a thumb on a button.
    """
    def _handle(kind, payload):
        global pending_mark
        t = time.monotonic()

        if kind == "gps":
            speed = payload.get("speed")
            log_row(writer, "gps", t, extra={
                "speed": "" if speed is None else f"{float(speed):.3f}",
                "lat": f"{float(payload['lat']):.7f}" if payload.get("lat") is not None else "",
                "lon": f"{float(payload['lon']):.7f}" if payload.get("lon") is not None else "",
                "gacc": f"{float(payload['acc']):.1f}" if payload.get("acc") is not None else "",
            })
            if speed is not None:
                print(f"    >> gps {float(speed) * 3.6:5.1f} km/u")
            return

        mark_kind = str(payload.get("kind", ""))
        if mark_kind not in ("mark_on", "mark_off", "coast_on", "coast_off"):
            raise ValueError(f"onbekende markering: {mark_kind!r}")
        log_row(writer, mark_kind, t)
        print(f"    >> {mark_kind} vanaf de telefoon op t={t:.3f}")

        # Coasting is its own ground truth and has no firmware edge to race
        # against, so only brake marks feed the latency matcher.
        if mark_kind.startswith("mark_"):
            wants_braking = mark_kind == "mark_on"
            with write_lock:
                already = last_braking_state == wants_braking
                pending_mark = None if already else (wants_braking, t)
            if already:
                print("       (firmware zat al in deze staat: geen latency te meten)")
    return _handle


async def handle_keyboard_input(client: BleakClient, writer):
    """Wacht op input van de gebruiker zonder de telemetrie te blokkeren."""
    global pending_mark
    print("\n--- CONTROLE PANEEL ACTIEF ---")
    print("Typ commando's en druk op Enter (telemetrie loopt gewoon door):")
    print("  - Typ: FACTORY, CAL, REBOOT, SCAN of UNPAIR")
    print("  - Typ: FWD x,y,z -> zet de rijrichting (telemetry_analyze.py rekent hem uit)")
    print("  - Typ JSON voor config: {\"thLight\":0.05, \"thHard\":0.20}")
    print("  - Typ: B  -> je begint NU met remmen (ground truth ON)")
    print("  - Typ: N  -> je stopt NU met remmen (ground truth OFF)")
    print(f"Log bestand: {LOG_PATH}")
    print("------------------------------\n")

    while True:
        line = await asyncio.to_thread(sys.stdin.readline)
        line = line.strip()
        if not line:
            continue

        try:
            if line.upper() in ("B", "N"):
                mark_t = time.monotonic()
                wants_braking = (line.upper() == "B")
                log_row(writer, f"mark_{'on' if wants_braking else 'off'}", mark_t)

                if last_braking_state == wants_braking:
                    # Firmware already sits in the state we're marking (it fired
                    # before we pressed the key, or never left it) - no fresh edge
                    # will arrive, so there's nothing to match against.
                    print(f"\n[MARK] {'BRAKE' if wants_braking else 'RELEASE'} gemarkeerd op t={mark_t:.3f}. "
                          f"Firmware zat al in deze staat (mogelijk te vroeg gedetecteerd).\n")
                    pending_mark = None
                else:
                    pending_mark = (wants_braking, mark_t)
                    print(f"\n[MARK] {'BRAKE' if wants_braking else 'RELEASE'} gemarkeerd op t={mark_t:.3f}. "
                          f"Wacht op firmware-detectie om latency te berekenen ...\n")

            elif line in ["FACTORY", "CAL", "REBOOT", "UNPAIR", "SCAN"] or \
                    line.startswith(("FWD ", "OTA:")):
                await client.write_gatt_char(UUID_COMMAND, line.encode("utf-8"))
                print(f"\n[!] Commando verzonden: {line}\n")

            elif line.startswith("{") and line.endswith("}"):
                await client.write_gatt_char(UUID_CONFIG, line.encode("utf-8"))
                print(f"\n[!] Configuratie geüpdatet: {line}\n")

            else:
                print(f"\n[?] Onbekende input: '{line}'. Gebruik B, N, een commando, of JSON.\n")

        except Exception as e:
            print(f"\n[X] Fout bij verzenden: {e}\n")


async def main(args):
    print(f"Scanning for '{NAME_PREFIX}*' ...")
    device = await BleakScanner.find_device_by_filter(
        lambda d, ad: (d.name or "").startswith(NAME_PREFIX), timeout=15.0
    )

    if device is None:
        print("No device found. Is the board powered and advertising?")
        sys.exit(1)

    print(f"Found: {device.name} ({device.address}), connecting ...")
    async with BleakClient(device) as client:
        info = await client.read_gatt_char(UUID_DEVINFO)
        cfg = await client.read_gatt_char(UUID_CONFIG)
        info_text = info.decode(errors="replace")
        print("Device info:", info_text)
        print("Config     :", cfg.decode(errors="replace"))

        # Refuse to record a device that has no IMU. The firmware advertises
        # this in DEVINFO, so we can bail out here -- before the log file is
        # created -- rather than producing a CSV full of a synthetic wave that
        # looks exactly like a real recording. Recording such a unit is not a
        # measurement, so there is nothing to salvage by continuing.
        try:
            info_json = json.loads(info_text)
            if info_json.get("demo"):
                print("\n" + "!" * 72)
                print("!! Dit apparaat staat in DEMO MODE: het heeft geen IMU gevonden.")
                print("!! De telemetrie is een synthetische golf en zou een waardeloze")
                print("!! opname opleveren, dus er wordt NIET gelogd.")
                print("!!")
                print("!! Hang een seriele monitor aan het bord (115200) voor de I2C-scan")
                print("!! die de firmware bij het opstarten print, of stuur het commando")
                print("!! SCAN om de bus opnieuw af te tasten.")
                print("!" * 72 + "\n")
                sys.exit(2)

            # Uncalibrated is not demo mode -- the samples ARE measurements --
            # but every tilt-derived number in them is built on an integrated
            # gyro whose zero-rate offset was never removed, and that walks the
            # gravity reference right around the compass. It produced the
            # standing-still "braking" in the 2026-08-07 recordings. Warn
            # loudly rather than refuse: the raw ax/ay/az are still worth
            # having, and this is exactly the state you want to be able to
            # record in order to prove it.
            # Firmware before v0.5.1 does not report "gcal" at all, which is
            # itself the answer: it had no automatic calibration.
            if not info_json.get("gcal", False):
                print("\n" + "?" * 72)
                print("?? WAARSCHUWING: deze unit heeft GEEN gyro-kalibratie.")
                print("?? De gyro-bias is nooit gemeten, dus de tilt-referentie drift")
                print("?? weg en 'braking' kan aan gaan terwijl je stilstaat. g, lx,")
                print("?? trust en frozen zijn hierdoor onbetrouwbaar; ax/ay/az niet.")
                print("??")
                print("?? Zet de unit stil en stuur het commando CAL, of herstart hem:")
                print("?? v0.5.1+ kalibreert automatisch bij het opstarten.")
                print("?" * 72 + "\n")
            else:
                print(f"Calibratie : gyro-bias {info_json.get('gbias')} deg/s, "
                      f"accel-schaal {info_json.get('ascale')} g")
        except json.JSONDecodeError:
            print("[!] DEVINFO is geen geldige JSON; kan demo-status niet vooraf bepalen.")

        global stop_event
        stop_event = asyncio.Event()

        DATA_DIR.mkdir(exist_ok=True)
        with open(LOG_PATH, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            writer.writeheader()

            server = None
            if args.serve:
                from telemetry_server import LiveServer
                server = LiveServer(port=args.port, on_event=make_web_handler(writer))
                try:
                    urls = server.start()
                except Exception as e:
                    # A failed server must not cost you the recording: the BLE
                    # link is the part that is hard to get back once the bike
                    # has been put away.
                    print(f"\n[X] Live-server kon niet starten: {e}")
                    print("[i] Opname gaat gewoon door, alleen zonder telefoon.\n")
                    server = None
                else:
                    lan = [u for u in urls if "127.0.0.1" not in u] or urls
                    print("\n" + "=" * 72)
                    print("LIVE VIEW -- open op je telefoon:")
                    for u in lan:
                        print(f"    {u}")
                    print("")
                    print("  EERSTE KEER op dit toestel: installeer eerst het certificaat,")
                    print("  anders laadt alleen Safari de pagina en Bluefy niet.")
                    print(f"    1. Open in SAFARI:  {lan[0]}ca.crt")
                    print("       (Safari waarschuwt onderweg: 'Show Details' -> 'visit this website')")
                    print("    2. Instellingen -> Profiel gedownload -> Installeer")
                    print("    3. Instellingen -> Algemeen -> Info -> Certificaatvertrouwens-")
                    print("       instellingen -> zet 'Remlicht Telemetry CA' aan")
                    print("")
                    print("  Daarna werkt elke browser zonder waarschuwing, ook na een")
                    print("  andere hotspot: alleen het servercertificaat wordt vernieuwd,")
                    print("  de CA die je vertrouwt blijft dezelfde.")
                    print("=" * 72 + "\n")
                    try:
                        server.publish({"kind": "devinfo", "data": json.loads(info_text)})
                    except json.JSONDecodeError:
                        pass

            await client.start_notify(UUID_TELEMETRY, on_telemetry(writer, server))

            # Race the input loop against the telemetry callback, so a device
            # that turns out to be in demo mode can end the session without
            # waiting for the user to press Enter.
            kb = asyncio.create_task(handle_keyboard_input(client, writer))
            stop = asyncio.create_task(stop_event.wait())
            try:
                _, pending = await asyncio.wait({kb, stop}, return_when=asyncio.FIRST_COMPLETED)
                for task in pending:
                    task.cancel()
            finally:
                if server is not None:
                    server.stop()

    # A log holding nothing but demo samples is worse than no log: it is the
    # exact artefact that sent us chasing a filter bug that did not exist.
    if demo_detected and real_samples == 0:
        Path(LOG_PATH).unlink(missing_ok=True)
        print(f"[i] {LOG_PATH} verwijderd: bevatte geen enkele echte meting.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--serve", action="store_true",
                   help="serveer de live-view voor je telefoon (zie telemetry_server.py)")
    p.add_argument("--port", type=int, default=8443, help="poort voor --serve (default 8443)")
    try:
        asyncio.run(main(p.parse_args()))
    except KeyboardInterrupt:
        print("\nStopped.")
