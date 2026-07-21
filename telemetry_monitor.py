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
    raw (ax,ay,az) and gravity-estimate (gx,gy,gz) axes when the firmware
    runs in DEV_MODE.

    While it's running, mark what you actually did with your hand/foot:
        Type: B  + Enter   -> "I am braking NOW" (ground truth ON)
        Type: N  + Enter   -> "I stopped braking NOW" (ground truth OFF)
    Each mark is written to the CSV too, and the script prints how long it
    took the firmware to notice (or how early it fired, negative = the
    firmware detected braking BEFORE you pressed B, i.e. a false positive
    from e.g. tilting the housing).
"""

import asyncio
import csv
import json
import sys
import time
from datetime import datetime

from bleak import BleakClient, BleakScanner

# UUIDs uit je ESP32 firmware
UUID_SERVICE   = "8f1d0001-4b3a-4e6f-9c2d-7a5e1b8c3d40"
UUID_TELEMETRY = "8f1d0002-4b3a-4e6f-9c2d-7a5e1b8c3d40"
UUID_CONFIG    = "8f1d0003-4b3a-4e6f-9c2d-7a5e1b8c3d40"
UUID_COMMAND   = "8f1d0004-4b3a-4e6f-9c2d-7a5e1b8c3d40" # <-- Toegevoegd voor commando's
UUID_DEVINFO   = "8f1d0005-4b3a-4e6f-9c2d-7a5e1b8c3d40"

NAME_PREFIX = "Remlicht"

LOG_PATH = f"telemetry_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
CSV_FIELDS = ["t_mono", "t_wall", "kind", "g", "braking", "ax", "ay", "az", "gx", "gy", "gz", "raw"]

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


def log_row(writer, kind, t_mono, parsed=None, raw=None):
    row = {"t_mono": f"{t_mono:.3f}", "t_wall": datetime.now().isoformat(timespec="milliseconds"), "kind": kind}
    if parsed is not None:
        for k in ("g", "braking", "ax", "ay", "az", "gx", "gy", "gz"):
            if k in parsed:
                row[k] = parsed[k]
    if raw is not None:
        row["raw"] = raw
    writer.writerow(row)


def on_telemetry(writer):
    def _handler(_, data: bytearray):
        global last_braking_state, pending_mark
        ts = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        t_mono = time.monotonic()
        text = data.decode("utf-8", errors="replace")
        try:
            parsed = json.loads(text)
            bar = "#" * min(30, int(parsed.get("g", 0) * 60))
            print(f"[{ts}] {text}  {bar}")
            log_row(writer, "sample", t_mono, parsed=parsed)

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


async def handle_keyboard_input(client: BleakClient, writer):
    """Wacht op input van de gebruiker zonder de telemetrie te blokkeren."""
    global pending_mark
    print("\n--- CONTROLE PANEEL ACTIEF ---")
    print("Typ commando's en druk op Enter (telemetrie loopt gewoon door):")
    print("  - Typ: FACTORY, CAL, of REBOOT")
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

            elif line in ["FACTORY", "CAL", "REBOOT", "UNPAIR"]:
                await client.write_gatt_char(UUID_COMMAND, line.encode("utf-8"))
                print(f"\n[!] Commando verzonden: {line}\n")

            elif line.startswith("{") and line.endswith("}"):
                await client.write_gatt_char(UUID_CONFIG, line.encode("utf-8"))
                print(f"\n[!] Configuratie geüpdatet: {line}\n")

            else:
                print(f"\n[?] Onbekende input: '{line}'. Gebruik B, N, een commando, of JSON.\n")

        except Exception as e:
            print(f"\n[X] Fout bij verzenden: {e}\n")


async def main():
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
        print("Device info:", info.decode(errors="replace"))
        print("Config     :", cfg.decode(errors="replace"))

        with open(LOG_PATH, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=CSV_FIELDS)
            writer.writeheader()

            await client.start_notify(UUID_TELEMETRY, on_telemetry(writer))
            await handle_keyboard_input(client, writer)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("\nStopped.")
