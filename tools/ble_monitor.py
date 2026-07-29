#!/usr/bin/env python3.11
"""Live BLE telemetry monitor for the MotoNav tracker — no phone app needed.

Scans for the device, subscribes to the telemetry characteristic, decodes each
50-byte packet, and prints a human-readable line at ~10 Hz. Use it on the bench
to confirm the firmware boots, gets a fix, and that lean/GPS look sane before
you ever ride with it.

    pip install bleak            # one dependency (CoreBluetooth on macOS)
    python ble_monitor.py                    # scan for "MotoNav" and stream
    python ble_monitor.py --name MyBike      # a re-badged device
    python ble_monitor.py --address <UUID>   # skip the scan
    python ble_monitor.py --raw              # also print the raw hex

macOS: the first run prompts for Bluetooth permission for your terminal app;
grant it in System Settings → Privacy & Security → Bluetooth, then re-run.
"""
from __future__ import annotations

import argparse
import asyncio
import struct
import sys

# Telemetry characteristic (notify). Matches config.h in the firmware; change
# the vendor prefix here if you changed MOTONAV_UUID_BASE.
TELEMETRY_CHAR = "b1ad0011-c0de-4a17-9a3e-1234567890ab"
DEFAULT_NAME = "MotoNav"

SD_STATE = {0: "FAIL", 1: "mounted", 2: "verified"}


def decode(b: bytes) -> dict:
    """Decode a telemetry packet. Trailing blocks are length-optional, so a
    shorter frame from older firmware still decodes as far as it goes."""
    n = len(b)
    if n < 18:
        return {"_short": n}

    def f(fmt: str, off: int):
        return struct.unpack_from("<" + fmt, b, off)[0]

    d: dict = {
        "lat": f("i", 0) / 1e7, "lon": f("i", 4) / 1e7,
        "speed_kmh": f("h", 8) / 10.0, "heading": f("h", 10),
        "lean": f("h", 12) / 10.0, "pitch": f("h", 14) / 10.0,
        "alt_m": f("h", 16),
    }
    if n >= 20:
        fs = f("B", 18)
        d["fix"], d["sats"], d["fw"] = fs & 1, fs >> 1, f("B", 19)
    if n >= 36:
        d["temp"] = f("h", 32) / 10.0
        d["mag"] = f("h", 34)
    if n >= 37:
        d["sd"] = SD_STATE.get(f("B", 36), "?")
    if n >= 45:
        d["rtc_epoch"] = f("I", 41)
    return d


def line(d: dict) -> str:
    if "_short" in d:
        return f"short frame ({d['_short']} B)"
    fix = "fix✓" if d.get("fix") else "no-fix"
    sats = d.get("sats", 0)
    pos = f"{d['lat']:.5f},{d['lon']:.5f}" if d.get("fix") else "—,—"
    return (f"lean {d['lean']:+5.1f}°  pitch {d['pitch']:+5.1f}°  "
            f"{d['speed_kmh']:4.0f} km/h  {fix} {sats:>2}sat  {pos}  "
            f"alt {d.get('alt_m', 0):>4}m  T{d.get('temp', 0):>4.1f}  "
            f"sd={d.get('sd', '?')}  fw0.{d.get('fw', '?')}")


async def run(name: str, address: str | None, raw: bool) -> int:
    try:
        from bleak import BleakClient, BleakScanner
    except ImportError:
        print("this tool needs bleak:  pip install bleak", file=sys.stderr)
        return 2

    if address is None:
        print(f"scanning for '{name}' … (Ctrl-C to stop)", file=sys.stderr)
        dev = await BleakScanner.find_device_by_name(name, timeout=15.0)
        if dev is None:
            print(f"no device named '{name}' found — is it powered and advertising?\n"
                  f"tip: run without a match to list nearby devices with --list",
                  file=sys.stderr)
            return 1
        address = dev.address
        print(f"found {name} @ {address}", file=sys.stderr)

    def on_packet(_char, data: bytearray) -> None:
        d = decode(bytes(data))
        text = line(d)
        if raw:
            text += "  " + bytes(data).hex()
        print(text, flush=True)

    async with BleakClient(address) as client:
        print(f"connected — subscribing to telemetry (Ctrl-C to stop)\n", file=sys.stderr)
        await client.start_notify(TELEMETRY_CHAR, on_packet)
        try:
            while client.is_connected:
                await asyncio.sleep(1.0)
        finally:
            await client.stop_notify(TELEMETRY_CHAR)
    return 0


async def list_devices() -> int:
    try:
        from bleak import BleakScanner
    except ImportError:
        print("this tool needs bleak:  pip install bleak", file=sys.stderr)
        return 2
    print("scanning 10 s …", file=sys.stderr)
    for d in await BleakScanner.discover(timeout=10.0):
        print(f"  {d.address}   {d.name or '(no name)'}")
    return 0


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--name", default=DEFAULT_NAME, help=f"device name (default: {DEFAULT_NAME})")
    p.add_argument("--address", help="BLE address/UUID to skip scanning")
    p.add_argument("--raw", action="store_true", help="append raw packet hex")
    p.add_argument("--list", action="store_true", help="just list nearby BLE devices and exit")
    args = p.parse_args(argv)

    try:
        if args.list:
            return asyncio.run(list_devices())
        return asyncio.run(run(args.name, args.address, args.raw))
    except KeyboardInterrupt:
        print("\nstopped", file=sys.stderr)
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
