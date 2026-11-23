#!/usr/bin/env python3
"""Poll /telemetry from a NanoFC-ESP32 board and log it to CSV or JSONL.

Usage:
  python3 tools/telemetry_logger.py --host 192.168.4.1 --out flight.csv [--hz 50] [--seconds 60]

CSV columns: t, roll, pitch, yaw, and the flat list/array fields.
JSONL keeps the full JSON objects (for tools/plot_telemetry.py --jsonl).
"""
import argparse
import csv
import json
import sys
import time
import urllib.request


def flatten(obj, prefix=""):
    out = {}
    for k, v in obj.items():
        key = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flatten(v, prefix=key + "_"))
        elif isinstance(v, list):
            for i, item in enumerate(v):
                out[f"{key}{i}"] = item
        else:
            out[key] = v
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="192.168.4.1", help="board IP or nanofc-esp32.local")
    ap.add_argument("--out", default="flight.csv", help="output .csv or .jsonl")
    ap.add_argument("--hz", type=float, default=50, help="poll rate")
    ap.add_argument("--seconds", type=float, default=60, help="stop after N seconds")
    args = ap.parse_args()

    url = f"http://{args.host}/telemetry"
    period = 1.0 / max(args.hz, 0.1)
    rows, fields = [], None

    print(f"logging {url} -> {args.out} ({args.hz:.0f} Hz, {args.seconds:.0f} s)")
    t0 = time.time()
    while time.time() - t0 < args.seconds:
        start = time.time()
        try:
            with urllib.request.urlopen(url, timeout=2) as r:
                obj = json.loads(r.read().decode())
            flat = flatten(obj)
            if fields is None:
                fields = sorted(flat.keys())
            rows.append(flat)
        except Exception as e:  # noqa: BLE001 - keep logging through dropouts
            print(f"warn: {e}", file=sys.stderr)
        sleep = period - (time.time() - start)
        if sleep > 0:
            time.sleep(sleep)

    if not rows:
        print("no telemetry captured", file=sys.stderr)
        return 1

    if args.out.endswith(".jsonl"):
        with open(args.out, "w") as f:
            for row in rows:
                f.write(json.dumps(row) + "\n")
    else:
        with open(args.out, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(rows)
    print(f"wrote {len(rows)} samples to {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
