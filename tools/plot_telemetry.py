#!/usr/bin/env python3
"""Plot NanoFC-ESP32 telemetry (CSV from tools/telemetry_logger.py or JSONL).

Usage:
  python3 tools/plot_telemetry.py flight.csv -o flight.png
  python3 tools/plot_telemetry.py flight.jsonl --fields roll pitch --jsonl -o out.png

Default figure: 2x2 grid (attitude, rates vs target, motors, battery/altitude).
Requires matplotlib.
"""
import argparse
import json
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.font_manager as fm  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402

for p in (
    "/usr/share/fonts/truetype/chinese/NotoSansSC-Regular.ttf",
    "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
):
    try:
        fm.fontManager.addfont(p)
    except Exception:
        pass
plt.rcParams["font.sans-serif"] = ["Noto Sans SC", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False


def load_rows(path, jsonl):
    rows = []
    if jsonl:
        with open(path) as f:
            for line in f:
                line = line.strip()
                if line:
                    obj = json.loads(line)
                    flat = {}
                    for k, v in obj.items():
                        if isinstance(v, dict):
                            for k2, v2 in v.items():
                                flat[f"{k}_{k2}"] = v2
                        elif isinstance(v, list):
                            for i, x in enumerate(v):
                                flat[f"{k}{i}"] = x
                        else:
                            flat[k] = v
                    rows.append(flat)
    else:
        import csv

        with open(path, newline="") as f:
            rows = list(csv.DictReader(f))
    # numeric coercion
    out = []
    for r in rows:
        num = {}
        for k, v in r.items():
            try:
                num[k] = float(v)
            except (TypeError, ValueError):
                pass
        out.append(num)
    return out


def series(rows, name):
    t0 = rows[0].get("state_uptimeMs", rows[0].get("uptimeMs", 0)) / 1000.0
    t = [(r.get("state_uptimeMs", r.get("uptimeMs", 0)) / 1000.0 - t0) for r in rows]
    return t, [r.get(name) for r in rows]


def plot(rows, out):
    fig, ax = plt.subplots(2, 2, figsize=(12, 7), constrained_layout=True)
    fig.suptitle("NanoFC-ESP32 telemetry")

    a = ax[0][0]
    for n in ("roll", "pitch", "yaw"):
        t, y = series(rows, n)
        a.plot(t, y, label=n)
    a.set_title("attitude [deg]")
    a.legend(loc="upper left", bbox_to_anchor=(1.01, 1))

    a = ax[0][1]
    for n, ls in (("rates0", "-"), ("ratesTarget0", "--")):
        t, y = series(rows, n)
        a.plot(t, y, ls, label=n.replace("0", " roll"))
    for n, ls in (("rates1", "-"), ("ratesTarget1", "--")):
        t, y = series(rows, n)
        a.plot(t, y, ls, label=n.replace("1", " pitch"))
    a.set_title("roll/pitch rates vs target [deg/s]")
    a.legend(loc="upper left", bbox_to_anchor=(1.01, 1))

    a = ax[1][0]
    for i in range(4):
        t, y = series(rows, f"motors{i}")
        a.plot(t, y, label=f"m{i}")
    a.set_title("motors [0..1]")
    a.legend(loc="upper left", bbox_to_anchor=(1.01, 1))

    a = ax[1][1]
    for n in ("voltage",):
        t, y = series(rows, n)
        a.plot(t, y, label=n)
    for n in ("baro_agl",):
        if n in rows[0]:
            t, y = series(rows, n)
            a2 = a.twinx()
            a2.plot(t, y, color="tab:green", label="agl [m]")
            a2.set_ylabel("AGL [m]")
    a.set_title("battery [V] / AGL [m]")
    a.legend(loc="upper left", bbox_to_anchor=(1.08, 1))

    for r in ax.flat:
        r.set_xlabel("time [s]")
        r.grid(alpha=0.3)

    fig.savefig(out, dpi=120)
    print(f"wrote {out}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("file")
    ap.add_argument("--jsonl", action="store_true")
    ap.add_argument("-o", "--out", default="telemetry.png")
    args = ap.parse_args()
    rows = load_rows(args.file, args.jsonl)
    if not rows:
        print("no rows", file=sys.stderr)
        return 1
    plot(rows, args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
