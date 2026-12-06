#!/usr/bin/env python3
"""Plot one Kidney Guard capture to a PNG.

Reads either CSV the project writes, since both have the same columns: the
board's flash log (one row per 10 ms window, from the 'd' dump) or a
recording from plot_stream.py -o (one row per sample). Draws two panels
on one time axis, in seconds from the first row:
    acceleration x, y, z and combined, in g, with the +/-50 g trigger dotted,
    drawn flat at rest like plot_stream.py: samples within --noise-band
    (default 10 g) of an axis's resting value draw as that value, the rest
    at their true value, and combined is worked out from what is drawn.
    The CSV itself stays raw; --noise-band 0 draws it unchanged
    the FSRs in raw ADC counts, 0-4095 drawn top to bottom so a harder
    press (a lower count) goes up, with the
    2030-count trigger dotted and approximate force in newtons on the
    right axis

The counts are what the board measured. The newtons are approximate: each
count is turned into the FSR's resistance
(4.7 kohm pull-up to 3.3 V, so R = 4.7k * adc / (4095 - adc)), then into
force from the typical resistance-vs-force curve for the FSRs used, Interlink
FSR 406s, in the FSR 400
Series data sheet (P/N 94-00027 Rev. E, page 3), read off the graph by eye.
The data sheet says the curve is for reference only and depends on the
actuation mechanics and sensor geometry; part-to-part spread is +/-6%, and
the ESP32 ADC itself is not perfectly linear. The curve ends at 2 kg
(~20 N, the data sheet's sensitivity range), marked by a dotted line:
harder presses, above it, extrapolate along the curve's last segment. Counts above the curve's start (~0.3 N) count as 0 N.

Usage:
    python3 Tools/plot_log.py Logs/impact.csv               # Logs/impact.png
    python3 Tools/plot_log.py Logs/impact.csv out.png
    python3 Tools/plot_log.py --noise-band 0 Logs/impact.csv  # raw accel

Requires:  python3 -m pip install -r Tools/requirements.txt
"""
import argparse
import csv
import math
import os

import numpy as np
import pyqtgraph as pg
import pyqtgraph.exporters
from PyQt6 import QtCore

from plot_stream import NOISE_BAND_G, NoiseGate

GATE_CHUNK_ROWS = 10        # rows per NoiseGate.apply(), like a stream packet

IMPACT_THRESHOLD_G = 50     # IMPACT_THRESHOLD_G in the sketch
FSR_HEAVY_ADC = 2030        # FSR_HEAVY_ADC in the sketch, at or below
COLORS = ("#257de0", "#f47230", "#00b894")
# Forces labelled on the FSR panel's right axis, where they fit
FSR_AXIS_NEWTONS = (0.5, 1, 2, 5, 10, 20, 30, 50, 75, 100, 150)
FSR_AXIS_MIN_GAP = 250      # counts between labels, so they don't overlap
LEFT_AXIS_PX = 70           # fixed axis widths keep the panels' time axes
RIGHT_AXIS_PX = 60          #  lined up
FSR_ADC_MAX = 4095          # the reading at rest
FSR_PULLUP_OHM = 4700
G_TO_N = 9.80665 / 1000
# FSR 400 series typical curve (data sheet page 3), (grams, ohms), read off
#  the log-log graph. The curve starts at ~26 g, where it rises steeply.
FSR_CURVE = ((28, 77000), (50, 30000), (100, 15300), (200, 8900),
             (400, 5000), (1000, 2620), (2000, 1510))
FSR_CURVE_MAX_N = FSR_CURVE[-1][0] * G_TO_N


def fsr_newtons(adc):
    """Approximate force for one FSR reading, see the module docstring."""
    if adc >= FSR_ADC_MAX:
        return 0.0
    ohms = FSR_PULLUP_OHM * adc / (FSR_ADC_MAX - adc)
    if ohms >= FSR_CURVE[0][1]:
        return 0.0  # below the curve's start
    # Interpolate log(grams) against log(ohms); past the last point, keep
    #  the last segment's slope
    for (g0, r0), (g1, r1) in zip(FSR_CURVE, FSR_CURVE[1:]):
        if ohms >= r1:
            break
    frac = math.log(ohms / r0) / math.log(r1 / r0)
    grams = math.exp(math.log(g0) + frac * math.log(g1 / g0))
    return grams * G_TO_N


def fsr_count_for(newtons):
    """The count that fsr_newtons() turns into this force (it falls as the
    count rises), found by bisection."""
    lo, hi = 0.0, float(FSR_ADC_MAX)
    for _ in range(40):
        mid = (lo + hi) / 2
        if fsr_newtons(mid) > newtons:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split("\n", 2)[2])
    parser.add_argument("csv", help="flash log dump or plot_stream.py -o CSV")
    parser.add_argument("png", nargs="?",
                        help="output (default: the CSV's name, .png)")
    parser.add_argument("--noise-band", type=float, default=NOISE_BAND_G,
                        help="draw acceleration within this many g of rest "
                             f"as flat, 0 draws it raw (default: {NOISE_BAND_G:g})")
    args = parser.parse_args()
    if args.noise_band < 0:
        parser.error("--noise-band can't be negative")
    src = args.csv
    out = args.png or os.path.splitext(src)[0] + ".png"
    with open(src) as f:
        rows = list(csv.DictReader(f))
    if not rows:
        parser.exit(1, f"{src} has no rows\n")

    t0 = float(rows[0]["ms"])
    t = [(float(r["ms"]) - t0) / 1000 for r in rows]
    xyz = np.array([[float(r[k]) for k in ("x_g", "y_g", "z_g")]
                    for r in rows])
    if args.noise_band:
        rate = (len(t) - 1) / t[-1] if t[-1] > 0 else 1000.0
        gate = NoiseGate(args.noise_band, rate)
        xyz = np.concatenate([gate.apply(xyz[i:i + GATE_CHUNK_ROWS])
                              for i in range(0, len(xyz), GATE_CHUNK_ROWS)])
    combined = np.linalg.norm(xyz, axis=1)

    app = pg.mkQApp()
    pg.setConfigOptions(antialias=True, background="w", foreground="#191919")

    def dotted():
        return pg.mkPen("#999", width=1, style=QtCore.Qt.PenStyle.DotLine)

    w = pg.GraphicsLayoutWidget()
    w.resize(1300, 780)
    w.addLabel(f"{os.path.basename(src)}: {len(rows)} rows, boot "
               f"{rows[0]['boot'] or '?'} from {t0 / 1000:.3f} s uptime",
               row=0, col=0, size="13pt")

    accel = w.addPlot(row=1, col=0)
    accel.addLegend(offset=(10, 5), colCount=4)
    for axis, color in enumerate(COLORS):
        accel.plot(t, xyz[:, axis], pen=pg.mkPen(color, width=2),
                   name="xyz"[axis])
    accel.plot(t, combined, name="combined",
               pen=pg.mkPen("#666666", width=1.5,
                            style=QtCore.Qt.PenStyle.DashLine))
    for v in (IMPACT_THRESHOLD_G, -IMPACT_THRESHOLD_G):
        accel.addItem(pg.InfiniteLine(
            v, angle=0, pen=dotted(),
            label=f"±{IMPACT_THRESHOLD_G} g trigger" if v > 0 else None,
            labelOpts={"position": 0.93, "color": "#666"}))
    accel.setLabel("left", "acceleration (g)" + (
        f", ±{args.noise_band:g} g noise band" if args.noise_band else ""))
    accel.showGrid(y=True, alpha=0.15)

    fsr = w.addPlot(row=2, col=0)
    fsr.addLegend(offset=(10, 5), colCount=3)
    fsr.setXLink(accel)
    for key, color in zip(("fsr_d8_adc", "fsr_d9_adc", "fsr_d10_adc"), COLORS):
        fsr.plot(t, [int(r[key]) for r in rows], pen=pg.mkPen(color, width=2),
                 name=key.split("_")[1].upper())
    fsr.addItem(pg.InfiniteLine(
        FSR_HEAVY_ADC, angle=0, pen=dotted(),
        label=(f"heavy squeeze trigger ≤{FSR_HEAVY_ADC} "
               f"(≈{fsr_newtons(FSR_HEAVY_ADC):.1f} N)"),
        labelOpts={"position": 0.85, "color": "#666"}))
    fsr.addItem(pg.InfiniteLine(
        fsr_count_for(FSR_CURVE_MAX_N), angle=0, pen=dotted(),
        label=(f"≈{FSR_CURVE_MAX_N:.0f} N, end of data sheet curve: "
               "newtons above this are extrapolated"),
        labelOpts={"position": 0.75, "color": "#666"}))
    fsr.setYRange(0, 4200)
    fsr.invertY(True)  # low counts, hard presses, at the top
    fsr.setLabel("left", "FSR ADC (0–4095, up = harder)")
    # Approximate force on the right, at the count that converts to it
    ticks = [(float(FSR_ADC_MAX), "0")]
    for newtons in FSR_AXIS_NEWTONS:
        count = fsr_count_for(newtons)
        if ticks[-1][0] - count >= FSR_AXIS_MIN_GAP:
            ticks.append((count, f"{newtons:g}"))
    fsr.showAxis("right")
    fsr.getAxis("right").setTicks([ticks, []])
    fsr.setLabel("right", "force (N), approx.")
    fsr.showGrid(y=True, alpha=0.15)

    fsr.setLabel("bottom", "seconds from first row")
    accel.setMaximumHeight(370)  # about half each, the FSR panel takes the rest
    for plot in (accel, fsr):
        plot.getAxis("left").setWidth(LEFT_AXIS_PX)
        if plot is not fsr:
            plot.showAxis("right")
            plot.getAxis("right").setTicks([[], []])  # spacer only
        plot.getAxis("right").setWidth(RIGHT_AXIS_PX)

    w.show()
    app.processEvents()
    pg.exporters.ImageExporter(w.scene()).export(out)
    print(out)


if __name__ == "__main__":
    main()
