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
    the force on each FSR in newtons, approximate, with the 2030-count
    trigger dotted in each sensor's color

The board measures counts. Each is turned into the conductance of the FSR, a
FlexiForce A401 with a 2.2 kohm pull-up to 3.3 V:
(4095 - adc) / (2.2 kohm * adc), in mS, which is roughly proportional to force,
and then into newtons with that sensor's FSR_N_PER_MS. The A401's maximum
recommended sensor current, 2.5 mA, is out of reach with 2.2 kohm (1.5 mA at
most); with a pull-up small enough to reach it, dotted lines mark it.
Recordings made with the earlier 4.7 or 1 kohm pull-ups get the wrong
forces.

Usage:
    python3 Tools/plot_log.py Logs/impact.csv               # Logs/impact.png
    python3 Tools/plot_log.py Logs/impact.csv out.png
    python3 Tools/plot_log.py --noise-band 0 Logs/impact.csv  # raw accel

Requires:  python3 -m pip install -r Tools/requirements.txt
"""
import argparse
import csv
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
LEFT_AXIS_PX = 70           # fixed, keeps the panels' time axes lined up
FSR_ADC_MAX = 4095          # the reading at rest
FSR_PULLUP_KOHM = 2.2
FSR_SUPPLY_V = 3.3
FSR_MAX_MA = 2.5            # A401 data sheet's max recommended current
# Newtons per mS for D8, D9 and D10. D8 and D10 are from people of known weight
#  balancing on one sensor at a time, see Logs/Calibration/CALIBRATION.md for
#  the data, limits and how to redo it: least squares through
#  zero of body weight against the peak conductance, a 21 ms running median to
#  drop single-sample glitches. Big Alan is left out. Rough: the people fitted
#  are up to 16% (D8) and 11% (D10) off, all weigh 730-867 N, and forces beyond
#  that are extrapolated. D9's sensor was replaced after those tests and the new
#  one is not calibrated, so it gets the average of the other two.
FSR_N_PER_MS = (3000, 3450, 3900)


def fsr_conductance(adc):
    """FSR conductance in mS from its reading, 0 at rest."""
    adc = max(adc, 1)  # 0 would mean no resistance at all
    return (FSR_ADC_MAX - adc) / (FSR_PULLUP_KOHM * adc)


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
    limits = [(FSR_HEAVY_ADC, f"trigger ≤{FSR_HEAVY_ADC}")]
    max_ma_count = FSR_ADC_MAX * (
        1 - FSR_MAX_MA * FSR_PULLUP_KOHM / FSR_SUPPLY_V)
    if max_ma_count > 0:  # else the pull-up keeps the current below it
        limits.append((max_ma_count, f"{FSR_MAX_MA:g} mA, A401 max"))
    for name, n_per_ms, color in zip(("D8", "D9", "D10"), FSR_N_PER_MS, COLORS):
        fsr.plot(t, [fsr_conductance(int(r[f"fsr_{name.lower()}_adc"]))
                     * n_per_ms for r in rows],
                 pen=pg.mkPen(color, width=2), name=name)
        for count, label in limits:
            newtons = fsr_conductance(count) * n_per_ms
            fsr.addItem(pg.InfiniteLine(
                newtons, angle=0,
                pen=pg.mkPen(color, width=1, style=QtCore.Qt.PenStyle.DotLine),
                label=f"{name} {label} (≈{newtons:.0f} N)",
                labelOpts={"position": 0.85, "color": color}))
    fsr.setLabel("left", "force (N), approx.")
    fsr.showGrid(y=True, alpha=0.15)

    fsr.setLabel("bottom", "seconds from first row")
    accel.setMaximumHeight(370)  # about half each, the FSR panel takes the rest
    for plot in (accel, fsr):
        plot.getAxis("left").setWidth(LEFT_AXIS_PX)

    w.show()
    app.processEvents()
    pg.exporters.ImageExporter(w.scene()).export(out)
    print(out)


if __name__ == "__main__":
    main()
