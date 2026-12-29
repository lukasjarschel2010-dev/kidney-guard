#!/usr/bin/env python3
"""Compare the guard materials from all the drop tests in Logs/.

Reads every full-rate recording whose name follows one of these patterns, and
prints Markdown tables with one row per material and one column per height:

    accel-gel-<material>-<height>cm[-<n>].csv     accelerometer on the gel
    fsr-no-gel-<material>-<height>cm[-<n>].csv    FSR on the board, no gel
    fsr8-no-gel-...                               same

Recordings of the same material and height form one test set. Each set is
represented by its drop with the highest peak, because a poorly aimed drop
reads too low. The hit length and the scaled force come from that same drop.

    z peak or other axis   highest reading on any single axis, in g from rest.
                           The combined acceleration is never used.
    peak force             on the FSR that was hit; the others are ignored
    hit length             impulse / peak force. Longer cushions better. It
                           hardly depends on aim or calibration.
    scaled force           ball's momentum / hit length: an estimate of the
                           whole hit's peak, not just the part on the sensor.
                           Leaves out the rebound, so real forces are higher.
                           See Docs/ScaledPeakForce.md.

The bounces after a drop don't count as drops. FSR forces use FSR_N_PER_MS from
plot_log.py, see Logs/Calibration/CALIBRATION.md for its limits.

With --png it also draws the four tables as bar charts in one PNG.

Usage:
    python3 Tools/compare_materials.py
    python3 Tools/compare_materials.py --png                # Logs/comparison.png
    python3 Tools/compare_materials.py --png charts.png
    python3 Tools/compare_materials.py --baseline white-medium-dense-black
    python3 Tools/compare_materials.py path/to/other/logs

Requires:  python3 -m pip install -r Tools/requirements.txt
"""
import argparse
import csv
import os
import re
import sys

import numpy as np
from PyQt6 import QtCore, QtGui

from plot_log import FSR_ADC_MAX, FSR_N_PER_MS, FSR_PULLUP_KOHM

G = 9.80665
NAME = re.compile(r"(accel-gel|fsr\d*-no-gel)-(.+)-(\d+)cm(?:-\d+)?\.csv")
AXES = ("x_g", "y_g", "z_g")
FSR_KEYS = ("fsr_d8_adc", "fsr_d9_adc", "fsr_d10_adc")
CONTACT_N = 15.0            # force above rest that counts as contact
HIT_N = 60.0                # a hit has at least HIT_ROWS rows above this:
HIT_ROWS = 3                #  glitches at rest last one row
CONTACT_GAP_ROWS = 4        # a contact is over after this many rows below
HIT_G = 30.0                # acceleration from rest that counts as a hit
ACCEL_DROP_GAP_S = 3.0      # rows above HIT_G closer than this are one drop
CUT_OFF_S = 0.02            # a hit this close to the end may be incomplete
FEW_DROPS = 5
LONE_PEAK = 0.75            # second highest peak below this share of the highest

# Test, title, better, value from a drop, unit, digits, compare with baseline
TABLES = (
    ("accel", "Peak acceleration on the gel", "lower",
     lambda d: d["peak"], "g", 0, True),
    ("force", "Peak force on the FSR, no gel", "lower",
     lambda d: d["peak"], "N", 0, True),
    ("force", "Peak force scaled to the ball's momentum, no gel", "lower",
     lambda d: d["scaled"], "N", 0, True),
    ("force", "Hit length, no gel", "longer",
     lambda d: d["ms"], "ms", 1, False),
)

# Bar colors in a fixed order that stays distinct for color-blind readers
SERIES = ("#257de0", "#f47230", "#00b894", "#f2a600",
          "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
INK, MUTED, GRID = "#191919", "#666666", "#e4e4e4"
CHART_W, CHART_H, CHART_SCALE = 1500, 1000, 2   # px, drawn at twice the size
BAR_PX, BAR_GAP_PX = 24, 2                      # widest bar, gap between bars


def read_log(path):
    """Time in s, acceleration in g and FSR counts, one row per sample."""
    with open(path) as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        raise ValueError("too few rows")
    if len({r["boot"] for r in rows}) > 1:
        raise ValueError("spans a reboot, which restarts the clock")
    if any(r["samples"] != "1" for r in rows):
        raise ValueError("not a full-rate recording")
    if any(not r[k] for r in rows for k in FSR_KEYS):
        raise ValueError("rows without FSR readings")
    return (np.array([float(r["ms"]) for r in rows]) / 1000,
            np.array([[float(r[k]) for k in AXES] for r in rows]),
            np.array([[float(r[k]) for k in FSR_KEYS] for r in rows]))


def runs(rows, max_step):
    """Split sorted row numbers wherever they are more than max_step apart."""
    if not len(rows):
        return []
    return np.split(rows, np.flatnonzero(np.diff(rows) > max_step) + 1)


def accel_drops(t, accel):
    """One dict per drop, with the highest reading on any single axis."""
    size = np.abs(accel - np.median(accel, axis=0))
    rows = np.flatnonzero(size.max(axis=1) > HIT_G)
    if not len(rows):
        return []
    drops = []
    for part in np.split(rows, np.flatnonzero(
            np.diff(t[rows]) > ACCEL_DROP_GAP_S) + 1):
        row, axis = np.unravel_index(size[part].argmax(), size[part].shape)
        drops.append({"peak": size[part[row], axis], "axis": "xyz"[axis],
                      "cut": t[-1] - t[part[row]] < CUT_OFF_S})
    return drops


def force_drops(t, counts, height_cm, ball_kg):
    """One dict per drop, from the FSR with the highest force in it."""
    counts = np.maximum(counts, 1)  # 0 would mean no resistance at all
    force = (FSR_ADC_MAX - counts) / (FSR_PULLUP_KOHM * counts) * FSR_N_PER_MS
    force -= np.median(force, axis=0)
    hits = []
    for column in force.T:
        for part in runs(np.flatnonzero(column > CONTACT_N), CONTACT_GAP_ROWS):
            if max((len(r) for r in runs(part[column[part] > HIT_N], 1)),
                   default=0) < HIT_ROWS:
                continue
            around = slice(max(part[0] - 1, 0), part[-1] + 2)
            hits.append({"start": t[part[0]], "end": t[part[-1]],
                         "peak": column[part].max(),
                         "impulse": np.trapezoid(column[around], t[around]),
                         "cut": t[-1] - t[part[-1]] < CUT_OFF_S})
    hits.sort(key=lambda h: h["start"])

    v_impact = np.sqrt(2 * G * height_cm / 100)
    # A bounce can't stay up longer than a ball leaving at the impact speed
    max_flight = 2 * v_impact / G * 1.05
    drops, previous_end = [], None
    for hit in hits:
        if previous_end is None or hit["start"] - previous_end > max_flight:
            hit["ms"] = hit["impulse"] / hit["peak"] * 1000
            hit["scaled"] = ball_kg * v_impact / hit["ms"] * 1000
            drops.append(hit)
        elif hit["start"] <= drops[-1]["end"] and (
                hit["peak"] > drops[-1]["peak"]):
            # Another FSR in the same hit, and the one that took more of it
            hit["ms"] = hit["impulse"] / hit["peak"] * 1000
            hit["scaled"] = ball_kg * v_impact / hit["ms"] * 1000
            drops[-1] = hit
        previous_end = max(previous_end or 0, hit["end"])
    return drops


def load(folder, ball_kg):
    """{test: {(material, height): drops}} and notes on what looks wrong."""
    sets = {"accel": {}, "force": {}}
    notes = []
    for name in sorted(os.listdir(folder)):
        match = NAME.fullmatch(name)
        if not match:
            continue
        kind, material, height = match[1], match[2], int(match[3])
        try:
            t, accel, counts = read_log(os.path.join(folder, name))
        except (ValueError, KeyError) as error:
            notes.append(f"{name}: skipped, {error}")
            continue
        if kind == "accel-gel":
            test, drops = "accel", accel_drops(t, accel)
        else:
            test, drops = "force", force_drops(t, counts, height, ball_kg)
        if not drops:
            notes.append(f"{name}: no hits found")
            continue
        if any(d["cut"] for d in drops):
            notes.append(f"{name}: the recording ends during a hit")
        sets[test].setdefault((material, height), []).extend(drops)
    return sets, notes


def print_table(title, test_sets, value, unit, baseline, materials,
                digits, compare):
    """value picks the number out of a drop."""
    heights = sorted({h for _, h in test_sets})
    best = {k: max(d, key=lambda x: x["peak"]) for k, d in test_sets.items()}
    table = [["Material"] + [f"{h} cm" for h in heights]]
    for material in materials:
        cells = [material]
        for height in heights:
            key = (material, height)
            if key not in best:
                cells.append("-")
                continue
            number = value(best[key])
            extra = [f"n={len(test_sets[key])}"]
            reference = best.get((baseline, height))
            if compare and material != baseline and reference:
                extra.insert(0, f"{number / value(reference) - 1:+.0%}")
            cells.append(f"{number:.{digits}f} {unit} ({', '.join(extra)})")
        table.append(cells)
    widths = [max(len(row[i]) for row in table) for i in range(len(table[0]))]
    table.insert(1, ["-" * w for w in widths])
    print(f"\n### {title}\n")
    for row in table:
        print("| " + " | ".join(c.ljust(w) for c, w in zip(row, widths)) + " |")


def nice_step(top):
    """A round axis step that gives about 4 or 5 grid lines up to top."""
    power = 10 ** np.floor(np.log10(top / 4))
    return next(m * power for m in (1, 2, 2.5, 5, 10) if m * power >= top / 5)


def draw_panel(p, box, test_sets, table, colors):
    """One bar chart in box, a QRectF: bars grouped by height."""
    _, title, better, value, unit, digits, _ = table
    left, right = QtCore.Qt.AlignmentFlag.AlignLeft, (
        QtCore.Qt.AlignmentFlag.AlignRight)
    centre = QtCore.Qt.AlignmentFlag.AlignHCenter
    middle = QtCore.Qt.AlignmentFlag.AlignVCenter

    def text(x, y, w, h, align, content, size=13, color=INK, bold=False):
        font = p.font()
        font.setPixelSize(size)
        font.setBold(bold)
        p.setFont(font)
        p.setPen(QtGui.QColor(color))
        p.drawText(QtCore.QRectF(x, y, w, h), align | middle, content)

    text(box.x(), box.y(), box.width(), 22, left, title, 16, bold=True)
    text(box.x(), box.y() + 22, box.width(), 20, left,
         f"{unit}, {better} is better", color=MUTED)
    plot = box.adjusted(52, 70, 0, -28)
    best = {k: max(d, key=lambda x: x["peak"]) for k, d in test_sets.items()}
    heights = sorted({h for _, h in best})
    step = nice_step(max(value(d) for d in best.values()))
    top = step * np.ceil(max(value(d) for d in best.values()) / step)
    for tick in np.arange(0, top + step / 2, step):
        y = plot.bottom() - tick / top * plot.height()
        p.setPen(QtGui.QPen(QtGui.QColor(MUTED if tick == 0 else GRID), 1))
        p.drawLine(QtCore.QPointF(plot.left(), y),
                   QtCore.QPointF(plot.right(), y))
        text(box.x(), y - 10, 44, 20, right, f"{tick:,.10g}", 12, MUTED)

    band = plot.width() / len(heights)
    for i, height in enumerate(heights):
        # Only the materials tested at this height, so there are no empty slots
        tested = [m for m in colors if (m, height) in best]
        slot = min(BAR_PX + 20, band * 0.9 / max(len(tested), 1))
        bar = min(BAR_PX, slot - BAR_GAP_PX)
        middle_x = plot.left() + band * (i + 0.5)
        text(middle_x - band / 2, plot.bottom() + 4, band, 22, centre,
             f"{height} cm")
        for j, material in enumerate(tested):
            number = value(best[material, height])
            x = middle_x + (j - (len(tested) - 1) / 2) * slot
            tall = number / top * plot.height()
            y = plot.bottom() - tall
            corner = min(4.0, tall, bar / 2)
            shape = QtGui.QPainterPath()    # round at the top only
            shape.moveTo(x - bar / 2, plot.bottom())
            shape.lineTo(x - bar / 2, y + corner)
            shape.quadTo(x - bar / 2, y, x - bar / 2 + corner, y)
            shape.lineTo(x + bar / 2 - corner, y)
            shape.quadTo(x + bar / 2, y, x + bar / 2, y + corner)
            shape.lineTo(x + bar / 2, plot.bottom())
            p.fillPath(shape, QtGui.QColor(colors[material]))
            few = "*" if len(test_sets[material, height]) < FEW_DROPS else ""
            text(x - 40, y - 19, 80, 18, centre, f"{number:.{digits}f}{few}",
                 11 if slot > 30 else 9)


def draw_charts(path, sets, materials, ball_kg):
    """All tables as bar charts in one PNG."""
    tables = [t for t in TABLES if sets[t[0]]]
    colors = dict(zip(materials, SERIES))
    sets = {test: {k: d for k, d in s.items() if k[0] in colors}
            for test, s in sets.items()}
    # Text needs an application object, and this keeps it alive
    app = QtGui.QGuiApplication.instance() or QtGui.QGuiApplication([])
    rows = (len(tables) + 1) // 2
    height = 110 + rows * (CHART_H - 150) // 2 + 40
    image = QtGui.QImage(CHART_W * CHART_SCALE, height * CHART_SCALE,
                         QtGui.QImage.Format.Format_RGB32)
    image.fill(QtGui.QColor("white"))
    p = QtGui.QPainter(image)
    p.setRenderHint(QtGui.QPainter.RenderHint.Antialiasing)
    p.scale(CHART_SCALE, CHART_SCALE)

    font = app.font()
    font.setPixelSize(22)
    font.setBold(True)
    p.setFont(font)
    p.setPen(QtGui.QColor(INK))
    p.drawText(QtCore.QPointF(40, 46), "Guard materials by drop height, "
               f"{ball_kg:g} kg ball")
    font.setPixelSize(14)
    font.setBold(False)
    p.setFont(font)
    x = 40
    for material, color in colors.items():
        p.fillRect(QtCore.QRectF(x, 67, 12, 12), QtGui.QColor(color))
        p.drawText(QtCore.QPointF(x + 18, 78), material)
        x += 18 + p.fontMetrics().horizontalAdvance(material) + 26
    panel_w, panel_h = (CHART_W - 40 * 3) / 2, (CHART_H - 150) / 2
    for i, table in enumerate(tables):
        draw_panel(p, QtCore.QRectF(40 + i % 2 * (panel_w + 40),
                                    110 + i // 2 * panel_h,
                                    panel_w, panel_h - 25),
                   sets[table[0]], table, colors)
    font.setPixelSize(12)
    p.setFont(font)
    p.setPen(QtGui.QColor(MUTED))
    p.drawText(QtCore.QPointF(40, height - 18),
               "Each bar is the drop with the highest peak for that material "
               f"and height.   * fewer than {FEW_DROPS} drops")
    p.end()
    return image.save(path, "PNG")


def set_notes(label, test_sets):
    """Reasons not to trust a test set's highest peak."""
    notes = []
    for (material, height), drops in sorted(test_sets.items()):
        peaks = sorted((d["peak"] for d in drops), reverse=True)
        problems = []
        if len(drops) < FEW_DROPS:
            problems.append(f"only {len(drops)} drop"
                            + ("s" if len(drops) > 1 else ""))
        if len(peaks) > 1 and peaks[1] < LONE_PEAK * peaks[0]:
            problems.append(f"highest peak stands alone ({peaks[0]:.0f}, "
                            f"then {peaks[1]:.0f})")
        axis = max(drops, key=lambda d: d["peak"]).get("axis", "z")
        if axis != "z":
            problems.append(f"highest peak is on {axis}, not z")
        if problems:
            notes.append(f"{label}, {material}, {height} cm: "
                         + "; ".join(problems))
    return notes


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split("\n", 2)[2])
    parser.add_argument("folder", nargs="?", help="default: the repo's Logs/",
                        default=os.path.join(os.path.dirname(os.path.dirname(
                            os.path.abspath(__file__))), "Logs"))
    parser.add_argument("--baseline", default="standard-guard",
                        help="material the percentages compare with "
                             "(default: %(default)s)")
    parser.add_argument("--png", nargs="?", const="", metavar="FILE",
                        help="also draw the tables as charts "
                             "(default file: comparison.png in the folder)")
    parser.add_argument("--ball-kg", type=float, default=4.0,
                        help="default: %(default)s")
    args = parser.parse_args()
    if args.ball_kg <= 0:
        parser.error("--ball-kg must be above 0")
    if not os.path.isdir(args.folder):
        parser.error(f"no folder {args.folder}")

    sets, notes = load(args.folder, args.ball_kg)
    accel, force = sets["accel"], sets["force"]
    materials = sorted({m for m, _ in [*accel, *force]},
                       key=lambda m: (m != args.baseline, m))
    if not materials:
        parser.exit(1, f"no drop tests found in {args.folder}\n")
    if args.baseline not in materials:
        parser.error(f"no tests of {args.baseline}, only of "
                     + ", ".join(materials))

    print(f"Highest peak per material and height, {args.ball_kg:g} kg ball. "
          f"n = drops, % = against {args.baseline}.")
    print("\n### Drop energy\n")
    for height in sorted({h for _, h in [*accel, *force]}):
        energy = args.ball_kg * G * height / 100
        print(f"- {height} cm: {energy:.1f} J")
    for test, title, better, value, unit, digits, compare in TABLES:
        if sets[test]:
            print_table(f"{title} ({better} is better)", sets[test], value,
                        unit, args.baseline, materials, digits, compare)
    notes += set_notes("acceleration", accel) + set_notes("force", force)
    if notes:
        print("\n### Check these\n")
        for note in notes:
            print(f"- {note}")
    if args.png is not None:
        path = args.png or os.path.join(args.folder, "comparison.png")
        if not draw_charts(path, sets, materials[:len(SERIES)], args.ball_kg):
            parser.exit(1, f"could not write {path}\n")
        # Not on stdout, which may be going into a Markdown file
        print(f"charts: {path}", file=sys.stderr)
        if len(materials) > len(SERIES):
            print("charts leave out " + ", ".join(materials[len(SERIES):]),
                  file=sys.stderr)


if __name__ == "__main__":
    main()
