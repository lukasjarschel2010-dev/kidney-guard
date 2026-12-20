#!/usr/bin/env python3
"""Energy into the ballistic gel for each drop in a plot_stream.py -o CSV.

Test stack, top to bottom: ball, kidney guard (or none), stiff plate, three
FlexiForce A401s, stiff plate with the accelerometer fixed to it, gel, board.
All the force into the gel passes through the A401s, and the accelerometer
moves with the gel's top surface, so

    E_gel = integral of F_gel * v dt, from first contact to max compression

    F_gel   change in the three A401 forces from rest, minus plate mass * a
    a       change in acceleration from rest on the vertical axis, down positive
    v, x    a integrated once (speed) and twice (gel compression), 0 at contact

At 1 kHz the steep start of a hit falls between samples, which puts v off by a
constant from then on. It is corrected by taking the gel's surface to be back
at its starting height SETTLE_MS after the contact. In simulated 4 kg, 50 cm
drops with this sensor's noise, that left single drops scattering by about
0.7 to 1.6 J and reading up to 11% low on average, against scatter of up to 8 J
without it. So average several drops. A gel that springs back slowly, or a
plate that tips, breaks the assumption.

"into gel" is that energy. "kept" carries on to the end of the contact, so the
energy the gel gives back while it springs up is taken off; it is the rougher
of the two. Only the first hit of each drop is used; the bounces after it give
the rebound speed.

Forces need the A401 calibration, in newtons per mS of conductance: either
FSR_N_PER_MS in plot_log.py or --n-per-ms here, as one value or one each for
D8, D9 and D10. Results are only as good as that calibration.

Each drop is checked, and what looks wrong is printed below it:
    impulse      integral of F dt against the ball's m * (v_impact + v_rebound)
                 + m * g * contact time, which must match within 20%
    energy       no more than the ball's m * g * h
    compression  less than the gel's thickness, and it must reach a maximum
    sensors      acceleration near the 400 g limit, FSR counts too low to
                 resolve, one FSR taking most of the force, missing samples

Usage:
    python3 Tools/gel_energy.py Logs/steel4kg_guard_50cm.csv --height-cm 50 \\
        --plate-kg 0.2 --n-per-ms 480 510 495

Needs full-rate recordings (no -r), not the board's flash log, whose rows are
10 ms windows. Requires:  python3 -m pip install -r Tools/requirements.txt
"""
import argparse
import csv

import numpy as np

from plot_log import FSR_ADC_MAX, FSR_N_PER_MS, FSR_PULLUP_KOHM

G = 9.80665
FSR_KEYS = ("fsr_d8_adc", "fsr_d9_adc", "fsr_d10_adc")
CONTACT_N = 20.0            # total force above rest that counts as contact
MIN_PEAK_N = 100.0          # contacts that stay below this are ignored
CONTACT_GAP_MS = 5.0        # a contact is over once below CONTACT_N this long
SETTLE_MS = 10.0            # gel surface back at its start, after the contact
REST_MS = (500.0, 20.0)     # rest is the median from/to this long before a hit
MIN_REST_ROWS = 50
MAX_CONTACT_MS = 100.0      # longer is a push, not a hit
MAX_NEGATIVE_SHARE = 0.05   # of the drop's energy, that noise can put "kept" at
# A step between rows this much longer than usual means missing samples. The
#  plotter spreads each packet's 10 samples evenly, so one lost sample makes
#  all 10 steps 10% longer rather than one step twice as long.
MAX_STEP_RATIO = 1.05
ACCEL_LIMIT_G = 390.0       # the sensor's range is +/-400 g
MIN_COUNT = 300             # lower counts are too coarse, and the ADC nonlinear
MAX_FSR_SHARE = 0.6         # of the impulse, 1/3 each when centred
IMPULSE_TOLERANCE = 0.2


def cumulative(y, t):
    """Running trapezoid integral of y over t, starting at 0."""
    return np.concatenate(([0.0], np.cumsum((y[1:] + y[:-1]) / 2 * np.diff(t))))


def find_contacts(t, force):
    """(first, last) row of each contact, t in seconds."""
    rows = np.flatnonzero(force > CONTACT_N)
    if not len(rows):
        return []
    runs = np.split(rows, np.flatnonzero(
        np.diff(t[rows]) > CONTACT_GAP_MS / 1000) + 1)
    # One row more on each side, where the force is still or again at rest
    return [(max(r[0] - 1, 0), min(r[-1] + 1, len(t) - 1))
            for r in runs if force[r].max() >= MIN_PEAK_N]


def analyse(t, accel_g, counts, n_per_ms, args):
    """One dict per drop. accel_g is the vertical axis, down positive."""
    counts = np.maximum(counts, 1)  # 0 would mean no resistance at all
    fsr_n = (FSR_ADC_MAX - counts) / (FSR_PULLUP_KOHM * counts) * n_per_ms
    overall_rest = np.median(fsr_n, axis=0)
    contacts = find_contacts(t, (fsr_n - overall_rest).sum(axis=1))

    v_impact = np.sqrt(2 * G * args.height_cm / 100)
    e_drop = args.ball_kg * G * args.height_cm / 100
    # A bounce can't stay up longer than a ball leaving at the impact speed
    max_flight = 2 * v_impact / G * 1.05
    drops = []
    previous_end = None
    for n, (i, j) in enumerate(contacts):
        bounce = (previous_end is not None
                  and t[i] - previous_end <= max_flight)
        previous_end = t[j]
        if bounce:
            continue
        warnings = []
        rest = ((t >= t[i] - REST_MS[0] / 1000)
                & (t <= t[i] - REST_MS[1] / 1000))
        if rest.sum() < MIN_REST_ROWS:
            print(f"skipped the hit at {t[i]:.3f} s: too little rest before it")
            continue
        part = slice(i, j + 1)
        tt = t[part]
        each = fsr_n[part] - np.median(fsr_n[rest], axis=0)
        force = each.sum(axis=1)
        # Integrate on to where the gel has settled, see the docstring
        settled = int(np.searchsorted(t, t[j] + SETTLE_MS / 1000))
        if settled >= len(t):
            print(f"skipped the hit at {t[i]:.3f} s: the recording ends "
                  "during it")
            continue
        longer = slice(i, settled + 1)
        a = (accel_g[longer] - np.median(accel_g[rest])) * G
        v = cumulative(a, t[longer])
        x = cumulative(v, t[longer])
        v[1:] -= x[-1] / (t[settled] - t[i])
        a, v = a[:len(tt)], v[:len(tt)]
        x = cumulative(v, tt)
        energy = cumulative((force - args.plate_kg * a) * v, tt)
        k = int(np.argmax(x))

        # Rebound speed, from the time in the air before the next contact
        v_rebound = None
        if n + 1 < len(contacts):
            flight = t[contacts[n + 1][0]] - t[j]
            if flight <= max_flight:
                v_rebound = G * flight / 2
        impulse = np.trapezoid(force, tt)
        weight = args.ball_kg * G * (tt[-1] - tt[0])
        low, high = (args.ball_kg * (v_impact + r) + weight for r in (
            (0.0, v_impact) if v_rebound is None else (v_rebound, v_rebound)))
        if not (low * (1 - IMPULSE_TOLERANCE) <= impulse
                <= high * (1 + IMPULSE_TOLERANCE)):
            expected = (f"{low:.1f}" if low == high
                        else f"{low:.1f} to {high:.1f}")
            warnings.append(f"impulse {impulse:.1f} N s, expected {expected}: "
                            "check the calibration and that all the force "
                            "passes through the FSRs")
        if k == 0:
            warnings.append("the gel never compresses: check --axis and "
                            "--axis-down")
        elif k == len(x) - 1:
            warnings.append("compression never reaches a maximum: the "
                            "acceleration is off, e.g. tilt or vibration")
        if energy[-1] < -MAX_NEGATIVE_SHARE * e_drop:
            warnings.append("the gel gives back more than it took: check "
                            "--axis and --axis-down")
        if (tt[-1] - tt[0]) * 1000 > MAX_CONTACT_MS:
            warnings.append("contact too long for a hit: a push?")
        if energy[k] > e_drop:
            warnings.append(f"more energy than the drop's {e_drop:.1f} J")
        if x[k] * 1000 >= args.gel_mm:
            warnings.append(f"compression reaches the gel's {args.gel_mm:g} mm")
        if np.abs(args.accel_all[part]).max() >= ACCEL_LIMIT_G:
            warnings.append("acceleration reaches the sensor's limit")
        if counts[part].min() < MIN_COUNT:
            warnings.append(f"FSR reading of {counts[part].min():.0f}, below "
                            f"{MIN_COUNT}: peak force is unreliable")
        share = np.trapezoid(each, tt, axis=0) / impulse
        if share.max() > MAX_FSR_SHARE:
            warnings.append(f"{('D8', 'D9', 'D10')[share.argmax()]} takes "
                            f"{share.max():.0%} of the force: off-centre hit?")
        if np.diff(tt).max() > MAX_STEP_RATIO * np.median(np.diff(t)):
            warnings.append("samples are missing during the hit")
        drops.append({
            "at": tt[0] - t[0], "into": energy[k], "kept": energy[-1],
            "share": energy[k] / e_drop, "peak_n": force.max(),
            "mm": x[k] * 1000, "ms": (tt[-1] - tt[0]) * 1000,
            "impulse": impulse, "rebound": v_rebound, "warnings": warnings})
    return drops


def main():
    parser = argparse.ArgumentParser(
        description=__doc__.splitlines()[0],
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__.split("\n", 2)[2])
    parser.add_argument("csv", help="full-rate plot_stream.py -o recording")
    parser.add_argument("--height-cm", type=float, required=True,
                        help="drop height, ball's lowest point to the surface")
    parser.add_argument("--plate-kg", type=float, required=True,
                        help="mass between the FSRs and the gel: the lower "
                             "plate with the accelerometer")
    parser.add_argument("--ball-kg", type=float, default=4.0,
                        help="default: %(default)s")
    parser.add_argument("--gel-mm", type=float, default=20.0,
                        help="gel thickness (default: %(default)s)")
    parser.add_argument("--n-per-ms", type=float, nargs="+", metavar="N",
                        help="A401 calibration, one value or one per FSR "
                             "(default: FSR_N_PER_MS in plot_log.py)")
    parser.add_argument("--axis", choices="xyz", default="z",
                        help="the accelerometer's vertical axis (default: z)")
    parser.add_argument("--axis-down", action="store_true",
                        help="that axis points down, not up")
    args = parser.parse_args()
    for name in ("height_cm", "ball_kg", "gel_mm"):
        if getattr(args, name) <= 0:
            parser.error(f"--{name.replace('_', '-')} must be above 0")
    if args.plate_kg < 0:
        parser.error("--plate-kg can't be negative")
    n_per_ms = args.n_per_ms or ([FSR_N_PER_MS] if FSR_N_PER_MS else None)
    if not n_per_ms:
        parser.error("the A401s aren't calibrated: give --n-per-ms, or set "
                     "FSR_N_PER_MS in plot_log.py")
    if len(n_per_ms) not in (1, len(FSR_KEYS)) or min(n_per_ms) <= 0:
        parser.error("--n-per-ms takes one or three values above 0")

    with open(args.csv) as f:
        rows = list(csv.DictReader(f))
    if len(rows) < 2:
        parser.exit(1, f"{args.csv} has too few rows\n")
    if len({r["boot"] for r in rows}) > 1:
        parser.exit(1, f"{args.csv} spans a reboot, which restarts the clock\n")
    if any(not r[k] for r in rows for k in FSR_KEYS):
        parser.exit(1, f"{args.csv} has rows without FSR readings\n")
    t = np.array([float(r["ms"]) for r in rows]) / 1000
    if any(r["samples"] != "1" for r in rows):
        parser.exit(1, f"{args.csv} isn't a full-rate recording, which has one "
                       "sample per row\n")
    args.accel_all = np.array([[float(r[f"{k}_g"]) for k in "xyz"]
                               for r in rows])
    # An axis pointing up reads less as the plate accelerates down
    vertical = args.accel_all[:, "xyz".index(args.axis)]
    down = vertical if args.axis_down else -vertical
    counts = np.array([[float(r[k]) for k in FSR_KEYS] for r in rows])

    drops = analyse(t, down, counts, np.array(n_per_ms), args)
    if not drops:
        parser.exit(1, f"no hits above {MIN_PEAK_N:g} N found\n")
    e_drop = args.ball_kg * G * args.height_cm / 100
    print(f"{args.ball_kg:g} kg from {args.height_cm:g} cm: {e_drop:.1f} J\n")
    print("  time s  into gel J  of drop  kept J  peak N  gel mm  contact ms"
          "  impulse N s  rebound m/s")
    for d in drops:
        rebound = "-" if d["rebound"] is None else f"{d['rebound']:.2f}"
        print(f"{d['at']:8.3f}  {d['into']:10.2f}  {d['share']:7.0%}  "
              f"{d['kept']:6.2f}  {d['peak_n']:6.0f}  {d['mm']:6.1f}  "
              f"{d['ms']:10.0f}  {d['impulse']:11.2f}  {rebound:>11}")
        for warning in d["warnings"]:
            print(f"          ! {warning}")
    good = [d["into"] for d in drops if not d["warnings"]]
    print(f"\n{len(good)} of {len(drops)} drops passed every check", end="")
    if len(good) > 1:
        print(f": {np.mean(good):.2f} J into the gel on average, "
              f"standard deviation {np.std(good, ddof=1):.2f} J", end="")
    print()


if __name__ == "__main__":
    main()
