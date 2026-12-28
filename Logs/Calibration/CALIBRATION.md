# FSR calibration: ADC counts to newtons

Status: provisional, 2026-12-27. Good to roughly 10-20% between 730 and 867 N on
FSR 1 and FSR 3. Everything outside that range is extrapolated.

## Use this

    conductance (mS) = (4095 - count) / (2.2 * count)
    force (N)        = K * conductance

| Sensor | CSV column | K (N per mS) | Basis |
|---|---|---|---|
| FSR 1 (D8) | `fsr_d8_adc` | 3000 | fitted, people used are up to 16% off |
| FSR 2 (D9) | `fsr_d9_adc` | 3450 | **not calibrated**: replaced since the tests, uses the average of the other two |
| FSR 3 (D10) | `fsr_d10_adc` | 3900 | fitted, people used are up to 11% off |

In code, the factors are `FSR_N_PER_MS` in `Tools/plot_log.py`.
`Tools/gel_energy.py` imports them. Change them there and here together.

| Count | FSR 1 | FSR 2 (average) | FSR 3 |
|---|---|---|---|
| 4095 | 0 N | 0 N | 0 N |
| 3500 | 232 N | 267 N | 301 N |
| 3000 | 498 N | 572 N | 647 N |
| 2500 | 870 N | 1000 N | 1131 N |
| 2030 (firmware trigger) | 1387 N | 1595 N | 1803 N |
| 2000 | 1428 N | 1643 N | 1857 N |
| 1500 | 2359 N | 2713 N | 3067 N |

![Calibration curves](fsr-calibration-curve.png)

## Conditions

- FlexiForce A401 sensors, 2.2 kohm pull-ups to 3.3 V, 12-bit ADC. A lower
  count means more force, and 4095 is no force.
- The 2.2 in the formula is the pull-up in kohm. Older recordings were made with
  4.7 or 1 kohm, and the CSVs don't say which. The change to 2.2 kohm was on
  2026-12-21, at an unknown time, so ask about recordings from that day.

## Data

Recorded 2026-12-22 at 1 kHz. Each person balanced on one sensor at a time for
a few seconds. Force is body weight (lb * 4.448), not a measured force: it
assumes all the weight was on the sensor. Weights are in `weights.csv`.

Peak count per person, from a 21 ms running median:

| Person | Force | FSR 1 | FSR 3 | Used |
|---|---|---|---|---|
| Stefan | 730 N | 2567 | 2858 | yes |
| Stathis | 801 N | 2656 | 2859 | yes |
| Little Alan | 818 N | 2457 | 2733 | yes |
| Kleoni | 867 N | 2668 | 2859 | yes |
| Big Alan | 1512 N | 2467 | 2577 | no |

The FSR 2 sensor used in these tests was replaced on 2026-12-23. Ignore the
`fsr_d9_adc` column in the `weight-test-*.csv` files and any other recording
made before then: it says nothing about the new sensor.

All drop tests in `Logs/` (`accel-gel-*` and `fsr8-*`) were made after
2026-12-23, so their FSR 2 readings are from the new sensor. File dates don't
show this, because git rewrites them.

`weight-test-lukas.csv` has no sustained load on any sensor and can't be used.
That weight is left out on purpose: don't ask for it or estimate it.

## Method

K is a least-squares line through zero of force against peak conductance, per
sensor, rounded to the nearest 100. The peak is the lowest 21 ms running median
of the counts. Don't use the single lowest count: it is a one-sample glitch,
about 70-300 counts below its neighbours.

Run from the repo root to reproduce the fit (prints 2997 and 3927):

```python
import csv
import numpy as np

PEOPLE = {"stefan": 164, "stathis": 180, "little-alan": 184, "kleoni": 195}
for column in ("fsr_d8_adc", "fsr_d10_adc"):
    force, conductance = [], []
    for name, lb in PEOPLE.items():
        with open(f"Logs/Calibration/weight-test-{name}-{lb}.csv") as f:
            counts = np.array([float(r[column]) for r in csv.DictReader(f)])
        windows = np.lib.stride_tricks.sliding_window_view(counts, 21)
        peak = np.median(windows, axis=1).min()
        force.append(lb * 4.44822)
        conductance.append((4095 - peak) / (2.2 * peak))
    force, conductance = np.array(force), np.array(conductance)
    print(column, round((force @ conductance) / (conductance @ conductance)))
```

## Decisions

- **Big Alan is left out** (user's decision). The signal was only 1.1-1.3 times
  the others' average, at 1.9 times the weight. The user believes some of the
  weight missed the sensor. Sensors flattening out at high force would look the
  same, and the data can't tell the two apart.
- **FSR 2's tests are left out** (user's decision). That sensor was replaced, and
  the new one hasn't been calibrated.
- **Peaks, not steady readings, are used** (user's decision). Earlier values of
  3200 and 4400 came from steady readings and are superseded.

## Limits

- The four weights span only 19%, and within them signal and weight don't
  correlate. How people stood matters more than what they weigh, so the data
  supports the average level, not that force and signal are proportional.
- If some weight missed the sensor for everyone, the K values are too high and
  real forces are lower than calculated.
- Nobody has checked that a fast impact reads the same as standing still.
- One-sample glitches at rest look like brief spikes, often 50-250 N.
  `Tools/gel_energy.py` took some for hits in
  `Logs/fsr8-gel-standard-guard-40cm.csv`: 0 of 15 "drops" passed its checks.

## To improve it

Put a stiff puck, slightly smaller than the sensing area, on the sensor and a
scale underneath, so all the load goes through the sensor and is measured. Hold
at least five loads (about 200 to 1500 N) for 5 s each, three times, on all
three sensors. If signal stops rising in proportion, fit a curve instead of K.
