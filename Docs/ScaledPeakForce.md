# Peak force scaled to the ball's momentum

How `Tools/compare_materials.py` gets the values in its table and chart "Peak
force scaled to the ball's momentum, no gel".

## Why

In the force tests, the guard lies on an FSR on the wooden board, without gel,
and a 4 kg steel ball is dropped on it. The FSR catches only part of the hit,
and how much depends on the aim and on how the material spreads the load. But
the momentum of the whole ball is known from its mass and drop height. So the
recorded pulse is scaled up until it accounts for all of it.

## Formula

    impact speed      v = sqrt(2 * g * drop height)
    ball's momentum   p = ball mass * v
    impulse           J = area under the FSR's force curve during the hit
    hit length        T = J / measured peak

    scaled peak         = p / T
                        = measured peak * p / J

`J / p` is the share of the hit that landed on the FSR. All values come from
the drop with the highest measured peak for that material and height, because
poorly aimed drops read too low. Only the FSR that was hit is used.

| Drop height | Impact speed | Momentum of 4 kg |
|---|---|---|
| 10 cm | 1.40 m/s | 5.6 N s |
| 20 cm | 1.98 m/s | 7.9 N s |
| 30 cm | 2.43 m/s | 9.7 N s |
| 40 cm | 2.80 m/s | 11.2 N s |
| 50 cm | 3.13 m/s | 12.5 N s |

## Example: standard guard, 20 cm

1. Impact speed: sqrt(2 * 9.81 * 0.20 m) = 1.98 m/s
2. Momentum: 4 kg * 1.98 m/s = 7.92 N s
3. Measured by the FSR: 983 N peak, 4.48 N s impulse
4. Hit length: 4.48 N s / 983 N = 4.6 ms
5. Share on the FSR: 4.48 / 7.92 = 57%
6. Scaled peak: 983 N / 0.57 = about 1740 N

## What it's good for

Aim and a sensor that reads too high or too low by a constant factor change the
peak and the impulse by about the same share, so they mostly cancel out. This
makes it fairer than the measured peak for materials tested on different FSRs.

Use it to compare materials, not as an exact force.

## Assumptions

- **The ball stops without bouncing.** A bounce adds momentum, so the real force
  is higher, up to twice for a perfect bounce. Bouncy materials look better here
  than they are.
- **The force on the FSR rises and falls like the whole hit.** If the edges of
  the guard carry load at another moment than the center, the result is off.
- **Gravity during the hit is left out.** It adds the ball's weight (39 N) times
  the contact time: roughly 3 to 12% of the momentum, the most for low drops.
- **Force is proportional to conductance**, as in
  [CALIBRATION.md](../Logs/Calibration/CALIBRATION.md). A sensor that flattens
  out at high force would make the scaled peak too low.
