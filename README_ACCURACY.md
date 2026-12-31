Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)

-----------------------

# NEO-F10N horizontal accuracy on Dragger

**Contents:**

- [What is this feature for?](#what-is-this-feature-for)
- [Experiment and reference](#experiment-and-reference)
- [Error over time](#error-over-time)
- [Horizontal track and density](#horizontal-track-and-density)
- [Choosing a covariance floor](#choosing-a-covariance-floor)
- [Using the result on Dragger](#using-the-result-on-dragger)

-------------

## What is this feature for?

A parked robot can look as if it is moving when its satellite position
drifts. During this one-hour test, the antenna stayed still while its
reported positions spread nearly 10 m apart. The robot needs a way to
give those readings less weight when combining them with wheel and motion
sensors.

The driver can set a lower limit on the uncertainty it reports. Dragger
uses **3 m² per horizontal principal axis** for the F10N. This changes how
much the filter can trust a fix. It leaves the measured position alone.

## Experiment and reference

On December 31, 2026, a stationary NEO-F10N produced **18,001 valid fixes**
over 3,600 seconds. All 18,000 receiver intervals were 200 ms. The receiver
used dual-band positioning with the GPS L5 health override enabled. Every
fix had receiver-computed NAV-COV covariance. The recording predates the
new tuning parameters.

After the run, Dragger's secondary ZED-F9P antenna occupied a point 10 cm
south of the original F10N antenna. Its first 30 seconds of fixed RTK
(real-time kinematic) observations gave 152 valid 3D fixes. The median
reported horizontal accuracy was 1.4 cm. We shifted the median F9P
position 0.10 m north to estimate the original antenna position.

All plots use elapsed time and local offsets. The horizontal error is
the distance from that corrected reference, calculated as
`sqrt(east_error² + north_error²)` in a local WGS84 tangent plane.
The reference was measured later and inherits uncertainty from the RTK
base position and antenna offset. It was not independently surveyed.

| Horizontal measurement | Result |
|---|---:|
| Median error | 1.46 m |
| Mean error | 1.86 m |
| Root mean square error | 2.24 m |
| 95th percentile error | 4.03 m |
| Largest error | 5.82 m |
| Mean signed error | 0.31 m east, 0.29 m south |
| Median receiver uncertainty (hAcc equivalent) | 0.72 m |

## Error over time

The log retained the combined horizontal uncertainty derived from NAV-COV,
`sqrt(EE + NN)`, rather than the raw NAV-PVT `hAcc` field. In a separate
125-epoch check, the two agreed within 0.5 mm. The orange trace uses this
equivalent value. It is a scale estimate, not a 95% confidence bound.

![Horizontal distance and receiver uncertainty over time, with signed east and north errors below](docs/accuracy-time.png)

The peak error occurred 57 minutes and 37 seconds into the run. The
receiver estimated 0.74 m at that instant, while the measured error was
5.82 m. The best and worst intervals below illustrate how much the error
changed while the reported uncertainty stayed similar.

| Elapsed minutes | Median error (m) | 95th percentile (m) | Peak (m) | Median hAcc equivalent (m) |
|---|---:|---:|---:|---:|
| 0–5 | 3.04 | 3.52 | 3.84 | 0.65 |
| 5–10 | 2.89 | 3.29 | 3.53 | 0.62 |
| 10–15 | 2.74 | 4.05 | 4.08 | 0.58 |
| 15–20 | 0.90 | 2.55 | 2.67 | 0.64 |
| 20–25 | 1.23 | 1.75 | 1.91 | 0.84 |
| 25–30 | 1.52 | 2.95 | 3.00 | 1.03 |
| 30–35 | 0.96 | 1.53 | 1.56 | 0.65 |
| 35–40 | 1.03 | 1.62 | 1.69 | 0.97 |
| 40–45 | 0.56 | 1.29 | 1.40 | 0.75 |
| 45–50 | 0.51 | 1.39 | 1.51 | 0.70 |
| 50–55 | 3.20 | 4.36 | 4.61 | 0.79 |
| 55–60 | 3.95 | 5.61 | 5.82 | 0.74 |

## Horizontal track and density

The left panel follows the position through time. The right panel counts
fixes in equal-sized cells. Both panels use the same scale and place the
corrected reference at the origin.

![East and north errors colored by elapsed time and binned by density, with the 4.24 m modeled radius](docs/accuracy-plane.png)

The two most distant fixes were 9.72 m apart. Summing consecutive steps
at 5 Hz gave 144.99 m of apparent travel, yet no single step exceeded
0.14 m. The cumulative distance depends on the sampling rate and includes
jitter. The 9.72 m span describes the footprint of the drift.

## Choosing a covariance floor

The recording retained the horizontal variance sum, so we cannot recover
the original ellipse orientation or individual axes. For the comparison,
we split that sum equally between independent East and North axes. With
`h` in meters, multiplier `k` and floor `F` in m², the model is

```text
variance per axis = max(k × h² / 2, F)
95% radius        = sqrt(5.991 × variance per axis)
```

The factor 5.991 is the 95th percentile of a chi-squared distribution
with two degrees of freedom. Under this circular Gaussian model, a fix
counts as covered when its measured error is within that radius.

Using the unrounded 95th percentile error gives a floor of
`4.03462² / 5.991 ≈ 2.72 m²`. Rounding up to 3 m² gives a standard
deviation of 1.73 m per axis and a 4.24 m radius. The largest horizontal
variance sum in the log was only 1.23 m², so both principal variances
would have been below this floor for every valid covariance matrix.

| Candidate | Full-hour coverage | Lowest five-minute coverage |
|---|---:|---:|
| Neutral settings | 46.54% | 0.00% |
| 12× multiplier only | 95.01% | 69.20% |
| **3 m² floor only** | **96.77%** | **68.40%** |
| 4 m² floor only | 98.61% | 83.33% |

The floor leaves larger principal variances intact when reception worsens.
A multiplier increases those variances too. The actual driver operates on
the full horizontal matrix, including East-North cross-covariance.

## Using the result on Dragger

The F10N launch block on Dragger uses a multiplier of 1.0 and a floor of
3.0 m². The standalone driver defaults to 1.0 and 0.0 m². See
[horizontal covariance tuning](https://github.com/slgrobotics/ublox_neo_f10n/blob/main/README.md#horizontal-covariance-tuning)
for launch arguments, fallback behavior and the published covariance type.

The 3 m² floor covered 96.77% of this hour but only 68.40% of the last
five minutes. East and North errors one minute apart had correlations
of about 0.84 and 0.83. Repeated fixes therefore carried much of the
same error. The floor cannot remove that drift.

These are in-sample comparisons from a single stationary run. Before
relying on the setting for navigation, compare the fused position with
an independent reference on another day and along a moving route.

-----------------------

Back to [Main Project Home](https://github.com/slgrobotics/articubot_one/wiki)
