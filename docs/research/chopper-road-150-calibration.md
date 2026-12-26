# Chopper Road 150 telemetry calibration

**Keep the bundled profile.** A two-parameter road-load fit improves the two
coastdowns used to estimate it and the confirmed fifth-gear uphill replay.
It worsens the main acceleration replay and has mixed results when one
coastdown predicts the other. The fitted pair is available as a separate local
profile. The known-gear pull supports the existing full-throttle curve near
6,700–7,300 rpm under the tested assumptions.

## Recordings and intervals

The primary recording is the 19:18 iPhone 13 Pro cargo-box run. The padded phone
was free to move slightly. The rider confirmed upright posture, full throttle
on the pulls, and clutch fully in with brakes released during coastdowns.
No measured throttle, brake, clutch, RPM, air temperature, wind, total mass,
fuel quantity or fuel-flow channel was present. The other two approximately
10 km recordings provided sampling and data-quality checks. Handlebar
vibration, the switch to a jacket pocket at about 4:35 in the second recording,
and unknown controls kept both out of parameter fits.

| Elapsed time | Use | Selection |
| --- | --- | --- |
| A 11:38–12:14 | Pull, 6.16 kW mean wheel power | Broad energy window includes shifts. Forward replay starts at 11:40.28 after launch. |
| A 12:17–12:49 | Coast, 90.5 → 40.2 km/h | Trims release and exit. 530 m by integrated speed. |
| B 14:15–14:49 | Pull, 5.16 kW | Wheel-level reconstruction. Shift timings unresolved. Conditional replays start at 14:22. |
| B 14:52–15:07 | Coast, 83.2 → 47.9 km/h | Clutch-in boundary inferred. 265 m by integrated speed. |
| C 16:59–17:19 | Full-throttle fifth, 6.02 kW | Known gear. 81.8 → 74.5 km/h over 428 m, +23.0 m elevation. |
| C 17:26–17:33 | Possible short glide | Context only. Control state and end uncertain. Excluded from fits. |

The earlier 93.6 km/h starting speed for A's coast includes part of the
uncertain release transition. B's earlier reported end speeds and the uphill
distance and grade are reproducible to useful precision. The maximum observed
four-second wheel-power average was 7.10 kW. The earlier 6.88 kW and three
interval means (5.92, 5.22 and 5.83 kW) agree approximately. Window selection,
elevation, integration and rotating inertia explain why exact values differ.
A brief peak or maximum steady engine output cannot be inferred from this.

## Sensor processing

- **Time and speed.** Recover the start epoch from the integer epoch timestamps
  and elapsed columns. Motion streams agree on the clock to within microseconds
  at the median. Accelerometer and gyro run at 99.49 Hz, GPS at 1 Hz and barometer
  at 0.93 Hz. The primary recording has one cached pre-start GPS sample, 25
  negative speed values and two GPS sample gaps over twice the nominal interval.
  Motion streams show no comparable gaps. Use valid GPS speed and elapsed-time
  interpolation over gaps. Median GPS horizontal, vertical and speed accuracy
  fields are 2 m, 3 m and 0.90 m/s respectively. Distance from coordinates is
  17.49 km versus 17.39 km from integrated speed. Local differences still matter.
- **Signed acceleration.** The calibrated accelerometer stream is gravity-free
  in m/s². The raw stream carries gravity, and its median magnitude is about
  1.02 g. Applying the quaternion as device-to-world maps measured gravity to
  vertical to within approximately \(2.4\times10^{-7}\) m/s² in the horizontal
  plane at the median. The inverse leaves 2.69 m/s² horizontally. Compare a
  fitted signed device-axis projection with world-frame acceleration projected
  along the GPS course and local grade. The device fit does better on the
  held-out segment. Lean, pitch, course uncertainty and phone movement limit
  both approaches. A 0.75 Hz gyro diagnostic gives a 90th-percentile rotational
  acceleration bound of about 0.18 m/s² per metre of lever arm in the selected
  windows. The actual offset from the centre of mass and the phone's relative
  motion are unknown, so no lever-arm correction is applied.
  [Sensor Logger export help](https://www.tszheichoi.com/sensorloggerhelp)
  [Apple Core Motion](https://developer.apple.com/documentation/CoreMotion/CMDeviceMotion?changes=_3_8)
- **Filtering and latency.** Zero-phase low-pass filters at 0.4, 0.75 and 1.5 Hz
  give held-out device-axis errors of 0.307, 0.310 and 0.325 m/s², with
  correlations 0.868, 0.864 and 0.849. World/course errors at those cutoffs
  are 0.362, 0.371 and 0.396 m/s². This reproduces the earlier 0.31 m/s² error
  but not the reported 0.922 correlation. The split is 510–790 s for training
  and 790–1100 s for validation. The global optimum samples IMU 0.9–1.05 s
  earlier than the corresponding GPS acceleration. Local optima in A, B and C
  are about 2.0 s earlier. GPS speed filtering and weak features influence
  these estimates. Treat lag as uncertain, use 3 Hz only to locate shift
  candidates, and keep IMU timing out of the GPS/barometer energy fit. Offline
  zero-phase filtering still attenuates sharp changes and can distort edges.
- **Elevation.** Compare raw GPS, GPS with a seven-second local polynomial
  filter, raw barometric relative altitude after offset alignment, and filtered
  barometric altitude with a 121-second GPS correction for drift. Exclude the
  pre-start pressure value and the first 30 seconds from offset estimation.
  Pressure ranges 911.2–917.4 hPa. After alignment the raw GPS/barometer
  disagreement is 2.19 m RMS. The slow GPS-minus-barometer signal varies from
  −1.90 to +3.39 m between the 5th and 95th percentiles. Both streams contribute
  error. The cargo box could also perturb pressure with speed, which this
  recording cannot separate from altitude. Use elevation differences for
  energy and a derivative of the smoothed distance-domain elevation for
  forward replay. A state estimator cannot resolve the missing control, wind
  and pressure observations.

## Road load and drivetrain accounting

The energy windows fit \(-\Delta E / \Delta s\) to the average resistive force.
Energy includes translational kinetic energy, wheel rotational energy (the
bundled inertia adds 8.74 kg effective mass at a 0.283 m rolling radius), and
potential energy of the 205 kg test assumption. The load model integrates
normal-force-scaled rolling and signed quadratic drag along the travelled path.
Wind is positive headwind. Density uses measured pressure and a trial
temperature of 25 °C. Coastdown excludes crank inertia because the clutch is in.
The same force equation supplies the integrated losses for the power pulls.
Trapezoidal quadrature uses the original GPS epochs and interpolated endpoints.
[EPA review of coastdown loss separation](https://www.epa.gov/sites/default/files/2020-05/documents/sae-2020-01-1064-use-trans-data-to-isola-indiv-loss-coastdown-road-load.pdf)

| Combined A and B | Effective force at level (N) | Drag area (m²) | Window RMS (N) |
| --- | ---: | ---: | ---: |
| Barometer, smoothed | 65.5 | 0.527 | 13.6 |
| GPS, smoothed | 46.3 | 0.590 | 17.5 |
| Barometer with slow GPS correction | 52.5 | 0.582 | 17.3 |
| Barometer, omitting wheel inertia | 64.7 | 0.505 | 13.4 |
| GPS, omitting wheel inertia | 45.5 | 0.568 | 17.0 |
| Earlier barometer estimate | 66.6 | 0.493 | 13.4 |
| Earlier GPS estimate | 49.6 | 0.544 | 16.4 |

The corrected-barometer fit uses eleven non-overlapping four-second windows.
Three- to six-second windows and changing the overlap move the answer to about
47–57 N and 0.56–0.61 m². Moving coast boundaries by a second gives about
47–53 N and 0.58–0.62 m². Using coordinates for distance gives 51.9 N and
0.619 m². A-only and B-only give 56.8 N/0.513 m² and 26.5 N/0.812 m².
A ±3 m/s shared wind assumption gives 36–68 N and 0.499–0.699 m². These are
sensitivity ranges. Overlapping windows and neighbouring observations share
sensor errors and the data cannot support a statistical confidence interval.
Omitting one window at a time gives 35.6–60.3 N and 0.509–0.713 m², indicating
substantial influence from individual windows. Adding a linear
speed term lowers RMS from 17.3 to 16.7 N while yielding negative constants
and drag area. The linear and quadratic regressors correlate at about 0.995.

The fitted constant can absorb tires, wheel bearings, unloaded chain or
transmission drag, residual clutch drag and measurement bias. Wheel power in
this study is tractive work at the wheel interface, inclusive of wheel spin-up.
Reported wheel torque is mean tractive force times rolling radius. Crank
torque estimates add the crank spin-up term after dividing transmitted torque
by the assumed loaded efficiency and overall gear ratio. Use the net catalog
brake curve and Motor Lab's existing atmospheric law. Solving that law backwards
adds engine friction and accessory torque before scaling by density, then
subtracts those losses at the reference density. A second friction deduction
from the net output would bias the comparison.

There is no evidence for a separate unloaded mechanical-loss field or a new
loaded efficiency curve. If the coastdown-derived constant is used, loaded
efficiency should represent *incremental* losses under torque so losses in the
constant are not charged twice. The experiment cannot confirm that the
existing assumed 0.91 efficiency isolates only incremental losses. This is a
reason to test the candidate as a pair and retain the current defaults.

## Torque and power cross-check

The bundled gearing is 3.333 primary, 3.000 final and
3.083 / 1.941 / 1.450 / 1.173 / 0.960 in the five forward gears. The manufacturer's
Brazilian documentation supports the gearing and equipment reference, and
the catalog reports 11.27 cv at 8,000 rpm and 1.16 kgf·m at 6,000 rpm.
The experiment specifies model year 2021/2022. The bike's actual tooth counts,
tire fitment and loaded circumference were not independently measured. The
provisional 0.2921 m radius would reduce C's mean 6,929 rpm to 6,713 rpm for the
same speed. An independent tachometer would resolve radius and RPM together.
[Haojue catalog](https://haojuemotos.com.br/storage/catalogos/CONHECA-A-CHOPPER-ROAD-150.pdf)
[Haojue owner’s manual](https://haojuemotos.com.br/storage/manual-proprietario/MANUAL-DO-PROPRIETARIO-HAJOUE-CHOPPER-ROAD-150.pdf)

In A the four plausible sequential shifts appear at aligned elapsed
697.74, 699.53, 701.81 and 705.13 s, at about 25, 40, 53 and 67 km/h. All
imply pre-shift RPM near 7,250–7,335 with the bundled radius. That is an
internal check on the sequence. In B there are multiple comparable dips and
gearing cannot be assigned confidently. Vibration is insufficient to
resolve gears or validate the earlier idle-frequency hypothesis, especially in
the upper rev range. A single-cylinder four-stroke fires at RPM/120 Hz, so
the fundamental at 6,000 rpm already exceeds the recorded Nyquist frequency
of 49.75 Hz. Wheel vibrations, harmonics and aliases introduce alternatives.

| Section | Mean wheel power | Equivalent wheel torque | Inference |
| --- | ---: | ---: | --- |
| A broad pull | 6.16 kW | 78.0 N·m | Includes shifts |
| B broad pull | 5.16 kW | 81.9 N·m | Gear unresolved |
| C confirmed fifth | 6.02 kW | 79.6 N·m | 6,929 rpm, 9.09 N·m at the crank locally |

C's reference-density result is **10.78 N·m and 7.82 kW**, versus **10.69 N·m**
on the bundled curve at that RPM. A's inferred fifth overlaps C's range.
Some brief, less certain third- and fourth-gear windows exceed catalog
peak torque after correction, so they cannot anchor a curve update. There
are no usable first- or second-gear curve points and no informative samples
below 3,500 rpm. The reported low-RPM sluggishness remains useful qualitative
feedback for a future known-gear, measured-RPM check.

| C four-second window | RPM | Wheel power (kW) | Crank torque locally / at reference density (N·m) |
| --- | ---: | ---: | ---: |
| 16:59–17:03 | 7,250 | 6.08 | 8.78 / 10.42 |
| 17:03–17:07 | 7,015 | 5.71 | 8.51 / 10.10 |
| 17:07–17:11 | 6,860 | 5.99 | 9.14 / 10.83 |
| 17:11–17:15 | 6,788 | 6.09 | 9.40 / 11.13 |
| 17:15–17:19 | 6,733 | 6.21 | 9.68 / 11.46 |

At 195–215 kg C's inferred wheel power changes from 5.73 to 6.31 kW. At
efficiencies 0.86–0.95 its reference torque spans 10.34–11.39 N·m. Temperature
of 15–30 °C gives 10.34–11.00 N·m. The current crank spin-up correction is
−0.021 N·m on C's modest deceleration and can be larger in lower gears when
engine speed rises quickly. The scenario sweeps vary one assumption at a time.
The refitted wind sweep leaves C wheel power nearly constant because the fits
use similar speed ranges and the same assumed wind. It cannot tell whether
the actual headwind differed between runs.

## Forward validation and adoption

Starting from measured initial speed, the offline replay integrates speed and
distance with Motor Lab's road-load, crank-inertia and full-load torque kernels.
It uses the measured elevation by distance and holds the chosen gear and
shift schedule fixed. Each shift has a short zero-drive window. Measured
speed is never fed back after initialization. This isolates vehicle
parameters from the optimizer's choice of throttle and shifts. It does not
validate launch clutch behaviour or strategy selection.

| Phase | Speed vs time RMS, baseline → candidate (km/h) | Speed vs distance RMS (km/h) |
| --- | ---: | ---: |
| A fitted coast | 1.77 → 1.49 | 2.01 → 1.94 |
| B fitted coast | 3.67 → 2.06 | 4.28 → 2.47 |
| C confirmed fifth | 1.47 → 0.66 | 1.52 → 0.66 |
| A engaged | 2.09 → 3.29 | 1.69 → 2.63 |
| B early shifts, conditional | 2.17 → 3.61 | 1.98 → 2.87 |
| B late shifts, conditional | 3.38 → 3.44 | 3.12 → 3.27 |

Holding out A gives 3.56 km/h RMS using B's fitted parameters. Holding out B
gives 3.13 using A's. The latter improves on the 3.67 baseline while the former
is worse than the 1.77 baseline. The barometric-only holdouts are 1.91 and
1.22 km/h respectively with a different replay grade. The short possible C
glide improves from 2.62 to 1.71 km/h RMS but its controls are unconfirmed.
C fifth's distance error falls from +7.6 to +0.5 m, and its end speed error
changes from +1.2 to −1.0 km/h. The local summary includes peak and terminal
speeds, target crossing times, acceleration errors and per-window output.

| Configuration | Bundled | Experimental |
| --- | ---: | ---: |
| `chassis.drag_area_m2` | 0.605 | 0.582437 |
| `chassis.rolling_coefficient` | 0.0165 | 0.026108 effective, ≈52.5 N at 205 kg |
| `chassis.wheel_radius_m` | 0.283 | 0.283 |
| `drivetrain.efficiency` | 0.91 assumed | 0.91 assumed |
| Crank curve, inertia and fuel model | Bundled | Bundled |

The extra digits reproduce the run and do not indicate measurement precision.
Keep both experimental road-load values out of the primary profile. The
experiments do not separately identify tire rolling, unloaded losses, loaded
efficiency, crank and wheel inertias, low-RPM torque, engine friction, idle
flow or BSFC. No production physics defect was established in this review.

## Reproduction and next measurements

Set `$cargoBoxZip`, `$commuteOneZip`, and `$commuteTwoZip` to the archive paths.
Pass the cargo-box archive first and the two optional commute archives via
`--supplement`. The script writes an aggregate summary, six figure panels
and a schema-validated experimental YAML. Figures use elapsed time and
distance. Keep generated files and source archives local under ignored
outputs or elsewhere outside version control.

```powershell
uv run --locked --with matplotlib python scripts/calibrate_chopper.py "$cargoBoxZip" outputs/calibration/chopper-road-150 --supplement "$commuteOneZip" --supplement "$commuteTwoZip"
```

1. Weigh the bike, equipped rider and cargo together, note fuel quantity and
   measure loaded rear-wheel rollout over several turns. Check the sprocket
   tooth counts and tire size. These remove multiple assumptions without
   another ride.
2. For new controlled measurements, secure the phone rigidly, log wind and
   temperature, and repeat both directions on the same stretch under similar
   conditions. Use a suitable controlled test location for dedicated
   coastdowns and full-throttle pulls. Separate placement and grade effects
   from mechanical changes before fitting. [Coastdown protocol](https://www.nhtsa.gov/sites/nhtsa.gov/files/2011-20740.pdf)
3. Use an independent tachometer or a securely mounted recording of the
   dashboard alongside a known-gear, repeatable roll-on. Prioritize the
   reported weak 3,000–3,500 rpm range. Test fuel separately with repeatable
   trips or a properly measured idle flow before fitting any fuel parameter.
