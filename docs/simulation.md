# Simulation model and benchmarks

The local API runs the route-wide optimization model and saves the
selected transitions with speed, gear, clutch, engine load, braking, fuel and
time. The result includes the exact route, vehicle and settings used.

The model has three independent layers. The **route** is a JSON contract of
distance-indexed conditions and knows nothing about how it was produced. The
**vehicle** shares chassis, drivetrain and road-load physics across all
motorcycles. The **engine** shares one warm four-stroke core, and its
**fuel system** decides how fuel is metered: a carburetor or electronic fuel
injection. The optimizer talks to the engine only through
`EngineModel.limits`, `EngineModel.operate` and `EngineModel.idle_fuel`.

## Model assumptions

- The Brazilian RC/RL/RH owner's manual supplies the 149 cm³ displacement,
  128 kg running-order mass, 9 L tank, warm idle range, and transmission
  ratios. The profile assumes 90% fuel fill in that reference mass. The
  Brazilian catalog supplies the power and torque peaks. The manual rounds
  peak power to 8.3 kW and gives a different tank capacity than the catalog.
  The exact model year and the test fuel behind the original engine
  measurements are unverified.
  [Haojue owner's manual](https://haojuemotos.com.br/storage/manual-proprietario/MANUAL-DO-PROPRIETARIO-HAOJUE-CHOPPER-ROAD-150.pdf)
  · [Haojue catalog](https://haojuemotos.com.br/storage/catalogos/CONHECA-A-CHOPPER-ROAD-150.pdf).
- The full-throttle torque curve comes from the two catalog peaks. Between
  idle and peak power it is a parabola with its top at peak torque, and never
  below a line from 60% of that torque at idle. An engine that EPA measured
  follows this shape within 10%. Crankshaft measurements replace the estimate
  over the range they cover. A profile without catalog peaks needs measurements
  at idle and at maximum RPM.
  [EPA engine and gearbox tests](https://doi.org/10.4271/2015-01-1140).
- The model uses dry air and barometric pressure with a standard lapse rate
  between −500 m and 5,000 m. A supplied pressure series overrides the
  barometric approximation. The road load uses signed wind-relative drag,
  rolling resistance, and path-distance-based grade.
  [NASA Glenn atmosphere model](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/earth-atmosphere-equation-metric/).

### Engine core

The engine is a Willans-type mean-effective-pressure model. With the trapped
air charge `x` (1 at full load) and torque `T = bmep · V_d / 4π`:

```text
imep_full(rpm, ρ) = (bmep_full_catalog(rpm) + fmep(rpm)) · ρ / ρ_ref
bmep(x)           = x · imep_full − fmep(rpm) − pmep_closed · (1 − x)
fmep(rpm)         = a + b · krpm + c · krpm² + P_accessory / (ω · V_d / 4π)
fuel              = x · imep_full · V_d · rpm / 120 / (η_i · LHV) · φ(x)
```

- The full-load curve sets `imep_full`, so full load reproduces the catalog
  torque at reference air. Only the combustion term scales with air density;
  friction does not.
- Friction follows the quadratic speed form of Patton, Nitschke and Heywood.
  The Haojue coefficients (0.6, 0.10, 0.012 bar) and 0.8 bar closed-throttle
  pumping are estimates for a small air-cooled single.
  [SAE 890836](https://doi.org/10.4271/890836).
- The alternator, ignition and lights draw a constant accessory power
  (100 W, estimated) whenever the crankshaft turns. Small motorcycles with
  always-on headlights usually use shunt regulators, which load the stator
  near full output regardless of electrical demand. The catalog peaks are
  taken as net ratings with this load connected.
- A closed throttle is choked, so it passes a constant air mass flow: the
  idle charge at idle RPM. That charge sets the lowest fired torque at every
  speed. Idle fuel follows from friction, pumping and efficiency with no
  separate constant (about 0.16 L/h for the Haojue).
- Fuel burns at a constant gross indicated efficiency `η_i` with the fuel's
  lower heating value (38.4 MJ/kg for Brazilian E30 gasoline by a mass mixing
  rule). The efficiency follows from two catalog values, the compression ratio
  `r` and the volume of one cylinder `V`:
  `η_i = (1 − r^−0.27) · (1 − 0.17 · (0.5 L / V)^⅓)`. The first factor is the
  ideal cycle. The second is heat lost to the walls, which weighs more in a
  small cylinder. It gives 0.34 for the Haojue, 0.40 for the HB20 and 0.34 for
  the Fusca. A measured value can replace it. The equivalence ratio `φ` is supplied by the fuel system.
  Fuel beyond stoichiometric adds no torque.
- Light load is inefficient for the physical reason it is in a throttled
  engine: friction and pumping take a larger share. The Haojue carburetor
  map has its lowest BSFC near 90% load, about 390 g/kWh with E30.
- Brake specific fuel consumption, part-load mixture, idle fuel and engine
  braking remain unvalidated against Haojue measurements.

### Fuel systems

| | Carburetor | Electronic fuel injection |
| --- | --- | --- |
| Part-load mixture `φ` | 1.08 (slightly rich) | 1.00 (closed loop) |
| Idle and near-closed throttle | 1.15 | 1.00 |
| Full load | 1.15 | 1.10 |
| Thin air | Fixed jets meter by volume, so `φ` rises by √(ρ_jet/ρ) | Compensated |
| Closed throttle in gear | Keeps burning the idle charge: idle fuel flow, about −2.1 N·m at 5,000 RPM | Cuts fuel above 2,000 RPM: zero flow, about −2.75 N·m at 5,000 RPM |

The difference that matters most for strategy is overrun. A carburetted
motorcycle burns idle fuel whether it coasts in gear or declutched, so it
glides declutched on level road to avoid engine braking; where braking is
needed anyway, either costs the same fuel. Injection makes in-gear
coasting free, which wins whenever braking is needed anyway, for example on a
speed-limited descent. Warm, injection is about 9% more economical in steady
cruise on this profile. A 125 cc dynamometer comparison found a 12–17% gap
cold that narrowed when warm.
[SAE 2012-32-0067](https://doi.org/10.4271/2012-32-0067).

### Vehicle and drivetrain

- Each interval uses constant acceleration, midpoint road loads and engine
  speed, and constant vehicle mass. The wheels' spin inertia (0.7 kg·m² for
  both) adds `I/r²` to the effective mass. In gear, the crank inertia
  (0.006 kg·m²) adds `J · (G/r) · a` to the required engine torque. The
  energy balance includes aerodynamic, rolling, grade, drive and braking work
  and the kinetic energy of the wheels. The model omits rollback, cold start,
  transient roll and pitch dynamics, and thermal effects.
- Drive force uses the rear tire's available grip. The normal load transfers
  rearward by `(m·a + F_grade)·h/L`, where `h` is combined rider and bike
  center-of-gravity height and `L` is wheelbase. The model rejects positive
  drive when the front normal force would be negative. The Haojue's 1.285 m
  wheelbase comes from the manual. The 55% rear share, 0.59 m CG height and
  16 N·m crank-side clutch capacity are estimates. Braking still uses both wheels.
  [Haojue owner's manual](https://haojuemotos.com.br/storage/manual-proprietario/MANUAL-DO-PROPRIETARIO-HAJOUE-CHOPPER-ROAD-150.pdf)
  · [Motorcycle load-transfer derivation](https://fenix.tecnico.ulisboa.pt/downloadFile/1407770020547901/Master%20Thesis.pdf).
- A vehicle profile has a `kind`: `motorcycle` or `car`. Each kind has its own
  chassis model and its own limits, for example a car's reference mass runs from
  500 to 4,500 kg. Engine, fuel, drivetrain, start-stop and the solver are shared.
  Only the traction limit differs. A motorcycle drives its rear wheel. A car sets
  `drive_axle` to `front`, `rear` or `all`. The driven load is the front share of
  the normal load minus the transfer (front), the rear share plus the transfer
  (rear) or the whole normal load (all). Acceleration therefore reduces the
  traction of a front-drive car. The wheelie guard on the front normal force
  applies to both kinds.
- The gearbox loses torque in two ways. A share goes to the loaded gears, chain
  and joints (`efficiency`). A fixed part goes to oil and bearings at any load
  (`drag_nm` plus `drag_nm_per_krpm`). The fixed part matters most in light
  driving. The Haojue keeps both in one efficiency of 0.91, because its
  telemetry could not separate them.
- An automatic car picks its own gears. See [Automatic gearboxes](#automatic-gearboxes).
- In a manual, a standing start can select 1,800, 2,250, 3,000, 4,500 or 6,000 RPM on the
  bundled bike. The graph charges time and fuel for the initial spin-up.
  It holds the chosen RPM while the clutch slips until the gearbox catches up.
  Fuel uses separate slip and locked operating points within an interval
  that crosses lock-up. The clutch transmits finite torque and dissipates
  heat at the speed difference. The crank accelerates with the wheel after
  lock-up. Optional comfort and minimum release-time limits are off by default.
  A creeping start below first-gear idle speed can also start in slip mode,
  with its initial engine speed already set to the chosen RPM.
- Declutched intervals idle. Each sequential click takes 0.25 s by default.
  A coupled shift includes its configured shift time and clutch synchronization.
  Short intervals can share a coast-to-engaged transition. Re-engagement
  brings the crank from its free speed `ω₀` to gearbox speed `ω` at a wheel
  work cost of `J·ω·(ω − ω₀)`. Slip heat is `½J·(ω − ω₀)²`.
- Speed and RPM traces include stationary spin-up, slip, lock and the two
  sides of a shift boundary. Engine load is a held interval estimate.
- The adaptive grid places its checkpoints on one distance grid. A bisection chooses
  the time scale `τ`, and the regular step is expected speed times `τ`,
  bounded by the selected minimum, maximum and interval budget. Expected
  speed follows the reference pace with acceleration and stopping envelopes.
  Extra caps resolve standing starts, stopped finishes and the 120 m around
  speed-band and grade changes. Regular step lengths are rounded down to a
  small set to reuse calculations. Every checkpoint is a multiple of the
  minimum step; only the route end is off this grid. Events, speed-target
  changes and road-condition changes move to the nearest grid point, so an
  interval never ends a hair from an event. Elevation, curvature and weather
  samples are not checkpoints: each interval takes its grade from the elevation
  at its two ends and its curvature from the sharpest sample inside it.
  Departure cells last at least 0.9 s at the expected launch pace and widen
  with the speed lattice, so that each can gain a few lattice speeds. Approach
  cells keep their size, since braking and natural deceleration round to the
  grid only once per glide, whatever the grid is.
- The speed lattice is normally 0.5 m/s, and always that fine below 4 m/s,
  where a launch cell can gain little. At the first half meter, the model
  adds speeds that split the initial constant-acceleration 1 m command.
  Short cells at high speed would hide gentle speed changes on a discrete
  lattice. The mesh keeps such cells mainly where conditions demand them,
  and held-throttle edges cross several cells before snapping to grid speed.
  If the graph exceeds its limit, the solver first reduces the distance
  interval budget, then coarsens the speed lattice as a fallback.

### Automatic gearboxes

The driver of an automatic controls only the accelerator and the brakes. The
solver does the same: it picks speeds, and the gearbox picks the gear.

- **Torque converter.** It replaces the clutch. The engine spins faster than the
  gearbox and gains torque in exchange, up to 1.9 times when the car starts to
  move. The rest becomes heat. The curves come from a GM 6T40 gearbox measured
  by the EPA. The vehicle's stall speed and torque gain scale them.
- **Lock-up.** From second gear up and above 1,200 RPM, the converter locks.
  Engine and gearbox then turn together, and a closed throttle can cut the fuel.
- **Shift map.** Light throttle shifts up near 1,650 RPM and down near 1,050 RPM.
  A heavier foot holds each gear longer. The map also comes from the 6T40, scaled
  to the RPM of peak power. The accelerator position follows the engine power.
- **Kickdown.** If the gear is too weak for the speed change, the gearbox drops
  to one that is strong enough.
- **Waiting in Drive.** The engine pushes against the stopped converter, so a wait
  burns more than in neutral.
- **Not included.** Shifts take no time and keep full torque. A real gearbox
  also limits torque in first gear. That makes a full-throttle start too quick.

## Solver model

The optimizer maps route conditions, vehicle parameters and settings to a
directed acyclic graph. A node records the station, speed, selected gear and
clutch state. During launch the state also carries the selected slip RPM. Each edge represents an allowed
transition, with predicted time, fuel, and objective cost. For a distance
interval `ds`, the required acceleration is `(v_end² - v_start²) / (2 ds)`.
The necessary wheel force follows from effective mass times acceleration
and the road loads. The engine model returns the load, fuel and any braking
required, and the graph keeps transitions that satisfy traction, drivetrain,
and terminal constraints.

Unpowered riding has no continuous control, so a single-interval edge can
only reach a grid speed by braking away the difference from its natural
deceleration. At 25 m and 0.5 m/s that wasted about a third of the glide's
energy and biased plans against gliding. Glide edges therefore span 2 to 12
intervals, declutched or in gear with the throttle closed, following the
exact natural deceleration. They round to the grid once, in the final
interval, by braking or, in gear, with a small throttle opening.

Full throttle has the same problem: it is the other end of the control range,
so a single-interval edge can only round its end speed down. Pull edges span
2 to 12 intervals at full load in one gear and also round once, in the final
interval, with a slightly lower load. The saved plan expands glides and pulls
back into their intervals.

A gear shift takes a fixed time, about 0.5 s, whatever the interval length.
An interval that lasts at least 0.35 s longer holds the whole shift. Otherwise
a shift edge crosses as many intervals as the shift needs: the vehicle rolls
until the clutch closes, then drives to any grid speed by the end of that
interval or, after full throttle, the next. Without these edges, short
intervals could not hold a shift, and a hard 0–100 km/h run lost more than a
second.

The solver adapter accepts the graph, additive costs, total time and fuel
constraints, and each edge's stage along the route. It translates them into a
sparse shortest-path problem for SciPy or a binary unit-flow model for SCIP
through OR-Tools. The adapter returns ordered transition indices, proof
status and, when available, the objective and lower bound. MotoLab maps those
transitions back into its own plan and telemetry, checks their continuity,
resource use, and energy balance, and saves the solver's output as MotoLab
JSON.

### Progress reporting

`solve` accepts an optional `progress(stage, done, total)` callable. Each stage
fixes one total and reports non-decreasing work at most 200 times, and its last
report has `done == total`. Exceptions from the callback propagate, so a worker
can cancel a solve. With no callback the solve is unchanged.

| Stage | Work counted | `done / total` |
| --- | --- | --- |
| `graph` | Route intervals while `RouteModel.build` adds edges | intervals built / all intervals |
| `glides` | Glides, full-throttle spans and shifts precomputed by `all_glides` | spans done / spans |
| `path` | The path search around `solve_path` | `0/1`, then `1/1` |
| `pricing` | Time and fuel pricing passes | pass / a fixed upper bound, closed at the bound |
| `policy` | Backward passes in `solve_signals` | stations done / station count |
| `finer` | Passes with finer speeds near the best plan | passes done / passes |
| `draws` | Sampled trips in `cycle_result` | draws done / `signal_draws` |

`graph` starts only after the early size projection has passed, so a grid that
is retried does not restart a stage the caller has already seen. The run worker
throttles these reports into `status.json` (see
[architecture](architecture.md#files-and-reproducibility)).


If the unconstrained shortest path meets all trip budgets, it is globally
optimal on this grid. Only two trip-wide limits are hard: the fuel budget and
an internal safety bound on travel time, `min(8 h, 90 s + length / 2 m/s)`,
which keeps an Economy plan with no time cost from crawling. A plan over the
bound is solved by pricing time:
each priced shortest path gives a Lagrangian lower bound, and bisection on
the price brackets the limit. Because the trade-off between fuel and time
jumps between plan families, the adapter also prices leading route stages
lower than the rest to blend a slower and a faster plan along the route, then
runs an exact time-constrained label search on the union of every plan found.
For an arrival target, in any objective, weighted shortest-path solves
provide an incumbent and a lower bound for the piecewise-linear lateness cost. SCIP handles small
coupled cases, up to 60,000 transitions and 15 seconds, and never replaces a
better plan. A graph projected above 8 million transitions first reduces the distance
budget. Only then does it try a coarser speed lattice, up to 4 m/s.

### Finer speeds near the best plan

The speed step is the largest source of error: every interval that ends off
the lattice pays to reach it. Halving the step on the whole grid costs up to
four times the memory, so finer steps look only in a corridor around the best
plan found so far:

- Each pass divides the step by up to 4 and keeps the speeds within 3 of the
  previous steps, and at least 0.75 m/s, of the plan at each station. All gears
  and clutch states stay available.
- Passes stop at 0.0625 m/s, or 0.125 m/s on routes with traffic lights, where
  a further pass gained only 0.4%.
- With lights, the corridor covers 200 sampled trips. The score of a policy
  counts every light outcome, sampled or not.
- A pass is kept only if its score is better. A corridor that would exceed the
  transition limit is halved until it fits.
- The result is the best plan inside the corridor, not a proven optimum of the
  fine lattice, so it has no lower bound. Starting from 0.5, 1 or 2 m/s changes
  the final score by up to 0.3% on the routes below, which suggests the
  corridor rarely hides a better plan.

| Route | Vehicle | Score on the 0.5 m/s grid | With finer speeds |
| --- | --- | --- | --- |
| Flat 2 km | Chopper Road 150 | 1.0794 | 1.0715 (−0.7%) |
| Flat 2 km | HB20 | 1.5255 | 1.5061 (−1.3%) |
| Hills 2.5 km, two stop signs | Chopper Road 150 | 1.3011 | 1.2648 (−2.8%) |
| Hills 2.5 km, two stop signs | HB20 | 2.0024 | 1.9434 (−2.9%) |
| Hills 1.5 km, two traffic lights | Chopper Road 150 | 1.5240 | 1.4936 (−2.0%) |
| Hills 1.5 km, two traffic lights | HB20 | 2.2941 | 2.2329 (−2.7%) |
| Performance, 400 m | HB20 | 10.2408 | 9.4451 (−7.8%) |
| Hills 15 km (2 m/s grid) | HB20 | 1.4390 | 1.3875 (−3.6%) |

Halving the distance intervals as well was tried on seven routes with both
vehicles. Scores moved by 0.4% at most, except a sprint that got 1.6% worse,
for up to twice the time, so the finer passes keep the mesh rules.

Solver status and the reported bound apply to this discretization and the
model assumptions.

- [SciPy sparse shortest-path solver](https://docs.scipy.org/doc/scipy/reference/generated/scipy.sparse.csgraph.dijkstra.html)
- [OR-Tools mixed-integer optimization with SCIP](https://developers.google.com/optimization/mip/mip_example)
- [Route-aware spatial optimization research](https://doi.org/10.1016/j.automatica.2023.111483)

## Objective and route targets

Map imports that include a forecast save the estimated age of recent rain at
the projected arrival time for each weather sample. From forecast uses that
profile with a configurable recent-rain window (one hour by default). Dry
and Wet are route-wide overrides. Mark individual distance ranges dry or wet
in the Route tab to correct the inferred condition on those stretches. Wet
intervals multiply the vehicle's grip
coefficient by a provisional 0.8 by default. This affects drive traction,
braking capacity, and the shared grip budget in corners. The forecast
estimates road wetness from hourly rainfall. Missing rain data uses the dry
baseline. Surface materials and standing water are outside this estimate.

Simulation settings are grouped into Trip, Driver, Road & weather, Traffic
signals, and Solver. Driver braking and cornering thresholds use the objective
defaults when the overrides are blank. For timed signals, Results can select
a seed and recompute the Monte Carlo spread over a subset of the saved
sampling bank. The saved bank size is configured in Solver. This keeps the
optimized policy and saved run snapshot unchanged.

Map imports estimate horizontal curvature from circles through three points
over a 20 m window. The route stores curvature in inverse metres and the route
editor accepts radius in metres, with zero representing straight road. Map
centerlines approximate the rider's path, particularly at intersections.
Reimport an existing map route to populate the profile, or set radius points
in the editor. The first model assumes no banking.

The optimizer estimates lateral acceleration as squared speed times curvature.
It uses the highest speed and sharpest curvature in the interval. On curves,
the combined longitudinal and lateral tire-force estimate must stay within
80% of the configured grip. Lateral usage also receives a time-weighted
quadratic penalty starting at 25% in Economy, 30% in Balanced, or 45% in
Performance. These are calibration defaults. Results show interval estimates
for lateral acceleration, lateral grip use, and combined grip use.

Engine use has two comfort penalties with the same form as the braking
penalty: a weight of 20 times the interval duration times a squared excess,
normalized like time. High revs are penalized above 85% of the redline by
default, with the excess measured as a share of the band from that point to
the redline and averaged over the interval's start and end RPM. Lugging
penalizes throttle above 25% of the range from closed to full load at low
RPM. It applies at full weight at idle and fades linearly to zero at a
ceiling of idle + k × (peak-power RPM − idle). The fuel system sets k: 0.25
for a carburetor and 0.125 for injection. The injection value follows the
WLTP minimum drive speed for higher gears, and the carburetor value matches
the rider's report of sluggish response below about 3,500 RPM. On the Haojue
the ceiling is about 3,350 RPM. A rider setting can override k.

Opening a closed throttle hesitates: a carburetor's vacuum-lifted slide and
the fuel film on the intake walls both settle over engine cycles, and fewer
cycles pass each second at low RPM. The delay is a fixed lag plus a number of
power cycles (one every two revolutions), scaled by the throttle opening:
0.1 s and 10 cycles for a carburetor, 0.05 s and 3 cycles for injection. A
full opening at 2,000 RPM therefore takes about 0.7 s on a carburetor and
0.14 s with injection. Torque is assumed to ramp in linearly, so half the
delay is charged as travel time in every objective, and the engine burns
20% (carburetor) or 5% (injection) extra fuel during it. The cost applies
where the throttle is known to have been closed: after a shift, on
re-engagement after a glide, and at launch. The solver state holds no
throttle history, so gradual roll-ons within a gear are covered only by the
lugging penalty. All these values are provisional and are to be calibrated
with phone-recorded roll-on and snap-throttle runs.

Friction braking has a soft threshold of 25% of available force in Economy,
30% in Balanced, and 50% in Performance. Each motion interval adds 20 times
its duration in seconds times the squared fraction above the threshold, using
the same time normalization as the speed-tracking cost. The physical brake
capacity and signal crossing rules still govern feasibility. The thresholds
and weight are provisional. The cost applies to all braking, including when
a changing light requires a hard stop. Approaching a stop sign, a fixed red
light, or a stopped finish, the minimum and reference speeds taper toward the
stop at the nominal deceleration corresponding to the threshold. The upper
speed bound is unchanged. Variable signals retain their shared route targets
across signal outcomes.

Time is normalized by a 14 m/s reference trip and fuel by 2.5 L/100 km.
Economy minimizes normalized fuel. Performance minimizes normalized travel
time. Balanced combines the two costs using the selected fuel weight. Every
objective adds a lateness penalty of 5 × (lateness / target)², already
dimensionless, when the optional arrival target on the Route tab is set.
Arriving early costs nothing extra, and a blank target leaves the plan to the
objective alone. The target is never a limit, so a target below what the
motorcycle can achieve leaves the plan feasible and as early as practical.
The penalty adds to the time cost: Performance already pays for every second,
and its marginal cost per second of lateness matches that time cost at about
10% lateness on a 14 m/s trip. Each objective also adds
0.25 seconds of equivalent cost per completed gear change and duration-
weighted quadratic deviations below the minimum, above the maximum, and
from the average. Average-speed deviations within ±10% of the tracking target
carry no tracking cost by default. Beyond that, the cost grows with the square
of the excess. The minimum and maximum penalties still apply. Set the tolerance
in Simulation → Driver, where 0% tracks the exact target. The average deviation
uses speed clamped to the band.
The average is the expected traffic speed and may lie outside the authored
limits, for example in a jam or where traffic exceeds the posted limit.
Traffic sets the pace: the effective band then stretches to include the
average, so riding with traffic carries no band penalty.
The provisional weights are 22 for below, 55 for above, and 5 for average
deviation. A minimum-speed section replaces the band's minimum inside
`[start_m, end_m)`, capped at the local maximum, so a stretch where traffic
expects more can be held above the default. A section above the maximum gives
a minimum equal to the maximum. A rolling finish must meet the minimum of the
final traversed
section when targets are enabled. The speed chart switch ignores its saved speed targets, penalties, diagnostics,
and rolling finish minimum when off. The optional arrival target is
independent of that switch.

The clutch is modeled as engaged or declutched, with re-engagement time and
slip energy charged by the physics. A slipping clutch while riding only turns
engine power into heat, so it is never the cheapest way to cover distance
above first-gear idle speed. Each declutch-and-re-engage cycle can also carry
a **clutch cycle penalty** in fuel-equivalent millilitres, for rider effort
and wear, much like a start-up cost in unit commitment. The default penalty is 0.1 mL per cycle.
At 40 km/h on a flat 3 km road, Economy with matched average and finish speed:

| Penalty per cycle | Clutch cycles | Economy | Speed swing |
| --- | ---: | ---: | --- |
| 0 mL | 24 (5.4/min) | 62.3 km/L | 34–49 km/h |
| 0.1 mL | 11 (2.4/min) | 61.5 km/L | 25–54 km/h |
| 0.5 mL | 7 (1.6/min) | 60.1 km/L | 25–58 km/h |
| 1 mL | 0 (0.0/min) | 54.5 km/L | 38–58 km/h |

A nonzero penalty reduces clutch cycling and can change the speed swing. Pulse-and-glide studies for cars
report the same trade-off with comfort penalties.
[Whitehair, Denlinger and Fathy](https://arxiv.org/abs/2012.11435).

## Route events and stop-start

The map importer matches OSRM's ordered route-node annotation to OSM nodes
queried from Overpass. It imports `highway=traffic_signals`,
`crossing=traffic_signals`, `highway=stop` / `stop=all`, and `highway=give_way`.
Directional node and parent-way tags are checked against the route's direction.
Signals within 30 m along the route are merged at the first signal reached;
stop nodes are placed 3 m before their mapped point. Events within 20 m of
either route endpoint are omitted. Source node and way IDs are preserved. OSM
coverage is incomplete, particularly for stop signs; imported events are
editable and raw provider responses are stored with the import.

Stop signs and closed lights require arrival at `STOP_SPEED = 0.35 m/s`. Their
wait is added to trip time and the route objective. A running engine burns its
modeled idle flow during the wait. A vehicle profile may enable start-stop:
after its configured minimum wait, idle fuel is replaced by a restart-fuel
estimate. Stationary waiting does not count as a speed-band violation. Open
lights do not add a stop or wait. Give-way events are displayed but do not yet
alter the riding plan.

Probabilistic lights run one cycle: green, then amber, then red. A light
sets the whole cycle (30-300 s) and the share of it that is green; red is
what is left after green and amber, and every light needs at least 5 s of
green and 5 s of red. Blank values fall back to the solver defaults: a 93 s
cycle at 43% green. Amber defaults to 3 s through 40 km/h, 4 s through
60 km/h, and 5 s above that, using the authored maximum speed as a proxy
for the posted limit. With no speed profile it uses 3 s. The amber
estimates follow the intervals discussed in section 6.7 of
[Brazilian MBST Volume V](https://www.gov.br/transportes/pt-br/assuntos/transito/arquivos-senatran/docs/Sinalizacao_semaforicavol_V_alterado.pdf/%40%40display-file/file).
Actual timings are specific to each intersection. Signalized pedestrian
crossings import with a 75 s cycle at 60% green. In the binary fallback
model the chance of red is the share of the cycle that is not green; an
explicit chance still wins, and the fixed-wait default is half of the time
that is not green.

At the first control station within sight (100 m by default), a random
arrival sees each colour with probability proportional to its duration.
The residual time is uniform over that phase. Conditional on the colour
surviving another interval, its remaining support shrinks by the time
elapsed. An observed switch starts a new phase clock. A countdown display
reveals the initial residual bucket too.

The clock uses 1 s buckets by default. Each edge advances it by the lower
or upper adjacent bucket count with weights proportional to the fractional
duration. This avoids rounding every short edge to zero. Colour changes
inside an edge use the edge's interpolated motion to check amber onset.
Cycle lengths and crossing times therefore have clock and motion grid
error. On amber, the rider must stop if (v^2/(2a)) fits before the line,
using comfortable deceleration (a=3\,\mathrm{m/s^2}) by default. Otherwise
the rider may proceed only if the current speed can clear the line before
red. An action with any unsafe branch is inadmissible. Red arrival requires
a stop and a wait to green. If red ends on the approach, the rider may
continue. The optimization integrates the conditional residual wait and
fuel, including the start-stop threshold. If amber requires a stop and
the rider reaches the line during amber, the wait includes the rest of
amber and the red phase.

The backward pass branches only inside visibility windows. Close
probabilistic signals within 30 m use the first control at the intersection.
Overlapping observations are evaluated jointly, including colour changes
during another light's wait. The lights' clocks run independently, so the
solver advances one at a time instead of listing every combination. When the configurable joint state budget is
exceeded, farther lights use the binary observation and fixed-wait model.
The result identifies those lights. Pooled-label search and SCIP are
skipped for probabilistic routes. When no
policy can handle every outcome, the failure reports the deepest dead
visibility station; every reveal in front of it is dead only because
infeasibility propagates backward.

### Synced lights (waves)

Lights on one road can be timed as a wave so a rider at its wave speed meets
green at every light after the first. The head light, the first by distance,
sets the timing: its cycle, green share, amber, countdown and binary chance
of red apply to every member, and the others carry no timing of their own.
Each light runs late against the one before it by the distance between them
divided by the wave speed, aligned to the start of green. The rider knows
the wave speed and the colours seen, but never a countdown, unless the head
shows one. The solver hands one clock from light to light at departure, so a
wave costs no more states than a single light, and the lag rounds to the
clock bucket (1 s by default). If the joint state budget cannot keep one
member, the whole wave falls back to the binary model. Create waves by hand
in the Events tab: Ctrl+click the lights and press Sync lights.

Expected fuel, time, and score come from the backward pass. Expected time
is used for the safety bound and the arrival target. Penalizing the
expected time, not the time of each outcome, keeps the backward pass additive
across stages. The pass prices each second at the penalty's slope at the
expected arrival.
The result reports the expected time against the target. Seeded replays (1,000
by default) estimate P10–P90 and provide alternate trips. The result keeps
the compact replay data so **Draw again** works after restart without solving.
The all-green trace can retry each group of overlapping windows to find
a ride that reached every light on green. The worst sampled trace has the highest sampled motion-and-wait
score. This is a sample extreme, and the spread excludes the lateness
penalty applied to the expected trip time. Signal colours appear on the
time axis.

To compare strategies fairly, set the **Arrival target** on the Route tab,
which holds the Economy plan's average speed within a few percent, and
**Finish at starting speed**, so no plan gains by shedding kinetic energy
before the line.

## Standing-start benchmark

The flat 1 km benchmark starts from rest with the bundled Haojue, an 80 kg
rider, and 4 L fuel. The reference speed is 50 km/h and the soft band is
0–50.4 km/h until 100 m, then 49.0–50.4 km/h. The reference-deviation weight
is 0.1 so the initial speed error does less to dictate launch intensity.
Balanced uses its default 50% fuel weight. Rider limits are off. The cruise
column measures the next 500 m after the first crossing of 50 km/h.

| Objective | Into second (s) | Into second (m) | Slip RPM | 0–50 km/h (s) | First 100 m fuel (mL) | Share of trip fuel | Next 500 m (km/h) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Economy | 5.09 | 21.4 | 1,800 | 16.74 | 4.05 | 17.2% | 49.4 |
| Balanced | 3.45 | 14.9 | 3,000 | 14.23 | 5.41 | 22.2% | 50.1 |
| Performance | 3.98 | 22.2 | 6,000 | 8.71 | 7.77 | 16.8% | 50.4 |

First-meter mean acceleration is 2.00, 3.13 and 4.50 m/s² for Economy,
Balanced and Performance, respectively. Performance uses the high-RPM
engine torque and keeps first longer. A higher launch intensity does not
necessarily mean an earlier upshift.

| Minimum step | Economy first 100 m (s / mL) | Balanced first 100 m (s / mL) | Performance first 100 m (s / mL) |
| --- | ---: | ---: | ---: |
| 2 m | 14.033 / 4.329 | 12.603 / 5.013 | 10.745 / 7.455 |
| 1 m | 14.920 / 4.048 | 11.825 / 5.413 | 10.664 / 7.766 |
| 0.5 m | 14.920 / 4.048 | 11.825 / 5.413 | 10.664 / 7.766 |

The 1 m and 0.5 m runs differ by less than 0.01% in first-100 m time and
fuel. Both hold one acceleration command through the first metre. The
0.5 m mesh integrates that command in two pieces and can resolve later
controls more finely when the budget permits. The 2 m mesh changes some
gear and clutch decisions, so the convergence claim applies to the stated
benchmark and the 1 m to 0.5 m comparison.

The owner's approximate 2–3 s to settle the clutch and reach second is a
calibration reference. An example rider setting is a 0.65 s minimum slip
release time and 2.8 m/s² comfortable launch acceleration. With Balanced
on this route it chooses 1,800 RPM and selects second at 3.68 s. Use
measured starts to tune such settings for a particular rider and route.

A flat 15 km route and a 15 km route with the bundled rolling-hills
profile extended to 15 km retained the default 0.5 m/s speed lattice.
Routes with many mandatory points can still need a coarser lattice.
The selected lattice and interval count are saved with the result.

## Fixture results

Runs use the bundled Haojue Chopper Road 150, 80 kg payload, 4 L of starting
fuel, a standing start, and a rolling finish. These are model predictions.

| Route | Targets | Objective | Time (s) | Fuel (mL) | Finish (km/h) |
| --- | --- | --- | ---: | ---: | ---: |
| Flat, 1 km | On | Economy | 79.5 | 22.4 | 39.6 |
| Flat, 1 km | On | Balanced | 75.9 | 24.6 | 41.4 |
| Flat, 1 km | On | Performance | 72.7 | 36.9 | 52.2 |
| Hills, 4.5 km | On | Economy | 365.4 | 93.7 | 32.4 |
| Hills, 4.5 km | Off | Economy | 638.9 | 65.5 | 19.8 |
| Downhill, 1 km | Off | Economy | 70.3 | 3.2 | 77.4 |

## Cars against official figures

The bundled cars use catalog data and general estimates. Nothing was tuned to
make these numbers match, except the wall-heat constant, which was fitted to a
different engine. `tests/test_official_figures.py` repeats the comparison.

| Car | Figure | Official | Model |
| --- | --- | ---: | ---: |
| HB20 1.6 manual | 0 to 100 km/h | 9.7 s | 10.3 s |
| HB20 1.6 manual | Top speed | 185 km/h | 204 km/h |
| Solaris 1.6 manual | European test, city | 8.0 L/100 km | 7.4 L/100 km |
| Solaris 1.6 manual | European test, road | 4.8 L/100 km | 5.4 L/100 km |
| Solaris 1.6 manual | European test, overall | 6.0 L/100 km | 6.1 L/100 km |
| HB20 1.6 automatic | 0 to 100 km/h | 11.0 s | 9.2 s |
| HB20 1.6 automatic | Top speed | 186 km/h | 201 km/h |
| Solaris 1.6 automatic | European test, city | 8.9 L/100 km | 7.5 L/100 km |
| Solaris 1.6 automatic | European test, road | 5.3 L/100 km | 5.3 L/100 km |
| Solaris 1.6 automatic | European test, overall | 6.6 L/100 km | 6.1 L/100 km |
| Fusca 1600 | 0 to 100 km/h | 18.3 s | 18.6 s |
| Fusca 1600 | Top speed | 138 km/h | 135 km/h |

- The Solaris has the HB20's engine and gearbox type. It stands in because the
  European test (NEDC) can be rebuilt exactly from straight lines, and the
  Brazilian one cannot.
- The official test starts with a cold engine. The model is always warm, which
  explains the lower city figures. Cold gearbox oil adds to the gap in the
  automatic.
- The automatic's full-throttle sprint is 16% too quick. The model has none of
  the torque limits that a real gearbox computer sets.
- The model overestimates the HB20's top speed by 10%.
- The Fusca's fuel use is not confirmed. The model gives about 11 km/L at a
  steady 100 km/h. Magazine tests from the 1970s report 9.8 km/L on the road and
  6 to 7 km/L in the city.

## Riding strategy study

Flat 3 km road, Economy, travel time held at the stated average speed (the
tables below came from an exact cap; the soft target arrives a few percent
late), starting and finishing at that speed, using the adaptive distance mesh and a
0.5 m/s speed lattice. Steady cruise
is the best gear at constant speed. Solver gaps were below 2%.

| Average | Carburetor steady | Carburetor solved | Gain | Declutched | Speed swing | Injection steady | Injection solved | Gain |
| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| 30 km/h | 64.7 km/L | 73.1 km/L | +13.1% | 64% | 23–38 km/h | 70.4 km/L | 80.7 km/L | +14.6% |
| 40 km/h | 54.1 km/L | 62.3 km/L | +15.1% | 60% | 34–49 km/h | 58.9 km/L | 68.4 km/L | +16.0% |
| 50 km/h | 44.5 km/L | 50.2 km/L | +12.7% | 53% | 41–63 km/h | 48.5 km/L | 54.1 km/L | +11.6% |
| 60 km/h | 36.6 km/L | 39.7 km/L | +8.7% | 44% | 52–70 km/h | 39.8 km/L | 42.8 km/L | +7.5% |
| 70 km/h | 30.3 km/L | 31.4 km/L | +3.6% | 31% | 59–79 km/h | 33.0 km/L | 34.0 km/L | +3.0% |
| 80 km/h | 25.4 km/L | 25.3 km/L | -0.2% | 3% | 67–81 km/h | 27.7 km/L | 27.6 km/L | -0.1% |

Pulse and glide, a pulse in top gear near 80–90% load followed by a
declutched glide, beats steady cruise at low and medium speed. Its advantage
shrinks as aerodynamic drag grows. At 80 km/h the steady baseline and the
solved plan have similar fuel use.
This agrees with optimal-control studies of the strategy for cars, which
find a critical speed above which steady driving is optimal.
[Whitehair, Denlinger and Fathy](https://arxiv.org/abs/2012.11435)
· [Fuel-optimal cruising with a stepped transmission](https://trid.trb.org/view/1376413).
The gains are model predictions that depend most on the light-load fuel
penalty, idle fuel and drivetrain losses, all of which need measurement.

Grid convergence on a 2 km version at 40 and 50 km/h, carburetor:

| Speed step | 40 km/h | 50 km/h |
| --- | ---: | ---: |
| 1 m/s | 60.7 km/L | 48.3 km/L |
| 0.5 m/s (default) | 62.2 km/L | 50.1 km/L |
| 0.25 m/s | 62.3 km/L | 50.3 km/L |

On these runs the 0.5 m/s lattice is within 0.3% of the 0.25 m/s
lattice. The adaptive mesh also changes the number of spatial intervals
when the speed lattice changes its estimated workload.

### Why convergence needed care

The physics converges easily; the discretized optimizer is the sensitive
part. Two effects dominated:

1. **The ends of the throttle have no continuous control.** At part load, any
   end speed can be reached exactly by choosing the load. A glide or overrun
   only decelerates at its natural rate, and full throttle only accelerates
   at its own, so a single-interval edge can land on a grid speed only by
   braking or backing off the difference. That loss looked like physics but
   was an artefact. Multi-interval glide and pull edges remove most of it.
2. **A time constraint makes the problem non-convex.** Plans come in
   families (steady, or pulse-and-glide with a given amplitude), and
   travel time jumps between families. A single price on time cannot reach
   every time in between, so the adapter blends plans along the route and
   searches their union exactly. The remaining difference to the
   Lagrangian lower bound is reported as the solver gap and was below 2% in
   these studies.

## How optimistic are these numbers?

Steady cruise at 40 km/h, carburetor, against plausible pessimistic values
for each uncertain input:

| Assumption | 40 km/h | 60 km/h |
| --- | ---: | ---: |
| Current profile | 54.1 km/L | 36.6 km/L |
| Rolling resistance 0.015 → 0.020 | −6% | −4% |
| Drag area 0.65 → 0.72 m² | −3% | −5% |
| Drivetrain efficiency 0.91 → 0.86 | −3% | −3% |
| Indicated efficiency 0.32 → 0.29 | −9% | −9% |
| Friction constant 0.6 → 0.8 bar | −5% | −3% |
| Alternator and lights 100 → 150 W | −3% | −1% |
| All together | 40.6 km/L (−25%) | 28.0 km/L (−23%) |

Pulse and glide keeps its advantage with all pessimistic values, at a smaller
size: +10% instead of +14% at 40 km/h and +4% instead of +8% at 60 km/h on a
2 km version. The absolute economy could therefore be up to about a quarter
optimistic, and the relative strategy ranking is the more robust result.
These figures are also for warm, steady, traffic-free riding without stops,
so they are not comparable with fill-up averages from everyday use. A few
measurements would narrow the range, in order of influence: fuel flow at
steady speed in top gear (indicated efficiency and friction), a coastdown in
neutral (drag and rolling resistance), idle fuel flow, and a coastdown in
gear (engine braking).

## File layout

```text
outputs/
  vehicles/<vehicle-id>.yaml
  projects/<project-id>/
    project.json
    draft.json
    runs/<run-id>/
      route.json
      request.json
      status.json
      result.json
```

A completed or infeasible run has a result file. Failed and interrupted runs
retain their request, route and status. The server loads the saved result
after restart, and marks runs interrupted if their worker stopped before
writing a result. Open saved results from the project in the application.
