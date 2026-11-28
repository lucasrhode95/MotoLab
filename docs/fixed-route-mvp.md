# Fixed-route MVP model and benchmarks

The CLI and local API use the same route-wide optimization model and save the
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
- The bounded linear torque estimator keeps the two catalog anchors and
  compatible extra crankshaft measurements. It interpolates net torque and
  caps inferred values by the supplied torque and power envelope. The idle
  and redline anchors are estimated when measurements are unavailable. A
  sample-only profile requires measurements at both modeled RPM endpoints.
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
- Fuel burns at a constant gross indicated efficiency `η_i` (0.32) with the
  fuel's lower heating value (38.4 MJ/kg for Brazilian E30 gasoline by a mass
  mixing rule). The equivalence ratio `φ` is supplied by the fuel system.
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
  lateral and pitch dynamics, and thermal effects.
- Declutched intervals idle and retain the selected gear. One control
  interval can contain several sequential clicks if their total shift time
  fits. Each click incurs a cost and appears in the gear trace. A multi-interval
  natural glide holds its selected gear. Clutch engagement brings the crank from its free speed `ω₀` to
  the gearbox speed `ω`. The wheels supply `J·ω·(ω − ω₀)`, of which
  `½J·(ω − ω₀)²` is slip heat. After a gear change the crank starts from the
  previous gear's speed, slowed by friction and pumping during the shift
  delay. First gear slips at the launch RPM until the gearbox catches up.
  The engine trace samples the start of launch, clutch lock and the coupled
  endpoint. At a clutch boundary, separate samples show each side.
- The editable route step aligns authored breakpoints. The control grid
  preserves those effective breakpoints and uses a nominal interval at least
  as large as the chosen step, 12.5 m, the route length divided by 1,000,
  and an allowance based on geared speed and shift time. Speeds are spaced at
  the configured speed step (0.5 m/s by default) in the powered region, with
  explicit initial and terminal values. The stopped finish uses 0.35 m/s.

## Solver model

The optimizer maps route conditions, vehicle parameters and settings to a
directed acyclic graph. A node records the station, speed, selected gear and
whether the clutch is engaged. Each edge represents an allowed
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
interval, by braking or, in gear, with a small throttle opening. The saved
plan expands each glide back into its intervals.

The solver adapter accepts the graph, additive costs, total time and fuel
constraints, and each edge's stage along the route. It translates them into a
sparse shortest-path problem for SciPy or a binary unit-flow model for SCIP
through OR-Tools. The adapter returns ordered transition indices, proof
status and, when available, the objective and lower bound. MotoLab maps those
transitions back into its own plan and telemetry, checks their continuity,
resource use, and energy balance, and saves the solver's output as MotoLab
JSON.

If the unconstrained shortest path meets all trip budgets, it is globally
optimal on this grid. A hard travel-time limit is solved by pricing time:
each priced shortest path gives a Lagrangian lower bound, and bisection on
the price brackets the limit. Because the trade-off between fuel and time
jumps between plan families, the adapter also prices leading route stages
lower than the rest to blend a slower and a faster plan along the route, then
runs an exact time-constrained label search on the union of every plan found.
For an Economy time goal, weighted shortest-path solves provide an incumbent
and a lower bound for the piecewise-linear lateness cost. SCIP handles small
coupled cases, up to 60,000 transitions and 15 seconds, and never replaces a
better plan. A graph projected above 8 million transitions is rebuilt with
a coarser speed grid (1, then 2 m/s), which lets routes of 15 km and more run.

### Continuous speeds for long routes

With the graph's gear, clutch and fuel-cut choice fixed for every interval,
the rest of the problem is linear in squared speed (kinetic energy), forces
and time, like economic dispatch once generating units are committed. A
linear program (OR-Tools GLOP) then sets continuous speeds with no speed
grid:

- Fuel per metre in each gear is a convex maximum of 6–10 planes in wheel
  force and squared speed, fitted to the exact engine model by max-affine
  regression with several starts (about 0.7% mean error from 15% to full
  load). Below 15% load the mixture enrichment is not convex and is left out.
  The closed-throttle idle charge is a separate floor per second.
- Full-load force and travel time are approximated conservatively: chords
  of the force curve are lowered to stay under it, and chords of 1/v lie
  above it. Drag uses the mean of squared speeds, which never understates
  resistance. Clutch re-engagement costs force, spin-up work and idle fuel.
- Launches and stops below 3 m/s keep the graph's speeds.
- The continuous plan is replayed through the exact physics, and kept only
  if it scores better than the graph plan.

**Continuous speeds** is automatic by default: it runs when a route needed a
coarser grid. Fits are cached per vehicle, gear and air density.

| Route | Grid only | With continuous speeds |
| --- | --- | --- |
| Flat 15 km, pulse and glide at 50 km/h, 1 m/s grid | 309.8 mL, 17 s | 299.4 mL (−3.4%), 20 s |
| Mixed 15 km (hills, wind, limits), 1 m/s grid | 343.4 mL, score 0.980, 17 s | 342.5 mL, score 0.960 (−2.0%), 29 s |
| Flat 3 km and fixtures, 0.5 m/s grid | — | 0–0.3% better, 4–7 s more |

A full mixed-integer program that could also change gears and clutch was
tried first. Started from the graph plan, it never found a better sequence
within 20–120 s, and its lower bound stayed 4–99% below the best plan: the
relaxation can run the engine partly on, which removes the cost of cycling
it, much as start-up costs weaken unit-commitment relaxations. Its gains all
came from continuous speeds, so only the linear program is kept.
Solver status and the reported bound apply to this discretization and the
model assumptions.

- [SciPy sparse shortest-path solver](https://docs.scipy.org/doc/scipy/reference/generated/scipy.sparse.csgraph.dijkstra.html)
- [OR-Tools mixed-integer optimization with SCIP](https://developers.google.com/optimization/mip/mip_example)
- [Route-aware spatial optimization research](https://doi.org/10.1016/j.automatica.2023.111483)

## Objective and route targets

Time is normalized by a 14 m/s reference trip and fuel by 2.5 L/100 km.
Economy minimizes normalized fuel and penalizes lateness when an active
time goal is set. Performance minimizes normalized travel time. Balanced
combines the two costs using the selected fuel weight. Each objective adds
0.25 seconds of equivalent cost per completed gear change and duration-
weighted quadratic deviations below the minimum, above the maximum, and
from the average. The average deviation uses speed clamped to the band.
The average is the expected traffic speed and may lie outside the authored
limits, for example in a jam or where traffic exceeds the posted limit.
Traffic sets the pace: the effective band then stretches to include the
average, so riding with traffic carries no band penalty.
The provisional weights are 22 for below, 55 for above, and 5 for average
deviation. A rolling finish must meet the minimum of the final traversed
section when targets are enabled. The global switch removes speed and
time-goal penalties, diagnostics, and the rolling finish minimum from the run.

The clutch is modeled as engaged or declutched, with re-engagement time and
slip energy charged by the physics. A slipping clutch while riding only turns
engine power into heat, so it is never the cheapest way to cover distance
above first-gear idle speed. Each declutch-and-re-engage cycle can also carry
a **clutch cycle penalty** in fuel-equivalent millilitres, for rider effort
and wear, much like a start-up cost in unit commitment. It is off by default.
At 40 km/h on a flat 3 km road, Economy with matched average and finish speed:

| Penalty per cycle | Clutch cycles | Economy | Speed swing |
| --- | ---: | ---: | --- |
| 0 | 24 (5.3/min) | 62.6 km/L | 31–45 km/h |
| 0.1 mL | 11 (2.5/min) | 61.6 km/L | 29–56 km/h |
| 0.5 mL | 7 (1.6/min) | 59.6 km/L | 25–58 km/h |
| 1 mL or more | 0 | 54.5 km/L | 38–56 km/h |

A small penalty halves the clutch work for about 2% more fuel; the plan
glides less often with a larger speed swing. Pulse-and-glide studies for cars
report the same trade-off with comfort penalties.
[Whitehair, Denlinger and Fathy](https://arxiv.org/abs/2012.11435).

To compare strategies fairly, set **Maximum travel time**, a hard limit that
fixes the Economy plan's average speed, and **Finish at starting speed**, so
no plan gains by shedding kinetic energy before the line.

## Fixture results

Runs use the bundled Haojue Chopper Road 150, 80 kg payload, 4 L of starting
fuel, a standing start, and a rolling finish. These are model predictions.

| Route | Targets | Objective | Time (s) | Fuel (mL) | Finish (km/h) |
| --- | --- | --- | ---: | ---: | ---: |
| Flat, 1 km | On | Economy | 80.1 | 21.5 | 37.8 |
| Flat, 1 km | On | Balanced | 76.8 | 23.4 | 41.4 |
| Flat, 1 km | On | Performance | 73.6 | 30.7 | 52.2 |
| Hills, 4.5 km | On | Economy | 366.5 | 92.9 | 32.4 |
| Hills, 4.5 km | Off | Economy | 637.5 | 65.9 | 21.6 |
| Downhill, 1 km | Off | Economy | 70.5 | 3.3 | 77.4 |

## Riding strategy study

Flat 3 km road, Economy, hard travel-time limit at the stated average speed,
starting and finishing at that speed, 25 m and 0.5 m/s grid. Steady cruise
is the best gear at constant speed. Solver gaps were below 2%.

| Average | Carburetor steady | Carburetor optimal | Gain | Declutched | Speed swing | Injection steady | Injection optimal | Gain |
| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| 30 km/h | 64.7 km/L | 73.3 km/L | +13% | 64% | 23–38 km/h | 70.4 km/L | 81.0 km/L | +15% |
| 40 km/h | 54.1 km/L | 62.6 km/L | +16% | 60% | 31–45 km/h | 58.9 km/L | 67.7 km/L | +15% |
| 50 km/h | 44.5 km/L | 50.1 km/L | +13% | 53% | 41–63 km/h | 48.5 km/L | 54.2 km/L | +12% |
| 60 km/h | 36.6 km/L | 39.7 km/L | +9% | 44% | 52–70 km/h | 39.8 km/L | 43.0 km/L | +8% |
| 70 km/h | 30.3 km/L | 31.4 km/L | +4% | 31% | 59–79 km/h | 33.0 km/L | 34.0 km/L | +3% |
| 80 km/h | 25.4 km/L | ≈ steady | 0% | 0% | — | 27.7 km/L | ≈ steady | 0% |

Pulse and glide, a pulse in top gear near 80–90% load followed by a
declutched glide, beats steady cruise at low and medium speed. Its advantage
shrinks as aerodynamic drag grows, and steady cruise is optimal by 80 km/h.
This agrees with optimal-control studies of the strategy for cars, which
find a critical speed above which steady driving is optimal.
[Whitehair, Denlinger and Fathy](https://arxiv.org/abs/2012.11435)
· [Fuel-optimal cruising with a stepped transmission](https://trid.trb.org/view/1376413).
The gains are model predictions that depend most on the light-load fuel
penalty, idle fuel and drivetrain losses, all of which need measurement.

Grid convergence on a 2 km version at 40 and 50 km/h, carburetor:

| Speed step | 40 km/h, 25 m | 50 km/h, 25 m |
| --- | ---: | ---: |
| 1.0 m/s | 60.3 km/L | 48.2 km/L |
| 0.5 m/s (default) | 61.7 km/L | 49.9 km/L |
| 0.25 m/s | 62.6 km/L | 49.9 km/L |

A 1 m/s grid understates the optimum by 3–4%. The 0.5 m/s default is within
about 1.5% of the 0.25 m/s grid at roughly a quarter of the graph size. A
regression test fails if halving the default step moves the optimum by more
than about 2%.

### Why convergence needed care

The physics converges easily; the discretized optimizer is the sensitive
part. Two effects dominated:

1. **Unpowered riding has no continuous control.** Under power, any end
   speed can be reached exactly by choosing the load. A glide or overrun
   only decelerates at its natural rate, so a single-interval edge can land
   on a grid speed only by braking off the difference. That loss looked like
   physics but was an artefact. Multi-interval glide edges remove most of it.
2. **A hard time limit makes the problem non-convex.** Plans come in
   families (steady, or pulse-and-glide with a given amplitude), and
   travel time jumps between families. A single price on time cannot reach
   every time in between, so the adapter blends plans along the route and
   searches their union exactly. The remaining difference to the
   Lagrangian lower bound is reported as the solver gap and was below 2% in
   these studies.

The continuous-speed linear program described above removes the speed grid
for the graph's gear sequence. It is used automatically where the grid had to
be coarsened, since the 0.5 m/s grid is already within a fraction of a
percent on shorter routes.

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
writing a result. The CLI can inspect the saved summary with `motolab show`.
