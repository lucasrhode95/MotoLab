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
fmep(rpm)         = a + b · krpm + c · krpm²                (bar)
fuel              = x · imep_full · V_d · rpm / 120 / (η_i · LHV) · φ(x)
```

- The full-load curve sets `imep_full`, so full load reproduces the catalog
  torque at reference air. Only the combustion term scales with air density;
  friction does not.
- Friction follows the quadratic speed form of Patton, Nitschke and Heywood.
  The Haojue coefficients (0.6, 0.10, 0.012 bar) and 0.8 bar closed-throttle
  pumping are estimates for a small air-cooled single.
  [SAE 890836](https://doi.org/10.4271/890836).
- A closed throttle is choked, so it passes a constant air mass flow: the
  idle charge at idle RPM. That charge sets the lowest fired torque at every
  speed. Idle fuel follows from friction, pumping and efficiency with no
  separate constant (about 0.12 L/h for the Haojue).
- Fuel burns at a constant gross indicated efficiency `η_i` (0.32) with the
  fuel's lower heating value (38.4 MJ/kg for Brazilian E30 gasoline by a mass
  mixing rule). The equivalence ratio `φ` is supplied by the fuel system.
  Fuel beyond stoichiometric adds no torque.
- Light load is inefficient for the physical reason it is in a throttled
  engine: friction and pumping take a larger share. The Haojue carburetor
  map has its lowest BSFC near 90% load, about 380 g/kWh with E30.
- Brake specific fuel consumption, part-load mixture, idle fuel and engine
  braking remain unvalidated against Haojue measurements.

### Fuel systems

| | Carburetor | Electronic fuel injection |
| --- | --- | --- |
| Part-load mixture `φ` | 1.08 (slightly rich) | 1.00 (closed loop) |
| Idle and near-closed throttle | 1.15 | 1.00 |
| Full load | 1.15 | 1.10 |
| Thin air | Fixed jets meter by volume, so `φ` rises by √(ρ_jet/ρ) | Compensated |
| Closed throttle in gear | Keeps burning the idle charge: idle fuel flow, about −2 N·m at 5,000 RPM | Cuts fuel above 2,000 RPM: zero flow, about −2.5 N·m at 5,000 RPM |

The difference that matters most for strategy is overrun. A carburetted
motorcycle burns idle fuel whether it coasts in gear or declutched, so it
prefers declutched glides that avoid engine braking. Injection makes in-gear
coasting free, which wins whenever braking is needed anyway, for example on a
speed-limited descent. Warm, injection is about 8% more economical in steady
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
- Declutched intervals idle and the selected gear is free: a glide can end in
  any gear. Clutch engagement brings the crank from its free speed `ω₀` to
  the gearbox speed `ω`. The wheels supply `J·ω·(ω − ω₀)`, of which
  `½J·(ω − ω₀)²` is slip heat. After a gear change the crank starts from the
  previous gear's speed, slowed by friction and pumping during the shift
  delay. First gear may slip at low speed during launch.
- The editable route step aligns authored breakpoints. The control grid
  preserves those effective breakpoints and uses a nominal interval at least
  as large as the chosen step, 12.5 m, the route length divided by 1,000,
  and an allowance based on geared speed and shift time. Speeds are spaced at
  the configured speed step (0.5 m/s by default) in the powered region, with
  explicit initial and terminal values. The stopped finish uses 0.35 m/s.

## Solver model

The optimizer maps route conditions, vehicle parameters and settings to a
directed acyclic graph. A node records the station, speed and either the
engaged gear or the declutched state. Each edge represents an allowed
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
better plan. Graphs above 8 million transitions report a workload error.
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
The provisional weights are 22 for below, 55 for above, and 5 for average
deviation. A rolling finish must meet the minimum of the final traversed
section when targets are enabled. The global switch removes speed and
time-goal penalties, diagnostics, and the rolling finish minimum from the run.

To compare strategies fairly, set **Maximum travel time**, a hard limit that
fixes the Economy plan's average speed, and **Finish at starting speed**, so
no plan gains by shedding kinetic energy before the line.

## Fixture results

Runs use the bundled Haojue Chopper Road 150, 80 kg payload, 4 L of starting
fuel, a standing start, and a rolling finish. These are model predictions.

| Route | Targets | Objective | Time (s) | Fuel (mL) | Finish (km/h) |
| --- | --- | --- | ---: | ---: | ---: |
| Flat, 1 km | On | Economy | 80.1 | 20.6 | 37.8 |
| Flat, 1 km | On | Balanced | 76.8 | 22.5 | 41.4 |
| Flat, 1 km | On | Performance | 73.6 | 29.8 | 52.2 |
| Hills, 4.5 km | On | Economy | 367.4 | 88.7 | 32.4 |
| Hills, 4.5 km | Off | Economy | 663.9 | 58.2 | 21.6 |
| Downhill, 1 km | Off | Economy | 70.5 | 2.4 | 77.4 |

## Riding strategy study

Flat 3 km road, Economy, hard travel-time limit at the stated average speed,
starting and finishing at that speed, 25 m and 0.5 m/s grid. Steady cruise
is the best gear at constant speed. Solver gaps were below 2%.

| Average | Carburetor steady | Carburetor optimal | Gain | Declutched | Speed swing | Injection steady | Injection optimal | Gain |
| --- | ---: | ---: | ---: | ---: | --- | ---: | ---: | ---: |
| 30 km/h | 70.7 km/L | 81.4 km/L | +15% | 65% | 22–38 km/h | 77.1 km/L | 89.7 km/L | +16% |
| 40 km/h | 57.2 km/L | 67.0 km/L | +17% | 60% | 31–45 km/h | 62.3 km/L | 72.7 km/L | +17% |
| 50 km/h | 46.2 km/L | 52.3 km/L | +13% | 53% | 41–63 km/h | 50.3 km/L | 56.7 km/L | +13% |
| 60 km/h | 37.5 km/L | 40.9 km/L | +9% | 44% | 52–70 km/h | 40.9 km/L | 44.2 km/L | +8% |
| 70 km/h | 30.8 km/L | 32.0 km/L | +4% | 31% | 59–79 km/h | 33.6 km/L | 34.6 km/L | +3% |
| 80 km/h | 25.7 km/L | ≈ steady | 0% | 0% | — | 28.0 km/L | ≈ steady | 0% |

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
| 1.0 m/s | 64.3 km/L | 50.2 km/L |
| 0.5 m/s (default) | 66.4 km/L | 52.0 km/L |
| 0.25 m/s | 66.8 km/L | 52.4 km/L |

A 1 m/s grid understates the optimum by 3–4%. The 0.5 m/s default is within
about 1% of the 0.25 m/s grid at roughly a quarter of the graph size.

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
