# Fixed-route MVP model and benchmarks

The CLI and local API use the same route-wide optimization model and save the
selected transitions with speed, gear, clutch, throttle, braking, fuel and
time. The result includes the exact route, vehicle and settings used.

## Model assumptions

- The Brazilian RC/RL/RH owner's manual supplies the 128 kg running-order mass,
  9 L tank, warm idle range, and transmission ratios. The profile assumes 90%
  fuel fill in that reference mass. The Brazilian catalog supplies the
  power and torque peaks. The manual rounds peak power to 8.3 kW and gives a
  different tank capacity than the catalog. The exact model year and the
  test fuel behind the original engine measurements are unverified.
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
  rolling resistance, and path-distance-based grade. Torque scales with air
  density. Air-fuel response beyond that simple correction, including jetting,
  manifold dynamics, and mixture changes, needs data.
  [NASA Glenn atmosphere model](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/earth-atmosphere-equation-metric/).
- Equivalent load is throttle raised to 1.35. The net torque blends the
  full-load curve with an estimated negative closed-throttle torque at
  elevated RPM. The fuel model adds a positive idle/overrun flow to a
  positive-power term built from a provisional 355 g/kWh base coefficient.
  The coefficient rises at very low and very high load and away from midrange
  RPM. The warm, unloaded model idles during shifts and declutched coasting.
  Engine-off fuel flow is zero. Fuel mass converts to volume using an
  assumed 0.755 kg/L blend density. This shape follows common mapping practice.
  The parameters are engineering estimates pending Haojue fuel-flow or
  repeatable road measurements.
  [FASTSim model calibration](https://natlabrockies.github.io/fastsim/modeling-vehicles/)
  · [125 cc carbureted chassis-dynamometer study](https://doi.org/10.4271/2012-32-0067).
- Each route interval uses constant acceleration, midpoint road loads and
  engine speed, and constant vehicle mass. The energy balance includes
  aerodynamic, rolling, grade, drive and braking work. The model omits
  rollback, cold start, lateral and pitch dynamics, and thermal effects.
- Clutch-open intervals idle. For closed intervals the solver selects the
  modeled wheel force through the chosen gear. It allows slip at low speed
  during launch and reserves time and accounts for estimated crank spin-up
  work on re-engagement. A gear change also consumes the configured shift
  delay. Reported slip time and heat use approximate interval-level estimates.
- The editable route step aligns authored breakpoints. The control grid
  preserves those effective breakpoints and uses a nominal interval at least
  as large as the chosen step, 12.5 m, the route length divided by 1,000,
  and an allowance based on geared speed and shift time. The graph uses
  discrete speeds, normally spaced at 1 m/s in the powered region, with
  explicit initial and terminal values. The stopped finish uses 0.35 m/s.

## Solver model

The optimizer maps route conditions, vehicle parameters and settings to a
layered directed graph. A state records distance, speed, gear, and whether
the clutch is engaged. Each edge represents an allowed transition, with
predicted time, fuel, and objective cost. For a distance interval `ds`, the
required acceleration is `(v_end² - v_start²) / (2 ds)`. The necessary wheel
force follows from mass times acceleration and the road loads. The model
calculates the throttle and braking required and keeps transitions that
satisfy traction, drivetrain, and terminal constraints.

The solver adapter accepts the graph, additive costs, and total time and
fuel constraints. It translates those inputs into a sparse shortest-path
problem for SciPy or a binary unit-flow model for SCIP through OR-Tools.
The adapter returns ordered transition indices, proof status and, when
available, the objective and lower bound. MotoLab maps those transitions
back into its own plan and telemetry, checks their continuity, resource use,
and energy balance, and saves the solver's output as MotoLab JSON.

If the unconstrained shortest path meets all trip budgets, it is globally
optimal on this grid. For an Economy time goal, weighted shortest-path
solves can provide an incumbent and a lower bound for the piecewise-linear
lateness cost. SCIP handles coupled cases that need a mixed-integer solve,
subject to a 350,000-transition limit and a 15-second solve limit. A feasible
result includes the solver bound when available. Graphs above 4 million
transitions report a workload error. Solver status applies to this
discretization and model assumptions.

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

## Fixture results

Runs use the bundled Haojue Chopper Road 150, 80 kg payload, 4 L of starting
fuel, a standing start, and a rolling finish. These are model predictions.

| Route | Targets | Objective | Time (s) | Fuel (mL) | Finish (km/h) |
| --- | --- | --- | ---: | ---: | ---: |
| Flat, 1 km | On | Economy | 78.4 | 26.5 | 39.6 |
| Flat, 1 km | On | Balanced | 76.7 | 28.2 | 43.2 |
| Flat, 1 km | On | Performance | 74.0 | 32.8 | 50.4 |
| Hills, 4.5 km | On | Economy | 362.2 | 112.0 | 32.4 |
| Hills, 4.5 km | Off | Economy | 584.4 | 91.9 | 18.0 |
| Downhill, 1 km | Off | Economy | 96.4 | 4.9 | 43.2 |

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
