# MotoLab development roadmap

The [fixed-route MVP](fixed-route-mvp.md) is implemented. Open items below
cover subsequent features and calibration work.

The first release is a local batch workflow. A user opens a project, sets its
vehicle, route and objective in the draft, runs the simulation, and views the
saved result with its input snapshot. Design those screens first, then
implement a single static-route path end to end. Milestones 1–4 and the initial
objective and result work in milestone 6 define that release. The API-based
Route Importer follows later and uses the same engine.

See the [architecture](architecture.md) for contracts and the
[engineering references](research.md) for evidence and model choices. Open the
[interactive wireframe](wireframes/motolab.html) from a local checkout. It uses
sample results and has no dependencies.

## First real fixed-route run

Build and validate the engine with hand-authored fixtures before connecting the
full editor. Verify the physics and optimization separately.

| Order | Deliverable | Ready when |
| --- | --- | --- |
| 1 | **DOM-01/02/03, SIM-00**. Define vehicle YAML, route JSON, and run inputs. Create one Haojue profile, a flat 1 km fixture, and a multi-segment hilly fixture. | Both routes load locally. Vehicle values distinguish manufacturer data from estimates. The same route supports runs with the speed profile and time goal on or off. |
| 2 | **PHY-01, ENG-01/02**. Implement signed road loads, gearing, and a first warm-engine torque and fuel-flow model. Research in parallel with RES-01 and RES-02. | Tests cover units, hill and wind signs, gearing, power and torque anchors, idle, and closed throttle. Fuel-map uncertainty and assumptions are recorded. |
| 3 | **SIM-01/02/03**. Model launch, shifts and road loads as spatial transitions. Check flat, hilly, downhill and stopped-finish routes. | Results include speed, gear, RPM, fuel and travel time. Energy and continuity checks pass. Infeasible runs report a reason. |
| 4 | **SIM-04**. Expose local commands to run a scenario and read its result. | A self-contained result can be read after restart. |
| 5 | **OPT-01/02/04, RES-03**. Formulate the route-wide model and solve it through an adapter. | All objectives return a solver-selected plan with feasibility and proof status. Compare fuel, time, and speed diagnostics across the global on/off modes. |
| 6 | **UI-01/02/03/04/05/07, OPT-06**. Connect the project and Static workflow to the same runner and saved result. | A project opens on Results. A user can start a run from its draft, reopen the run and its exact inputs after restart, and reuse those inputs in a draft. Validate the optional targets before adding the importer or broader analyses. |

These fixed-route checkpoints run offline with SciPy and OR-Tools' bundled SCIP.

## 0. Repository foundation

- [x] **FND-01** Establish the repository, documentation, and source layout.
  The README describes the package that exists. The architecture specifies the
  planned system, and the roadmap defines increments and validation.
- [x] **FND-02** Configure the Python package and reproducible development
  environment. A clean environment can install and import the package, run the
  Pytest smoke test, and pass Ruff lint and formatting checks.
- [x] **FND-03** Establish and publish the initial `main` branch on the
  verified personal GitHub repository. Review the staged tree for local and
  confidential material and verify the sole personal author and committer.
- [x] **FND-04** Adopt the [MIT License](../LICENSE), including Python package
  metadata. Review compatibility and notices for any third-party code or data
  as it is introduced.

## 1. MVP vehicle, route, and road loads

- [x] **DOM-01** Define the versioned vehicle YAML and SI unit contracts.
  Decide the validation approach. Accept a complete
  configuration, reject invalid values, and test reference mass and fuel
  bookkeeping, catalog unit conversion, both peak value/RPM pairs, derived
  power and measured overrides. Keep provenance optional while supporting
  source and reference notes.
- [x] **DOM-02** Define and validate versioned JSON for static and provider
  routes. Use cumulative road-path distance and a shared lookup contract.
  Tests cover a minimum length of 1 km in the Static editor, uneven points,
  per-field defaults and overrides, linear environment and stepwise speed
  data, strict `max > average > min` validation when the optional speed
  profile exists, endpoints, missing data,
  and invalid geometry.
  Produce flat, uphill, downhill, and multi-hill routes with different
  altitudes and weather, including routes that return to their starting altitude.
- [x] **DOM-03** Build the first bundled vehicle profile for the Haojue
  Chopper Road 150. Depends on DOM-01. Identify model year and market and
  start from the owner’s manual in the [engineering references](research.md).
  Record the mass basis and cite sourced values and estimates. Verify a local
  custom profile loads through the same schema without engine changes.
- [x] **PHY-01** Implement atmosphere, gearing, and longitudinal road loads.
  Depends on DOM-01 and DOM-02. Choose and document the atmosphere formula,
  pressure override and validity range. Check signed drag, rolling and grade
  resistance, gearing and RPM, reference values, and unit consistency against
  analytical cases. Account for headwind, tailwind, altitude, and temperature.

## 2. MVP carbureted engine and fuel use

- [x] **ENG-01** Compare evidence for small carbureted engines before choosing
  the engine and fuel-flow formulation. Use DOM-03 and RES-02. Produce
  candidate maximum torque and efficiency curves with provenance, reference
  conditions, uncertainties, and applicability. Resolve the full-throttle
  curve through one estimator accepting both catalog peaks and optional
  samples. Test that it retains supplied anchors, fits within the usable RPM
  range and stated peaks, and reports conflicting inputs. State the reference
  fuel and whether it was measured or assumed. Use peak power and torque checks and
  suitable published measurements where available.
- [x] **ENG-02** Implement the RPM, throttle, atmosphere, and state contract
  and the first semi-empirical carbureted model. Depends on ENG-01 and PHY-01.
  Return net torque, derived power, fuel flow, and useful diagnostics. Explain
  nonlinear partial load, airflow and mixture treatment, losses, possible
  enrichment, and effects of altitude and temperature. Test positive power,
  zero output, idle, deceleration, coasting, and engine-off cases. Test
  conversion between fuel mass and liters using the reference density.
  Document how fuel flow stays meaningful where BSFC is undefined.

## 3. Fixed-route model and batch analysis

- [x] **SIM-00** Establish flat, hilly, uphill and downhill fixtures. Check
  time, distance, work and fuel. Cover runs without speed or time targets.
- [x] **SIM-01** Model feasible transitions with longitudinal forces,
  throttle, RPM, traction, braking, launch, clutch slip, and shifts.
- [x] **SIM-02** Recover the solver-selected route, telemetry, controls,
  fuel, distance and time. Validate route continuity and energy accounting.
- [x] **SIM-03** Align effective route points to the requested distance step.
  Preserve authored points and both endpoints. Test tie-breaking and
  collisions, and document the control grid and solver work limits.
- [x] **SIM-04** Create one file-backed run directory per submission and
  associate it with a project ID. Depends on SIM-02. Save the canonical
  route, input snapshot, resolved request, status and a
  self-contained JSON result with the effective route, speed exceptions,
  commands, versions and assumptions. Write status and results atomically.
  Verify completed runs reopen after restart, unfinished runs have an
  interrupted state, and saved plans load directly.

## 4. Static workflow

- [x] **UI-00** Sketch the route, vehicle and results screens to establish the
  interaction model for the first workflow.
- [x] **UI-01** Set up React and TypeScript under `src/` and a local Python API
  around the file-backed runner. Depends on SIM-02 and SIM-04 for a complete
  run. Start with fixture files to exercise the screen workflow. Demonstrate
  that the UI and a Python caller invoke the same engine.
- [x] **UI-02** Build the Static route editor and vehicle profile screen.
  Depends on DOM-01, DOM-02, and DOM-03. Show aligned graphs with constant
  defaults and a shared dashed cursor. Use dashed min and max speed and solid
  average. Test left-click creation and edit/delete, drag, fixed endpoints,
  arrow-key nudging by one step, and a touch and keyboard alternative. Include
  total length validation. Support built-in and custom profiles with an
  explicit Save changes action and a schematic to navigate field groups.
  Show peak power and torque with separate RPMs and selectable catalog units.
- [x] **UI-03** Implement route JSON import and download in the editor and
  route download on results. Reject invalid imports without losing the draft,
  prompt before overwriting or leaving unsaved edits, and test preserved
  endpoints and units across download and import. Use the browser's native
  reload or close warning where supported.
- [x] **UI-04** Give Results visual emphasis as the first project tab.
  Add Run simulation to the persistent header and give each run its own URL.
  Depends on UI-01 and SIM-04. Select the new run after
  submission. Poll the stored status, show an indeterminate indicator, then
  render persisted results and charts. Reopen a saved run after restart without recomputing.
  Report infeasible, failed and interrupted runs. Require a simple reliable
  progress measure before adding percentages.
- [x] **UI-05** Add Simulation (advanced) with a bounded step slider and
  numeric input, engine point placement, initial state, objective settings,
  and three separate speed-penalty weights. Add one run-wide switch for the
  route speed profile and time goal. Allow a blank time goal when on, preserve
  inputs when off, and omit inactive objectives and diagnostics. Verify edits
  remain at authored precision until the engine normalizes them.
- [ ] **UI-06** Add Vehicle editor previews for full-throttle torque and
  derived power after the initial fixed-route release. Use the real estimator
  to render both curves, mark sampled and inferred data, and let users enter
  additional torque or power samples at known RPMs. Show method selection and
  comparison once more than one estimator is available.
- [x] **UI-07** Build the project list and project-wide draft/run selector.
  Add New project, create stable links, and open the latest run on Results. Check empty
  projects, searching by run metadata, read-only snapshots across all tabs,
  draft preservation while browsing, and confirmation before copying over
  edits. Verify a copied snapshot can be edited and submitted for a new run.

## 5. Benchmark scenarios and operating maps

- [ ] **STR-01** Establish analytical or measured baselines at constant
  speed and throttle where feasible. Use them to check fuel, timing and
  the operating limits of solved plans.
- [ ] **STR-02** Quantify when solved plans use pulse and glide. Compare
  vehicles, distances, time goals and endpoint states on equivalent
  scenarios, accounting for endpoint kinetic energy.
- [ ] **STR-03** Generate performance and operating maps across speed, gear,
  RPM, throttle, grade, weather, and payload. Report acceleration intervals,
  maximum speed and sustainable grade per gear, fuel and efficiency maps, and
  torque and power curves. Validate units and mark infeasible combinations.
  Visualize the results through UI-04 when available.

## 6. Initial optimization

- [x] **OPT-01** Define the optimization request and result contracts. Accept
  an economy, performance, or balanced objective, its settings, and the
  scenario constraints. Define the normalization of speed, fuel, and time
  costs and score late-but-feasible economy results. Verify separate
  penalties above and below the speed band, tracking on both sides of the
  average, and accumulation by severity and time across all objectives.
  Cover feasible launch and speed-band transitions and the rolling finish
  when the profile is active. With targets off, verify that speed penalties,
  the time-goal penalty, and the speed-band finish condition are absent.
  Store the global mode, effective weights, and resolved settings for
  reproducibility. Depends on SIM-04.
- [x] **OPT-02** Generate speed, gear, throttle, clutch and braking plans with
  predicted fuel, time, and feasibility across the three objectives.
- [x] **OPT-06** Connect objective selection and results to the API and UI.
  Depends on OPT-02, UI-02, and UI-04. From the same scenario, submit each of
  the three objectives with its applicable settings and display the resulting
  speed, gear, shifts, controls, fuel, and time. Test the infeasible result
  flow and confirm the saved plan can be displayed after restart.
- [ ] **OPT-03** Sweep time targets or normalized weights to compute a
  preliminary fuel–time trade-off. Show achievable solutions, identify
  nondominated points, and report additional fuel for an achievable time
  saving.

## 7. Route Importer and deeper optimization

- [ ] **GEO-01** Evaluate importer APIs after the Static workflow. Compare
  geometry, elevation and conditions coverage, quality, licensing, and API
  limits. Require a free personal-use plan without a trial or expiry.
  Registration and usage quotas are acceptable. Verify terms and practical
  limits on representative routes before choosing the provider.
- [ ] **GEO-02** Implement Route Importer using the selected provider. Depends
  on GEO-01 and DOM-02. Normalize fetched data into the same JSON as the
  Static editor. Verify the same engine and offline results workflow, including
  elevation noise, bad grades, bridges, and tunnels where relevant.
- [x] **OPT-04** Solve route-wide speed, gear and clutch choices on a
  spatial grid. Use SciPy or SCIP through a solver I/O adapter and store the
  normalized plan directly.
- [ ] **OPT-05** Produce route-level Pareto analyses and assess sensitivity
  to grid resolution, clutch slip estimates and fuel-map calibration.
  Depends on OPT-04 and OPT-03.

## Model validation and engine split

- [x] **ENG-03** Share one warm engine core across fuel systems and add an
  electronic fuel-injection profile with overrun fuel cut-off and altitude
  compensation. Migrate schema 1 vehicle profiles.
- [x] **SIM-05** Include wheel and crank inertia, clutch re-engagement
  energy, and timed sequential gear selection while declutched.
- [x] **OPT-07** Add a hard travel-time limit, a finish at the starting speed,
  a configurable speed grid, and multi-interval glide edges. Document grid
  convergence and the pulse-and-glide study.

- [x] **OPT-08** Long routes coarsen the speed grid automatically, and a
  linear program sets continuous speeds for the graph's gear and clutch
  sequence. A full mixed-integer refinement was evaluated and dropped; see
  the [model notes](fixed-route-mvp.md#continuous-speeds-for-long-routes).

- [x] **IMP-01** Build a route from a start and destination picked on a map:
  OSRM path and typical speeds, Open-Meteo elevation and weather, stored
  locally with the raw responses.
- [ ] **IMP-02** Add speed limits and live traffic from a traffic provider
  (TomTom or HERE free tier) as the maximum and average speeds.

## Parallel research and calibration

- [ ] **RES-01** Validate the [initial model choices](research.md) using
  engineering benchmarks before implementing richer models. Compare FASTSim
  energy accounting and relevant motorcycle models with a longitudinal point
  mass and mapped fuel flow. Document performance, accuracy, complexity
  and applicable notices before reusing code or raising model fidelity.
- [ ] **RES-02** Build a traceable reference set on longitudinal motorcycle
  dynamics, small carbureted engine efficiency, BSFC, atmosphere and coastdown,
  eco-driving, pulse and glide, shift optimization, dynamic programming, and
  route control. Work alongside DOM-03 and ENG-01. Document reference
  conditions, which equations or estimates each source supports, and gaps.
- [ ] **RES-03** Calibrate speed-penalty shapes, scales, and defaults using
  [published methods](research.md#speed-penalty-calibration), weight sweeps,
  scenario tests, and user feedback on saved riding plans. Compare a steady
  average-speed baseline, launch and changing bands, and candidates that
  linger outside the band. Log fuel, time, reference error, and time and
  magnitude on each side of the band. Keep the tuned presets versioned and
  repeat the benchmarks when feedback suggests changes.
- [ ] **RES-04** Evaluate [fuel blend evidence](research.md#fuel-blend-research)
  for the reference engine. Check the test fuels behind torque and consumption
  data, document density and energy-content assumptions, and identify whether
  published measurements support a blend-dependent fuel or torque model.
- [ ] **CAL-01** Improve parameter provenance and design safe, repeatable
  observation workflows. Investigate community data, physical measurements,
  controlled coastdown, GPS, RPM versus speed, and fuel observations. Define
  units, repeatability checks, and reference conditions. Use published and
  dynamometer observations where available.
- [ ] **CAL-02** Implement identifiability and fitting for effective radius,
  drag, rolling or combined drivetrain losses, idle fuel, engine maps, and
  acceleration behavior as datasets allow. Depends on CAL-01 and relevant
  forward models. Compare fitted parameters with held-out observations where
  possible and report uncertainty, parameter correlations, and overfit risk.
- [ ] **CAL-03** Add assisted calibration screens after CAL-02 and UI-02.
  Guide observations, import raw data, show fit quality and uncertainty, and
  let users accept or reject candidate configuration updates.
- [ ] **CAL-04** Add parameter sensitivity, uncertainty propagation, and
  Monte Carlo analysis with versioned assumptions and seeds. Use uncertainty
  intervals to prioritize measurements and compare model assumptions.

## Longer-term extensions

- [ ] **EXT-01** Evaluate richer simulated-route constraints, including
  mandatory stops and curves, if the available data supports useful offline
  studies. Benchmark the need before introducing an interaction model.
- [ ] **EXT-02** Evaluate time-varying weather and traffic as recorded inputs
  if needed for a reproducible offline simulation.
- [ ] **EXT-03** Add fuel injection and additional motorcycles and engine
  types. Evaluate thermal behavior and refine clutch, drivetrain inertia,
  slip, tire, and braking models when evidence warrants it. Consider lateral
  dynamics and cornering when a use case needs them.
- [ ] **EXT-04** Import real-world telemetry and compare it with simulated
  runs. Define units and alignment, then preserve data provenance and rights.
- [ ] **EXT-05** Define public distribution and contribution workflows after
  FND-04 if the project begins accepting outside contributions or builds releases.
- [ ] **EXT-06** Add built-in and custom fuel profiles under Simulation
  (advanced) once RES-04 supports blend comparisons. Validate a fuel profile's
  applicability to the engine model and preserve its resolved properties in
  saved runs. Show which changes affect the result and which are descriptive.
