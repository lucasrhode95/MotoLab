# MotoSim development roadmap

The first release is a local batch workflow. A user opens a project, sets its
vehicle, route and objective in the draft, runs the simulation, and views the
saved result with its input snapshot. Design those screens first, then
implement a single static-route path end to end. Milestones 1–4 and the initial
objective and result work in milestone 6 define that release. The API-based
Route Importer follows later and uses the same engine.

See the [architecture](architecture.md) for contracts and the
[engineering references](research.md) for evidence and model choices. Open the
[interactive wireframe](wireframes/motosim.html) from a local checkout. It uses
sample results and has no dependencies.

## First real fixed-route run

Build and validate the engine with hand-authored fixtures before connecting the
full editor. Verify the physics and optimization separately.

| Order | Deliverable | Ready when |
| --- | --- | --- |
| 1 | **DOM-01/02/03, SIM-00**. Define vehicle YAML, route JSON, and run inputs. Create one Haojue profile, a flat 1 km fixture, and a multi-segment hilly fixture. | Both routes load locally. Vehicle values distinguish manufacturer data from estimates. The same route supports runs with the speed profile and time goal on or off. |
| 2 | **PHY-01, ENG-01/02**. Implement signed road loads, gearing, and a first warm-engine torque and fuel-flow model. Research in parallel with RES-01 and RES-02. | Tests cover units, hill and wind signs, gearing, power and torque anchors, idle, and closed throttle. Fuel-map uncertainty and assumptions are recorded. |
| 3 | **SIM-01/02/03**. Run a deterministic command-driven forward simulation against the flat fixture. Add simplified launch and shifts, then run the hilly fixture. | The bike starts, shifts, and completes both routes. Output contains speed, gear, RPM, fuel, and travel time. Step refinement and energy checks pass. Stalled or unreachable runs terminate with a reason. |
| 4 | **SIM-04**. Expose one local command for a saved run and replay. | The command writes a self-contained result that can be read after restart. Replaying its inputs produces equivalent outputs within stated tolerances. This is the first real simulation. |
| 5 | **OPT-01/02, RES-03**. Evaluate a bounded set of cruise speeds and shift policies. Add a small set of segment-specific targets if the hilly benchmark needs it. | All objectives return the best feasible candidate found. Forward replay verifies the selected commands. Compare fuel, time, and speed diagnostics across the global on/off modes and tune provisional defaults. This is the first engine MVP. |
| 6 | **UI-01/02/03/04/05/07, OPT-06**. Connect the project and Static workflow to the same runner and saved result. | A project opens on Results. A user can start a run from its draft, reopen the run and its exact inputs after restart, and reuse those inputs in a draft. Validate the optional targets before adding the importer or broader analyses. |

Start with a bounded Python candidate search. Add SciPy through the project
environment when integration, interpolation, or calibration calls for it.
Compare other solvers after profiling representative routes and formulating
the model they would solve. These fixed-route checkpoints run offline.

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

- [ ] **DOM-01** Define the versioned vehicle YAML and SI unit contracts.
  Decide the validation approach. Accept a complete
  configuration, reject invalid values, and test reference mass and fuel
  bookkeeping, catalog unit conversion, both peak value/RPM pairs, derived
  power and measured overrides. Keep provenance optional while supporting
  source and reference notes.
- [ ] **DOM-02** Define and validate versioned JSON for static and provider
  routes. Use cumulative road-path distance and a shared lookup contract.
  Tests cover a minimum length of 1 km in the Static editor, uneven points,
  per-field defaults and overrides, linear environment and stepwise speed
  data, strict `max > average > min` validation when the optional speed
  profile exists, endpoints, missing data,
  and invalid geometry.
  Produce flat, uphill, downhill, and multi-hill routes with different
  altitudes and weather, including routes that return to their starting altitude.
- [ ] **DOM-03** Build the first bundled vehicle profile for the Haojue
  Chopper Road 150. Depends on DOM-01. Identify model year and market and
  start from the owner’s manual in the [engineering references](research.md).
  Record the mass basis and cite sourced values and estimates. Verify a local
  custom profile loads through the same schema without engine changes.
- [ ] **PHY-01** Implement atmosphere, gearing, and longitudinal road loads.
  Depends on DOM-01 and DOM-02. Choose and document the atmosphere formula,
  pressure override and validity range. Check signed drag, rolling and grade
  resistance, gearing and RPM, reference values, and unit consistency against
  analytical cases. Account for headwind, tailwind, altitude, and temperature.

## 2. MVP carbureted engine and fuel use

- [ ] **ENG-01** Compare evidence for small carbureted engines before choosing
  the engine and fuel-flow formulation. Use DOM-03 and RES-02. Produce
  candidate maximum torque and efficiency curves with provenance, reference
  conditions, uncertainties, and applicability. Resolve the full-throttle
  curve through one estimator accepting both catalog peaks and optional
  samples. Test that it retains supplied anchors, fits within the usable RPM
  range and stated peaks, and reports conflicting inputs. State the reference
  fuel and whether it was measured or assumed. Use peak power and torque checks and
  suitable published measurements where available.
- [ ] **ENG-02** Implement the RPM, throttle, atmosphere, and state contract
  and the first semi-empirical carbureted model. Depends on ENG-01 and PHY-01.
  Return net torque, derived power, fuel flow, and useful diagnostics. Explain
  nonlinear partial load, airflow and mixture treatment, losses, possible
  enrichment, and effects of altitude and temperature. Test positive power,
  zero output, idle, deceleration, coasting, and engine-off cases. Test
  conversion between fuel mass and liters using the reference density.
  Document how fuel flow stays meaningful where BSFC is undefined.

## 3. MVP forward simulation and batch analysis

- [ ] **SIM-00** Establish documented fixtures and pass criteria. Write
  one flat and one hilly route, explicit initial and finish states, and a
  repeatable command sequence. Use analytical simple cases to check
  distance, time, and energy. Include a route with no speed profile or time
  goal and confirm that switching targets off leaves geometry and environment
  identical.

- [ ] **SIM-01** Implement state, command, and event contracts and batch
  forward integration. Depends on PHY-01 and ENG-02. Define actuator ranges,
  RPM and traction limits, braking, simplified launch, clutch, shifts, and
  stall behavior. Show acceleration and deceleration driven by commands,
  including an unreachable target and clean termination at a route, target, or
  time limit.
- [ ] **SIM-02** Implement Python batch runs, telemetry and fuel integration.
  Depends on SIM-01 and DOM-02. Evaluate local route conditions as position
  changes. Record state, inputs, forces, and fuel, including time spent
  stationary. Derive basic acceleration times and achievable speed. Replay
  identical controls for the same version and inputs within stated tolerances.
- [ ] **SIM-03** Validate the time integrator and spatial distance step.
  Preserve authored points, align the engine's copy to the chosen grid
  station, and keep both endpoints exact. Test tie-breaking and collisions.
  Benchmark runtime and convergence on flat and hilly routes, including starts,
  stops, speed transitions, shifts, and fuel and energy accounting. Coordinate UI and
  backend bounds for spatial step and total work. Document tolerances and
  unsupported operating regimes.
- [ ] **SIM-04** Create one file-backed run directory per submission and
  associate it with a project ID. Depends on SIM-02. Save the canonical
  route, input snapshot, resolved request, status and a
  self-contained JSON result with the effective route, speed exceptions,
  commands, versions and assumptions. Write status and results atomically.
  Verify completed runs reopen after restart, unfinished runs have an
  interrupted state, and replay needs only saved inputs.

## 4. Static workflow

- [x] **UI-00** Sketch the route, vehicle and results screens to establish the
  interaction model for the first workflow.
- [ ] **UI-01** Set up React and TypeScript under `src/` and a local Python API
  around the file-backed runner. Depends on SIM-02 and SIM-04 for a complete
  run. Start with fixture files to exercise the screen workflow. Demonstrate
  that the UI and a Python caller invoke the same engine.
- [ ] **UI-02** Build the Static route editor and vehicle profile screen.
  Depends on DOM-01, DOM-02, and DOM-03. Show aligned graphs with constant
  defaults and a shared dashed cursor. Use dashed min and max speed and solid
  average. Test left-click creation and edit/delete, drag, fixed endpoints,
  arrow-key nudging by one step, and a touch and keyboard alternative. Include
  total length validation. Support built-in and custom profiles with an
  explicit Save changes action and a schematic to navigate field groups.
  Show peak power and torque with separate RPMs and selectable catalog units.
- [ ] **UI-03** Implement route JSON import and download in the editor and
  route download on results. Reject invalid imports without losing the draft,
  prompt before overwriting or leaving unsaved edits, and test preserved
  endpoints and units across download and import. Use the browser's native
  reload or close warning where supported.
- [ ] **UI-04** Give Results visual emphasis as the first project tab.
  Add Run simulation to the persistent header and give each run its own URL.
  Depends on UI-01 and SIM-04. Select the new run after
  submission. Poll the stored status, show an indeterminate indicator, then
  render persisted results and charts. Reopen a saved run after restart without recomputing.
  Report infeasible, failed and interrupted runs. Require a simple reliable
  progress measure before adding percentages.
- [ ] **UI-05** Add Simulation (advanced) with a bounded step slider and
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
- [ ] **UI-07** Build the project list and project-wide draft/run selector.
  Add New project, create stable links, and open the latest run on Results. Check empty
  projects, searching by run metadata, read-only snapshots across all tabs,
  draft preservation while browsing, and confirmation before copying over
  edits. Verify a copied snapshot can be edited and submitted for a new run.

## 5. Controller benchmarks and operating maps

- [ ] **STR-01** Implement constant speed, constant throttle, constant RPM
  where feasible, and rule-based maximum-performance controllers with
  configurable shift policies. Use them as optimization baselines and test
  cases. Depends on SIM-01. Verify tracking, limits, response when targets are
  infeasible, and command replay.
- [ ] **STR-02** Implement pulse and glide and compare it with steady baselines.
  Depends on STR-01, SIM-04, and modeled clutch behavior. Configure both speed
  bounds, acceleration throttle and gear, shift policy, and coasting clutch
  state. Compare equivalent distances, travel times or average speeds,
  environments, vehicle configurations, and endpoint states. Account for
  different endpoint kinetic energy and report fuel, time, and assumptions.
- [ ] **STR-03** Generate performance and operating maps across speed, gear,
  RPM, throttle, grade, weather, and payload. Report acceleration intervals,
  maximum speed and sustainable grade per gear, fuel and efficiency maps, and
  torque and power curves. Validate units and mark infeasible combinations.
  Visualize the results through UI-04 when available.

## 6. Initial optimization

- [ ] **OPT-01** Define the optimization request and result contracts. Accept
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
- [ ] **OPT-02** Generate riding plans from the selected objective. Start with
  steady-state speed and gear, shift points, and candidate controller
  parameters. Build a minimal forward-verified search for each objective,
  then extend candidates after STR-01 and STR-02. Return the speed
  profile, gear and shift schedule, available control commands, predicted
  fuel and travel time, and feasibility. Compare grid search or simple SciPy
  methods with baselines and verify the completed plan through forward replay.
- [ ] **OPT-06** Connect objective selection and results to the API and UI.
  Depends on OPT-02, UI-02, and UI-04. From the same scenario, submit each of
  the three objectives with its applicable settings and display the resulting
  speed, gear, shifts, controls, fuel, and time. Test the infeasible result
  flow and confirm the stored request and plan can be rerun or replayed.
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
- [ ] **OPT-04** Formulate route-wide speed and gear optimization and compare
  discrete dynamic programming and other formulations before choosing solver
  dependencies. Depends on OPT-02 and DOM-02. Add specialized approaches
  where justified by benchmarked feasibility, accuracy, or runtime.
- [ ] **OPT-05** Produce route-level Pareto analyses and improve optimal
  control to include shift timing, throttle, clutch, and braking as warranted.
  Depends on OPT-04 and OPT-03. Verify selected solutions through forward
  replay, document approximations, and show the achievable fuel–time frontier.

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
