# MotoLab development roadmap

## Planned improvements

- [ ] **UI-06** Add Vehicle editor previews for full-throttle torque and
  derived power after the initial fixed-route release. Use the real estimator
  to render both curves, mark sampled and inferred data, and let users enter
  additional torque or power samples at known RPMs. Show method selection and
  comparison once more than one estimator is available.
- [ ] **STR-01** Establish analytical or measured baselines at constant
  speed and throttle where feasible. Use them to check fuel, timing and
  the operating limits of solved plans.
- [ ] **STR-02** Quantify when solved plans use pulse and glide. Compare
  vehicles, distances, arrival targets and endpoint states on equivalent
  scenarios, accounting for endpoint kinetic energy.
- [ ] **STR-03** Generate performance and operating maps across speed, gear,
  RPM, throttle, grade, weather, and payload. Report acceleration intervals,
  maximum speed and sustainable grade per gear, fuel and efficiency maps, and
  torque and power curves. Validate units and mark infeasible combinations.
  Visualize the results through UI-04 when available.
- [ ] **OPT-03** Sweep time targets or normalized weights to compute a
  preliminary fuel–time trade-off. Show achievable solutions, identify
  nondominated points, and report additional fuel for an achievable time
  saving.
- [ ] **OPT-05** Produce route-level Pareto analyses and assess sensitivity
  to grid resolution, clutch slip estimates and fuel-map calibration.
  Depends on OPT-04 and OPT-03.
- [ ] **IMP-02** Use measured or predicted traffic speeds for the average when
  available. Map imports already read numeric speed limits from OpenStreetMap.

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
  The [Chopper Road 150 study](research/chopper-road-150-calibration.md) provides
  a first road-load fit and held-out replay. Repeat controlled coastdowns and
  measure loaded rollout and rpm before adopting parameters.
- [ ] **CAL-03** Add assisted calibration screens after CAL-02 and UI-02.
  Guide observations, import raw data, show fit quality and uncertainty, and
  let users accept or reject candidate configuration updates.
- [ ] **CAL-04** Add parameter sensitivity, uncertainty propagation, and
  Monte Carlo analysis with versioned assumptions and seeds. Use uncertainty
  intervals to prioritize measurements and compare model assumptions.

## Longer-term extensions

- [ ] **EXT-01** Model curves and lean/traction limits if route geometry and
  validation data support useful offline studies.
- [ ] **EXT-02** Evaluate time-varying weather and traffic as recorded inputs
  if needed for a reproducible offline simulation.
- [ ] **EXT-03** Add more motorcycles and engine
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
