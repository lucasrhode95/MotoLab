# MotoSim architecture

MotoSim aims to provide a configurable digital twin for longitudinal motorcycle
performance and energy analysis. It should answer how quickly a motorcycle
accelerates between two speeds, how fast it can go in each gear, and which
combinations of speed, gear, RPM, and throttle use the least fuel. It should also
show how payload, grade, altitude, temperature, and wind change those results.
For a given route and set of conditions, the user selects an economy,
performance, or balanced objective. MotoSim generates a riding plan and
estimates its fuel use and travel time.

The first reference vehicle is the Haojue Chopper Road 150. Engine and vehicle
parameters will remain editable so that another motorcycle using supported
engine technology can be added through data. The current repository establishes
the package and specification. The models and examples below describe planned
behavior. See the [roadmap](roadmap.md) for scope, dependencies, and acceptance
criteria.

## System boundaries

The application runs locally. Python owns the physics, simulation, optimization,
and application services. React and TypeScript own configuration and visualization.
A Python caller must be able to run a scenario in-process using local inputs,
independently of the UI, HTTP, external data, and persistence.

| Responsibility | Boundary |
| --- | --- |
| Domain models | Vehicle, environment, route, scenario, state, controls, and result contracts |
| Physics | Evaluates forces, torques, fuel flow, and other physical quantities |
| Simulation | Evaluates route conditions and commands, integrates state, handles events, and records telemetry |
| Controllers | Generate throttle, brake, clutch, and gear commands from state and context |
| Optimization | Computes a feasible riding plan from the scenario, objective, and constraints |
| Route providers | Generate, import, or fetch source data and associated provenance |
| Route processing | Enriches and normalizes data, validates the route, and evaluates conditions by position |
| Calibration | Estimates parameters from observations and reports fit and uncertainty |
| Backend API | Exposes application services and simulation controls when a frontend needs them |
| Frontend | Edits inputs and presents simulations, scientific charts, and comparisons |

These responsibilities can share a package or process. Add modules as their
functionality is implemented. Keep production source in `src/`, tests in
`tests/`, and technical documentation in `docs/`. Use English for code,
comments, documentation, and Git history. Prefer simple functions and dataclasses,
and use classes when they improve encapsulation or composition. Start with
physically defensible approximations, explicit units and constants, and documented
validity limits. Add complexity when it improves a measurable outcome and can be
supported by data.

NumPy and SciPy are candidates for numerical work. FastAPI and Pydantic are
candidates for HTTP and boundary validation. Plotly.js is a candidate for
scientific charts. JSON or YAML are candidates for editable files. Introduce
specialized solvers when the problem warrants them and compilation tools such as
Numba after profiling. A local Python package and development tools suffice for
the foundation.

## Vehicle and scenario inputs

Give each motorcycle an independent human-editable configuration, for example
`data/motorcycles/haojue_chopper_road_150.yaml` if YAML is chosen. Normalize to SI
units at the boundary. Use explicit names and units such as `distance_m` in
serialized fields. Convert user-facing units at import or presentation. RPM is a
convenient engine-map and display coordinate. Convert to rad/s for SI calculations.

| Area | Initial model inputs | Later refinements |
| --- | --- | --- |
| Vehicle and payload | Reference mass and its basis, fuel quantity and density, rider, passenger, cargo | Dimensions where needed, tank capacity, changing mass during a run if significant |
| Engine and fuel | RPM bounds and idle, maximum torque curve, partial-load and fuel-flow assumptions, engine braking | Displacement, cylinders, compression ratio, volumetric efficiency, mixture and fuel properties including lower heating value and ethanol content, separate friction, pumping and accessory models |
| Transmission and clutch | Primary reduction, gear ratios, sprocket tooth counts, efficiency, effective radius, simplified clutch and shifts | Shift dynamics, clutch torque capacity, engagement and slip, individual inertias |
| Tires and brakes | Effective rolling radius, rolling resistance coefficient, grip and braking limits | Tire dimensions, pressure and temperature effects, surface and speed dependence |
| Aerodynamics | Combined drag area for a reference rider posture | Posture changes and independently supported drag coefficient and frontal area |

Displacement, fuel properties, and similar parameters become required only when
the chosen physical model needs them. Distinguish dry mass, curb or wet mass,
and fuel included in the stated mass. One candidate bookkeeping rule is
`total_mass = reference_mass − reference_fuel_mass + current_fuel_mass + payload_mass`,
where payload includes rider, passenger, and cargo, and the reference mass
describes the operating fluids in scope. Resolve other fluid differences when
converting a dry reference to operating mass. Update current fuel mass from
integrated flow if varying mass is enabled.

Derive final drive ratio from rear/front sprocket teeth, nominal radius from tire
dimensions, power from torque and angular velocity, fuel volume from fuel mass
and density, and coupled RPM from speed, radius, and gearing. Derive atmosphere,
grade, and distance-specific consumption from their underlying inputs. An explicit
measured effective rolling radius should take precedence over a nominal radius
derived from dimensions. Define precedence for each additional override and
validate consistency of redundant values at import.

Provenance is optional metadata on relevant parameters. Use `manufacturer`,
`literature`, `community`, `estimated`, `measured`, and `calibrated` with
references, notes, uncertainty ranges, and reference conditions where available.
Research the reference vehicle using manufacturer documents and service manuals
first, then technical literature, reliable tests, community or owner observations,
and explicit engineering estimates. Record model year and market whenever they
affect applicability. Estimated inputs are sufficient for early simulation.

## Longitudinal physics

The simulator advances in response to controls, including when the target speed
is infeasible. Prescribed speed cycles can serve as experiments or controller
targets. Positive speed and force point along the route, positive grade is
uphill, and positive headwind opposes forward travel. Positive engine torque
drives the wheel and negative torque can represent engine braking.

For forward motion, a starting force balance is:

```text
m_eff × dv/dt = F_drive − F_aero − F_roll − F_grade − F_mech − F_brake
ds/dt = v
F_grade = m × g × sin(theta)
F_roll  = Crr × m × g × cos(theta)
v_rel   = v + headwind
F_aero  = 0.5 × rho_air × CdA × v_rel × abs(v_rel)
```

`m` is current physical mass. `m_eff` also accounts for modeled, mechanically
coupled rotational inertia. `F_drive` can be negative during coupled engine
braking. A sufficiently strong tailwind makes `F_aero` negative and supplies a
forward force. The rolling expression applies while moving forward. Define the
stationary contact, brake holding, launch, and rollback policy before using the
equations near zero speed. Charge each loss once. For example, if engine friction
and pumping are already in net crank torque, and the transmission already
accounts for gear losses, `F_mech` covers only additional modeled losses.

### Atmosphere

Evaluate altitude, ambient temperature, wind, and any available explicit pressure
at the current route position. Prefer supplied measured pressure. Otherwise use
an altitude-based standard atmosphere approximation with a documented range and
reference constants. An initial dry-air calculation is
`rho_air = pressure / (R_dry_air × absolute_temperature)`. Humidity is optional
and can refine density when supported. Engine airflow, mixture, output torque,
and efficiency need separately justified atmospheric responses. NASA Glenn
documents candidate standard-atmosphere equations. [NASA Glenn atmosphere model](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/earth-atmosphere-equation-metric/)

### Transmission and limits

```text
G_total = primary_ratio × selected_gear_ratio × rear_teeth / front_teeth
engine_rpm = 60 × v × G_total / (2π × effective_wheel_radius)
F_drive = net_engine_torque × G_total × drive_efficiency / effective_wheel_radius
```

The RPM and tractive force expressions apply with an engaged clutch, negligible
tire slip, and, for the force expression, positive power flow. Define efficiency
for reverse power flow separately. With the clutch disengaged or slipping, engine
speed evolves independently of wheel speed and transmitted torque depends on
clutch state. Start with simplified launch, clutch, and nonzero-duration shift
behavior, and document when the simplification breaks down. Add crankshaft,
flywheel, drivetrain, and wheel inertias as useful. For a rigidly coupled
component with inertia `J` and speed ratio `k` relative to the wheel, its
equivalent mass is `J × k² / r²`. Remove or change coupling during slip and shifts.

Enforce idle or minimum sustainable RPM, maximum RPM, gear operating ranges,
available torque, tire traction, and braking limits. Define stall behavior or
its approximation and distinguish a stopped engine from idle. Detailed wheel
slip, tire behavior, wheelies, cornering, and lateral dynamics are future work.

## Carbureted engine and fuel flow

The first engine model is semi-empirical and represents a carbureted internal
combustion engine. Other technologies, including electronic fuel injection,
should fit behind the same conceptual contract. It takes RPM, throttle,
atmospheric conditions, and relevant state, including temperature if modeled. It
returns net crankshaft torque, fuel mass flow, derived mechanical power, and
available efficiency and diagnostic quantities.

Build an RPM-indexed maximum torque curve and a nonlinear partial-load model.
Use supported approximations for airflow and volumetric efficiency, mixture and
high-load enrichment, friction and pumping losses, and operating efficiency.
Allow altitude and temperature to affect both airflow and output. Model idle,
closed-throttle deceleration, and disengaged coasting explicitly. Carburetion
alone gives no basis for assuming electronic deceleration fuel cut-off.

```text
mechanical_power_W = net_torque_Nm × (2π × engine_rpm / 60)
fuel_flow_g_per_hour = BSFC_g_per_kWh × mechanical_power_kW
```

Brake specific fuel consumption (BSFC) expresses mass of fuel per mechanical
energy delivered. The second relationship applies at positive brake power in
the modeled BSFC domain. Idle, zero output, negative torque, engine braking,
and free-running coasting require a direct fuel-flow model or a complementary
branch. Include engine-off behavior. Document the transition between regimes so
fuel flow remains physically meaningful. Peak torque and peak power constrain
an estimated map but leave the rest of the torque curve and partial loads
underdetermined. Compare estimated maps with published data where available and
record their provenance and uncertainty.

## Canonical routes

A provider produces route data from a synthetic generator, manual editor, GPS
track, file, or external dataset. Enrichment can combine geometry, elevation,
weather, and traffic from different sources. Normalization resolves units,
defaults, and missing values, validates the route, and makes it consumable
through a conceptually pure `route.at(distance_m)` operation. Simulation and
optimization receive the same local representation and do not call providers.

The route is an ordered set of spatial points starting at zero and ending at
total route length, with strictly increasing distances in meters and arbitrary
positive intervals. Geographic coordinates are optional. Sampling resolution is
independent of integration and telemetry rates. The initial route varies with
position only, `R(s)`. Time-varying weather and traffic can eventually use
`R(s, t)`.

| Property | Proposed MVP semantics |
| --- | --- |
| Elevation, temperature, humidity, longitudinal wind | Linear interpolation between resolved values |
| Explicit pressure | Linear if a valid series is supplied. Otherwise use the atmosphere model where pressure is absent, following a documented normalization rule |
| Surface, speed limit, average car speed, average motorcycle speed | Piecewise constant on `[s_i, s_(i+1))`. At the last point use its value. Traffic and limits can remain unavailable |
| Elevation-derived grade | Use the current elevation segment and the terminal segment at the endpoint. Expose any percent-grade convention explicitly |
| Coordinates, curvature, other geometry | Optional when relevant. Establish semantics alongside geographic ingestion |

The proposed distance convention is cumulative road-path distance. For each
linear elevation segment, `sin(theta) = delta_elevation / delta_path_distance`.
A displayed highway-style percent grade uses `100 × tan(theta)`. With horizontal
distance as input, resolve geometry before normalization. Verify the convention,
boundary behavior, and handling of invalid geometry with contract tests. Stop at
the route endpoint and reject out-of-range route evaluation rather than silently
extrapolating.

This example uses uneven spacing and illustrative input units. Exact schema and
serialization choices remain open.

```yaml
schema_version: 1
name: Synthetic hill
defaults:
  temperature_c: 25
  humidity_pct: 60
  headwind_mps: 0
  road_surface: asphalt
points:
  - distance_m: 0
    elevation_m: 930
  - distance_m: 100
    elevation_m: 932
  - distance_m: 350
    elevation_m: 940
    temperature_c: 24
  - distance_m: 3000
    elevation_m: 930
```

As a starting rule, resolve explicit point values ahead of route-wide defaults
and interpolate resolved values. Track known values, explicit assumptions,
unavailable optional fields, and missing required fields. Reject a missing
required value, invalid units or ranges, inadequate point count, and impossible
elevation geometry. Preserve unavailable constraints such as a missing speed
limit, and require the data needed by the applicable simulation mode. Validation
operates on local data.

Begin with flat roads, constant uphill and downhill grades, hills, a return to
starting elevation, and variations of altitude, temperature, and wind. Add
manual editing of distance and elevation points. Later, evaluate GPX, CSV and
JSON imports, OpenStreetMap, GraphHopper, digital elevation models, weather APIs,
and traffic data. Check licensing, API limits, coverage, and whether traffic
speeds are measured and vehicle-specific. Handle bridges, tunnels, elevation
noise, and bad gradients during preprocessing.

## Simulation and controls

Treat the following as independent dimensions. A batch replay can use realistic
constraints. A manually controlled real-time run can use ideal constraints.

| Dimension | Modes |
| --- | --- |
| Constraints | **Ideal**, initially. Apply vehicle limits, grade, atmosphere, and wind in a virtual experiment free of traffic, lights, and mandatory speed limits. **Realistic**, later. Apply legal limits, mandatory stops, lights, curvature, comfort, and safety constraints as supported by route data |
| Execution | Batch as quickly as practical, real-time paced by the wall clock, accelerated, paused, and single-step |
| Control source | Commands generated by the optimizer, experimental or benchmark controllers, manual controls for interactive experiments, or replay of recorded commands |

Realistic simulations may penalize deviation from car or motorcycle traffic
speeds, with separately configurable costs for being faster and slower. Legal
and safety constraints remain independently enforced. Ideal-mode and
clutch-disengaged coasting experiments describe virtual behavior.

The simulation state includes elapsed simulation time, distance, speed, engine
speed when independent, selected gear, clutch and shift state, and remaining
fuel. A controller receives vehicle state, environment, route context, and the
simulated step duration, then emits throttle, brake, clutch, and gear commands.
Define exact types, ranges, actuator semantics, and event priority during
implementation. Physics consumes the same commands from every source.

For each advance, evaluate route conditions and controller commands, integrate
the governing equations, update drivetrain and fuel state, and sample
telemetry. Handle events such as changes in route segment, shift and clutch
transitions, stops, stall, target speed, destination, and time limits. Define
behavior when a target cannot be reached. Keep simulation time, wall-clock
pacing, integration tolerance or step size, telemetry sampling, and rendering
frequency independent. Evaluate a fixed step around 10 ms as one starting
point and compare with tighter steps or adaptive integration. Execution modes
should agree within numerical tolerance for the same recorded commands and
scenario.

### Benchmark and experimental controllers

| Controller | Purpose |
| --- | --- |
| Manual | Pass rider commands to the simulation |
| Constant speed | Track a target speed within actuator and vehicle limits |
| Constant throttle | Hold a given throttle opening |
| Constant RPM | Track a target RPM where feasible |
| Pulse and glide | Alternate acceleration and coasting between speed bounds |
| Maximum performance | Provide an acceleration or travel-time benchmark with a rule-based controller |
| Optimized | Apply commands or a policy produced by optimization |
| Replay | Reproduce a recorded sequence |

Use predefined controllers as test cases, benchmarks, or candidate plans for
the optimizer. The optimizer can search gear-shifting policies and pulse and
glide parameters, including lower and upper speed, acceleration throttle and
gear, and clutch-engaged or disengaged coasting. High-load operation can change
pumping losses, efficiency, and enrichment. Varying speed changes drag.
Coasting can still consume fuel, and engine braking, shifts, and rotational
inertia affect the time and energy cost of a cycle. For controlled comparisons,
match vehicle and environment inputs, distance, travel time or average speed,
and initial and final states. Account for unequal endpoint kinetic energy when
applicable.

## Optimization

An optimization request specifies the motorcycle and route, payload and
environment, initial state, applicable constraints, and one of three objectives.
Objective settings express trade-offs such as the economy travel-time limit or
the relative costs used for a balanced run. The optimizer selects the riding
strategy within those constraints.

The general problem is hybrid nonlinear optimal control. Continuous decisions
can include speed, throttle, RPM where independently controlled, clutch, and
braking. Gear and shift timing introduce discrete choices and events. Vehicle
physics constrains the feasible combinations.

| Objective | Formulation |
| --- | --- |
| Economy | Minimize total fuel while completing the route within a travel-time limit or equivalent performance constraint |
| Performance | Minimize travel time subject to physical and applicable operational constraints |
| Balanced | Combine normalized costs for fuel, time, comfort, gear changes, and traffic-flow deviations as applicable |

An optimization result includes a riding plan, predicted fuel and travel time,
and feasibility against the requested constraints. Present the speed profile,
selected gear and shift points, and available throttle, braking, and clutch
commands along the route by distance or elapsed time. Speed and RPM profiles
are predicted states from the forward simulation. Preserve the corresponding
control sequence for replay. When the request is infeasible, report which
constraints prevent a plan where the solver can identify them.

Start by evaluating a small set of benchmark strategies. Then search candidate
parameters with grid search or SciPy, estimate efficient steady-state speed and
gear, and find shift points. A pulse and glide search can vary the two speed
bounds, acceleration throttle, and gear selection. Progress to route-wide
control when the simpler formulations have been validated.

Evaluate dynamic programming for discretized route and gear decisions,
CasADi with IPOPT for continuous nonlinear control, SCIP for mixed-integer
nonlinear formulations, and CPLEX for compatible linear or quadratic
formulations. Select tools after defining the problem. Use the simulation model
or document each approximation, then replay candidate controls in the forward
simulator to check feasibility and objective values. Generate nondominated
fuel–time solutions so users can quantify the marginal fuel cost of saving time.

## Frontend and analysis

Build a responsive engineering interface. Use concise forms, visible units,
scientific charts, and scenarios that can be compared under shared assumptions.
React sends commands and renders Python results. Keep advanced numerical
settings apart from common scenario inputs.

| Area | Planned capabilities |
| --- | --- |
| Motorcycle editor | Select, create, duplicate, edit, validate, restore defaults, import, and export. Show editable inputs, derived values, estimates, and parameter sources distinctly |
| Scenario editor | Select motorcycle and route, set rider, passenger, cargo, initial fuel and vehicle state, environmental assumptions, constraints, execution speed, and numerical settings |
| Optimization | Select economy, performance, or balanced and set applicable objective parameters. Show the resulting speed and gear profiles, shift points and available controls, predicted fuel and travel time, and feasibility |
| Route editor | Edit arbitrary distance and elevation points, add or remove points, edit environmental fields and defaults, and chart elevation and grade. Add imports, maps, and provider enrichment later. Produce canonical route inputs |
| Run controls | Start, pause, resume, stop, reset, change execution speed, single-step, and accept manual throttle, brake, clutch, and gear inputs |
| Live telemetry | Speed, acceleration, RPM, gear, throttle, clutch, distance, elapsed simulation time, elevation, grade, fuel flow, instant and average distance-specific consumption, accumulated and remaining fuel, torque, and power |
| Diagnostic telemetry | Drag, rolling resistance, gravity, other losses, efficiency, kinetic and potential energy, pressure, and air density as supported |
| Charts | Synchronize time or distance axes for route profile, speed, state, commands, fuel, forces, power, torque, and efficiency. Show instant and aggregate values and overlay or compare runs |

Report fuel volume flow in `mL/min` or `L/h`, distance-specific consumption in
`mL/km`, `L/100 km`, or `km/L`, and fuel used as accumulated mass or volume.
`mL/km` is the preferred chart unit when higher values should indicate greater
consumption. Instantaneous distance-specific consumption is fuel volume flow
divided by speed and is undefined at zero speed. Use time-based flow for idle
and preserve repeated-distance samples and their fuel use in distance charts.
Compute averages from integrated fuel and distance totals using the appropriate
conversion.

Add analyses for 0-to-target and arbitrary-interval acceleration times,
maximum speed by gear and overall, sustainable grade by gear, fuel consumption
by speed and gear, speed/gear heatmaps, RPM and throttle efficiency, torque and
power curves, BSFC or equivalent maps, and fuel–time and Pareto charts. Mark
infeasible operating points clearly or exclude them from feasibility maps.

## Files and reproducibility

Prefer local, versioned, human-editable files for motorcycles, routes, scenarios,
and recorded control sequences. Use CSV or Parquet for larger telemetry when
needed. A reproducible optimization request captures the resolved vehicle and
route data, payload, fuel and other initial conditions, environment, objective
and its settings, constraints, model and schema versions, numerical settings,
and any random seed. Save the resulting plan, commands, and predicted outcomes
with the request. Capture resolved provider data at run time so requests can be
shared and rerun offline and saved commands can be replayed through the forward
simulator. Given equivalent inputs and model versions, results should agree
within stated tolerances. Add persistence infrastructure when a concrete
requirement calls for it.

## Calibration and validation

Calibration is a parallel track. Early scenarios use documented nominal
estimates. Improve them using physical measurements, GPS speed and acceleration,
controlled coastdown, fuel observations, RPM and speed pairs, manufacturer
information, and existing dynamometer data where available. Use safe controlled
conditions and design for repeatability. Specialized equipment is optional.

Future assisted workflows will guide the user through selecting a parameter or
procedure, reading measurement instructions, importing or entering observations,
estimating parameters, reviewing fit and uncertainty, and accepting or
rejecting configuration changes. Targets include rolling radius, drag area,
rolling resistance, combined drivetrain losses, idle fuel flow, and torque,
fuel, and acceleration behavior.

Use least squares or another justified method. Account for measurement and
environmental uncertainty, parameter correlation and identifiability, dataset
quality, and overfitting. Limited data can identify combined effects even when
individual parameters are ambiguous. Matching aggregate fuel use alone provides
limited evidence about individual model parameters. Keep calibration outputs in
configurations. Add sensitivity analysis, uncertainty propagation, Monte Carlo
experiments, confidence intervals, and comparison of model assumptions as the
datasets justify them.

| Validation layer | Required evidence |
| --- | --- |
| Configuration and contracts | Valid and invalid inputs, unit conversion, derived values and overrides, uneven route spacing, interpolation, boundaries, defaults, and missing-data handling |
| Physical behavior | Engine-off and zero throttle, stationary and moving behavior, flat acceleration, climbing and descending, headwind and tailwind, atmosphere, coupled RPM, clutch states, drag scaling, fuel integration, energy accounting, and limits |
| Numerical behavior | Analytical checks for simplified cases, stability and time-step convergence, event and discontinuity handling, determinism, replay, and agreement across execution modes |
| Optimization | Feasibility, correct objective values, baseline comparison, infeasible constraints, and agreement with forward replay |
| Experimental accuracy | Appropriately sourced comparisons with measurements or published results, with uncertainty and applicability stated |

Report software correctness, numerical accuracy, physical plausibility, and
experimental accuracy separately. Experimental calibration is optional for
development, comparison, and optimization.

## Research and open decisions

FASTSim is a candidate reference for equations, road loads, energy accounting,
numerical methods, validation, vehicle representations, and architecture. Its
project overview describes standard and custom drive-cycle evaluation. Review
the relevant source and compare that formulation with MotoSim's rider-command
forward simulation before selecting any reuse. Confirm licensing for individual
files and dependencies, preserve notices and attribution, and document the
origin of any adapted code. Check whether an equation is simpler to implement
directly. [FASTSim source and documentation](https://github.com/NatLabRockies/fastsim)

Research motorcycle longitudinal dynamics, small carbureted engines and
comparable BSFC data, atmosphere corrections, coastdown, eco-driving, pulse
and glide, shift optimization, route optimal control, and dynamic programming.
The roadmap tracks this research. The equations above are modeling proposals
and there is no experimental validation for MotoSim yet.

Open decisions include the input schema and serialization format, final route
geometry and normalization semantics, engine-map formulation and reference
parameters, launch and stall behavior, numerical integration and event
handling, UI/API transport, provider selection, solver selection, and
distribution licensing. Record each decision with its assumptions and tests
when its implementation begins.
