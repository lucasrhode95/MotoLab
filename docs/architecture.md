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

The application runs local batch simulations of routes. The first release
supports hand-authored routes. A future importer produces the same route input.
Python owns the physics, simulation, optimization, and application services.
React and TypeScript own configuration and visualization.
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
scientific charts. Use JSON for routes and generated artifacts and YAML for
human-editable inputs such as vehicle profiles. Introduce
specialized solvers when the problem warrants them and compilation tools such as
Numba after profiling. A local Python package and development tools suffice for
the foundation.

## Vehicle and scenario inputs

Give each motorcycle an independent YAML configuration, for example
`data/motorcycles/haojue_chopper_road_150.yaml`. Bundle the Haojue as the first
built-in profile and store user-created profiles locally. The UI can create a
new profile from scratch or copy a built-in profile into an editable one.

Use SI units internally and in normalized route data. Use explicit field
names such as `distance_m`, `speed_mps`, and `temperature_k`. Convert provider
values at ingestion and UI values at the display and input boundaries, such as
km, km/h, and °C. RPM is a convenient engine-map and display coordinate.
Convert to rad/s for SI calculations.

Let users enter peak power and its RPM and peak torque and its RPM from the
vehicle's technical specifications. Accept common catalog units, including
kW or cv for power and N·m or kgf·m for torque. Convert them to watts,
newton-metres, and radians per second for calculation. Keep the source and
its original units with the input provenance.

| Area | Initial model inputs | Later refinements |
| --- | --- | --- |
| Vehicle and payload | Reference mass and its basis, fuel quantity and density, rider, passenger, cargo | Dimensions where needed, tank capacity, changing mass during a run if significant |
| Engine and fuel | RPM bounds and idle, maximum torque curve, partial-load and fuel-flow assumptions, reference fuel and its density, engine braking | Displacement, cylinders, compression ratio, volumetric efficiency, blend-dependent mixture and fuel response, separate friction, pumping and accessory models |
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

Start with an RPM-indexed maximum torque curve and a small nonlinear
torque and fuel-flow map for a warm engine. Use comparable measurements as
modeling evidence and record provenance for estimated cells. See the
[engineering references](research.md).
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
an estimated map at their respective RPMs but leave the rest of the torque
curve and partial loads underdetermined. Convert peak power to torque at
its RPM using `P = T × ω`. Check consistency with the reported peak torque
and vice versa, allowing for catalog rounding. Derive the power curve from
the torque curve. Compare estimated maps with published data where available
and record their provenance and uncertainty.

### Torque curve estimation

Resolve the full-throttle torque curve before starting the simulation.
An estimator takes the usable RPM range and the supplied catalog peaks or
full-throttle samples. It returns an evaluable torque curve
with its valid range, method version, and source versus inferred points.
The engine queries the resolved curve at the current speed. It uses the
same curve contract for sparse specifications and measured inputs.
Partial-throttle torque and fuel flow remain separate model inputs.

Start with one estimator that accepts both a pair of catalog peaks and a
larger set of samples. When measured points cover the usable range, allow
the estimator to derive the peaks from the curve. Convert power samples to
torque at the corresponding RPM, combine consistent duplicates, and report
conflicting inputs. Accept
comparable crankshaft measurements with compatible reference conditions.
Identify wheel readings separately until an applicable conversion is supported.

Use transparent assumptions for the regions the samples do not cover.
Compare bounded linear interpolation with shape-preserving interpolation
as warranted by the evidence. Check the implied torque and power peaks
across the usable range and show conflicts instead of silently moving a
supplied point. Extra samples constrain the curve near those operating
points. Label inferred regions and retain the inputs and resolved curve in
saved runs for repeatable replay.

When the Vehicle editor gains curve previews, plot torque and derived
power against RPM, distinguish catalog points, measured samples, and
inferred regions, and show the selected method and its assumptions. Use
the same estimator as the backend simulation. Let users add samples
through a table and compare methods when there is more than one.

### Reference fuel

Use one documented reference fuel for the first engine model. Record the
fuel assumed by the torque and fuel-flow maps and the source or estimate for
its density. Integrate fuel mass and use that density to report liters and
convert the starting fuel volume to mass. For an efficiency-based calculation,
use the reference fuel's lower heating value. A direct mass-flow or BSFC map
already describes fuel use for its calibration blend. Comparing blends with
that model requires separate evidence about the engine's response to them.
Keep the reference blend and effective properties in the run snapshot.

When blend comparison is supported, put reusable fuel profiles in
**Simulation (advanced)**. Default to the fuel associated with the selected
engine calibration. Provide versioned built-in profiles named by grade and
blend, such as **Brazil regular E32**, and allow users to save custom YAML
profiles. Capture the ethanol percentage by volume and source, along with
blend density at a stated temperature and lower heating value where the model
uses it. Model changes to mixture or metering with applicable data.
Record octane of the finished blend, including its rating scale, as optional
metadata until a knock or ignition response is modeled.

Use documented defaults for modeling assumptions. Add a UI control when
users have a reason to change the input and the engine can interpret the
change. Keep reusable scenario inputs in **Simulation (advanced)** and show
the resolved values in saved results. See [fuel blend research](research.md#fuel-blend-research).

## Canonical routes

Static mode uses a route authored in the editor or loaded from a MotoSim JSON
file. Its conditions depend only on position and stay fixed throughout the run.
Route Importer mode will add a provider adapter once an API is selected. Both
paths produce the same versioned route JSON. Normalize provider units and
resolve defaults before execution. The optimizer and forward simulator query
the same local representation through `route.at(distance_m)`.

The route is an ordered set of spatial points starting at zero and ending at
total route length, with strictly increasing distances in meters and arbitrary
positive intervals. Geographic coordinates are optional. Sampling resolution is
independent of the solver's time integration. The Static editor requires a
total length of at least 1,000 m. Default values seed a flat profile for each
field across the whole route. Store explicit overrides at their distances and
allow each graph to add further values at an existing distance.

| Property | Proposed MVP semantics |
| --- | --- |
| Elevation, temperature, humidity, longitudinal wind | Linear interpolation between resolved values |
| Explicit pressure | Linear if a valid series is supplied. Otherwise use the atmosphere model where pressure is absent, following a documented normalization rule |
| Optional minimum, average/reference, and maximum route speed | Piecewise constant on `[s_i, s_(i+1))`. An authored profile defines a preferred band and cruising target for the whole route. Validate `0 ≤ min < average < max` for the resolved profile. |
| Surface | Piecewise constant. Supply as an optional field when the model supports it. |
| Elevation-derived grade | Use the current elevation segment and the terminal segment at the endpoint. Expose any percent-grade convention explicitly |
| Coordinates, curvature, other geometry | Optional when relevant. Establish semantics alongside geographic ingestion |

Use cumulative road-path distance. For each
linear elevation segment, `sin(theta) = delta_elevation / delta_path_distance`.
A displayed highway-style percent grade uses `100 × tan(theta)`. With horizontal
distance as input, resolve geometry before normalization. Verify the convention,
boundary behavior, and handling of invalid geometry with contract tests. Stop at
the route endpoint and reject out-of-range route evaluation rather than silently
extrapolating.

This illustrative JSON has uneven spacing and explicit synthetic defaults.
Exact field names and default values should be checked with the first schema.

```json
{
  "schema_version": 1,
  "name": "Synthetic hill",
  "length_m": 3000,
  "defaults": {
    "elevation_m": 930,
    "temperature_k": 298.15,
    "headwind_mps": 0,
    "min_speed_mps": 1.6666666667,
    "reference_speed_mps": 15,
    "max_speed_mps": 25
  },
  "points": [
    {"distance_m": 0},
    {"distance_m": 100, "elevation_m": 932},
    {"distance_m": 350, "elevation_m": 940, "temperature_k": 297.15},
    {"distance_m": 3000}
  ]
}
```

The default seeds each field at both endpoints unless an endpoint supplies an
override. A field interpolates between its own authored samples. This keeps
an altitude edit from changing temperature at the same distance. Validate
strictly increasing distances, merged speed intervals, physical ranges,
required fields, and grade geometry. Preserve missing optional information
and distinguish synthetic assumptions from imported observations and limits.

Choose the importer API later based on geometry, elevation quality, conditions
coverage, licensing, and limits. Handle bridges, tunnels, elevation noise, and
bad gradients during preprocessing. Imported routes are also simulated offline.

### Speed penalties and transitions

One run-wide switch enables the road speed profile and the optional travel-time
goal. It applies to the whole route. Route files may omit the entire speed
profile, and a run with targets enabled may leave the time goal blank. With
targets off, the authored values remain in the draft and saved route. Skip
speed-tracking and band penalties, the time-goal penalty, and the speed-band
finish minimum. The selected fuel or time objective, vehicle dynamics,
initial states, route completion, and solver termination rules still apply.
Persist the switch and effective settings so the same route can be replayed
and compared in either mode.

Apply separate finite penalties below the route minimum and above the route
maximum in all three objectives. Increase cost with the magnitude and duration
of the excursion. Brief departures, such as a launch from the configurable
starting speed of 0 km/h or a transition to a different speed band, can be
feasible. Tune the penalties to discourage lingering below the band to save fuel
or above it to save time. Achievable speed follows from modeled power, gearing,
RPM limits, grade, and road loads.

With the profile active, penalize deviation in either direction from the local
average. A feasible steady ride at the average has zero tracking cost and
serves as a comparison baseline. The fuel model determines how it compares to
other plans. Keep the finish condition separate from penalty tuning. With the
profile active, a rolling finish must meet the minimum of the final traversed
segment. Without the profile, use the scenario's physical finish state.
Use equivalent endpoint conditions when comparing strategies to avoid giving
credit for different residual kinetic energy.

One candidate formulation integrates three normalized losses over elapsed
simulation time. An increasing loss function can penalize large excursions
more strongly. Test linear and quadratic forms before choosing.

```text
below = max(min_speed - speed, 0)
above = max(speed - max_speed, 0)
tracking = abs(clamp(speed, min_speed, max_speed) - average_speed)
speed_cost = integral(w_below × loss(below / speed_scale)
                    + w_above × loss(above / speed_scale)
                    + w_average × loss(tracking / speed_scale)) dt / time_scale
```

Clamping the tracking term in this candidate keeps the cost continuous at the
band edges and leaves further deviation to the outside-band terms. Integrate
over simulated time so a long low-speed period contributes even when it covers
little distance. Define the scales and the interaction with fuel and time
objectives before settling weights. Record time and maximum excursion on each
side, tracking error, and the cost components for forward replay and tuning.
Use published approaches, repeatable test routes, and feedback from actual use
to calibrate and review defaults. See [speed-penalty research](research.md#speed-penalty-calibration).

## Batch simulation

A run applies the route's declared conditions and vehicle constraints. Only
simulated routes are in scope. Commands come from the optimizer or internal
benchmarks and recorded plans can be replayed for verification.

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
behavior when a target cannot be reached. Use time-domain integration for
launches, stops, and other events. The editable distance step controls the
spatial planning grid. Keep the authored positions in the route file. The
engine aligns interior positions to the nearest, previous, or next grid
station according to the run setting. Keep both endpoints exact even when
the last interval is short. Default to nearest and break ties toward the next
station. Preserve distinct chart fields at a shared station and report
conflicting values for the same field so the user can adjust the route or
resolution. Validate the effective route after alignment. Keep integration
tolerances and chart sampling independent. Verify selected plans with forward
integration and test convergence against finer time steps and spatial grids.

Validate step size in the UI and backend. Benchmark the provisional range of
5–250 m, default 25 m, and a maximum of 20,000 planning intervals including
breakpoints. Reject a request that exceeds the budget and explain how to use a
coarser step or a shorter route. Revisit these values with convergence and
runtime evidence.

### Benchmark and experimental controllers

| Controller | Purpose |
| --- | --- |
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
Objective settings express trade-offs such as the economy travel-time goal or
the relative costs used for a balanced run. The optimizer selects the riding
strategy within those constraints.

The general problem is hybrid nonlinear optimal control. Continuous decisions
can include speed, throttle, RPM where independently controlled, clutch, and
braking. Gear and shift timing introduce discrete choices and events. Vehicle
physics constrains the feasible combinations.

| Objective | Formulation |
| --- | --- |
| Economy | Prioritize low fuel consumption and penalize late arrival when a travel-time goal is set. Report the time difference. |
| Performance | Minimize travel time subject to physical and applicable operational constraints |
| Balanced | Combine normalized costs for fuel, time, comfort, gear changes, and traffic-flow deviations as applicable |

Include the speed cost in each objective so quicker or lower-fuel candidates
also account for sustained departures from the route's target pace. Evaluate
how the cost trades off against the time goal in Economy. Retain the goal
outcome as a separate result.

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

The landing page lists local projects and has a **New project** action.
Each project has a stable ID and a direct link. It has one editable draft
containing the route, vehicle settings, and simulation settings, plus a
history of runs. Each run has its own ID, status, and immutable copy of the
configuration used at submission.

Open a project on the **Results** tab. Put it first and give it distinct
visual emphasis next to Route, Vehicles, and Simulation (advanced). Select
the latest run by default, or open a specific run through its link. With no
runs, show the empty state and leave the draft active.

Use one project-wide selector for **Draft settings** and individual runs.
Sort runs newest first and search by run number, objective, date, or status.
Keep the selection while switching tabs. Route, Vehicles, and Simulation show
the snapshot when a saved run is selected. Mark that mode read-only and
disable **Run simulation**. **Use settings as draft** copies that snapshot
into the editable draft. Confirm before replacing draft edits. Browsing runs
preserves the draft. Keep the MVP focused on one run at a time.

Use the full available workspace. On wide screens, keep controls and result
summaries in narrower columns beside the charts. Give charts the remaining
width and let them grow with the available height. Stack controls and charts
on narrow screens and keep chart rows tall enough to read and edit.

| Area | Planned capabilities |
| --- | --- |
| Vehicle profiles | Select the bundled Haojue or create, copy, and edit a local profile. Use **Save changes** to write the custom profile. Group fields by part with a schematic that highlights the group being edited. Show derived values, estimates, and sources. |
| Static route | Select the motorcycle and objective. Set total distance and edit the route charts. Import and download route JSON. |
| Simulation (advanced) | Set the distance step, engine point placement, starting state and scenario assumptions. Enable route speed targets and the optional travel-time goal for the whole run. Configure the objective and speed-penalty weights. |
| Results | Show the selected run's status, speed, gear and shifts, available commands, fuel and travel time, time-goal outcome, speed-penalty diagnostics, and feasibility. Download the route associated with that run. |

### Static route editor

- Stack graphs with a shared horizontal distance axis from zero to the route
  length. Give each graph its own vertical scale and units. Start with speed
  (dashed minimum and maximum, solid average), altitude, temperature, and
  headwind. At startup show constant defaults across the full length.
  Explain the preferred band, cruising target, and travel-time goal in
  expandable details next to the route controls.
- Show one vertical dashed cursor at the same distance across every chart.
  Hide it when the pointer leaves the plots outside an active drag.
- Left-click empty chart space to add a point. Left-click an existing point
  to select it and open the nearby menu with one input per series and a
  delete action. Apply the validated values or cancel. Merge values at a
  shared distance without changing other charts.
- Hold and drag an existing point to move it. Clamp movement to the route
  and keep endpoint points anchored. Left and right arrow keys nudge the
  selected point by the configured distance step. Keep authored positions
  at their entered precision. Provide an explicit add or edit action for
  touch and keyboard users.
- When the total distance changes, redraw the shared axis. Keep interior
  samples at their entered distances and move the terminal endpoint with
  the total length. If shortening would discard custom samples, preserve
  the draft and ask the user to resolve the conflict.
- In Simulation (advanced), link the distance slider and numeric field. Validate range
  and workload before submission. Persist the applied step, placement
  setting, and effective route with the saved run.
- Accept the same versioned JSON that either screen downloads. Validate an
  import before replacing the draft and ask for confirmation when it would
  overwrite edits. Warn on in-app navigation away from dirty edits and use
  the browser's native unsaved-changes warning for reload or close where
  supported. A successful run saves its own immutable route snapshot.
- Use a play icon before the **Run simulation** label in the header. After
  saving the submitted snapshot, select the new run and open Results. Poll its
  stored status and show indeterminate progress while work is queued or
  running. Use a percent only if the engine can report a reliable measure with little
  complexity. Display completed, infeasible, failed, and interrupted states.

Show synchronized time or distance charts for the selected run. Later analysis
can add RPM, throttle, clutch, acceleration, fuel flow, forces, torque, power,
and engine efficiency. Defer run comparison.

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

Use local, versioned YAML for editable vehicle profiles and other editable
preset inputs. Use versioned JSON for routes and generated simulation
artifacts. Store each project's metadata and editable draft under its stable
ID. Keep a separate directory per run within its project. Run files use the
following layout.

| File | Contents |
| --- | --- |
| `route.json` | Immutable copy of the accepted route, for round-trip import and download |
| `request.json` | Project and run IDs, authored configuration, resolved vehicle and reference fuel snapshots, scenario inputs, objective, numerical settings, and model and schema versions |
| `status.json` | Queued, running, completed, infeasible, failed, or interrupted, with any diagnostic message |
| `result.json` | Self-contained completed or infeasible result with authored and effective routes, resolved request, versions, feasibility, time-goal outcome and speed-penalty diagnostics, and available plan, commands, fuel, time, and sampled series |

Use local routes such as `/projects/:projectId` for the project and
`/projects/:projectId/runs/:runId` for a specific run. Validate that the run
belongs to the addressed project. Persist the route and request before
acknowledging submission. A local batch
worker reads them and writes result and status files. Write through a temporary
file and atomically replace it. Publish the terminal status after the
corresponding result is durable. The local API starts work, polls status, and
serves persisted files. The UI renders completed results from the file after a
restart without rerunning the model or loading the current vehicle profile.
Mark an unfinished run interrupted if the server restarts without its worker.
Use a bounded number of workers and start with one.

Include payload, initial fuel and vehicle state, resolved environment,
constraints, objective settings, numerical settings, and any random seed
needed for reproduction. Include provider data used at execution time so a
request can be replayed offline. Given equivalent inputs and model versions,
results should agree within stated tolerances.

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
| Numerical behavior | Analytical checks for simplified cases, time and spatial convergence, event and discontinuity handling, determinism, and forward replay |
| Workflow and persistence | Route round trips, canceled import and navigation protection, bounded workload, run-state transitions, restart behavior, and reading past results without recomputation |
| Optimization | Feasibility, correct objective values, baseline comparison, infeasible constraints, and agreement with forward replay |
| Experimental accuracy | Appropriately sourced comparisons with measurements or published results, with uncertainty and applicability stated |

Report software correctness, numerical accuracy, physical plausibility, and
experimental accuracy separately. Experimental calibration is optional for
development, comparison, and optimization.

## Research and open decisions

The [engineering research](research.md) records the initial review and
model choices. Validate the proposed models against analytical cases and
published or measured observations before enlarging their scope. Confirm
applicable licenses and record the origin and required notices for any code
or data brought into the MIT-licensed repository.

Open decisions include the exact schema, profile assumptions, launch and
stall behavior, solver and event handling, workload defaults, and route
importer provider. Update the research notes when testing changes a choice.
