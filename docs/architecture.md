# MotoLab architecture

MotoLab aims to provide a configurable digital twin for longitudinal motorcycle
performance and energy analysis. It should answer how quickly a motorcycle
accelerates between two speeds, how fast it can go in each gear, and which
combinations of speed, gear, RPM, and throttle use the least fuel. It should also
show how payload, grade, altitude, temperature, and wind change those results.
For a given route and set of conditions, the user selects an economy,
performance, or balanced objective. MotoLab generates a riding plan and
estimates its fuel use and travel time.

The first reference vehicle is the Haojue Chopper Road 150. Editable vehicle
profiles support additional motorcycles using the same engine technology.
Cars are a separate vehicle type (`kind: car`) with their own chassis model and
the same solver. The bundled cars are the Hyundai HB20 1.6 and the Volkswagen Fusca 1600.
The [simulation model](simulation.md) specifies the implemented model and
benchmarks. The architecture also describes future analyses and extensions.
See the [roadmap](roadmap.md) for scope and acceptance criteria.

## System boundaries

The application runs local batch simulations on hand-authored and imported
routes using the same route model.
Python owns the physics, simulation, optimization, and application services.
React and TypeScript own configuration and visualization.
A Python caller must be able to run a scenario in-process using local inputs,
independently of the UI, HTTP, external data, and persistence.

| Responsibility | Boundary |
| --- | --- |
| Domain models | Vehicle, environment, route, scenario, state, controls, and result contracts |
| Physics | Evaluates forces, torques, fuel flow, and other physical quantities |
| Optimization | Maps MotoLab inputs to the route model and converts the selected transitions into a MotoLab plan |
| Solver adapter | Compiles the neutral route path problem to SciPy or SCIP and normalizes solver output |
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

The app uses NumPy to construct the route model, SciPy and SCIP to optimize
it, FastAPI and Pydantic at the HTTP boundary, and React for charts and data
entry. Use JSON for routes and generated artifacts and YAML for vehicle
profiles. The app and both solver libraries run locally.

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

Prescribed speed cycles can serve as validation data. Positive speed and
force point along the route, positive grade is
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
coupled rotational inertia: both wheels always, and the crank while the clutch
is engaged. `F_drive` can be negative during coupled engine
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
its approximation and distinguish a stopped engine from idle. The route's
curvature profile supplies lateral demand and a shared tire grip budget for
cornering and longitudinal force. Detailed tire slip and roll dynamics are
outside this approximation.

## Engine and fuel systems

One warm four-stroke engine core serves every motorcycle. It combines the
full-load torque curve with friction and pumping mean effective pressures and
an indicated efficiency (a Willans-type model). A fuel system profile, a
`carburetor` or `injection` value of `engine.fuel_system.kind`, decides the
mixture across load, the response to air density, and whether a closed
throttle cuts fuel. The optimizer uses only this contract:

| Call | Returns |
| --- | --- |
| `limits(rpm, density)` | Lowest fired and full-load brake torque |
| `operate(rpm, torque, density)` | Shaft torque, load and fuel flow that meet a demand; the brakes supply any shortfall |
| `idle_fuel(density)` | Fuel flow at declutched idle |

A future engine technology, such as a two-stroke or an electric motor,
implements the same calls. The [simulation model](simulation.md#engine-core)
documents the equations and the current parameters.

### Earlier carbureted design notes

The first engine model was semi-empirical and represented a carbureted
internal combustion engine. The notes below remain as design guidance.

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
saved runs for repeatable offline execution.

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
**Simulation**. Default to the fuel associated with the selected
engine calibration. Provide versioned built-in profiles named by grade and
blend, such as **Brazil regular E32**, and allow users to save custom YAML
profiles. Capture the ethanol percentage by volume and source, along with
blend density at a stated temperature and lower heating value where the model
uses it. Model changes to mixture or metering with applicable data.
Record octane of the finished blend, including its rating scale, as optional
metadata until a knock or ignition response is modeled.

Use documented defaults for modeling assumptions. Add a UI control when
users have a reason to change the input and the engine can interpret the
change. Keep reusable scenario inputs in **Simulation** and show
the resolved values in saved results. See [fuel blend research](research.md#fuel-blend-research).

## Canonical routes

Static mode uses a route authored in the editor or loaded from a MotoLab JSON
file. Its conditions depend only on position and stay fixed throughout the run.
The map importer uses OSRM for the road path and Open-Meteo for conditions. Both
paths produce the same versioned route JSON. Normalize provider units and
resolve defaults before execution. The optimizer queries the local representation through `route.at(distance_m)`.

The route has strictly increasing authored point distances in meters.
Resolution supplies endpoints at zero and total route length from the declared
defaults and overrides. A future provider adapter can add geographic metadata.
The Static
editor requires a total length of at least 1,000 m. Default values seed a flat
profile for each field across the whole route. Store explicit overrides at
their distances and allow each graph to add further values at an existing
distance.

| Property | Route semantics |
| --- | --- |
| Elevation, temperature, humidity, longitudinal wind | Linear interpolation between resolved values |
| Explicit pressure | Linear if a valid series is supplied. Otherwise use the atmosphere model where pressure is absent, following a documented normalization rule |
| Optional minimum, average/reference, and maximum route speed | Three independent step series, each set only by points that carry it. A value holds on `[s_i, s_(i+1))` and the first value also covers `[0, s_0)`. A point's `*_speed_off` switch turns that target off before it (`before`, back to the previous point or the start) or after it (`after`, up to the next point or the end). Where a target is unset or off it adds no penalty: a missing minimum is 0, a missing maximum is unbounded and a missing average has no tracking term. Where both bounds apply, `min ≤ max`. The solver clamps the average between them, so a limit caps a faster traffic pace. Route defaults carry no speed targets. |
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
    "headwind_mps": 0
  },
  "points": [
    {"distance_m": 0, "min_speed_mps": 1.6666666667, "reference_speed_mps": 15, "max_speed_mps": 25},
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

The first importer uses OSRM's public OpenStreetMap router for the road path
and per-segment typical speed, and Open-Meteo for terrain elevation
(Copernicus DEM) and the hourly forecast of temperature, surface pressure,
precipitation and 10 m wind. The path is resampled every 50 m. Elevation is smoothed over 200 m
and its grade capped at 15%, because terrain models spike at bridges and
cuttings. Weather is sampled every 3 km at the hour the motorcycle reaches
each point, from the router's travel times. Wind is projected onto the travel
bearing and scaled by 0.6 from 10 m to rider height, using a logarithmic
profile over open terrain. The average speed is the distance-weighted OSRM
routing estimate over roughly 400 m, without quantizing speed. Departure time
selects the weather forecast and does not affect routing. The route records
its sources and track, and the raw responses are stored locally.

Road condition is a step series of points, like the speed targets. Each point
is `dry` or `wet` and holds until the next one; the first also covers the
start, and a route without points is dry. The importer adds a point wherever
the forecast condition changes. A wet point carries `rain_age_hours`, the hours
since the rain stopped; blank means 0, a fully wet road. Grip scales from
`wet_grip_multiplier` at age 0 linearly back to dry grip at
`drying_time_hours` (2 h by default). `road_condition_override` replaces the
points for the whole route, and `rain_age_override_hours` gives a wet override
its age.

Each consecutive pair of OSRM nodes is matched to an OSM road way from Overpass.
The numeric speed limit for the travel direction becomes a maximum point at the
segment boundary, and the import's `min_speed_fraction` of it (50% by default,
set on the map page) a minimum point. The share is not stored on the route.
Missing, conditional, and conflicting values are unknown: the points switch
both targets off there, so they apply no minimum or maximum penalty. A routing
estimate outside the mapped band is preserved for display. The optimizer clamps
its pace target to the band while keeping both bounds fixed.
A traffic provider can later supply measured or predicted average speeds.
Choose further providers based on geometry, elevation quality,
conditions coverage, licensing, and limits. Handle bridges, tunnels, elevation noise, and
bad gradients during preprocessing. Imported routes are also simulated offline.

For route controls, request OSRM's ordered OSM node annotations and match those
IDs against Overpass in batches. Keep signal, stop, and give-way nodes only when
the route direction agrees with any directional tags on the node or parent way.
Merge nearby signal heads along the route into one event, retain OSM node/way
IDs as provenance, and omit events close to the route endpoints. The importer
stores raw Overpass data alongside OSRM and Open-Meteo responses. OpenStreetMap
coverage is incomplete; an unavailable Overpass service leaves a usable route
and returns a warning. `OVERPASS_SERVERS` lists the public servers tried in
order. A timeout, a retryable HTTP status or a non-JSON body (a mirror's HTML
error page) moves to the next server; another HTTP error stops, since the query
would fail everywhere. The warning lists each server's host and reason. The importer does not currently use Mapillary.

Intermediate stops are OSRM waypoints. OSRM returns one leg per waypoint pair,
and each leg's annotations repeat the road segment that holds the waypoint, so
`join_legs` merges the legs into one annotation list before everything else
runs. The result is one route and one run. Each stop becomes a `stop_sign`
event at its position along the route, with the stop's `wait_s`, so the
optimizer halts and waits without a solver change. OSM events within 20 m of a
stop are dropped, and stops closer than 20 m to each other or to the endpoints
are rejected. The API accepts at most 10 stops. A stop with a 0 s wait is a
pass-through: it still splits the router's legs, but adds no event and drops
none. The route keeps every stop in `waypoints`, as its distance along the track
and its wait, so the map page reopens with the same stops, pass-throughs
included.

The importer runs as a background job. `POST /api/routes/imports` accepts the
same endpoints, departure, name and minimum-speed share, and
returns `202` with a job ID. `GET /api/routes/imports/{id}` reports the job's
status and five ordered steps: `route` (OSRM road path), `map` (traffic controls
and speed limits), `elevation`, `weather` and `assemble`. Each step reports
`pending`, `running`, `done`, `skipped` or `failed`, with an optional note such
as the Overpass mirror retry, and optional done/total counts for batched work.
A step that never starts is `skipped`; `weather` is skipped when no departure
was given. The job keeps the built route and the raw provider responses under
`imports/` and holds only the latest 20 jobs in memory.

Route events are distance-indexed route JSON. Stop signs and closed traffic
lights add an exact optimizer station, a required stop, a configurable wait,
and a relaunch. An open traffic light has no physical effect. Give-way signs
are retained for display and traceability but do not yet constrain speed.
Probabilistic lights use one spatial graph with local observation states.
At a reveal station the backward pass averages the first colour by its share
of the cycle, with a uniform residual duration or a countdown observation.
The survival update and phase changes advance with each edge's duration in
configurable clock buckets. The amber onset decision checks comfortable
stopping distance and the time to clear at the current speed. Unsafe branches
are rejected before minimizing over actions. A red arrival charges the
conditional wait to green and corresponding idle or restart fuel. See the
[cycle model and timing estimates](simulation.md#route-events-and-stop-start).

Each state contains only the visible, unpassed signals. The solver composes
overlapping observations, and the joint state budget reserves binary states
for farther lights when the full cycle product would be too large. The motion
stations stay fixed as visibility changes. Cycle-aware glides end at reveal
points or the next signal line, where the rider can act on the observation.
Compiled Bellman updates handle the common single-cycle window. Expected time
limits and the optional arrival target use repeated backward passes with
different prices. Discrete policies can leave a gap between the best priced
feasible policy and the constrained optimum. The fuel budget checks the
maximum fuel across possible outcomes of a candidate policy.

The result stores trip statistics, scenario traces, and a compressed replay
bank of the selected edges and observations for the Monte Carlo draws.
The signal draw endpoint expands a saved draw into telemetry with the saved
vehicle and route inputs. It does not build the route graph again or optimize
a new policy.

### Speed penalties and transitions

The switch beside the speed chart applies to the whole route. When it is
off, the draft and saved route retain the speed values, and the solver omits
speed tracking, band penalties, and the speed-band finish minimum. The
optional arrival target is independent and stored as `time_goal_s`. It adds a
lateness penalty in every objective. Leaving it blank omits the penalty. Travel
time has no user-set hard cap.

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
side, tracking error, and the cost components for diagnostics and tuning.
Use published approaches, repeatable test routes, and feedback from actual use
to calibrate and review defaults. See [speed-penalty research](research.md#speed-penalty-calibration).

## Batch simulation

A fixed-route run evaluates the authored conditions and vehicle constraints.
The backend resolves the input snapshot, submits it to the route model, and
writes the selected plan and diagnostics to the result file.

The solver mesh preserves every authored route point. Between points it uses
expected route speed and a time scale chosen to fit an interval budget.
Acceleration and braking envelopes refine starts and stops. Shorter spacings
also cover grade and speed-band changes. If graph size requires a retry, the
solver first lowers the interval budget, then coarsens the speed lattice if
needed. The result records the applied budget, interval count and speed spacing.

The standing-start state carries a candidate slip RPM through clutch lock.
The graph includes crank spin-up, fuel at the slip and locked operating
points, clutch heat, and the rear traction and front-load constraints.
Timed open-clutch gear selection can span several spatial intervals.
The result saves separate phase samples for the speed, RPM and clutch charts.

## Optimization

An optimization request specifies the motorcycle and route, payload and
environment, initial state, applicable constraints, and one of three objectives.
Objective settings express trade-offs such as the arrival target or
the relative costs used for a balanced run. The optimizer selects the riding
strategy within those constraints.

The general problem is hybrid nonlinear optimal control. Continuous decisions
can include speed, throttle, RPM where independently controlled, clutch, and
braking. Gear and shift timing introduce discrete choices and events. Vehicle
physics constrains the feasible combinations.

| Objective | Formulation |
| --- | --- |
| Economy | Prioritize low fuel consumption |
| Performance | Minimize travel time subject to physical and applicable operational constraints |
| Balanced | Combine normalized costs for fuel, time, comfort, gear changes, and traffic-flow deviations as applicable |

Every objective also penalizes arriving later than the optional arrival target
and reports the time difference.

Include the speed cost in each objective so quicker or lower-fuel candidates
also account for sustained departures from the route's target pace. Evaluate
how the cost trades off against the arrival target. Retain the target
outcome as a separate result.

The route optimizer creates a layered graph over speed, gear, and clutch
state. Each edge encodes a feasible transition derived from the work–energy
equation, with time, fuel and cost coefficients. A solver-neutral path
problem carries the graph and resource constraints. The solver adapter
compiles it to a sparse SciPy shortest-path problem or a SCIP mixed-integer
problem. It returns ordered edge indices, status, objective and bound.
The optimizer maps those indices to MotoLab's interval plan, shifts and
telemetry. The worker writes the MotoLab result, and the UI reads that file
through the local API. Solver-native objects stay inside the adapter.

Optimality applies to the discretized model. Show feasible status and the
bound when the solver has a plan and an optimality gap. See
[the fixed-route model](simulation.md) for limits and benchmark results.

## Frontend and analysis

The landing page lists local projects and has a **New project** action.
Each project has a stable ID and a direct link. It has one editable draft
containing the route, vehicle settings, and simulation settings, plus a
history of runs. Each run has its own ID, status, and immutable copy of the
configuration used at submission.

Open a project on the **Results** tab. Put it first and give it distinct
visual emphasis next to Route, Vehicle, and Simulation. Select
the latest run by default, or open a specific run through its link. With no
runs, show the empty state and leave the draft active.

Keep project controls in the single top bar to leave the height to the
workspace. The project name replaces the MotoLab title and opens a searchable
project menu; the logo returns to the project list. On the right, a status dot
reads Saved, Saving, Not saved or Saved run, followed by the run selector and
**Run simulation**. On narrow screens the status keeps only its dot and the
run button reads **Run**.

The draft saves itself half a second after the last edit, and on leaving the
project. A draft the server rejects stays in the editor with the reason above
it, and leaving asks first. Vehicle profiles are shared by projects, so they
keep their own **Save changes**; finish that before running.

Use one project-wide selector for **Draft** and individual runs.
Sort runs newest first and search by run number, objective, date, or status.
Keep the selection while switching tabs. Route, Vehicle, and Simulation show
the snapshot when a saved run is selected. Browsing runs preserves the draft.

Every edit goes to the draft. Editing a saved run starts a new draft from its
snapshot and leaves the run untouched. **Run simulation** always runs what is
on screen, so on a saved run it repeats that run's settings. Both ask first
when they would replace a draft that differs from the newest run. If the run's
vehicle profile was changed or deleted since, its vehicle returns as a new
profile.

Results opens with travel time, fuel used and fuel economy. With traffic
lights it adds the average and the range that covers 8 in 10 trips.

Use the full available workspace. On wide screens, keep controls and result
summaries in narrower columns beside the charts. Give charts the remaining
width and let them grow with the available height. Stack controls and charts
on narrow screens and keep chart rows tall enough to read and edit.

| Area | Controls and data |
| --- | --- |
| Vehicle | Select or edit a profile by part. Each profile can include a free-text description and sources; a **Sources** link after the description opens them in a dialog. The drawing keeps its height and stays in view while the form scrolls. |
| Route | Set a manual distance or preview a road path, edit conditions, speed targets, road-condition sections and stop/signal events, toggle speed targets, set an optional arrival target, and transfer route JSON through the actions menu. |
| Simulation | Configure Trip, Driver, Road & weather, Traffic signals, and Solver settings. |
| Results | Show the saved plan, let the chart cursor locate it on the map, and export its route or result. |

### Route workspace

The map importer previews the OSRM road path after endpoint selection. Route
JSON and run snapshots carry distance-indexed map coordinates independently
of the environmental sampling. Hovering a route chart moves a marker along
that track. Results with a time axis first convert the hover time to distance
using the saved plan. Manual routes can omit the track.

A route without a track shows a large **Route from map** call to action in
the map card, and the manual editor stays fully usable. A route with a track
shows its map and a **Change from map** button. The picker then starts from the
track's first and last point and from the `stop_sign` events whose source reads
`stop N`, with their waits. Applying the result replaces the draft only after
confirmation.

The picker is a page of its own at `/projects/<id>/map`, not a dialog. The left
column holds the points, the weather switch and departure, and an **Advanced**
section for the minimum-speed share. Only that column
scrolls, and the import progress and actions stay pinned at its foot. The map
fills the rest. The page edits the draft, so it never redirects to the latest
run. Leaving with a built but unused route asks first, whether by **Back to
route**, browser navigation or closing the tab.

The route editor groups its charts into tabs that share the zoom, the cursor
and the sidebar map: **Speed** (speed targets), **Events** (traffic controls),
**Terrain** (altitude, curvature) and **Weather** (temperature, headwind, road
condition). Fewer charts per tab gives each more height for editing. **Add
point** offers only the open tab's measurements. Each field has a minimum step
that drags respect; road condition's step of one keeps it at dry or wet. While
the road condition override is on, its chart is disabled.

Every search-and-select menu uses one shared component that closes on Escape
or a click outside it.


- Stack graphs with a shared horizontal distance axis from zero to the route
  length. Give each graph its own vertical scale and units. Start with speed
  (dashed minimum and maximum, solid average), altitude, temperature, and
  headwind. At startup show constant defaults across the full length. A new
  project has no speed targets; its speed chart shows an empty 0–100 km/h scale.
  Explain the preferred band, cruising target, and arrival target beside
  the **Speed targets** chart title. Hide the speed chart, speed
  fields, and arrival-target input while the global targets setting is off, and keep the
  authored values in the route.
- Show one vertical dashed cursor at the same distance across every chart.
  Hide it when the pointer leaves the plots outside an active drag.
- Use **Add point** or click empty chart space to open all active
  measurements for one distance. Save the edited values and keep the
  other measurements on their existing curves. Speed fields start blank, and
  a blank field adds no point to that line. Click an existing marker
  to edit or delete its chart's values; a speed marker edits only its own
  line, and its **Advanced** section holds the switch that turns the target off
  before or after it. Escape closes the point editor and discards unapplied
  changes.
- Hold and drag an existing point to move it in both directions: along the
  route for its distance and up or down for its value. Hold Shift to move only
  in the direction the pointer travelled further. Each direction needs 4 px
  before it counts. Clamp the distance to the route and the value to its
  allowed range, and keep endpoint points at their distance while letting
  their value change. Left and right arrow keys nudge the
  selected point by the configured minimum distance step. Keep authored positions
  at their entered precision. Provide an explicit add or edit action for
  touch and keyboard users.
- When the total distance changes, redraw the shared axis. Keep interior
  samples at their entered distances and move the terminal endpoint with
  the total length. If shortening would discard custom samples, preserve
  the draft and ask the user to resolve the conflict.
- In Simulation → Solver, validate the distance range and interval budget.
  Persist the requested settings, applied mesh and exact route with the
  saved run. Configure the objective
  here, where the optimization settings are grouped. Offer field help
  for the simulation, route, and vehicle parameters.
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
| `status.json` | Queued, running, completed, infeasible, failed, or interrupted, with any diagnostic message. A running run also carries `progress` with the solver stage and its completed and total work; the terminal states clear it |
| `result.json` | Self-contained completed or infeasible result with authored and effective routes, resolved request, versions, feasibility, arrival-target outcome and speed-penalty diagnostics, solver status, and available plan, fuel, time, and sampled series |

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
request can be run again offline. Given equivalent inputs and model versions,
results should agree within stated tolerances.

## Local API

The loopback API serves the React application and accepts requests from its own
local origin only. A run's status file is the only thing the UI polls.

| Method and path | Purpose |
| --- | --- |
| `GET /api/projects`, `POST /api/projects` | List and create projects |
| `GET /api/projects/{project}`, `DELETE /api/projects/{project}` | Read a project with its draft and runs, or delete it |
| `PUT /api/projects/{project}/draft` | Replace the editable draft |
| `POST /api/projects/{project}/runs` | Submit a run (`202`) |
| `GET /api/projects/{project}/runs/{run}` | Status and request snapshot |
| `GET /api/projects/{project}/runs/{run}/result`, `/route` | Saved result and route files |
| `GET /api/projects/{project}/runs/{run}/signal-draw/{index}` | Expand one saved signal draw |
| `POST /api/projects/{project}/runs/{run}/vehicle` | Get the profile with a run's exact vehicle, restoring it when it has changed |
| `POST /api/routes/validate`, `/search`, `/preview` | Validate a route, search addresses, preview the road path |
| `POST /api/routes/imports`, `GET /api/routes/imports/{id}` | Start a route import job and poll its steps |
| `GET /api/vehicles`, `POST /api/vehicles`, `PUT /api/vehicles/{id}` | List and save vehicle profiles |
| `GET /api/settings/defaults` | Default simulation settings |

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

The [Chopper Road 150 telemetry study](research/chopper-road-150-calibration.md)
uses an offline forward replay with the production force and torque kernels.
It keeps fitted road load in a local comparison profile. Coastdowns measure
aggregate unloaded road losses, while engaged pulls constrain crank output
and loaded transmission efficiency together. Fitting those terms separately
requires independent observations.

| Validation layer | Required evidence |
| --- | --- |
| Configuration and contracts | Valid and invalid inputs, unit conversion, derived values and overrides, uneven route spacing, interpolation, boundaries, defaults, and missing-data handling |
| Physical behavior | Engine-off and zero throttle, stationary and moving behavior, flat acceleration, climbing and descending, headwind and tailwind, atmosphere, coupled RPM, clutch states, drag scaling, fuel integration, energy accounting, and limits |
| Numerical behavior | Analytical checks for simplified cases, grid sensitivity, discontinuity handling, determinism, and analytical physics checks |
| Workflow and persistence | Route round trips, canceled import and navigation protection, bounded workload, run-state transitions, restart behavior, and reading past results without recomputation |
| Optimization | Feasibility, correct objective values, baseline comparison, infeasible constraints, and selected-transition energy balance |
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
