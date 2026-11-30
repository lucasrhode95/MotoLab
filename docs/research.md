# Engineering references and model choices

These findings inform the simulation model. See the
[implemented model and benchmarks](simulation.md) for the
choices used by the engine and the remaining calibration gaps.

## Traffic signal references

| Reference | What fits MotoLab |
| --- | --- |
| [SUMO traffic lights](https://eclipse.dev/sumo/docs/Simulation/Traffic_Lights.html) | SUMO derives its generated amber durations from the incoming road speed and distinguishes drivers who can brake comfortably from those already too close. MotoLab uses that same separation and checks that continuing can clear the stop line before red. |
| [SUMO Green Light Optimal Speed Advisory](https://eclipse.dev/sumo/docs/Simulation/GLOSA.html) | SUMO slows toward a known upcoming green and can account for a detector's queue estimate. Use its reported arrival behavior as a comparison for MotoLab's countdown case. In colour-only mode the rider has only a distribution over switch times. |
| [Gaspard and Vladimirsky, Optimal Driving Under Traffic Signal Uncertainty](https://arxiv.org/abs/2201.04521) | Their backward optimal control branches when the driver learns the switch time and identifies a forbidden region where the vehicle can neither stop nor clear the light. The spatial graph uses the same ideas to price conditional observations and reject unsafe actions. |
| [Shafik, Eteifa and Rakha, Optimization of Vehicle Trajectories Considering Uncertainty in Actuated Traffic Signal Timings](https://arxiv.org/abs/2208.13709) | Their advisory optimizes a trajectory from a distribution of switch times. Recorded time-to-switch distributions would be a useful alternative to fixed-cycle residuals for actuated lights when local data is available. |

Useful validation cases are a visible countdown that allows coasting to
green, the same cycle with only colour visible, and approaches on both
sides of the comfortable braking boundary. Compare clock resolutions on
the same motion mesh before interpreting a small fuel difference. For
busy intersections the next modeling step is a queue clearance delay or
a measured switch-time distribution for a particular movement. Both need
local data. The current cycle policy assumes a clear road at the signal.

On the 200 m short-red fixture (12 s green, 3 s amber, 8 s red and 60 m
visibility), a 1 s clock gave an expected score of 1.5467 versus 1.6076
for the binary approximation on that fixture. Clock buckets of 0.5 s
and 0.25 s gave scores of 1.5506 and 1.5520. The expected fuel at those
three resolutions was 5.99, 5.61, and 5.94 mL. The combined score is
more stable than either of its components on this fixture, so use the
fuel and time results separately when comparing a small change.

| Reference | What MotoLab adopts |
| --- | --- |
| NLR FASTSim combines vehicle parameters with prescribed drive cycles and steps through them to compute achieved speed and energy flows. [FASTSim simulation documentation](https://natlabrockies.github.io/fastsim/simdrive/) | Reuse the idea of independent vehicle inputs and test scenarios. Use prescribed cycles as optional validation data for the physical parameters. |
| MathWorks documents a longitudinal motorcycle model with vertical and pitch dynamics, and mapped engine models with torque and fuel-flow tables. [Motorcycle body model](https://www.mathworks.com/help/autoblks/ref/motorcyclebodylongitudinalinplane.html) · [Mapped engine models](https://www.mathworks.com/help/autoblks/ug/internal-combustion-mapped-and-core-engine-models.html) | Begin with a longitudinal point-mass model and explicit drivetrain limits. Use a small, semi-empirical torque and fuel-flow map. Consider pitch and load transfer if validation shows they materially affect a target regime. |
| A 125 cc motorcycle study used steady engine-dynamometer fuel maps for a carbureted engine and checked transient consumption on a chassis dynamometer. [SAE 2012-32-0067](https://saemobilus.sae.org/papers/experimental-numerical-comparison-fuel-economy-125cc-motorcycles-carburetor-electronic-port-fuel-injection-based-different-drive-cycles-2012-32-0067) | Start with an explicitly estimated warm-engine map, including dedicated idle and overrun fuel-flow behavior. Use the study to guide validation. Its measurements are for a different motorcycle. Validate the Haojue separately and add cold-start modeling if the intended runs require it. |
| SUMO models limits per road segment and distinguishes the limit from how fast vehicles travel. [SUMO vehicle speed documentation](https://eclipse.dev/sumo/docs/Simulation/VehicleSpeed.html) | Keep segment bounds separate from average/reference speed. The importer estimates a band from routing speeds. |
| Dollar et al. use position discretization and work–energy equations for route-aware velocity planning. Their study minimizes wheel-input energy for a truck over slopes. [Automatica paper](https://doi.org/10.1016/j.automatica.2023.111483) | Use a bounded spatial planning grid, retaining grade and speed-condition breakpoints. Use the work–energy equation to build a graph of reachable speed, gear, and clutch states. |
| SciPy's ODE solver documents event detection and step-size limits, including when crossings can be missed. [SciPy integration documentation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html) | Keep the user-facing distance step separate from the time integrator. Verify convergence and resolve stops, shifts, and route boundaries explicitly before committing to integrator defaults. |

## Model validation against the literature

| Evidence | MotoLab choice |
| --- | --- |
| Willans-line models treat fuel energy as linear in brake work at constant speed, with an intercept from friction and pumping. [Phlips, FISITA 2014](https://go.fisita.com/store/papers/FISITA2014/F2014-CET-140) · [Wu and Ross, SAE 1999-01-0554](https://saemobilus.sae.org/content/1999-01-0554/) | The shared engine core burns fuel in proportion to gross indicated work with explicit friction and pumping terms, so idle fuel, engine braking and the light-load penalty follow from the same parameters. |
| SI friction mean effective pressure grows roughly quadratically with engine speed. [Patton, Nitschke and Heywood, SAE 890836](https://doi.org/10.4271/890836) | `fmep = a + b·krpm + c·krpm²`, with estimated coefficients for a small air-cooled single. |
| A carburetor keeps delivering fuel at closed throttle; overrun fuel cut-off needs added hardware. Many injection systems cut fuel on closed-throttle deceleration. [US 9243578](https://patents.google.com/patent/US9243578) | Separate fuel-system profiles. Carburetors burn the idle charge on overrun; injection cuts fuel above a configurable speed. |
| A 125 cc carburetor used 12–17% more fuel than port injection cold, with a smaller gap warm. [SAE 2012-32-0067](https://doi.org/10.4271/2012-32-0067) | Warm models only. The bundled carburetor runs about 8% richer at part load. |
| Upright riders measured about 0.50 m² drag area on a sport motorcycle in a full-scale wind tunnel. [Warwick study](https://wrap.warwick.ac.uk/180779/) | 0.605 m² for an unfaired chopper with an upright rider: 0.65 m² cut by 7% after a recorded clutch-in coast. On a 5.6% descent at about 65 km/h, speed held steady, implying 110–125 N total resistance against the 147 N the earlier values predicted. |
| Published flywheel inertia for 125 cc engines is about 0.007 kg·m². [Measured trials flywheel](https://sites.google.com/view/electricmotiontech-com/home/what-makes-a-good-trials-motor/flywheel-inertia) | 0.006 kg·m² crank inertia and 0.7 kg·m² for both wheels, as estimates. |
| Pulse and glide beats steady cruise below a critical speed for SI engines; above it, steady cruise is optimal. Discrete gears make the problem mixed-integer. [Whitehair et al.](https://arxiv.org/abs/2012.11435) · [Stepped-gear study](https://trid.trb.org/view/1376413) · [Pulse-mode operating point study](https://bvbvf1.bib-bvb.de/vufind/PrimoRecord/cdi_proquest_journals_2758089650) | The route graph keeps gears discrete and finds the same pattern, with gains falling to zero by 80 km/h. See the [strategy study](simulation.md#riding-strategy-study). |

Open validation needs, in order of influence on strategy results: idle fuel
flow (a burette test), fuel flow at two or three steady speeds in top gear,
a coastdown in neutral for drag area and rolling resistance, and closed
throttle coastdown in gear for engine braking.

## First built-in motorcycle

The Brazilian Haojue Chopper Road 150 owner's manual identifies a 149 cm³
single-cylinder engine, 8.3 kW maximum power, transmission ratios, and 128 kg
mass in running order. The manual defines the mass using filled operating
fluids and at least 90% tank fill. Record that reference basis before adjusting
for a user's fuel load. [Haojue owner's manual, specifications](https://haojuemotos.com.br/storage/manual-proprietario/MANUAL-DO-PROPRIETARIO-HAJOUE-CHOPPER-ROAD-150-v2.pdf)

Haojue's Brazilian catalog provides two engine-curve anchors: about 8.29 kW
at 8,000 RPM and 11.38 N·m at 6,000 RPM after SI conversion. It lists dry
mass and a different tank capacity from the owner's manual. Confirm the
model year and market before combining values, and preserve each source's
mass basis. [Haojue catalog](https://haojuemotos.com.br/storage/catalogos/CONHECA-A-CHOPPER-ROAD-150.pdf)

Use the documented final-drive ratio until sprocket counts are verified.
Treat the torque curve between anchors, drag area, effective rolling radius,
and fuel map as estimates where measurement evidence is missing. A published
fuel-consumption figure needs its test conditions before it can serve as a
calibration target.

## Research before implementation

For each proposed change, record the source, operating assumptions, expected
effect, and a test that could reject the choice. Start with flat-road
acceleration, steady-speed gradients, and an energy-balance check. Compare
multiple discretizations on a hilly route with a speed-bound change. Test
launch and stop transitions, then compare plans on equivalent distance and
endpoint conditions. Document runtime and sensitivity before changing the
default step.

The graph formulation uses SciPy's compiled shortest-path solver for the
additive problem. For coupled cases, the same edges become binary flow
variables in SCIP through OR-Tools. Both run locally. IBM's CPLEX Community
Edition caps problems at 1,000 variables and constraints, below the size of
the default route graph. [SciPy shortest path](https://docs.scipy.org/doc/scipy/reference/generated/scipy.sparse.csgraph.dijkstra.html)
· [OR-Tools integer optimization](https://developers.google.com/optimization/mip/mip_example)
· [IBM CPLEX editions](https://www.ibm.com/products/ilog-cplex-optimization-studio/pricing).

## Speed-penalty calibration

Hamednia et al. model soft speed limits for eco-driving with sharp objective
penalties. MathWorks documents scaling and separate softening settings for
lower and upper output limits in nonlinear model predictive control. Use
these as starting points for MotoLab benchmarks. The vehicle model, route,
units, and optimization objective determine meaningful weights for MotoLab.
[Eco-driving study](https://research.chalmers.se/en/publication/527007) ·
[MathWorks constraint formulation](https://www.mathworks.com/help/mpc/ug/specify-constraints-for-nonlinear-mpc.html).

Compare linear and quadratic penalties on a flat route with a feasible
steady average speed, a launch from rest, a climb where acceleration is
limited, and an abrupt reduction in the preferred maximum. Sweep one weight
at a time, then compare combinations across Economy, Performance, and
Balanced. Record the fuel and time trade-off, square or absolute speed
deviation as appropriate, how long and how far the plan strays from the
band, and speed at the rolling finish. Compare against deliberately slow and
fast baselines and check that a physically reasonable transient remains
feasible.

Review saved plans with the user to identify which deviations feel too slow,
too fast, or acceptable for the modeled scenario. Turn those cases into
repeatable fixtures and revisit the presets with those fixtures. Choose
defaults after the benchmark and feedback rounds.

## Fuel blend research

In November 2026, Brazil's regular and regular additized gasoline used
E32 by volume under a temporary rule. Premium gasoline stayed at E25.
Treat these as dated reference blends. Verify the fuel used in historical
Haojue tests separately from the retail blend in a new simulation.
[ANP blend announcement](https://www.gov.br/anp/pt-br/canais_atendimento/imprensa/noticias-comunicados/e32-gasolina-com-32-de-etanol-passa-a-valer-temporariamente-a-partir-de-amanha-1-8) ·
[November 2026 MME confirmation](https://www.gov.br/mme/pt-br/assuntos/noticias/novembro-26/mme-reforca-que-nao-ha-risco-de-desabastecimento-de-etanol-anidro-durante-a-entressafra/).

Ethanol has less energy per liter than gasoline. A blend also changes
stoichiometric air–fuel ratio, and the carburetor's response affects how
the engine actually runs. A 125 cc motorcycle study varied the blend and
carburetor nozzles to examine this relationship. Use such data to guide
modeling while validating the applicable range for the Haojue.
[U.S. DOE fuel properties](https://afdc.energy.gov/files/u/publication/ethanol_handbook.pdf) ·
[Carbureted motorcycle blend study](https://saemobilus.sae.org/papers/a-study-carbureted-motorcycle-exhaust-emissions-using-gasoline-ethanol-blended-fuels-2008-32-0021).

Octane measures knock resistance. The effect on actual torque or economy
depends on the engine and its tuning. Keep the reported finished-fuel
rating and scale, such as RON, separate from density and energy content.
[U.S. EIA octane explanation](https://www.eia.gov/energyexplained/gasoline/octane-in-depth.php).

## Full-throttle torque estimation

Use the catalog power and torque peaks as crankshaft anchors, then evaluate
extra samples when available. Test a bounded linear estimate first. Compare
it with a shape-preserving interpolant if held-out measurements justify the
additional complexity. A shape-preserving fit in torque still needs a check
of the derived power curve across the operating range.
[SciPy shape-preserving interpolation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.interpolate.PchipInterpolator.html).

## Projects and results interface

Autodesk Fusion separates Setup and Results and shows status for each submitted
study. SimScale groups post-processing under individual runs. Simulink's
Simulation Data Inspector organizes signals by run and opens the latest run
after simulation. MotoLab uses a prominent Results tab and one run selector for
the whole project, with a separate editable draft and direct links to runs.
[Fusion results](https://help.autodesk.com/cloudhelp/ENU/Fusion-Simulate/files/SIM-ACCESS-RESULTS-TASK.htm) ·
[SimScale post-processing](https://www.simscale.com/docs/post-processing/) ·
[Simulink run inspection](https://www.mathworks.com/help/simulink/ug/visual-inspection-of-signal-data.html).
