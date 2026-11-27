# Engineering references and model choices

These findings inform the first static-route release. Revisit each choice
against a test or benchmark before increasing model complexity.

| Reference | What MotoSim adopts |
| --- | --- |
| NLR FASTSim combines vehicle parameters with prescribed drive cycles and steps through them to compute achieved speed and energy flows. [FASTSim simulation documentation](https://natlabrockies.github.io/fastsim/simdrive/) | Reuse the idea of independent vehicle inputs and test scenarios. Build a forward simulator so a speed and gear plan can be computed as an output. Use prescribed cycles as optional validation fixtures. |
| MathWorks documents a longitudinal motorcycle model with vertical and pitch dynamics, and mapped engine models with torque and fuel-flow tables. [Motorcycle body model](https://www.mathworks.com/help/autoblks/ref/motorcyclebodylongitudinalinplane.html) · [Mapped engine models](https://www.mathworks.com/help/autoblks/ug/internal-combustion-mapped-and-core-engine-models.html) | Begin with a longitudinal point-mass model and explicit drivetrain limits. Use a small, semi-empirical torque and fuel-flow map. Consider pitch and load transfer if validation shows they materially affect a target regime. |
| A 125 cc motorcycle study used steady engine-dynamometer fuel maps for a carbureted engine and checked transient consumption on a chassis dynamometer. [SAE 2012-32-0067](https://saemobilus.sae.org/papers/experimental-numerical-comparison-fuel-economy-125cc-motorcycles-carburetor-electronic-port-fuel-injection-based-different-drive-cycles-2012-32-0067) | Start with an explicitly estimated warm-engine map, including dedicated idle and overrun fuel-flow behavior. Use the study to guide validation. Its measurements are for a different motorcycle. Validate the Haojue separately and add cold-start modeling if the intended runs require it. |
| SUMO models limits per road segment and distinguishes the limit from how fast vehicles travel. [SUMO vehicle speed documentation](https://eclipse.dev/sumo/docs/Simulation/VehicleSpeed.html) | Keep segment bounds separate from average/reference speed. Use explicit synthetic assumptions and keep traffic interaction outside the first release. |
| Dollar et al. use position discretization and work–energy equations for route-aware velocity planning. Their study minimizes wheel-input energy for a truck over slopes. [Automatica paper](https://doi.org/10.1016/j.automatica.2023.111483) | Use a bounded spatial planning grid, retaining grade and speed-condition breakpoints. Start with a small candidate search and verify each selected plan with time-domain forward simulation. Compare richer spatial methods when the benchmark demonstrates a need. |
| SciPy's ODE solver documents event detection and step-size limits, including when crossings can be missed. [SciPy integration documentation](https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html) | Keep the user-facing distance step separate from the time integrator. Verify convergence and resolve stops, shifts, and route boundaries explicitly before committing to integrator defaults. |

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
launch and stop behavior in time, then compare candidate plans on equivalent
distance and endpoint conditions. Document runtime and sensitivity before
changing the default step or adopting dynamic programming.

Start with a deterministic candidate search and use SciPy when its
integration or interpolation tools help. IBM's CPLEX Community Edition is
free and limits models to 1,000 variables and 1,000 constraints. Evaluate
it only after a benchmark calls for a compatible optimization formulation.
[SciPy integration](https://docs.scipy.org/doc/scipy/reference/generated/scipy.integrate.solve_ivp.html) ·
[IBM CPLEX editions](https://www.ibm.com/products/ilog-cplex-optimization-studio/pricing).

## Speed-penalty calibration

Hamednia et al. model soft speed limits for eco-driving with sharp objective
penalties. MathWorks documents scaling and separate softening settings for
lower and upper output limits in nonlinear model predictive control. Use
these as starting points for MotoSim benchmarks. The vehicle model, route,
units, and optimization objective determine meaningful weights for MotoSim.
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
after simulation. MotoSim uses a prominent Results tab and one run selector for
the whole project, with a separate editable draft and direct links to runs.
[Fusion results](https://help.autodesk.com/cloudhelp/ENU/Fusion-Simulate/files/SIM-ACCESS-RESULTS-TASK.htm) ·
[SimScale post-processing](https://www.simscale.com/docs/post-processing/) ·
[Simulink run inspection](https://www.mathworks.com/help/simulink/ug/visual-inspection-of-signal-data.html).
