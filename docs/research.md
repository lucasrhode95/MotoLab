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

The available specifications support an initial vehicle profile. Source peak
torque and its RPM, power RPM, sprocket data or documented final-drive ratio,
and fuel-flow evidence before populating the model. Label drag area, effective
rolling radius, and fuel-map assumptions as estimates wherever measurement
evidence is missing. A published fuel-consumption figure needs its test
conditions before it can serve as a calibration target.

## Research before implementation

For each proposed change, record the source, operating assumptions, expected
effect, and a test that could reject the choice. Start with flat-road
acceleration, steady-speed gradients, and an energy-balance check. Compare
multiple discretizations on a hilly route with a speed-bound change. Test
launch and stop behavior in time, then compare candidate plans on equivalent
distance and endpoint conditions. Document runtime and sensitivity before
changing the default step or adopting dynamic programming.
