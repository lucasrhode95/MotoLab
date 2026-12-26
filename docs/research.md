# Sources behind the models

Each choice in the simulation, where it comes from, and how far the source supports
it. [How the simulation works](simulation.md) explains the result.

## Engine

| Choice | Source | Limits |
| --- | --- | --- |
| Fuel grows in a straight line with engine work, on top of a fixed cost for friction and pumping | Willans line: [Phlips, FISITA 2014](https://go.fisita.com/store/papers/FISITA2014/F2014-CET-140), [Wu and Ross, SAE 1999-01-0554](https://saemobilus.sae.org/content/1999-01-0554/) | Warm engines |
| Friction grows with the square of engine speed | [Patton, Nitschke and Heywood, SAE 890836](https://doi.org/10.4271/890836) | Coefficients are estimates for each vehicle |
| The shape of the full-throttle torque curve | [EPA tests, SAE 2015-01-1140](https://doi.org/10.4271/2015-01-1140) | One modern car engine, within 10% |
| A carburettor keeps feeding a closed throttle, and injection can cut the fuel | [US patent 9243578](https://patents.google.com/patent/US9243578) | |
| A carburettor burns more than injection | [SAE 2012-32-0067](https://doi.org/10.4271/2012-32-0067): 12 to 17% more on a cold 125 cc engine, less when warm | The model uses 8% in normal driving |
| A cold engine burns more over the first 12.7 km | [EMEP/EEA guidebook, October 2021](https://unfccc.int/sites/default/files/resource/Manuel%20Copert%205.pdf), tables 3-38 and 3-39 | Averages of petrol cars, from −10 to 30 °C. No motorcycles |
| Crank inertia of a 150 cc engine | [Measured flywheels](https://sites.google.com/view/electricmotiontech-com/home/what-makes-a-good-trials-motor/flywheel-inertia), about 0.007 kg·m² | A similar engine, not the same |

## Automatic gearbox

| Choice | Source | Limits |
| --- | --- | --- |
| Torque converter curves, shift map, gearbox drag | [EPA tests, SAE 2015-01-1140](https://doi.org/10.4271/2015-01-1140), a GM 6T40 | Scaled to the HB20. Hyundai publishes neither curves nor torque limits |
| HB20 power, torque and sprint | [Hyundai HB20 catalogue](https://www.hyundai.com.br/content/dam/hmb/cat%C3%A1logos/HB20_2019.pdf) | |
| HB20 automatic gear ratios | [Autoo listing](https://www.autoo.com.br/hyundai/hb20/2020/launch-edition-16-16v-flex-automatico-4p/) | A 2020 car with the same gearbox type |

## Vehicles

- **Chopper Road 150:** [owner's manual](https://haojuemotos.com.br/storage/manual-proprietario/MANUAL-DO-PROPRIETARIO-HAOJUE-CHOPPER-ROAD-150.pdf)
  and [catalogue](https://haojuemotos.com.br/storage/catalogos/CONHECA-A-CHOPPER-ROAD-150.pdf).
  They disagree on tank size. Air drag comes from a recorded coast.
  [Full study](research/chopper-road-150-calibration.md).
- **Fusca 1600:** [specification sheet](http://carburadosecia.blogspot.com/2014/03/ficha-tecnica-vw-fusca-1600_3.html)
  and [engine list](https://fuscaclubedejundiai.webnode.com.br/news/motores-volkswagen-fusca/),
  both from enthusiasts.
- **Air drag of an upright rider:** [Warwick wind-tunnel study](https://wrap.warwick.ac.uk/180779/),
  about 0.50 m² on a sport motorcycle.

Each vehicle file lists its own sources and says which values are guesses.

## Driving strategy

- **Cutting the road, not the clock, into pieces:** [Dollar and others](https://doi.org/10.1016/j.automatica.2023.111483)
  do the same for trucks on hills. Hills, limits and lights belong to places, so the
  pieces line up with them.
- **Pulse and glide:** [Whitehair and others](https://arxiv.org/abs/2012.11435) and
  [optimal cruising with gears](https://trid.trb.org/view/1376413) find the same pattern
  and the same loss of advantage at higher speed.
- **Speed limits as strong preferences:** [Hamednia and others](https://research.chalmers.se/en/publication/527007).
  The weights here are our own.

## Usual speeds

- **Road path and speeds:** [OSRM's car profile](https://github.com/Project-OSRM/osrm-backend/blob/master/profiles/car.lua)
  drives at 80% of a mapped limit.
- **What drivers do:** times shown by [Google Maps](https://www.google.com/maps/dir/Curitiba,+PR/Foz+do+Igua%C3%A7u,+PR/)
  for ten trips. [How they compare](simulation.md#the-usual-speed). They are estimates
  too, and change with the day.

## Traffic lights

- **Planning with an unknown switch time:** [Gaspard and Vladimirsky](https://arxiv.org/abs/2201.04521).
  They also describe the zone where a driver can neither stop nor clear the light. The
  plan may not enter it.
- **Learning from recorded timings:** [Shafik, Eteifa and Rakha](https://arxiv.org/abs/2208.13709).
  Useful if local data ever becomes available.
- **Amber times:** [Brazilian signalling manual](https://www.gov.br/transportes/pt-br/assuntos/transito/arquivos-senatran/docs/Sinalizacao_semaforicavol_V_alterado.pdf/%40%40display-file/file),
  section 6.7, and [SUMO](https://eclipse.dev/sumo/docs/Simulation/Traffic_Lights.html).

## Fuel in Brazil

- **Ethanol share:** regular gasoline was 32% ethanol in November 2026, under a
  temporary rule, and premium 25%. [ANP](https://www.gov.br/anp/pt-br/canais_atendimento/imprensa/noticias-comunicados/e32-gasolina-com-32-de-etanol-passa-a-valer-temporariamente-a-partir-de-amanha-1-8),
  [MME](https://www.gov.br/mme/pt-br/assuntos/noticias/novembro-26/mme-reforca-que-nao-ha-risco-de-desabastecimento-de-etanol-anidro-durante-a-entressafra/).
- **The bundled vehicles assume 30%.** Two points more ethanol means less than 1%
  less energy per litre.
- **Ethanol has less energy per litre** than gasoline and needs less air:
  [US Department of Energy handbook](https://afdc.energy.gov/files/u/publication/ethanol_handbook.pdf).
  How a carburettor copes with that depends on its jets:
  [SAE 2008-32-0021](https://saemobilus.sae.org/papers/a-study-carbureted-motorcycle-exhaust-emissions-using-gasoline-ethanol-blended-fuels-2008-32-0021).
- **Octane is not energy.** It measures resistance to knocking, which the model does
  not cover: [EIA](https://www.eia.gov/energyexplained/gasoline/octane-in-depth.php).

## Search

- **Cheapest path:** one pass over the moves in road order. No move goes backwards, so
  a general shortest-path search is not needed.
- **Faster ways to search:** what was tried, kept and left out.
  [Full study](research/faster-planning.md).
- **With a limit on time or fuel:** [SCIP through OR-Tools](https://developers.google.com/optimization/mip/mip_example),
  on small problems only.
