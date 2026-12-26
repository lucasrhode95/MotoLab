# What is next

Ordered by how much each item would improve the answers.

## Closer to reality

- **Cold start.** The model is always warm. That is the main reason city
  consumption comes out low, 8% to 16% in the European test.
- **Realistic highway speeds.** The map service assumes 80% of the speed limit, so long
  trips take 15 to 25% longer than published times. A share nearer the limit would match them better.
- **Measured fuel use for the bundled vehicles.** Fill-to-fill averages, or fuel flow
  at two or three steady speeds, would settle engine efficiency and friction. Those
  are the largest unknowns.
- **Torque limits of automatics.** Real gearboxes hold the engine back in first gear
  and while shifting. Without them, 0 to 100 km/h is 16% too quick.
- **Other traffic.** Speeds come from typical road speeds, not from queues.
- **Give-way signs.** They are imported and have no effect yet.
- **Banked curves and leaning,** if a trip ever needs them.

## Faster and lighter

- **Heights without a daily limit.** Open-Meteo allows about three 300 km routes a
  day and takes minutes. Terrain tiles would take seconds and have no quota, at the
  cost of another data source.
- **City routes with many lights.** Lights close together are the slowest thing to
  plan.

## Easier to use

- **Compare two runs** side by side, on the same charts.
- **A shorter setup** for a first run.
- **Fuel stops** as part of the plan on long trips. Today the result only says that
  one is needed.
- **Torque and power curves** in the vehicle form, showing which points are measured.
- **Fuel or time trade-off:** one chart with how much fuel each saved minute costs.

## Calibration

- **Road tests at home:** a coast in neutral gives drag and rolling resistance, and a
  coast in gear gives engine braking. The
  [Chopper Road 150 study](research/chopper-road-150-calibration.md) shows what a phone
  can and cannot measure.
- **Penalty weights** for speed, braking and cornering are judgement calls. Plans that
  feel wrong on a road you know are the best evidence to tune them.
- **Fuel blends:** ethanol share changes both energy and mixture. See
  [fuel in Brazil](research.md#fuel-in-brazil).
