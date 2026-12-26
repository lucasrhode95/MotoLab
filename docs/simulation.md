# How the simulation works

Motor Lab answers one question: **what is the best way to ride or drive this
road?** You give it a road, a vehicle and a goal. It returns a plan: the speed,
gear, throttle and brakes along the whole road, with the time and fuel they take.

- [In short](#in-short)
- [What it leaves out](#what-it-leaves-out)
- [How good are the numbers?](#how-good-are-the-numbers)
- [The road](#the-road)
- [The engine](#the-engine)
- [The gearbox](#the-gearbox)
- [What "best" means](#what-best-means)
- [Traffic lights and stops](#traffic-lights-and-stops)
- [How the best plan is found](#how-the-best-plan-is-found)
- [Coasting on purpose](#coasting-on-purpose)

## In short

1. **Cut the road into short pieces**, from 1 m near a stop to 100 m on open road.
2. **List the choices at every cut:** each speed, in steps of 1.8 km/h, in each gear.
3. **Price every move** from one choice to the next. Physics says whether it is
   possible, how long it takes and how much fuel it burns.
4. **Find the cheapest chain of moves** from start to finish.
5. **Repeat with finer speeds** near that plan, down to 0.2 km/h.

The plan comes straight from the moves that were priced. Nothing is smoothed or
adjusted afterwards, and every plan must pass an energy check: the work of the
engine equals the losses plus the change in speed and height.

## What it leaves out

Read results as the best case for a skilled driver on an empty road.

- **No other traffic.** Only the [usual speed](#the-usual-speed) of the road counts, not
  today's jam.
- **A warm engine,** unless you turn on the [cold start](#cold-start).
- **No extras.** No air conditioning, no roof rack, no soft tyres.
- **Straight-line physics.** Curves limit speed and grip. Leaning is not simulated.
- **No give-way behaviour.** Give-way signs are shown and have no effect.
- **Constant weight.** Burned fuel does not make the vehicle lighter.

## How good are the numbers?

### Cars against official figures

Nothing was tuned to make these match. One constant of the engine model was
fitted, to a different engine. `tests/test_official_figures.py` repeats the
comparison on every test run.

| Car | Figure | Official | Model | Difference |
| --- | --- | ---: | ---: | ---: |
| HB20 1.6 manual | 0 to 100 km/h | 9.7 s | 10.3 s | +6% |
| HB20 1.6 manual | Top speed | 185 km/h | 204 km/h | +10% |
| Solaris 1.6 manual | European test, city | 8.0 L/100 km | 8.1 L/100 km | +1% |
| Solaris 1.6 manual | European test, road | 4.8 L/100 km | 5.6 L/100 km | +17% |
| Solaris 1.6 manual | European test, overall | 6.0 L/100 km | 6.5 L/100 km | +9% |
| HB20 1.6 automatic | 0 to 100 km/h | 11.0 s | 9.2 s | −16% |
| HB20 1.6 automatic | Top speed | 186 km/h | 201 km/h | +8% |
| Solaris 1.6 automatic | European test, city | 8.9 L/100 km | 8.2 L/100 km | −8% |
| Solaris 1.6 automatic | European test, road | 5.3 L/100 km | 5.5 L/100 km | +4% |
| Solaris 1.6 automatic | European test, overall | 6.6 L/100 km | 6.5 L/100 km | −2% |
| Fusca 1600 | 0 to 100 km/h | 18.3 s | 18.6 s | +2% |
| Fusca 1600 | Top speed | 138 km/h | 135 km/h | −2% |

- **Why the Solaris?** It has the HB20's engine and type of gearbox. Its European
  test is defined by straight lines, so it can be repeated exactly. The Brazilian
  test cannot.
- **The European test starts cold,** and so does the model here. With a warm engine
  its city figures would be 7% too low for the manual and 16% for the automatic.
- **The automatic sprints too well.** A real gearbox limits the engine in first
  gear and during shifts. Hyundai does not publish those limits.
- **The Fusca's fuel use is not confirmed.** The model gives about 11 km/L at a
  steady 100 km/h. Magazines of the 1970s measured 9.8 km/L on the road and 6 to
  7 km/L in the city.
- **The motorcycle's fuel use is not confirmed** either. Its engine power was
  checked on the road: see the [Chopper Road 150 study](research/chopper-road-150-calibration.md).

### Real trips from Curitiba

Roads, speed limits and lights come from OpenStreetMap, elevation and weather from
Open-Meteo. The goal is **Balanced** and the engine starts warm.

| Trip | Vehicle | Distance | Lights | Time | Average | Fuel | Economy |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Santa Felicidade to Batel | HB20 automatic | 7.9 km | 13 | 15 min | 32 km/h | 0.43 L | 18.6 km/L |
| Rodoferroviária to Barigui | HB20 automatic | 8.5 km | 37 | 22 min | 23 km/h | 0.61 L | 14.0 km/L |
| Politécnico to Ópera de Arame | HB20 automatic | 11.0 km | 23 | 20 min | 32 km/h | 0.71 L | 15.4 km/L |
| Praça Tiradentes to the airport | HB20 automatic | 17.7 km | 36 | 29 min | 36 km/h | 0.97 L | 18.3 km/L |
| Praça Tiradentes to the airport | Chopper Road 150 | 17.7 km | 36 | 30 min | 36 km/h | 0.43 L | 41.0 km/L |
| Florianópolis | HB20 automatic | 302 km | 43 | 4 h 23 min | 69 km/h | 12.4 L | 24.3 km/L |
| Florianópolis | Chopper Road 150 | 302 km | 43 | 4 h 30 min | 67 km/h | 8.5 L | 35.6 km/L |
| São Paulo | HB20 automatic | 401 km | 63 | 5 h 55 min | 68 km/h | 18.2 L | 22.0 km/L |
| Foz do Iguaçu | HB20 automatic | 636 km | 24 | 9 h 15 min | 69 km/h | 27.9 L | 22.8 km/L |

- **Do the times make sense?** Google Maps expects about 9 h 10 min to Foz, 5 h 50 min
  to São Paulo and 4 h 20 min to Florianópolis on a Tuesday at 10:00. See
  [the usual speed](#the-usual-speed).
- **Why so economical?** The plan coasts to every red light it can see, never meets
  traffic and starts warm. Brazil's official figures for the automatic HB20 are
  9.9 km/L in the city and 12.5 km/L on the road.
- **Use the comparison, not the absolute number.** Two plans or two vehicles on
  the same road share the same optimism.

### What the guesses are worth

Some values are guesses, because no maker publishes them. This is how steady-speed
economy moves if each guess is wrong in the bad direction:

| If this is worse than assumed | Chopper Road 150 at 60 km/h | HB20 manual at 90 km/h |
| --- | ---: | ---: |
| As bundled | 39.1 km/L | 20.2 km/L |
| Rolling resistance, 25% more | −4% | −5% |
| Air drag, 10% more | −4% | −4% |
| Gearbox losses, 50% more | −3% | −1% |
| Engine efficiency, 8% less | −8% | −8% |
| Engine friction, 25% more | −6% | −4% |
| Alternator and lights, 50% more | −1% | −1% |
| **All of them at once** | **−23%** | **−21%** |

The engine matters most, and it is the hardest part to measure at home.

### What the calculation is worth

The answer should not depend on how the calculation starts:

| Vehicle | First speed step | Score | Time | Fuel |
| --- | ---: | ---: | ---: | ---: |
| Chopper Road 150 | 1.8 km/h | 1.1719 | 211.3 s | 129.0 mL |
| Chopper Road 150 | 3.6 km/h | 1.1719 | 211.0 s | 129.1 mL |
| Chopper Road 150 | 7.2 km/h | 1.1719 | 211.3 s | 129.0 mL |
| HB20 manual | 1.8 km/h | 1.4165 | 201.3 s | 185.6 mL |
| HB20 manual | 3.6 km/h | 1.4165 | 201.3 s | 185.6 mL |
| HB20 manual | 7.2 km/h | 1.4171 | 205.1 s | 184.3 mL |

Long routes are planned in stretches. That should not change the answer either:

| Vehicle | Planned | Score | Time | Fuel |
| --- | --- | ---: | ---: | ---: |
| Chopper Road 150 | Whole | 1.0223 | 1,013.1 s | 623 mL |
| Chopper Road 150 | In stretches | 1.0222 | 1,014.1 s | 623 mL |
| HB20 manual | Whole | 1.1490 | 975.1 s | 774 mL |
| HB20 manual | In stretches | 1.1478 | 976.0 s | 771 mL |

## The road

Four forces act on the vehicle. The engine or the brakes make up the difference.

| Force | Depends on |
| --- | --- |
| Air drag | Size and shape, air density, and the square of speed plus headwind |
| Rolling resistance | Weight and tyres |
| Slope | Weight and grade |
| Inertia | Weight and spinning wheels, plus the engine's crank in gear |

- **Air gets thinner** with height and heat. That cuts both drag and engine power.
  Curitiba, at 930 m, has about 10% less air than the coast.
- **Grip limits everything.** Drive, brakes and curves share the same tyre grip. On
  a wet road there is 20% less of it, recovering as the road dries.
- **Weight moves back** when accelerating. That helps a rear-wheel-drive car or a
  motorcycle and hurts a front-wheel-drive car. A motorcycle may not lift its
  front wheel.

Within a piece of road, acceleration is constant and forces use the middle speed.
Air pressure follows the
[standard atmosphere](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/earth-atmosphere-equation-metric/).

### The usual speed

The plan follows the average speed of each road. On a route from the map, that is
**85% of the speed limit**. Change it under **Advanced** when building the route:

| Share of the limit | Fits |
| --- | --- |
| 90% | An empty road |
| 85% | A good day |
| 80% | A busy day |

- **Where it comes from:** the driving times Google Maps showed in December 2026 for
  ten trips of 90 to 640 km. Its shortest times match about 88% of the limit. Its
  typical times on a Tuesday at 10:00 match 73%, or 78% on the three longest trips.
- **Why 85% then?** Google's times include lights, hills and speeding up. The plan adds
  those on top of the usual speed, about 6% to 10% on long trips.
- **Kind of road matters less than traffic.** Divided and undivided highways came out
  about the same, so one number serves both.
- **City streets are slower in real life.** Queues are not simulated. Google expects
  20 to 35 minutes for the city trips above, against 15 to 29.
- **Roads without a mapped limit** keep an estimate by type of road, whatever you choose.

## The vehicle

Every figure below belongs to the vehicle, and you can change it in **Vehicle**.

- **What makers publish** you type in: displacement, power, ratios, mass.
- **What they rarely publish** has a starting value under **Figures makers rarely
  publish**. It comes from tests of another engine or gearbox. The help of each field
  says which. The [list of sources](research.md) says how far to trust it.
- **Sizes** have no default, such as the wheelbase or the weight of the flywheel. A
  figure from another vehicle would be wrong without anyone noticing. A new profile
  starts from a small motorcycle or car to edit.

## The engine

One model serves every four-stroke engine. It needs only what a catalogue lists.

**Power.** Two catalogue points, peak torque and peak power, define the
full-throttle curve. Between idle and peak power it is a parabola with its top at
peak torque, and never below a line from 60% of that torque at idle. An engine
[measured by the EPA](https://doi.org/10.4271/2015-01-1140) follows this shape
within 10%. You can change the 60%, and how far torque and power fall at the maximum
RPM. Real measurements replace the estimate where they exist.

**Fuel.** Burning fuel pushes the pistons. Friction, pumping air past the
throttle and the alternator take their share first. The rest reaches the gearbox:

```text
fuel burned × efficiency = work at the crankshaft + friction + pumping + alternator
```

- **Light throttle is wasteful** because those shares stay almost the same while
  the useful work shrinks. This one fact explains most eco-driving advice.
- **Efficiency** follows from the compression ratio `r` and the volume of one
  cylinder `V`. Small cylinders lose more heat to their walls:
  `(1 − r^−0.27) · (1 − w · (0.5 L / V)^⅓)`. The wall loss `w` starts at 17%. It gives 34% for the motorcycle,
  40% for the HB20 and 34% for the Fusca.
- **Friction** grows with engine speed, as measured by
  [Patton, Nitschke and Heywood](https://doi.org/10.4271/890836).

### Cold start

Turn on **Cold engine at the start** in **Simulation → Trip** to add the fuel an engine
burns while it warms up. It is off by default.

| Trip at 20 °C | Extra fuel |
| --- | ---: |
| 2 km | 12% |
| 5 km | 11% |
| 10 km | 8% |
| 20 km | 4% |
| 50 km | 2% |
| 300 km | 0.3% |

- **It fades with distance.** The engine burns 13% more when you set off and nothing
  extra after 12.7 km.
- **Colder air costs more:** 17% on a 5 km trip at 10 °C, and 24% at 0 °C.
- **The numbers are averages of European petrol cars,** from the
  [EMEP/EEA guidebook](https://unfccc.int/sites/default/files/resource/Manuel%20Copert%205.pdf),
  tables 3-38 and 3-39. For a motorcycle they are a guess. Three figures of the engine
  set them: the extra fuel at 0 °C, the temperature that needs no extra, and the
  distance to warm up.
- **Only fuel changes.** A cold engine keeps its power, and a cold gearbox its losses.

### Carburettor or injection

They share the engine and differ in how they meter fuel:

| | Carburettor | Injection |
| --- | --- | --- |
| Mixture in normal driving | 8% extra fuel | Exact |
| Full throttle | 15% extra fuel | 10% extra fuel |
| Thin air | Gets richer | Corrects itself |
| Throttle closed, in gear | Keeps burning the idle amount | Cuts the fuel |
| Opening the throttle | Slow, wastes 20% extra for a moment | Quick, wastes 5% |

So a carburetted engine coasts best with the clutch in, and an injected one often
coasts best in gear, for free.

<details>
<summary>Equations</summary>

```text
bmep  = x · imep_full − fmep − pmep · (1 − x)
fmep  = a + b · krpm + c · krpm² + accessories
fuel  = x · imep_full · V_d · rpm / 120 / (efficiency · heating value) · mixture
```

`x` is the share of a full air charge. `bmep`, `imep` and `fmep` are the useful,
total and friction pressures on the piston. `V_d` is the engine's displacement.
Only the burning part scales with air density. The optimizer uses three calls:
`EngineModel.limits`, `operate` and `idle_fuel`.
</details>

## The gearbox

Losses come in two parts: a share of the torque (gears, chain) and a fixed drag
(oil, bearings). The fixed part matters most in gentle driving.

### Manual

- **Shifting takes time.** Closing the throttle, changing gear and closing the
  clutch take about half a second. The vehicle rolls meanwhile.
- **Starting off** slips the clutch at a chosen engine speed until the wheels
  catch up. The plan picks that speed.
- **The clutch can stay open** to coast, with the engine idling.
- **Closing the clutch costs energy,** because the engine must be brought back up
  to speed.

### Automatic

The driver has only the accelerator and the brake. The car picks the gear.

- **Torque converter.** It replaces the clutch. The engine spins faster than the
  gearbox and gains torque in exchange, up to 1.9 times when moving off. The rest
  becomes heat.
- **Lock-up.** From second gear and 1,200 RPM up on the HB20, the converter locks and wastes
  nothing. A closed throttle can then cut the fuel.
- **Shift map.** A light foot shifts the HB20 up near 1,650 RPM. A heavy foot holds each
  gear longer.
- **Kickdown.** If the gear is too weak, the gearbox drops to a stronger one.
- **Waiting in Drive** burns more than waiting in neutral, because the engine
  pushes against the stopped car.

Each car has its own converter curve, shift map and lock-up gear. Makers rarely publish
them, so they start from a
[GM six-speed measured by the EPA](https://doi.org/10.4271/2015-01-1140), scaled to
the car. You can edit both tables in **Vehicle → Drivetrain**. Shifts take no time in the model, which flatters full-throttle starts.

## What "best" means

Every plan gets a score. Lower is better. The score adds:

| Part | Economy | Balanced | Performance |
| --- | --- | --- | --- |
| Fuel | Full weight | Half, adjustable | None |
| Time | None | Half | Full weight |
| Riding below the minimum, above the maximum or away from the average speed | Yes | Yes | Yes |
| Arriving after the target time | Yes | Yes | Yes |
| Hard braking | Above 25% of the limit | Above 30% | Above 50% |
| Hard cornering | Above 25% of the grip | Above 30% | Above 45% |
| High revs, lugging and each gear change | Yes | Yes | Yes |

- **Speed targets are preferences, not walls.** A plan may leave the band for a
  moment when that pays, and pays more the further and the longer it strays.
- **The average speed has a 10% tolerance** by default. Inside it, nothing is charged.
- **The arrival target is a preference too.** An impossible one gives the earliest
  sensible arrival, not an error.
- **Traffic sets the pace.** If the average speed lies outside the limits, the
  band stretches to include it.
- **Grip and brakes are walls.** No plan can exceed them. Curves may use at most
  80% of the grip.

The weights are judgement calls, not measurements. Most can be changed in
**Simulation**. To compare plans fairly, give them the same arrival target and
finish at the starting speed. Otherwise a plan can win by arriving slower.

<details>
<summary>Weights and units</summary>

- Time is divided by the time of a trip at 14 m/s, and fuel by 2.5 L/100 km.
- Speed: 22 below the band, 55 above, 5 away from the average, times the squared
  difference over time.
- Braking, cornering, revs and lugging: 20 times the squared excess over time.
- Gear change: 0.25 s. Clutch cycle: 0.1 mL of fuel.
- Lateness: `5 × (lateness / target)²`.
- High revs start at 85% of the redline. Lugging fades out at 25% (carburettor)
  or 12.5% (injection) of the way from idle to peak-power RPM.
</details>

## Traffic lights and stops

- **Stop signs and closed lights:** the vehicle stops and waits a set time.
- **Open lights:** no effect.
- **Normal lights:** the driver arrives without knowing the colour and sees it only
  from 100 m away. The plan is a set of rules: what to do for each colour, seen
  at each point, at each speed. Its time and fuel are averages over every case.

A light goes green, amber, red. Defaults are a 93 s cycle with 43% green. Amber
lasts 3 to 5 s, depending on the speed limit, as in the
[Brazilian signalling manual](https://www.gov.br/transportes/pt-br/assuntos/transito/arquivos-senatran/docs/Sinalizacao_semaforicavol_V_alterado.pdf/%40%40display-file/file).
Real timings differ, so set them where you know them.

- **On amber,** the plan stops if it can do so comfortably. Otherwise it may pass
  only if it clears the line before red. Plans that could be caught are rejected.
- **Countdown displays** tell the driver the time left.
- **Waves** link lights so that a steady speed meets green at each one.
- **Start-stop** engines switch off in long waits and pay a little fuel to restart.
- **Too many lights in sight at once:** the farther ones become a simple "red or
  not" guess. The result names them.

Results show one sampled trip, the average, and the range that covers 8 in 10
trips. **Draw again** shows another of the 1,000 sampled trips.

## How the best plan is found

**A map of choices.** Every cut of the road has a set of speeds, gears and clutch
states. Moves between neighbours form a graph with up to 8 million links. The
cheapest path through it is the best plan on that grid.

**Coasting and full throttle need long moves.** With the throttle fully closed or
open, the vehicle decides its own speed, which rarely lands on the grid. Forcing
it there at every cut would waste a third of a glide. These moves therefore cross
up to 12 cuts and are rounded once.

**Finer speeds, only where it matters.** The whole grid at 0.2 km/h would not fit in
memory. Later passes look only near the best plan so far, and are kept only if
the score improves. This improves scores by 1 to 8%.

**Lights are solved backwards,** from the finish to the start, averaging over the
colours the driver may meet.

**Long routes are cut into stretches.** A plan looks a kilometre or two ahead, not a
hundred. Routes over 25 km work like this:

1. Cut the road every 10 to 20 km, at least 500 m from any light or stop.
2. Plan the 4 km around each cut to find the speed and gear that suit it.
3. Plan all stretches at once on several processor cores. Each starts and ends in
   the states found in step 2.
4. Join them.

A route with an arrival target it would miss is planned a second time, with every
stretch hurried by the same share.

**Limits:**

- Routes up to 1,000 km.
- If a grid is too large, the pieces of road get longer first and the first speed
  step coarser second, up to 14 km/h. The later passes still end at 0.2 to
  0.5 km/h.
- On routes in one piece, the plan may not use more fuel than the tank starts with.
  On long routes the result asks for a fuel stop instead.

## Coasting on purpose

Economy plans often accelerate briskly, then coast, then repeat. This is called
pulse and glide. It works because the engine is wasteful at light throttle: a few
strong pulls and free rolling burn less than a steady light throttle.

On a flat 3 km road, holding the average speed:

| Vehicle | Average speed | Steady | Best plan | Gain | Speeds used |
| --- | ---: | ---: | ---: | ---: | --- |
| Chopper Road 150 | 40 km/h | 56.8 km/L | 63.9 km/L | +12% | 34 to 50 km/h |
| Chopper Road 150 | 60 km/h | 39.1 km/L | 43.3 km/L | +11% | 48 to 72 km/h |
| Chopper Road 150 | 80 km/h | 27.5 km/L | 27.5 km/L | 0% | 79 to 84 km/h |
| HB20 manual | 61 km/h | 27.3 km/L | 31.2 km/L | +14% | 50 to 66 km/h |
| HB20 manual | 80 km/h | 22.4 km/L | 25.7 km/L | +15% | 68 to 93 km/h |
| HB20 manual | 100 km/h | 18.1 km/L | 20.1 km/L | +11% | 87 to 114 km/h |

- **The gain fades near the top of the engine's range,** because it already works
  hard at a steady speed. At 80 km/h the small motorcycle gains nothing.
- **Published studies agree** on the pattern and on a speed above which steady is
  best: [Whitehair and others](https://arxiv.org/abs/2012.11435),
  [optimal cruising with gears](https://trid.trb.org/view/1376413).
- **It is a finding about physics, not advice for traffic.** Following cars expect
  a steady speed.

Every table without a link comes from `scripts/benchmarks.py` or the tests.
