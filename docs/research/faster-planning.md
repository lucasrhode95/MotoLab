# Making the planner faster

**What worked:** the same search, with its formulas compiled to machine code. Plans
keep their scores and are ready two to five times sooner.

**What did not:** searching less. Every shortcut tried either lost quality or was no
faster.

A change had to keep scores within 0.2% of the planner before it, on real routes from
Curitiba.

## Where the time went

Building the graph took most of it: millions of small moves, each with its own engine,
gearbox and tyre calculation. Finding the best path afterwards was the small part.

## What is in the planner

| Change | Why it helps |
| --- | --- |
| Formulas compiled with [Numba](https://numba.readthedocs.io/), one move at a time | Each move stops as soon as it proves impossible. Array code worked every move out to the end |
| The cheapest path found in one pass along the road | No move goes backwards, so nothing needs a queue. 10 to 20 times faster than SciPy's general search |
| Light forecasts shared between gears | What a light may do depends on speed and time, not on the gear left behind |
| Stretches of a long trip reused after an edit | Only the changed part is planned again |

Seconds to plan, on a laptop with four cores:

| Route | Vehicle | Before | After | Score, before and after |
| --- | --- | ---: | ---: | ---: |
| Curitiba, 11 km, 23 lights | HB20 automatic | 35.7 | 10.8 | 2.7540 |
| Curitiba, 8 km, 13 lights | HB20 manual | 30 to 33 | 13.5 | 2.1939 |
| Road to Foz do Iguaçu, 6 km | HB20 manual | 12.5 | 4.9 | 1.1050 |
| Curitiba to Foz do Iguaçu, 636 km | HB20 automatic | 656 | 140 | 1.3004 |
| Curitiba to Florianópolis, 302 km | Chopper | 327 | 121 | 1.0015 |

Each old and new trip ran alone. A trip across a city takes 10 to 35 seconds. The first
run after an update takes about 40 seconds longer, to compile.

**One lesson about Numba:** the first compiled version was slower than the old code. It
counted who still used each array at every call. Switching that off for formulas that
make no arrays made one move 13 times faster.

## What was left out

| Idea | Result |
| --- | --- |
| **Narrow corridor, moved until the plan stops touching its edges** | Settles on worse plans: +0.27% towards Foz do Iguaçu, +0.42 to 0.45% towards Florianópolis. Slower too |
| **Value tube:** keep only the states that some nearly best trip passes through | +0.09 to +2.4%, and often more moves than today. A rough first grid misjudges which states matter |
| **Coarser first grid,** 1 m/s instead of 0.5 m/s | Within 0.03%, but no faster |
| **Threads around array code** | Twice as slow. Python runs one thread at a time between the array operations |

**Likely reason:** good plans pulse and glide. A rough plan may put its pulses in other
places, and a search close to it never sees the better ones.

## What others do

- **Refining only near the best path:** [Raphael](https://ai.dmi.unibas.ch/research/reading_group/raphael-pami2001.pdf)
  proves the result exact if the rough costs never overestimate. Our rough grid gives no
  such promise, because rounding speeds can make a move cheaper or dearer.
- **Adding time points only where needed:** [dynamic discretization discovery](https://optimization-online.org/2019/02/7082/),
  for schedules and routes that depend on the time.
- **Replacing the search over controls with a transform:** [Kolarijani and others](https://arxiv.org/pdf/2102.08880v3).
  It needs smooth, separable costs. Gear shifts and fuel cut-off are neither.
- **Kinetic energy instead of speed as the grid:** [Hellström and others](https://www.vehicular.isy.liu.se/Publications/Articles/CEP_10_EHJALN.html),
  for trucks. Not tried here. The long coasting moves already avoid most of the rounding
  it cures.
- **Choosing the gear in a separate, inner problem:** [Hamednia and others](https://arxiv.org/pdf/2002.02357.pdf).
  Not tried here. Shifts on a small engine cost time and speed, so they belong in the plan.

## What could come next

- **Traffic lights** are now the slowest part of a city trip: a third to a half of the time.
- **A lower bound from the rough grid** would make refining exact, as in Raphael's method.
