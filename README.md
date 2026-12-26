# Motor Lab

Motor Lab finds the best way to ride or drive a road. Pick a route on the map, a
vehicle and a goal. It plans the speed, gears, throttle and brakes for the whole
trip and shows the time and fuel they take.

- **Vehicles:** motorcycles and cars, with a carburettor or fuel injection, manual
  or automatic. Four are included: Haojue Chopper Road 150, Hyundai HB20 1.6 manual
  and automatic, and Volkswagen Fusca 1600. Add your own from a catalogue.
- **Roads:** real ones with their hills, curves, speed limits, traffic lights and
  weather, up to 1,000 km. Or draw one by hand.
- **Goals:** Economy, Performance or Balanced, with an optional arrival time.

Everything runs on your computer. Only the map needs the internet.

**Before you trust a number:** the plan is the best case for a skilled driver on an
empty road with a warm engine. Real trips burn more. Comparisons between plans are
more reliable than the numbers themselves. See
[How good are the numbers?](docs/simulation.md#how-good-are-the-numbers)

## Start

You need [uv](https://docs.astral.sh/uv/getting-started/installation/) and
[Node.js](https://nodejs.org/) 22.12 or newer.

On Windows, double-click `start.bat`. It installs what is missing, starts the app
and opens it. Anywhere else:

```shell
npm ci
uv run --locked python -m motor_lab
```

Then open <http://127.0.0.1:8000>.

## Your first trip

1. Choose **New project**.
2. In **Route**, press **Route from map**. Click the start and the destination, then
   **Build route**.
3. In **Vehicle**, pick a vehicle.
4. In **Simulation**, pick a goal and the fuel in the tank.
5. Press **Run simulation**.

The draft saves itself. Each run is kept with its exact inputs, so you can compare
runs and start again from any of them.

**How long it takes:**

| Route | Building it | Planning it |
| --- | --- | --- |
| Across a city, 10 km | Seconds | 10 to 35 seconds |
| 300 km | About 6 minutes | About 2 minutes |
| 640 km | About 8 minutes | About 2.5 minutes |

- **After an edit,** a trip over 25 km only plans the stretches you changed, as long as
  the app stays open. With an **Arrival target** that asks for a faster trip, most of it
  is planned again.
- **After an update,** the first run takes about 40 seconds longer.

## Using the map

- **Points:** click the map or type an address. You can also paste coordinates, as
  Google Maps copies them.
- **Stops:** up to 10, each with a wait. A wait of 0 s only steers the route.
- **Order:** drag a point's handle to reorder.
- **Departure time** picks the weather forecast. It does not change the path or
  add traffic.
- **Average speed** is 85% of the speed limit. Under **Advanced**, choose 90% for an
  empty road or 80% for a busy day.
- **Missing data:** if speed limits or lights could not be fetched, a yellow
  warning says so. **Rebuild route** tries again.

Maps are not perfect, stop signs least of all. Check the lights and signs in
**Route** and correct them there.

## Editing a route

Four tabs share one zoom: **Speed**, **Terrain**, **Events** and **Weather**.

- **Add** a point by clicking the chart, **move** it by dragging, and **edit** it by
  clicking it.
- **Zoom in** on a long route to see its points. They are hidden while they would
  overlap.
- **Speed targets** are minimum, average and maximum. Each holds until its next
  point. Leave one out and it costs nothing.
- **Traffic lights** can have their own cycle, or follow a wave: Ctrl+click several
  and press **Sync lights**.
- **Switches** turn speed targets or events off for a run without deleting them.

## Comparing plans fairly

For a short trip from home, turn on **Cold engine at the start** in **Simulation → Trip**.
It adds about 11% of fuel to a 5 km trip.

Give both runs the same **Arrival target** in **Route** and the finish **Match
starting speed** in **Simulation → Trip**. Otherwise a plan can look economical just
because it is slower or ends at a crawl.

## Your data

Everything is in `outputs/`. Deleted projects move to `outputs/deleted-projects/`.
Projects saved by an older version may stop opening after an update.

Building a route sends its points to public services: OSRM (roads), Overpass
(limits and lights), Open-Meteo (height and weather) and Photon (addresses).
Open-Meteo is free for non-commercial use and allows about three 300 km routes a day.

## Learn more

- [How the simulation works](docs/simulation.md), and how far to trust it
- [How the code is organised](docs/architecture.md)
- [Sources behind the models](docs/research.md)
- [What is next](docs/roadmap.md)

## Develop

```shell
uv run --locked pytest
uv run --locked ruff check .
uv run --locked ruff format --check .
npm run build
uv run --locked python scripts/benchmarks.py
```

The last one prints the tables of the documentation. In PyCharm, run
`uv sync --locked` once, choose `.venv` as the interpreter and press **Motor Lab** in
the Run widget.

[MIT License](LICENSE)
