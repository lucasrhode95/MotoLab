# How the code is organised

Motor Lab is a local web app: a Python server that does the maths and a React page
that edits inputs and draws results. Everything runs on your computer. Only
building a route from the map needs the internet.

```text
browser (src/web)  ──HTTP──▶  api.py ──▶ storage.py ──▶ planning/  ──▶ physics/
   edits, charts                          drafts, runs    the plan       engine, drag, grip
                                              ▲               │               │
                                              │               └──────┬────────┘
                                         map_import/                 ▼
                                         roads, weather     vehicles/, route.py, settings.py
                                                                  the inputs
```

## Where things are

**Inputs**

| File | Job |
| --- | --- |
| `vehicles/` | A vehicle and its parts: `engine.py`, `gearbox.py`, `chassis.py` |
| `route.py`, `road.py` | A route as saved, and the road at any distance along it |
| `settings.py` | The settings of a run, and the draft that holds all three |
| `data/*.yaml`, `data/*.json` | Bundled vehicles and example routes |

**Building a route from the map:** `map_import/`

| File | Job |
| --- | --- |
| `importer.py` | Puts the route together, step by step |
| `osrm.py` | Road path and usual speeds |
| `overpass.py` | Lights, signs and speed limits |
| `places.py`, `geometry.py`, `web.py` | Addresses, distances and curves, requests |

**Physics:** `physics/`

| File | Job |
| --- | --- |
| `torque_curve.py` | Full-load torque from catalog figures or measurements |
| `engine.py` | Fuel and torque at any speed and load |
| `forces.py`, `driveline.py` | Road, air and tyre forces. Gear ratios and losses |

**Finding the plan:** `planning/`, from the outside in

| File | Job |
| --- | --- |
| `stretches.py` | Plans long routes in parts and joins them |
| `solve.py`, `solve_lights.py` | Plan one piece of road, without and with lights |
| `refine.py` | Starts coarse, then gets finer near the best plan |
| `mesh.py` | Cuts the road into pieces |
| `route_model.py` | The stations, speeds and nodes every vehicle shares |
| `motion.py` | What road and tyres allow between two stations |
| `manual.py`, `manual_motion.py`, `manual_edges.py` | Clutch, shifts and launches: the model, its formulas, every move |
| `automatic.py`, `automatic_motion.py` | Torque converter and shift map: the model, its formulas and moves |
| `score.py` | What a plan is scored on |
| `shortest_path.py` | Finds the cheapest path through the moves |
| `lights/` | Light timing, and the compiled calculation of when to slow down |
| `trace.py`, `replay.py` | Turn a plan into the numbers and trips you see |

**Compiled code:** `compiled.py`. Formulas that run millions of times are compiled
to machine code by [Numba](https://numba.readthedocs.io/).

- **`@formula`** marks a function on single numbers. It may read arrays but never makes one.
- **`@compiled`** marks a loop over many cases. It may make arrays.
- **Write them like plain Python.** One case at a time with `if`, no array tricks.
- **Changes are picked up.** The first run after one compiles again.

**App**

| File | Job |
| --- | --- |
| `progress.py` | Reports how far a run has got |
| `storage.py` | Saves projects, drafts, runs and vehicles, and runs one simulation at a time |
| `api.py` | The HTTP interface |

**Screens,** in `src/web/`

| Folder | Job |
| --- | --- |
| `project/` | Project list, top bar, autosave, and the page that holds the four tabs |
| `route/` | Route editor: charts, point and event forms, light waves |
| `map/` | Builds a route from points on a map |
| `vehicle/` | Vehicle form and drawing (`docs/wireframes/*.svg`) |
| `results/` | Key numbers, driving plan and charts of a run |
| `chart.tsx`, `routemap.tsx`, `inputs.tsx`, `model.ts` | Charts, map, form fields and data types they all share |

**Around it:** tests in `tests/`, benchmark and calibration scripts in `scripts/`.

## Rules

- **Units:** SI everywhere in the code and files, with the unit in the name
  (`distance_m`, `speed_mps`). Only the screens show km/h and °C.
- **Check inputs once,** where they are defined. Code behind them trusts them.
- **No code for old files.** When a format changes, old projects may stop loading.
  See [AGENTS.md](../AGENTS.md).
- **Bump `MODEL_VERSION`** when the physics changes and **`OPTIMIZER_VERSION`** when
  the search or the result format changes, both in `planning/solve.py`. Runs saved by
  another version are refused.
- **The physics knows nothing about the search,** and the search calls the engine
  only through `limits`, `operate` and `idle_fuel`. A new kind of engine needs
  only those three.
- **A new kind of drivetrain** is a subclass of `RouteModel`, chosen in
  `refine.model_type`. `RouteModel` lists what it must answer: which gear to start
  in, how hard it can push, and what each speed change costs. That is where an
  electric motor would go.

## A route

A route is a JSON file: a length, points along it and events. Distances are in
metres from the start.

```json
{
  "schema_version": 1,
  "name": "Small hill",
  "length_m": 3000,
  "defaults": {"elevation_m": 930, "temperature_k": 298.15},
  "points": [
    {"distance_m": 0, "reference_speed_mps": 15, "max_speed_mps": 22.2},
    {"distance_m": 1200, "elevation_m": 955},
    {"distance_m": 3000, "elevation_m": 935}
  ],
  "events": [{"distance_m": 1800, "kind": "stop_sign"}]
}
```

| Value | Between two points |
| --- | --- |
| Elevation, temperature, headwind, pressure, curvature | Straight line |
| Minimum, average and maximum speed | Holds until the next point that sets it |
| Dry or wet road | Holds until the next point that sets it |

- A point sets only what it lists. The other values keep their own lines.
- `max_speed_off: "after"` ends a speed target at a point, and `"before"` ends it
  up to that point.
- A missing speed target costs nothing.

## Building a route from the map

`POST /api/routes/imports` starts a background job with five steps:

| Step | Service | Result |
| --- | --- | --- |
| `route` | OSRM | Road path, and a speed for each road |
| `map` | Overpass (OpenStreetMap) | Speed limits, lights, stop and give-way signs |
| `elevation` | Open-Meteo | Height every 90 m, or 3,000 points on routes over 270 km |
| `weather` | Open-Meteo | Temperature, wind, pressure and rain every 3 km, at the hour you get there |
| `assemble` | none | One route file |

- **Average speeds** start from OSRM, which drives at 80% of a mapped limit. They are
  scaled to the share you choose, 85% by default.
- **Heights** are smoothed over 200 m and slopes capped at 15%, because terrain
  data spikes at bridges and cuttings.
- **Wind** is turned into headwind and reduced from 10 m to rider height.
- **Curves** come from the shape of the road, over 20 m windows.
- **Minimum speed** is a share of the limit, half by default.
- **Lights** within 30 m of each other count as one. Signs and lights that face
  another direction are dropped.
- **Overpass down?** Two more servers are tried, then a saved answer for the same
  road. Otherwise the route comes without limits and lights, and the page says so.
- **Open-Meteo is limited** per address: about 600 heights a minute and 10,000 a
  day. A 300 km route takes about 6 minutes and a day allows about three such
  imports. The app waits out the minute limit and stops at once on the daily one.

## Files on disk

```text
outputs/
  vehicles/<vehicle>.yaml          your vehicles
  imports/                         built routes and the raw answers of the services
  deleted-projects/                projects you deleted
  projects/<project>/
    project.json                   name and dates
    draft.json                     what you are editing
    runs/<run>/
      route.json                   the route as you wrote it
      request.json                 everything needed to repeat the run
      status.json                  queued, running, completed, infeasible, failed or interrupted
      result.json                  the plan
```

- A run never changes after it starts. Editing one starts a new draft.
- Files are written under another name first and then swapped in, so a crash
  leaves no half-written file.
- Runs that were going when the server stopped are marked interrupted.

## HTTP interface

The server listens only on this computer.

| Method and path | Purpose |
| --- | --- |
| `GET`, `POST /api/projects` | List or create projects |
| `GET`, `DELETE /api/projects/{project}` | Read or delete one |
| `PUT /api/projects/{project}/draft` | Save the draft |
| `POST /api/projects/{project}/runs` | Start a run |
| `GET /api/projects/{project}/runs/{run}` | Status and inputs of a run |
| `GET .../runs/{run}/result`, `GET .../runs/{run}/route` | Its files |
| `GET .../runs/{run}/signal-draw/{index}` | Another sampled trip through the lights |
| `POST .../runs/{run}/vehicle` | Bring back the exact vehicle of a run |
| `POST /api/routes/validate`, `/search`, `/preview` | Check a route, find an address, draw a path |
| `POST /api/routes/imports`, `GET /api/routes/imports/{id}` | Build a route and follow it |
| `GET`, `POST /api/vehicles`, `PUT /api/vehicles/{id}` | List and save vehicles |
| `GET /api/vehicles/starters` | Vehicles and parts a new profile starts from |
| `GET /api/settings/defaults` | Default settings |

## Progress of a run

The page reads `status.json`. A running run carries the stage and how much of it is
done. Each stage counts once from zero to its total.

| Stage | What is counted |
| --- | --- |
| `stretches` | Parts of a long route. The other stages do not show then |
| `glides`, `graph` | Pieces of road |
| `path`, `pricing` | Searches for the cheapest path |
| `policy` | Pieces of road, with lights |
| `finer` | Passes with finer speeds |
| `draws` | Sampled trips |
