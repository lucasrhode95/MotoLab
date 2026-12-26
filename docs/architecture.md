# How the code is organised

Motor Lab is a local web app: a Python server that does the maths and a React page
that edits inputs and draws results. Everything runs on your computer. Only
building a route from the map needs the internet.

```text
browser (src/web)  ──HTTP──▶  api.py ──▶ storage.py ──▶ stretches.py ──▶ optimizer.py
   edits, charts                          drafts, runs     long routes      one route
                                              │                                │
                              route_import.py │              route_model.py, automatic.py
                              roads, weather  ▼                     moves on the road
                                          outputs/                             │
                                                                          physics.py
                                                                     engine, drag, grip
```

## Where things are

**Inputs**

| File | Job |
| --- | --- |
| `domain.py` | Every input: vehicle, route, settings. Checks them once, on arrival |
| `data/*.yaml`, `data/*.json` | Bundled vehicles and example routes |
| `route_import.py` | Builds a route from map services |

**Simulation**

| File | Job |
| --- | --- |
| `physics.py` | Torque curve, engine, road forces, grip |
| `mesh.py` | Cuts the road into pieces |
| `route_model.py` | Lists and prices the moves with a manual gearbox |
| `automatic.py` | The same for an automatic: converter, shift map |
| `optimizer.py` | Plans one route, then refines the speeds |
| `solver_adapter.py` | Finds the cheapest path through the moves |
| `signal_cycle.py`, `signal_policy.py` | Traffic light timing and rules |
| `cycle_policy.py`, `cycle_kernel.py` | The compiled calculation for lights |
| `stretches.py` | Plans long routes in parts and joins them |
| `progress.py` | Reports how far a run has got |

**App**

| File | Job |
| --- | --- |
| `storage.py` | Saves projects, drafts, runs and vehicles, and runs one simulation at a time |
| `api.py` | The HTTP interface |
| `src/web/main.tsx` | Top bar, projects, autosave |
| `src/web/route.tsx`, `chart.tsx` | Route editor and its charts |
| `src/web/mapimport.tsx`, `routemap.tsx`, `addresssearch.tsx` | Map page |
| `src/web/vehicles.tsx` | Vehicle form and drawing (`docs/wireframes/*.svg`) |
| `src/web/advanced.tsx` | Simulation settings |
| `src/web/results.tsx` | Results |

**Around it:** tests in `tests/`, benchmark and calibration scripts in `scripts/`.

## Rules

- **Units:** SI everywhere in the code and files, with the unit in the name
  (`distance_m`, `speed_mps`). Only the screens show km/h and °C.
- **Check inputs once,** in `domain.py`. Code behind it trusts them.
- **No code for old files.** When a format changes, old projects may stop loading.
  See [AGENTS.md](../AGENTS.md).
- **Bump `MODEL_VERSION`** when the physics changes and **`OPTIMIZER_VERSION`** when
  the search or the result format changes, both in `optimizer.py`. Runs saved by
  another version are refused.
- **The physics knows nothing about the search,** and the search calls the engine
  only through `limits`, `operate` and `idle_fuel`. A new kind of engine needs
  only those three.
- **A new kind of gearbox** is a subclass of `RouteModel`, chosen in
  `optimizer.model_type`.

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
