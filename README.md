# MotoLab

MotoLab simulates motorcycle riding plans on routes selected on a map or set up manually. Choose a motorcycle
and an economy, performance, or balanced objective. The simulator estimates the
speed, gear changes, fuel use, and travel time for a solver-selected riding plan.
The bundled reference motorcycle is the Brazilian Haojue Chopper Road 150.
The bundled reference car is the Brazilian Hyundai HB20 1.6 AT 2018, modeled with a manual gearbox.

The application runs offline and saves drafts and immutable run snapshots
locally. Static routes and results use JSON. Vehicle profiles use YAML. Python
runs the model and a local API, and the interface uses React and TypeScript.

## Run locally

From the repository root, use Python 3.12 or newer through
[uv](https://docs.astral.sh/uv/getting-started/installation/) and Node.js 22.12
or newer.

```shell
npm ci
uv run --locked python -m motolab
```

Open [MotoLab](http://127.0.0.1:8000) and choose **New project**. The default
1 km route is ready to simulate. The project retains one draft and a history of
read-only runs. Everything sits in one top bar: the project name, which opens a
menu to search and switch projects, the tabs, the draft status, the run picker,
the save icon and **Run simulation**. The icon on the far left returns to the
project list. **Use as draft** restores the inputs of a selected run for editing. **Route** has a switch for the speed graph. Set an optional arrival
target to penalize late arrival in any objective, or leave it blank. Starting fuel is optional.
New drafts request 10 L and use up to the selected vehicle's tank capacity.
Deleting a project moves its draft and saved runs to `outputs/deleted-projects/`.

Data lives in `outputs/` in the working directory. The server binds to
loopback, and simulations use the bundled local solvers.

## Build a route from the map

In **Route**, the **Map** card shows a large **Route from map** button until the
route has a map path. You can ignore it and enter a route by hand with the
charts. Once a route has a map path, **Change from map** on the same card
reopens the picker with that route's start, stops and destination, and you
confirm before the new route replaces the draft.

**Rebuild route** runs the whole import again for the same points, as on the
first build. Use it to fill in data that a provider outage left out. When
traffic controls and speed limits were unavailable, or came from a previous
lookup, a yellow warning on the map page and in the **Route** card says so and
offers the rebuild. Close a warning with its × button. Warnings use yellow
throughout MotoLab; errors stay red.

The picker is its own page, at `/projects/<id>/map`: the points and options on
the left, the map on the right. **Cancel** or the browser's back button
returns to the editor and asks first if you built a route without using it.
The **i** next to **Add stop** sums up the map controls.

Search for an address or place in the
**Start** and **Destination** fields, or click the map: a small menu offers
**Start here**, **Destination here** and **Add stop here**. A new stop goes
where it falls along the current road path. Drag the start, the destination or
a stop on the map to move it. The pins read like a media player: play for the
start, pause for a stop, a small dot for a 0 s pass-through, and a square for
the destination. Stops are numbered 1 to N in route order, on the pin and on
the field. The same badges label the fields, and the pin of the field
you are editing grows and gets a ring.

Drag a field's handle to reorder the points, or focus the handle and press the
up and down arrow keys. Any point can move, the start and the destination
included, and the stops are renumbered.

**Auto-draw route**, at the top of the map, redraws the road path after every
change. Turn it off to save provider calls: the map then shows only the points,
and the route appears on **Build route**. The choice is kept on this browser.
The picker can center on your device with browser permission. Without it, the
picker opens on the current route, the last area you chose on this browser, or a
world view. Address searches go to [Photon](https://github.com/komoot/photon)
when submitted, with an approximate area when available. A pasted coordinate pair, as Google Maps copies it
(`-25.59629, -49.40125` or `25°34'39.3"S 49°23'43.4"W`), picks that point
directly and is not sent to Photon.

Choose **Add stop** to route through intermediate places, up to 10. Each stop
has its own wait in seconds (60 by default). The trip halts there for that
time, then continues, and the stop is added to the route as a stop-sign event.
Map traffic controls within 20 m of a stop are replaced by it. A wait of 0 s
passes through without stopping: use it to steer the road path away from the
router's choice. It adds no event and keeps the traffic controls beside it. A stop closer
than 20 m to another stop, the start or the destination is rejected.

Review the road path preview and set a departure time for a weather forecast,
or turn it off. The forecast also sets the road condition: dry or wet, with
the hours since the rain stopped. **Advanced** holds the minimum speed as a
share of each road's limit. **Sources** lists the data providers. MotoLab uses OSRM for roads and typical speeds and Open-Meteo
for elevation and weather. Map import needs an internet connection.
The route and raw provider responses are kept in `outputs/imports/`. Hover
over a chart in **Route** or **Results** to mark that location on the map.
Use **Route actions** to import or export route JSON.

The route editor splits its charts into four tabs that share one zoom and
cursor:

- **Speed**: the speed targets.
- **Terrain**: altitude and curvature.
- **Events**: a **Traffic lights** chart and a **Signs** chart for stop and
  give-way signs. Click a chart to add one there; click or drag a symbol to
  edit or move it, and nudge a selected one with the arrow keys. The switch
  beside **Traffic lights** turns all events off for the simulation and keeps
  them in the route.
- **Weather**: temperature, headwind and road condition. Road condition is a
  dry or wet step line. A wet point can carry a rain age, the hours since the
  rain stopped; blank means fully wet. Grip recovers linearly over the drying
  time in **Simulation → Road & weather**. **Override** sets one condition, and
  for wet an optional rain age, for the whole route.

**Add point** offers only the measurements of the open tab. Dragging snaps to
each chart's step, so road condition moves only between dry and wet.

Every search-and-select menu, such as the project and run pickers, closes on
Escape or a click outside it.

Minimum, average and maximum speed are three separate lines. A point sets only
the values you fill in; leave a field blank for no point on that line. Each
value holds until that line's next point, and the first value also covers the
start, so one point sets the whole route. A new project has no speed targets
and shows an empty 0–100 km/h chart. Where a line has no value, the plan gets
no penalty for that target. A point's **Advanced** switch turns its target off
before or after it, for example to cap the speed on one stretch only.

Map imports also match the route's OpenStreetMap node IDs against Overpass to
find traffic lights, stop signs, and give-way signs. Stops affect the simulated
plan; give-way signs are currently recorded for reference. This is best effort:
OSM coverage varies, especially for stop signs, and you can edit imported events
in the route editor. MotoLab tries up to three public Overpass servers in turn,
then checks for a saved lookup on the exact same directed route.
If map data is unavailable, the route still imports and
the map page shows a warning that names each server and why it failed. Mapillary detection is not enabled.

The importer writes OpenStreetMap's mapped speed limit for that road and
direction as maximum points, and the share set on the map page (half by
default) as minimum points. Where the limit is missing or ambiguous, the
points switch both targets off. The average uses OSRM's routing estimates over
roughly 400 m, without rounding to fixed speed increments. The importer has no
live or historical traffic feed. Departure time selects the weather forecast
and does not change OSRM's path.
Open-Meteo's free tier is limited per IP address and for non-commercial use.
Elevation is sampled every 90 m, about the terrain model's resolution, and
interpolated linearly in between. A route longer than about 54 km gets 600
evenly spaced samples instead, Open-Meteo's budget of about 600 points per
minute. The spacing and the cap are constants in `route_import.py`. When a
second import or the weather forecast goes over the minute's budget, the import
shows the wait, retries a minute later, and fails after three refused retries.

## Run from PyCharm

Open the MotoLab repository as a project and use its `.venv` as the Python
interpreter. Run `uv sync --locked` from the repository root to create that
environment. Select **MotoLab** in the Run widget. The shared run
configuration builds the frontend and opens [MotoLab](http://127.0.0.1:8000)
in your default browser once the local server is listening.

## Model and development

The engine is a shared warm four-stroke model with a carburetor or electronic
fuel-injection fuel system, chosen in the vehicle profile. Fuel predictions use
estimated friction, pumping and efficiency parameters and have yet to be
validated against a Haojue dynamometer or road dataset. To compare strategies at the same
average and endpoint speeds, set the arrival target and choose **Match starting
speed** as the finish in Simulation → Trip. SciPy solves the route path model,
OR-Tools supplies SCIP when trip-wide constraints require a mixed-integer
solve, and GLOP refines speeds continuously on long routes. An optimal
result is optimal on the modeled grid. The adaptive mesh resolves standing
starts with short intervals and preserves authored route points. The solver
chooses the launch RPM within rear grip, front-load, engine and clutch limits.
Use **Simulation → Solver** to set the distance range and interval budget,
or enable optional launch comfort limits. The model notes cover the
assumptions, operating limits, and fixture benchmarks.

- [Architecture](docs/architecture.md)
- [Development roadmap](docs/roadmap.md)
- [Engineering references and model choices](docs/research.md)
- [Simulation model and benchmarks](docs/simulation.md)

```shell
uv run --locked pytest
uv run --locked ruff check .
uv run --locked ruff format --check .
npm run build
```

MotoLab is distributed under the [MIT License](LICENSE).
