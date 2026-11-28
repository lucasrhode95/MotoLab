# MotoLab

MotoLab simulates motorcycle riding plans on fixed routes. Choose a motorcycle
and an economy, performance, or balanced objective. The simulator estimates the
speed, gear changes, fuel use, and travel time for a solver-selected riding plan.
The bundled reference motorcycle is the Brazilian Haojue Chopper Road 150.

The application runs offline and saves drafts and immutable run snapshots
locally. Static routes and results use JSON. Vehicle profiles use YAML. Python
runs the model and a local API, and the interface uses React and TypeScript.

## Run locally

From the repository root, use Python 3.12 or newer through
[uv](https://docs.astral.sh/uv/getting-started/installation/) and Node.js 22.12
or newer.

```shell
npm ci
npm run build
uv run --locked motolab serve
```

Open [MotoLab](http://127.0.0.1:8000) and choose **New project**. The default
1 km route is ready to simulate. The project retains one draft and a history of
read-only runs. **Use settings as draft** restores the inputs of a selected run
for editing. In **Simulation (advanced)**, turn off the global speed/time
switch to optimize without those targets.

The default data directory is `outputs/` in the working directory. Set
`--data-dir` before the subcommand to use a different directory. The server
binds to loopback. No external API, cloud service, or commercial solver is
required to run a simulation.

## Build a route from the map

In **Route**, choose **Route from map**, click the start and the destination,
and set the departure time. MotoLab asks OSRM (OpenStreetMap routing) for the
road path and typical speeds, and Open-Meteo for elevation and the weather
forecast along the way, then replaces the draft route. Both services are free
and need no account; this step needs an internet connection, and the
simulation stays offline. The route and the raw provider responses are kept
in `outputs/imports/`. From the command line:

```shell
uv run --locked motolab import --from=-23.5505,-46.6333 --to=-23.6236,-46.5755 --depart now --out my-route.json
```

Speed limits and live traffic are not imported yet: the speed band is
estimated from typical road speeds (average), with half of it as the minimum
and 1.25 times it as the maximum. Edit it in the route editor if needed.
Open-Meteo's free tier is limited per IP address and for non-commercial use.

## Run from PyCharm

Open the MotoLab repository as a project and use its `.venv` as the Python
interpreter. Run `uv sync --locked` from the repository root to create that
environment. Select **MotoLab** in the Run widget. The shared run
configuration builds the frontend and opens [MotoLab](http://127.0.0.1:8000)
in your default browser once the local server is listening.

## Run and inspect results from the command line

```shell
uv run --locked motolab run --fixture hills --objective economy --time-goal-min 6
uv run --locked motolab run --route my-route.json --vehicle my-bike.yaml --no-targets
uv run --locked motolab run --fixture flat --objective economy --no-targets --start-kmh 40 --finish start_speed --max-time-min 1.5
uv run --locked motolab show path/to/result.json
```

The run command prints the saved result path. `show` reads the summary and
solver status from that file. MotoLab saves the solver-selected plan directly.
Clutch slip during launch and re-engagement is approximated in the model.
Use a different data directory for CLI writes while the server is open, or
stop the server first.

## Model and development

The engine is a shared warm four-stroke model with a carburetor or electronic
fuel-injection fuel system, chosen in the vehicle profile. Fuel predictions use
estimated friction, pumping and efficiency parameters and have yet to be
validated against a Haojue dynamometer or road dataset. The third command
above compares riding strategies fairly: a hard time limit fixes the average
speed and the finish speed matches the start. SciPy solves the route path model,
OR-Tools supplies SCIP when trip-wide constraints require a mixed-integer
solve, and GLOP refines speeds continuously on long routes. An optimal
result is optimal on the modeled grid. The model notes cover the
assumptions, operating limits, and fixture benchmarks.

- [Architecture](docs/architecture.md)
- [Development roadmap](docs/roadmap.md)
- [Interactive wireframe](docs/wireframes/motolab.html)
- [Engineering references and model choices](docs/research.md)
- [Fixed-route model and benchmarks](docs/fixed-route-mvp.md)

```shell
uv run --locked pytest
uv run --locked ruff check .
uv run --locked ruff format --check .
npm run build
```

MotoLab is distributed under the [MIT License](LICENSE).
