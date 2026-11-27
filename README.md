# MotoSim

MotoSim is a project to build a configurable motorcycle physics simulator for
studying acceleration, fuel consumption, and riding strategies. For a given
motorcycle, route, and set of riding conditions, the user will select an economy,
performance, or balanced objective. MotoSim will calculate a riding plan with
speeds and gears along the route and estimate its fuel use and travel time. The
first planned reference motorcycle is the Haojue Chopper Road 150.

The first release will run offline simulations on static routes authored in
the route editor. A future route importer will feed the same engine. Routes and
saved results use JSON. Vehicle profiles use YAML.

The repository currently contains an importable Python package and development
checks. The simulator and interface are planned. Python will handle modeling
and simulation, with a React and TypeScript interface for configuration and
analysis.

- [Architecture](docs/architecture.md)
- [Development roadmap](docs/roadmap.md)
- [Interactive wireframe](docs/wireframes/motosim.html)
- [Engineering references and model choices](docs/research.md)

## Development setup

Use [uv](https://docs.astral.sh/uv/getting-started/installation/) with Python 3.12
or newer. Run these commands from the repository root.

```shell
uv sync --locked
uv run --locked python -c "import moto_sim"
uv run --locked pytest
uv run --locked ruff check .
uv run --locked ruff format --check .
```

MotoSim is distributed under the [MIT License](LICENSE).
