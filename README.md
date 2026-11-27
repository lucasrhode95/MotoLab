# MotoSim

MotoSim is a project to build a configurable motorcycle physics simulator for
studying acceleration, fuel consumption, and riding strategies. Its goal is to
show how speed, gear, throttle, payload, weather, and road grade affect
performance and energy use. The first planned reference motorcycle is the
Haojue Chopper Road 150.

The repository currently contains an importable Python package and development
checks. The simulator and interface are planned. Python will handle modeling
and simulation, with a React and TypeScript interface for configuration and
analysis.

- [Architecture](docs/architecture.md)
- [Development roadmap](docs/roadmap.md)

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

The repository is public. The project license is pending.
