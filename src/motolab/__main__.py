"""Local MotoLab server, batch execution, and saved results."""

import argparse
import asyncio
import json
import webbrowser
from datetime import datetime, timezone
from pathlib import Path
from shutil import which
from subprocess import run

import uvicorn
from filelock import Timeout

from .api import create_app
from .domain import Route, Settings
from .route_import import Place, import_route
from .storage import (
    BUILTIN,
    Store,
    default_draft,
    read_json,
    read_route,
    read_vehicle,
    require_current_model,
    route_data,
)


class BrowserServer(uvicorn.Server):
    async def startup(self, sockets=None):
        await super().startup(sockets=sockets)
        if self.started:
            port = self.servers[0].sockets[0].getsockname()[1]
            url = f"http://127.0.0.1:{port}/"
            if not await asyncio.to_thread(webbrowser.open_new_tab, url):
                print(f"Open MotoLab at {url}")


def build_frontend():
    npm = which("npm")
    if npm is None:
        raise ValueError("npm is required to build the MotoLab frontend.")
    if not Path("node_modules").is_dir() and run([npm, "ci"]).returncode:
        raise ValueError("npm ci could not install the frontend dependencies.")
    if run([npm, "run", "build"]).returncode:
        raise ValueError("The MotoLab frontend build failed.")


def main():
    parser = argparse.ArgumentParser(prog="motolab")
    parser.add_argument("--data-dir", type=Path, default=Path("outputs"))
    actions = parser.add_subparsers(dest="action", required=True)
    serve = actions.add_parser("serve", help="Open the local application server")
    serve.add_argument("--port", type=int, default=8000)
    serve.add_argument("--frontend", type=Path, default=Path("dist"))
    serve.add_argument(
        "--build", action="store_true", help="Build the local frontend first"
    )
    serve.add_argument(
        "--open", action="store_true", help="Open the UI when the server is ready"
    )
    run = actions.add_parser("run", help="Simulate a fixture or a local route JSON")
    source = run.add_mutually_exclusive_group()
    source.add_argument(
        "--fixture", choices=("flat", "hills", "uphill", "downhill"), default="flat"
    )
    source.add_argument("--route", type=Path)
    run.add_argument("--vehicle", type=Path, help="Custom vehicle YAML")
    run.add_argument(
        "--objective",
        choices=("economy", "performance", "balanced"),
        default="balanced",
    )
    run.add_argument("--no-targets", action="store_true")
    run.add_argument(
        "--time-goal-min",
        type=float,
        help="Set the optional Economy time goal on the route",
    )
    run.add_argument("--step-m", type=int, default=25)
    run.add_argument(
        "--finish", choices=("rolling", "stop", "start_speed"), default="rolling"
    )
    run.add_argument(
        "--start-kmh", type=float, default=0, help="Starting speed in km/h"
    )
    run.add_argument(
        "--max-time-min",
        type=float,
        help="Hard travel-time limit, which fixes the average speed for Economy",
    )
    run.add_argument(
        "--speed-step-mps", type=float, default=0.5, help="Optimizer speed grid"
    )
    run.add_argument(
        "--continuous-speeds", choices=("auto", "on", "off"), default="auto"
    )
    run.add_argument(
        "--clutch-penalty-ml",
        type=float,
        default=0,
        help="Fuel-equivalent cost per declutch and re-engage cycle",
    )
    run.add_argument("--project", help="Use an existing project")
    importer = actions.add_parser(
        "import", help="Build a route JSON from a start and destination"
    )
    importer.add_argument(
        "--from", dest="start", required=True, help="LAT,LON, e.g. --from=-23.55,-46.63"
    )
    importer.add_argument("--to", dest="end", required=True, help="LAT,LON")
    importer.add_argument(
        "--depart",
        help="Departure time for the weather forecast: ISO 8601 with a time "
        "zone, or 'now'. Without it, the route has no weather.",
    )
    importer.add_argument("--name", help="Route name")
    importer.add_argument("--out", type=Path, help="Also write the route JSON here")
    show = actions.add_parser("show", help="Read a saved simulation result")
    show.add_argument(
        "result", type=Path, help="Path to the self-contained result.json"
    )
    args = parser.parse_args()

    try:
        if args.action == "serve":
            if args.build:
                build_frontend()
            if args.open and not (args.frontend / "index.html").is_file():
                raise ValueError(
                    "Build the frontend before opening it. Use serve --build --open."
                )
            config = uvicorn.Config(
                create_app(args.data_dir, args.frontend.resolve()),
                host="127.0.0.1",
                port=args.port,
            )
            server = BrowserServer(config) if args.open else uvicorn.Server(config)
            server.run()
            return
        if args.action == "import":

            def place(text):
                latitude, longitude = (float(part) for part in text.split(","))
                return Place(latitude, longitude)

            departure = None
            if args.depart == "now":
                departure = datetime.now(timezone.utc)
            elif args.depart:
                departure = datetime.fromisoformat(args.depart)
                if departure.tzinfo is None:
                    raise ValueError("Give the departure time zone, e.g. -03:00.")
            route, raw = import_route(
                place(args.start), place(args.end), departure=departure, name=args.name
            )
            store = Store(args.data_dir)
            key = store.save_import(route, raw)
            if args.out:
                args.out.write_text(
                    json.dumps(route_data(route), indent=2) + "\n", encoding="utf-8"
                )
            print(
                f"{route.name}: {route.length_m / 1000:.2f} km, {len(route.points)} "
                f"points. Saved in {store.imports_root / key}"
            )
            return
        if args.action == "show":
            result = read_json(args.result)
            require_current_model(result["request"])
            print(
                json.dumps(
                    {
                        key: result.get(key)
                        for key in ("feasible", "reason", "summary", "solver")
                    },
                    indent=2,
                )
            )
            return
        store = Store(args.data_dir)
        with store.writer():
            route = (
                Route.model_validate_json(args.route.read_text(encoding="utf-8-sig"))
                if args.route
                else read_route(f"{args.fixture}.json")
            )
            if args.time_goal_min is not None:
                route = Route.model_validate(
                    {**route.model_dump(), "time_goal_s": args.time_goal_min * 60}
                )
            settings = Settings(
                objective=args.objective,
                use_route_targets=not args.no_targets,
                step_m=args.step_m,
                finish=args.finish,
                start_speed_mps=args.start_kmh / 3.6,
                max_time_s=None
                if args.max_time_min is None
                else args.max_time_min * 60,
                speed_step_mps=args.speed_step_mps,
                clutch_penalty_ml=args.clutch_penalty_ml,
                continuous_speeds=args.continuous_speeds,
            )
            draft = store.draft(args.project) if args.project else default_draft()
            draft.route = route
            draft.settings = settings
            if args.vehicle:
                vehicle = read_vehicle(args.vehicle.read_text(encoding="utf-8-sig"))
                draft.vehicle_id = store.save_vehicle(vehicle)["id"]
            elif not args.project:
                draft.vehicle_id = BUILTIN
            project = args.project or store.create_project(route.name, draft)["id"]
            status = store.submit(project, draft)
            status = store.execute(project, status["id"])
            folder = store.run_folder(project, status["id"])
            print(
                f"{status['status']}: {folder / 'result.json' if (folder / 'result.json').exists() else folder / 'status.json'}"
            )
            if status["message"]:
                print(status["message"])
            if status["status"] != "completed":
                raise SystemExit(2)
    except Timeout:
        parser.exit(
            2,
            "Another MotoLab process is writing to this data directory. Stop it or choose another --data-dir.\n",
        )
    except (ValueError, OSError) as exc:
        parser.exit(2, f"{exc}\n")


if __name__ == "__main__":
    main()
