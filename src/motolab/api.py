"""Loopback HTTP interface for the local React application."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import asynccontextmanager
from pathlib import Path
from threading import Lock
from typing import Annotated, Literal
from uuid import uuid4

from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import AwareDatetime, Field, StringConstraints, ValidationError

from .domain import Draft, Fraction, Input, Name, Route, Settings, Vehicle
from .optimizer import replay_cycle_draw
from .route_import import Place, Stop, import_route, preview_route, search_places
from .storage import Store, Worker, read_json, resolved_inputs, route_data


class ProjectName(Input):
    name: Name


class Coordinates(Input):
    latitude: Annotated[float, Field(ge=-90, le=90)]
    longitude: Annotated[float, Field(ge=-180, le=180)]


class StopPoint(Coordinates):
    wait_s: Annotated[float, Field(ge=0, le=3600)] = 60


class RouteEndpoints(Input):
    start: Coordinates
    end: Coordinates
    stops: list[StopPoint] = Field(default_factory=list, max_length=10)

    def places(self):
        return Place(self.start.latitude, self.start.longitude), Place(
            self.end.latitude, self.end.longitude
        )

    def stop_places(self):
        return tuple(
            Stop(stop.latitude, stop.longitude, stop.wait_s) for stop in self.stops
        )


class AddressSearch(Input):
    query: Annotated[
        str, StringConstraints(strip_whitespace=True, min_length=3, max_length=200)
    ]
    near: Coordinates | None = None


class RouteImport(RouteEndpoints):
    departure: AwareDatetime | None = None
    name: Name | None = None
    road_condition: Literal["forecast", "dry", "wet"] | None = None
    min_speed_fraction: Fraction = 0.5


IMPORT_STEPS = ("route", "map", "elevation", "weather", "assemble")
IMPORT_JOBS_KEPT = 20


class ImportJobs:
    """Run route imports in the background and keep their recent progress."""

    def __init__(self, store):
        self.store = store
        self.lock = Lock()
        self.jobs = {}
        self.executor = ThreadPoolExecutor(max_workers=2)

    def start(self, request):
        key = uuid4().hex
        skipped = request.departure is None
        steps = {
            name: {
                "key": name,
                "state": "skipped" if name == "weather" and skipped else "pending",
                "done": None,
                "total": None,
                "note": None,
            }
            for name in IMPORT_STEPS
        }
        with self.lock:
            self.jobs[key] = {
                "status": "running",
                "steps": steps,
                "result": None,
                "error": None,
            }
            self._trim()
        self.executor.submit(self._run, key, request)
        return key

    def snapshot(self, key):
        with self.lock:
            job = self.jobs.get(key)
            if job is None:
                raise FileNotFoundError("Import job was not found.")
            return {
                "status": job["status"],
                "steps": [dict(step) for step in job["steps"].values()],
                "result": job["result"],
                "error": job["error"],
            }

    def _trim(self):
        for key in [
            key for key, job in self.jobs.items() if job["status"] != "running"
        ]:
            if len(self.jobs) <= IMPORT_JOBS_KEPT:
                break
            del self.jobs[key]

    def _report(self, key):
        def report(step, done=None, total=None, note=None):
            with self.lock:
                steps = self.jobs[key]["steps"]
                record = steps[step]
                # Steps run in order, so a step that stops reporting has finished.
                for other in steps.values():
                    if other is not record and other["state"] == "running":
                        other["state"] = "done"
                if done is not None:
                    record["done"] = done
                if total is not None:
                    record["total"] = total
                if note is not None:
                    record["note"] = note
                if done is not None and done == record["total"]:
                    record["state"] = "done"
                elif record["state"] != "done":
                    record["state"] = "running"

        return report

    def _run(self, key, request):
        try:
            route, raw = import_route(
                *request.places(),
                stops=request.stop_places(),
                departure=request.departure,
                name=request.name,
                road_condition=request.road_condition,
                min_speed_fraction=request.min_speed_fraction,
                cached_overpass=self.store.cached_overpass,
                progress=self._report(key),
            )
            with self.store.lock:
                import_id = self.store.save_import(route, raw)
            result = {
                "route": route_data(route),
                "import_id": import_id,
                "event_import_warning": raw.get("event_import_warning"),
            }
            self._finish(key, "completed", result=result)
        except Exception as error:
            self._finish(key, "failed", error=str(error))

    def _finish(self, key, status, **changes):
        with self.lock:
            job = self.jobs[key]
            for step in job["steps"].values():
                if step["state"] == "running":
                    step["state"] = "done" if status == "completed" else "failed"
                elif step["state"] == "pending":
                    step["state"] = "skipped"
            job.update(status=status, **changes)

    def close(self):
        self.executor.shutdown(wait=True, cancel_futures=True)


def create_app(data_dir: Path, frontend: Path | None = None) -> FastAPI:
    store = Store(data_dir)

    @asynccontextmanager
    async def lifespan(app):
        with store.writer():
            app.state.worker = Worker(store)
            app.state.imports = ImportJobs(store)
            try:
                yield
            finally:
                app.state.imports.close()
                app.state.worker.close()

    app = FastAPI(title="MotoLab local API", lifespan=lifespan)

    @app.middleware("http")
    async def local_origin(request: Request, call_next):
        origin = request.headers.get("origin")
        host = request.headers.get("host", "")
        allowed = host.split(":")[0] in {
            "127.0.0.1",
            "localhost",
            "testserver",
        } or host.startswith("[::1]")
        if (
            not allowed
            or origin
            and origin not in {f"http://{host}", f"https://{host}"}
        ):
            return JSONResponse(
                {"detail": "MotoLab accepts requests from its own local origin."},
                status_code=403,
            )
        return await call_next(request)

    @app.exception_handler(ValueError)
    async def invalid(_request, error):
        detail = (
            "; ".join(item["msg"] for item in error.errors())
            if isinstance(error, ValidationError)
            else str(error)
        )
        return JSONResponse({"detail": detail}, status_code=422)

    @app.exception_handler(FileNotFoundError)
    async def missing(_request, _error):
        return JSONResponse(
            {"detail": "The requested local file or record was not found."},
            status_code=404,
        )

    @app.get("/api/settings/defaults")
    def settings_defaults():
        return Settings()

    @app.get("/api/projects")
    def projects():
        return store.projects()

    @app.post("/api/projects", status_code=201)
    def create(body: ProjectName):
        return store.create_project(body.name)

    @app.get("/api/projects/{project}")
    def detail(project: str):
        return {
            "project": store.project_card(store.project(project)),
            "draft": store.draft(project),
            "runs": store.runs(project),
        }

    @app.delete("/api/projects/{project}")
    def delete(project: str):
        store.delete_project(project)
        return {"id": project}

    @app.put("/api/projects/{project}/draft")
    def save(project: str, draft: Draft):
        return store.save_draft(project, draft)

    @app.post("/api/projects/{project}/runs", status_code=202)
    def submit(project: str, draft: Draft, request: Request):
        return request.app.state.worker.submit(project, draft)

    @app.get("/api/projects/{project}/runs/{run}")
    def run_info(project: str, run: str):
        folder = store.run_folder(project, run)
        return {
            "status": read_json(folder / "status.json"),
            "request": read_json(folder / "request.json"),
        }

    @app.get("/api/projects/{project}/runs/{run}/result")
    def result(project: str, run: str):
        path = store.run_folder(project, run) / "result.json"
        if not path.is_file():
            raise HTTPException(404, "This run has no saved result.")
        return FileResponse(path, media_type="application/json")

    @app.get("/api/projects/{project}/runs/{run}/route")
    def route(project: str, run: str):
        return FileResponse(
            store.run_folder(project, run) / "route.json",
            filename="motolab-route.json",
            media_type="application/json",
        )

    @app.get("/api/projects/{project}/runs/{run}/signal-draw/{index}")
    def signal_draw(
        project: str,
        run: str,
        index: int,
        draws: Annotated[int | None, Query(ge=1, le=5000)] = None,
    ):
        result = read_json(store.run_folder(project, run) / "result.json")
        draft, vehicle, route, curve = resolved_inputs(result["request"])
        return replay_cycle_draw(
            result, index, route, vehicle, draft.settings, curve, draws=draws
        )

    @app.post("/api/projects/{project}/runs/{run}/use-as-draft")
    def use_settings(project: str, run: str):
        return store.use_run(project, run)

    @app.post("/api/routes/validate")
    def validate_route(route: Route):
        return route_data(route)

    @app.post("/api/routes/search")
    def find_address(request: AddressSearch):
        near = request.near
        return {
            "matches": search_places(
                request.query, Place(near.latitude, near.longitude) if near else None
            )
        }

    @app.post("/api/routes/preview")
    def preview(request: RouteEndpoints):
        return {"track": preview_route(*request.places(), request.stop_places())}

    @app.post("/api/routes/imports", status_code=202)
    def start_import(body: RouteImport, request: Request):
        return {"id": request.app.state.imports.start(body)}

    @app.get("/api/routes/imports/{import_id}")
    def import_info(import_id: str, request: Request):
        return request.app.state.imports.snapshot(import_id)

    @app.get("/api/vehicles")
    def vehicles():
        return store.vehicles()

    @app.post("/api/vehicles", status_code=201)
    def create_vehicle(vehicle: Vehicle):
        return store.save_vehicle(vehicle)

    @app.put("/api/vehicles/{vehicle_id}")
    def update_vehicle(vehicle_id: str, vehicle: Vehicle):
        return store.save_vehicle(vehicle, vehicle_id)

    if frontend is not None and (frontend / "index.html").is_file():
        app.mount(
            "/assets",
            StaticFiles(directory=frontend / "assets"),
            name="frontend-assets",
        )

        @app.get("/", include_in_schema=False)
        @app.get("/projects/{project}", include_in_schema=False)
        @app.get("/projects/{project}/map", include_in_schema=False)
        @app.get("/projects/{project}/runs/{run}", include_in_schema=False)
        def ui():
            return FileResponse(frontend / "index.html")
    else:

        @app.get("/", include_in_schema=False)
        def startup():
            return {
                "detail": "Build the frontend with npm ci and npm run build. API documentation is at /docs."
            }

    return app
