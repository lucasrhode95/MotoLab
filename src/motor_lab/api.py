"""Loopback HTTP interface for the local React application."""

from collections.abc import AsyncIterator
from concurrent.futures import ThreadPoolExecutor
from contextlib import asynccontextmanager
from pathlib import Path
from threading import Lock
from typing import Annotated, Any
from uuid import uuid4

from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from pydantic import AwareDatetime, Field, StringConstraints, ValidationError
from starlette.middleware.base import RequestResponseEndpoint

from .map_import.importer import import_route
from .map_import.osrm import preview_route
from .map_import.places import Place, Stop, search_places
from .map_import.web import ImportProgress
from .planning.stretches import replay_trip
from .route import Route
from .settings import Draft, Settings
from .storage import Store, Worker, read_json, resolved_inputs, route_data
from .units import Fraction, Input, Name
from .vehicles import Vehicle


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

    def places(self) -> tuple[Place, Place]:
        return Place(self.start.latitude, self.start.longitude), Place(
            self.end.latitude, self.end.longitude
        )

    def stop_places(self) -> tuple[Stop, ...]:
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
    min_speed_fraction: Fraction = 0.5
    usual_speed_fraction: Annotated[float, Field(ge=0.3, le=1)] = 0.85


IMPORT_STEPS = ("route", "map", "elevation", "weather", "assemble")
IMPORT_JOBS_KEPT = 20


class ImportJobs:
    """Run route imports in the background and keep their recent progress."""

    def __init__(self, store: Store):
        self.store = store
        self.lock = Lock()
        self.jobs = {}
        self.executor = ThreadPoolExecutor(max_workers=2)

    def start(self, request: RouteImport) -> str:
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

    def snapshot(self, key: str) -> dict[str, Any]:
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

    def _trim(self) -> None:
        for key in [
            key for key, job in self.jobs.items() if job["status"] != "running"
        ]:
            if len(self.jobs) <= IMPORT_JOBS_KEPT:
                break
            del self.jobs[key]

    def _report(self, key: str) -> ImportProgress:
        def report(
            step: str,
            done: int | None = None,
            total: int | None = None,
            note: str | None = None,
        ) -> None:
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

    def _run(self, key: str, request: RouteImport) -> None:
        try:
            route, raw = import_route(
                *request.places(),
                stops=request.stop_places(),
                departure=request.departure,
                name=request.name,
                min_speed_fraction=request.min_speed_fraction,
                usual_speed_fraction=request.usual_speed_fraction,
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

    def _finish(self, key: str, status: str, **changes: Any) -> None:
        with self.lock:
            job = self.jobs[key]
            for step in job["steps"].values():
                if step["state"] == "running":
                    step["state"] = "done" if status == "completed" else "failed"
                elif step["state"] == "pending":
                    step["state"] = "skipped"
            job.update(status=status, **changes)

    def close(self) -> None:
        self.executor.shutdown(wait=True, cancel_futures=True)


def create_app(data_dir: Path, frontend: Path | None = None) -> FastAPI:
    store = Store(data_dir)

    @asynccontextmanager
    async def lifespan(app: FastAPI) -> AsyncIterator[None]:
        with store.writer():
            app.state.worker = Worker(store)
            app.state.imports = ImportJobs(store)
            try:
                yield
            finally:
                app.state.imports.close()
                app.state.worker.close()

    app = FastAPI(title="Motor Lab local API", lifespan=lifespan)

    @app.middleware("http")
    async def local_origin(
        request: Request, call_next: RequestResponseEndpoint
    ) -> Response:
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
                {"detail": "Motor Lab accepts requests from its own local origin."},
                status_code=403,
            )
        return await call_next(request)

    @app.exception_handler(ValueError)
    async def invalid(_request: Request, error: ValueError) -> JSONResponse:
        detail = (
            "; ".join(item["msg"] for item in error.errors())
            if isinstance(error, ValidationError)
            else str(error)
        )
        return JSONResponse({"detail": detail}, status_code=422)

    @app.exception_handler(FileNotFoundError)
    async def missing(_request: Request, _error: FileNotFoundError) -> JSONResponse:
        return JSONResponse(
            {"detail": "The requested local file or record was not found."},
            status_code=404,
        )

    @app.get("/api/settings/defaults")
    def settings_defaults() -> Settings:
        return Settings()

    @app.get("/api/projects")
    def projects() -> list[dict[str, Any]]:
        return store.projects()

    @app.post("/api/projects", status_code=201)
    def create(body: ProjectName) -> dict[str, Any]:
        return store.create_project(body.name)

    @app.get("/api/projects/{project}")
    def detail(project: str) -> dict[str, Any]:
        return {
            "project": store.project_card(store.project(project)),
            "draft": store.draft(project),
            "draft_was_run": store.draft_was_run(project),
            "runs": store.runs(project),
        }

    @app.delete("/api/projects/{project}")
    def delete(project: str) -> dict[str, str]:
        store.delete_project(project)
        return {"id": project}

    @app.put("/api/projects/{project}/draft")
    def save(project: str, draft: Draft) -> Draft:
        return store.save_draft(project, draft)

    @app.post("/api/projects/{project}/runs", status_code=202)
    def submit(project: str, draft: Draft, request: Request) -> dict[str, Any]:
        return request.app.state.worker.submit(project, draft)

    @app.get("/api/projects/{project}/runs/{run}")
    def run_info(project: str, run: str) -> dict[str, Any]:
        folder = store.run_folder(project, run)
        return {
            "status": read_json(folder / "status.json"),
            "request": read_json(folder / "request.json"),
        }

    @app.get("/api/projects/{project}/runs/{run}/result")
    def result(project: str, run: str) -> FileResponse:
        path = store.run_folder(project, run) / "result.json"
        if not path.is_file():
            raise HTTPException(404, "This run has no saved result.")
        return FileResponse(path, media_type="application/json")

    @app.get("/api/projects/{project}/runs/{run}/route")
    def route(project: str, run: str) -> FileResponse:
        return FileResponse(
            store.run_folder(project, run) / "route.json",
            filename="motor-lab-route.json",
            media_type="application/json",
        )

    @app.get("/api/projects/{project}/runs/{run}/signal-draw/{index}")
    def signal_draw(
        project: str,
        run: str,
        index: int,
        draws: Annotated[int | None, Query(ge=1, le=5000)] = None,
    ) -> dict[str, Any]:
        result = read_json(store.run_folder(project, run) / "result.json")
        draft, vehicle, route, curve = resolved_inputs(result["request"])
        return replay_trip(
            result, index, route, vehicle, draft.settings, curve, draws=draws
        )

    @app.post("/api/projects/{project}/runs/{run}/vehicle")
    def run_vehicle(project: str, run: str) -> dict[str, Any]:
        return store.run_vehicle(project, run)

    @app.post("/api/routes/validate")
    def validate_route(route: Route) -> dict[str, Any]:
        return route_data(route)

    @app.post("/api/routes/search")
    def find_address(request: AddressSearch) -> dict[str, Any]:
        near = request.near
        return {
            "matches": search_places(
                request.query, Place(near.latitude, near.longitude) if near else None
            )
        }

    @app.post("/api/routes/preview")
    def preview(request: RouteEndpoints) -> dict[str, Any]:
        return {"track": preview_route(*request.places(), request.stop_places())}

    @app.post("/api/routes/imports", status_code=202)
    def start_import(body: RouteImport, request: Request) -> dict[str, str]:
        return {"id": request.app.state.imports.start(body)}

    @app.get("/api/routes/imports/{import_id}")
    def import_info(import_id: str, request: Request) -> dict[str, Any]:
        return request.app.state.imports.snapshot(import_id)

    @app.get("/api/vehicles")
    def vehicles() -> list[dict[str, Any]]:
        return store.vehicles()

    @app.get("/api/vehicles/starters")
    def vehicle_starters() -> dict[str, list[Any]]:
        return store.starters()

    @app.post("/api/vehicles", status_code=201)
    def create_vehicle(vehicle: Vehicle) -> dict[str, Any]:
        return store.save_vehicle(vehicle)

    @app.put("/api/vehicles/{vehicle_id}")
    def update_vehicle(vehicle_id: str, vehicle: Vehicle) -> dict[str, Any]:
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
        def ui() -> FileResponse:
            return FileResponse(frontend / "index.html")
    else:

        @app.get("/", include_in_schema=False)
        def startup() -> dict[str, str]:
            return {
                "detail": "Build the frontend with npm ci and npm run build. API documentation is at /docs."
            }

    return app
