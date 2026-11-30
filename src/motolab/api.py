"""Loopback HTTP interface for the local React application."""

from contextlib import asynccontextmanager
from pathlib import Path
from typing import Annotated, Literal

from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.responses import FileResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import AwareDatetime, Field, StringConstraints, ValidationError

from .domain import Draft, Input, Name, Route, Settings, Vehicle
from .optimizer import replay_cycle_draw
from .route_import import Place, import_route, preview_route, search_places
from .storage import Store, Worker, read_json, resolved_inputs, route_data


class ProjectName(Input):
    name: Name


class Coordinates(Input):
    latitude: Annotated[float, Field(ge=-90, le=90)]
    longitude: Annotated[float, Field(ge=-180, le=180)]


class RouteEndpoints(Input):
    start: Coordinates
    end: Coordinates

    def places(self):
        return Place(self.start.latitude, self.start.longitude), Place(
            self.end.latitude, self.end.longitude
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


def create_app(data_dir: Path, frontend: Path | None = None) -> FastAPI:
    store = Store(data_dir)

    @asynccontextmanager
    async def lifespan(app):
        with store.writer():
            app.state.worker = Worker(store)
            try:
                yield
            finally:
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
        return {"track": preview_route(*request.places())}

    @app.post("/api/routes/import")
    def import_from_map(request: RouteImport):
        route, raw = import_route(
            *request.places(),
            departure=request.departure,
            name=request.name,
            road_condition=request.road_condition,
            cached_overpass=store.cached_overpass,
        )
        with store.lock:
            key = store.save_import(route, raw)
        return {
            "route": route_data(route),
            "import_id": key,
            "event_import_warning": raw.get("event_import_warning"),
        }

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
