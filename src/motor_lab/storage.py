"""Atomic local project, profile and run persistence."""

import json
import logging
import os
from collections.abc import Callable, Iterator
from concurrent.futures import Future, ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import asdict
from datetime import datetime, timezone
from importlib.resources import files
from pathlib import Path
from re import fullmatch
from shutil import rmtree
from tempfile import NamedTemporaryFile, mkdtemp
from threading import BoundedSemaphore, RLock
from time import monotonic, sleep
from typing import Any
from uuid import uuid4

import yaml
from filelock import FileLock
from pydantic import ValidationError

from .map_import.osrm import join_legs
from .physics.torque_curve import CURVE_METHOD, CurvePoint, TorqueCurve, estimate_curve
from .planning.mesh import grid_route
from .planning.solve import MODEL_VERSION, OPTIMIZER_VERSION
from .planning.stretches import solve_trip
from .progress import ProgressCallback
from .road import RouteLookup
from .route import Route
from .settings import Draft
from .vehicles import Vehicle, parse_vehicle
from .vehicles.engine import Carburetor, FuelInjection
from .vehicles.gearbox import AutomaticGearbox, Gearing

BUILTIN = "haojue-chopper-road-150"
BUILTIN_VEHICLES = (
    BUILTIN,
    "hyundai-hb20-1-6-at-2018",
    "hyundai-hb20-1-6-mt-2018",
    "volkswagen-fusca-1600-1975",
)
DATA = files("motor_lab").joinpath("data")
PENDING = {"queued", "running"}
PROGRESS_INTERVAL_S = 0.25
LOGGER = logging.getLogger(__name__)
ASSUMPTIONS = [
    "Uncalibrated Willans-type fuel estimate of a warm engine. A cold start adds the average extra fuel of European petrol cars. Carburetor and fuel-injection profiles share the engine core and differ in metering.",
    "Longitudinal motion with no rollback and constant vehicle mass. Wheel and crank inertia are included.",
    "The solver optimizes a discretized spatial model. The saved trace comes directly from the selected transitions.",
    "Estimated clutch capacity and crank inertia. Repeated-start results can be sensitive to the control step.",
]


def _utc_now() -> str:
    return datetime.now(timezone.utc).isoformat()


def _retry_locked[T](action: Callable[[], T]) -> T:
    """Windows refuses a file for a moment while another thread replaces it."""
    for attempt in range(7):
        try:
            return action()
        except PermissionError:
            sleep(0.02 * (attempt + 1))
    return action()


def read_json(path: Path) -> dict[str, Any]:
    return json.loads(_retry_locked(lambda: path.read_text(encoding="utf-8")))


def _atomic_text(path: Path, content: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(
        mode="w", encoding="utf-8", dir=path.parent, delete=False
    ) as handle:
        temp = Path(handle.name)
        try:
            handle.write(content)
            handle.flush()
            os.fsync(handle.fileno())
        except BaseException:
            handle.close()
            temp.unlink(missing_ok=True)
            raise
    try:
        _retry_locked(lambda: os.replace(temp, path))
    finally:
        temp.unlink(missing_ok=True)


def atomic_json(path: Path, value: Any) -> None:
    _atomic_text(
        path,
        json.dumps(value, allow_nan=False, ensure_ascii=False, separators=(",", ":"))
        + "\n",
    )


def route_data(route: Route) -> dict[str, Any]:
    return route.model_dump(mode="json", exclude_none=True)


def read_route(name: str) -> Route:
    return Route.model_validate_json(DATA.joinpath(name).read_text(encoding="utf-8"))


def default_draft() -> Draft:
    return Draft(route=read_route("flat.json"))


def read_vehicle(text: str) -> Vehicle:
    try:
        vehicle = parse_vehicle(yaml.safe_load(text))
    except yaml.YAMLError as exc:
        raise ValueError(f"Invalid vehicle YAML: {exc}") from exc
    estimate_curve(vehicle.engine)
    return vehicle


def simulated_route(draft: Draft) -> Route:
    """The draft route as the run sees it: events on the checkpoint grid, and none when they are off."""
    if draft.settings.use_events:
        return grid_route(draft.route, draft.settings.step_min_m)
    return grid_route(
        draft.route.model_copy(update={"events": [], "waves": []}),
        draft.settings.step_min_m,
    )


def make_request(
    draft: Draft, vehicle: Vehicle, project_id: str, run_id: str
) -> dict[str, Any]:
    curve = estimate_curve(vehicle.engine)
    effective = simulated_route(draft)
    settings = draft.settings
    effective_settings = settings.model_dump(
        mode="json",
        exclude={
            "below_weight",
            "above_weight",
            "reference_weight",
            "reference_deadband",
        },
    )
    effective_settings["initial_fuel_l"] = settings.fuel_in_tank_l(vehicle)
    if effective.time_goal_s is not None:
        effective_settings["time_goal_s"] = effective.time_goal_s
    if settings.use_speed_targets and RouteLookup(effective).has_speed:
        for key in (
            "below_weight",
            "above_weight",
            "reference_weight",
            "reference_deadband",
        ):
            effective_settings[key] = getattr(settings, key)
    return {
        "schema_version": 1,
        "model_version": MODEL_VERSION,
        "optimizer_version": OPTIMIZER_VERSION,
        "project_id": project_id,
        "run_id": run_id,
        "submitted_at": _utc_now(),
        "draft": draft.model_dump(mode="json"),
        "vehicle": vehicle.model_dump(mode="json"),
        "effective_route": route_data(effective),
        "curve": asdict(curve),
        "assumptions": ASSUMPTIONS,
        "effective_settings": effective_settings,
    }


def _require_current_model(request: dict[str, Any]) -> None:
    if (
        request["model_version"] != MODEL_VERSION
        or request["optimizer_version"] != OPTIMIZER_VERSION
        or request["curve"]["method"] != CURVE_METHOD
    ):
        raise ValueError(
            "This run was saved by an older version of Motor Lab and can't be opened. "
            "Run the simulation again."
        )


def resolved_inputs(
    request: dict[str, Any],
) -> tuple[Draft, Vehicle, Route, TorqueCurve]:
    _require_current_model(request)
    authored = Draft.model_validate(request["draft"])
    vehicle = parse_vehicle(request["vehicle"])
    route = Route.model_validate(request["effective_route"])
    curve_data = request["curve"]
    curve = TorqueCurve(
        tuple(CurvePoint(**point) for point in curve_data["points"]),
        curve_data["max_torque_nm"],
        curve_data["max_power_w"],
    )
    return authored, vehicle, route, curve


def compute(
    request: dict[str, Any], progress: ProgressCallback | None = None
) -> dict[str, Any]:
    authored, vehicle, route, curve = resolved_inputs(request)
    result = solve_trip(
        route, vehicle, authored.settings, curve=curve, progress=progress
    )
    return {
        "schema_version": 1,
        "request": request,
        "route": route_data(authored.route),
        "effective_route": request["effective_route"],
        **result,
    }


class Store:
    def __init__(self, root: Path):
        self.root = root.resolve()
        self.projects_root = self.root / "projects"
        self.profiles_root = self.root / "vehicles"
        self.imports_root = self.root / "imports"
        self.lock = RLock()

    @contextmanager
    def writer(self) -> Iterator["Store"]:
        self.root.mkdir(parents=True, exist_ok=True)
        with FileLock(self.root / ".writer.lock", timeout=0):
            self._recover()
            yield self

    def _recover(self) -> None:
        for folder in self.projects_root.glob("*/runs/*"):
            path = folder / "status.json"
            if not fullmatch(r"[0-9a-f]{32}", folder.name) or not path.exists():
                continue
            status = read_json(path)
            if status["status"] in PENDING:
                if (folder / "result.json").exists():
                    result = read_json(folder / "result.json")
                    name = "completed" if result["feasible"] else "infeasible"
                    self.set_status(folder, status, name, result.get("reason"))
                else:
                    self.set_status(
                        folder,
                        status,
                        "interrupted",
                        "The worker stopped before finishing this run.",
                    )

    @staticmethod
    def _id(key: str) -> str:
        if not fullmatch(r"[0-9a-f]{32}", key):
            raise FileNotFoundError("Project, run, or vehicle was not found.")
        return key

    def project(self, key: str) -> Path:
        path = self.projects_root / self._id(key)
        if not (path / "project.json").is_file():
            raise FileNotFoundError("Project was not found.")
        return path

    def run_folder(self, project: str, run: str) -> Path:
        path = self.project(project) / "runs" / self._id(run)
        if not (path / "status.json").is_file():
            raise FileNotFoundError("Run was not found in this project.")
        _require_current_model(read_json(path / "request.json"))
        return path

    def project_card(self, path: Path) -> dict[str, Any]:
        metadata = read_json(path / "project.json")
        try:
            vehicle_name = self.vehicle(self.draft(metadata["id"]).vehicle_id).name
        except (FileNotFoundError, ValueError):
            vehicle_name = None
        return {**metadata, "vehicle_name": vehicle_name}

    def projects(self) -> list[dict[str, Any]]:
        with self.lock:
            return sorted(
                (
                    self.project_card(p.parent)
                    for p in self.projects_root.glob("*/project.json")
                    if fullmatch(r"[0-9a-f]{32}", p.parent.name)
                ),
                key=lambda item: item["created_at"],
                reverse=True,
            )

    def delete_project(self, project: str) -> None:
        with self.lock:
            path = self.project(project)
            if any(item["status"] in PENDING for item in self.runs(project)):
                raise ValueError(
                    "Wait for this project's simulation to finish before deleting it."
                )
            deleted = self.root / "deleted-projects"
            deleted.mkdir(exist_ok=True)
            path.rename(deleted / project)

    def create_project(self, name: str, draft: Draft | None = None) -> dict[str, Any]:
        key = uuid4().hex
        metadata = {"id": key, "name": name, "created_at": _utc_now()}
        self.projects_root.mkdir(parents=True, exist_ok=True)
        stage = Path(mkdtemp(prefix=".project-", dir=self.projects_root))
        try:
            atomic_json(
                stage / "draft.json", (draft or default_draft()).model_dump(mode="json")
            )
            atomic_json(stage / "project.json", metadata)
            stage.rename(self.projects_root / key)
        finally:
            if stage.exists():
                rmtree(stage)
        return self.project_card(self.projects_root / key)

    def runs(self, project: str) -> list[dict[str, Any]]:
        root = self.project(project) / "runs"
        return sorted(
            (
                read_json(p)
                for p in root.glob("*/status.json")
                if fullmatch(r"[0-9a-f]{32}", p.parent.name)
            ),
            key=lambda item: item["number"],
            reverse=True,
        )

    def draft(self, project: str) -> Draft:
        return Draft.model_validate(read_json(self.project(project) / "draft.json"))

    def save_draft(self, project: str, draft: Draft) -> Draft:
        """Save a draft that can be simulated: its vehicle exists and its events fit."""
        with self.lock:
            self.vehicle(draft.vehicle_id)
            simulated_route(draft)
            atomic_json(
                self.project(project) / "draft.json", draft.model_dump(mode="json")
            )
        return draft

    def draft_was_run(self, project: str) -> bool:
        """Whether the newest run used exactly the current draft."""
        runs = self.runs(project)
        if not runs:
            return False
        folder = self.project(project) / "runs" / runs[0]["id"]
        used = read_json(folder / "request.json")["draft"]
        return used == self.draft(project).model_dump(mode="json")

    def run_vehicle(self, project: str, run: str) -> dict[str, Any]:
        """The profile with the exact vehicle of a run.

        A profile that was changed or deleted since comes back as a new one.
        """
        request = read_json(self.run_folder(project, run) / "request.json")
        original = parse_vehicle(request["vehicle"])
        with self.lock:
            same = [
                record
                for record in self.vehicles()
                if record.get("vehicle") == original
            ]
            for record in same:
                if record["id"] == request["draft"]["vehicle_id"]:
                    return record
            return same[0] if same else self.save_vehicle(original)

    def save_import(self, route: Route, raw: dict[str, Any]) -> str:
        """Keep an imported route and its raw provider responses locally."""
        key = f"{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{uuid4().hex[:8]}"
        folder = self.imports_root / key
        atomic_json(folder / "route.json", route_data(route))
        atomic_json(folder / "providers.json", raw)
        return key

    def cached_overpass(
        self, annotation: dict[str, Any]
    ) -> tuple[str, dict[str, Any]] | None:
        """Look up prior map data on the exact directed OSRM segments."""
        for path in sorted(self.imports_root.glob("*/providers.json"), reverse=True):
            try:
                raw = read_json(path)
                if raw.get("event_import_warning") and not raw.get(
                    "overpass_cached_from"
                ):
                    continue
                overpass = raw.get("overpass")
                if not isinstance(overpass, dict) or not isinstance(
                    overpass.get("elements"), list
                ):
                    continue
                original = join_legs(raw["osrm"]["routes"][0]["legs"])
                if not all(
                    original.get(field) == annotation[field]
                    for field in ("nodes", "distance")
                ):
                    continue
                return raw.get("overpass_cached_from") or path.parent.name, overpass
            except (OSError, ValueError, KeyError, IndexError, TypeError):
                # Interrupted imports and unreadable snapshots do not block recovery.
                continue
        return None

    def vehicle(self, key: str) -> Vehicle:
        if key in BUILTIN_VEHICLES:
            return read_vehicle(
                DATA.joinpath(f"{key}.yaml").read_text(encoding="utf-8")
            )
        path = self.profiles_root / f"{self._id(key)}.yaml"
        return read_vehicle(path.read_text(encoding="utf-8"))

    def vehicles(self) -> list[dict[str, Any]]:
        records = [
            {"id": key, "builtin": True, "vehicle": self.vehicle(key)}
            for key in BUILTIN_VEHICLES
        ]
        for path in sorted(self.profiles_root.glob("*.yaml")):
            try:
                records.append(
                    {
                        "id": path.stem,
                        "builtin": False,
                        "vehicle": self.vehicle(path.stem),
                    }
                )
            except (ValidationError, ValueError, FileNotFoundError) as exc:
                records.append({"id": path.stem, "error": str(exc)})
        return records

    def starters(self) -> dict[str, list[Any]]:
        """Vehicles and parts a new profile starts from."""
        rows = yaml.safe_load(DATA.joinpath("starters.yaml").read_text("utf-8"))
        vehicles = [parse_vehicle(row) for row in rows]
        car = vehicles[-1].drivetrain
        shared = car.model_dump(include=set(Gearing.model_fields))
        return {
            "vehicles": vehicles,
            "fuel_systems": [Carburetor(), FuelInjection()],
            "gearboxes": [car, AutomaticGearbox(kind="automatic", **shared)],
        }

    def save_vehicle(self, vehicle: Vehicle, key: str | None = None) -> dict[str, Any]:
        estimate_curve(vehicle.engine)
        if key is None:
            key = uuid4().hex
        else:
            self._id(key)
            if not (self.profiles_root / f"{key}.yaml").is_file():
                raise FileNotFoundError("Custom vehicle profile was not found.")
        _atomic_text(
            self.profiles_root / f"{key}.yaml",
            yaml.safe_dump(
                vehicle.model_dump(mode="json", exclude_none=True),
                sort_keys=False,
                allow_unicode=True,
            ),
        )
        return {"id": key, "builtin": False, "vehicle": vehicle}

    @staticmethod
    def set_status(
        folder: Path,
        status: dict[str, Any],
        phase: str,
        message: str | None = None,
        progress: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        record = {
            **status,
            "status": phase,
            "updated_at": _utc_now(),
            "message": message,
        }
        record.pop("progress", None)
        if progress is not None:
            record["progress"] = progress
        atomic_json(folder / "status.json", record)
        return record

    def submit(self, project: str, draft: Draft) -> dict[str, Any]:
        key = uuid4().hex
        with self.lock:
            vehicle = self.vehicle(draft.vehicle_id)
            request = make_request(draft, vehicle, project, key)
            existing = self.runs(project)
            if any(item["status"] in PENDING for item in existing):
                raise ValueError(
                    "This project already has a queued or running simulation."
                )
            number = existing[0]["number"] + 1 if existing else 1
            root = self.project(project) / "runs"
            root.mkdir(exist_ok=True)
            stage = Path(mkdtemp(prefix=".run-", dir=root))
            try:
                atomic_json(stage / "route.json", route_data(draft.route))
                atomic_json(stage / "request.json", request)
                status = self.set_status(
                    stage,
                    {
                        "id": key,
                        "number": number,
                        "objective": draft.settings.objective,
                        "created_at": request["submitted_at"],
                    },
                    "queued",
                )
                self.save_draft(project, draft)
                stage.rename(root / key)
            finally:
                if stage.exists():
                    rmtree(stage)
        return status

    def execute(self, project: str, run: str) -> dict[str, Any]:
        folder = self.run_folder(project, run)
        status = read_json(folder / "status.json")
        if status["status"] != "queued":
            raise ValueError("Only queued runs can be executed.")
        try:
            status = self.set_status(folder, status, "running")
            progress = RunProgress(self, folder, status)
            result = compute(read_json(folder / "request.json"), progress=progress)
            atomic_json(folder / "result.json", result)
        except Exception as exc:
            return self.set_status(folder, status, "failed", str(exc))
        return self.set_status(
            folder,
            status,
            "completed" if result["feasible"] else "infeasible",
            result.get("reason"),
        )


class RunProgress:
    """Write a run's progress into its status file, at most every 0.25 s.

    The first call of each stage, a change of stage and the closing call of a
    stage always write, so the last stored value of a stage is exact.
    """

    def __init__(self, store: Store, folder: Path, status: dict[str, Any]):
        self.store = store
        self.folder = folder
        self.status = status
        self.stage = None
        self.written = None

    def __call__(self, stage: str, done: int, total: int) -> None:
        now = monotonic()
        if (
            stage != self.stage
            or done == total
            or self.written is None
            or now - self.written >= PROGRESS_INTERVAL_S
        ):
            self.stage = stage
            self.written = now
            self.status = self.store.set_status(
                self.folder,
                self.status,
                "running",
                progress={"stage": stage, "done": done, "total": total},
            )


class Worker:
    def __init__(self, store: Store):
        self.store = store
        self.slots = BoundedSemaphore(5)
        self.executor = ThreadPoolExecutor(max_workers=1)

    def submit(self, project: str, draft: Draft) -> dict[str, Any]:
        if not self.slots.acquire(blocking=False):
            raise ValueError("The local run queue is full.")
        try:
            status = self.store.submit(project, draft)
            future = self.executor.submit(self.store.execute, project, status["id"])
        except BaseException:
            self.slots.release()
            raise

        def release(done: Future) -> None:
            self.slots.release()
            if not done.cancelled() and (error := done.exception()):
                LOGGER.error(
                    "The run worker could not persist status for %s",
                    status["id"],
                    exc_info=error,
                )

        future.add_done_callback(release)
        return status

    def close(self) -> None:
        self.executor.shutdown(wait=True, cancel_futures=True)
