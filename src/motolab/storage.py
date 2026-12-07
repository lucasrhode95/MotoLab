"""Atomic local project, profile and run persistence."""

import json
import logging
import os
from concurrent.futures import ThreadPoolExecutor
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
from uuid import uuid4

import yaml
from filelock import FileLock
from pydantic import ValidationError

from .domain import Draft, Route, RouteLookup, parse_vehicle
from .mesh import grid_route
from .optimizer import MODEL_VERSION, OPTIMIZER_VERSION, solve, validate_first_stop
from .physics import CURVE_METHOD, CurvePoint, TorqueCurve, estimate_curve
from .route_import import join_legs

BUILTIN = "haojue-chopper-road-150"
BUILTIN_VEHICLES = (BUILTIN, "hyundai-hb20-1-6-at-2018")
DATA = files("motolab").joinpath("data")
PENDING = {"queued", "running"}
PROGRESS_INTERVAL_S = 0.25
LOGGER = logging.getLogger(__name__)
ASSUMPTIONS = [
    "Warm engine with an uncalibrated Willans-type fuel estimate. Carburetor and fuel-injection profiles share the engine core and differ in metering.",
    "Longitudinal motion with no rollback and constant vehicle mass. Wheel and crank inertia are included.",
    "The solver optimizes a discretized spatial model. The saved trace comes directly from the selected transitions.",
    "Estimated clutch capacity and crank inertia. Repeated-start results can be sensitive to the control step.",
]


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def atomic_text(path, content):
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
        for attempt in range(8):
            try:
                os.replace(temp, path)
                break
            except PermissionError as exc:
                # A Windows reader can briefly hold the destination open.
                if getattr(exc, "winerror", None) not in (5, 32) or attempt == 7:
                    raise
                sleep(0.02 * (attempt + 1))
    finally:
        temp.unlink(missing_ok=True)


def atomic_json(path, value):
    atomic_text(
        path,
        json.dumps(value, allow_nan=False, ensure_ascii=False, separators=(",", ":"))
        + "\n",
    )


def route_data(route):
    return route.model_dump(mode="json", exclude_none=True)


def read_route(name):
    return Route.model_validate_json(DATA.joinpath(name).read_text(encoding="utf-8"))


def default_draft():
    return Draft(route=read_route("flat.json"))


def read_vehicle(text):
    try:
        vehicle = parse_vehicle(yaml.safe_load(text))
    except yaml.YAMLError as exc:
        raise ValueError(f"Invalid vehicle YAML: {exc}") from exc
    estimate_curve(vehicle.engine)
    return vehicle


def simulated_route(draft):
    """The draft route as the run sees it: events on the checkpoint grid, and none when they are off."""
    if draft.settings.use_events:
        return grid_route(draft.route, draft.settings.step_min_m)
    return grid_route(
        draft.route.model_copy(update={"events": [], "waves": []}),
        draft.settings.step_min_m,
    )


def make_request(draft, vehicle, project_id, run_id):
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
        "submitted_at": utc_now(),
        "draft": draft.model_dump(mode="json"),
        "vehicle": vehicle.model_dump(mode="json"),
        "effective_route": route_data(effective),
        "curve": {key: value for key, value in asdict(curve).items() if key != "rpms"},
        "assumptions": ASSUMPTIONS,
        "effective_settings": effective_settings,
    }


def require_current_model(request):
    if (
        request["model_version"] != MODEL_VERSION
        or request["optimizer_version"] != OPTIMIZER_VERSION
        or request["curve"]["method"] != CURVE_METHOD
    ):
        raise ValueError("This saved run uses a different simulation model.")


def resolved_inputs(request):
    require_current_model(request)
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


def compute(request, progress=None):
    authored, vehicle, route, curve = resolved_inputs(request)
    result = solve(
        authored.route,
        vehicle,
        authored.settings,
        effective=route,
        curve=curve,
        progress=progress,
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
    def writer(self):
        self.root.mkdir(parents=True, exist_ok=True)
        with FileLock(self.root / ".writer.lock", timeout=0):
            self.recover()
            yield self

    def recover(self):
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
    def _id(key):
        if not fullmatch(r"[0-9a-f]{32}", key):
            raise FileNotFoundError("Project, run, or vehicle was not found.")
        return key

    def project(self, key):
        path = self.projects_root / self._id(key)
        if not (path / "project.json").is_file():
            raise FileNotFoundError("Project was not found.")
        return path

    def run_folder(self, project, run):
        path = self.project(project) / "runs" / self._id(run)
        if not (path / "status.json").is_file():
            raise FileNotFoundError("Run was not found in this project.")
        require_current_model(read_json(path / "request.json"))
        return path

    def project_card(self, path):
        metadata = read_json(path / "project.json")
        try:
            vehicle_name = self.vehicle(self.draft(metadata["id"]).vehicle_id).name
        except (FileNotFoundError, ValueError):
            vehicle_name = None
        return {**metadata, "vehicle_name": vehicle_name}

    def projects(self):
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

    def delete_project(self, project):
        with self.lock:
            path = self.project(project)
            if any(item["status"] in PENDING for item in self.runs(project)):
                raise ValueError(
                    "Wait for this project's simulation to finish before deleting it."
                )
            deleted = self.root / "deleted-projects"
            deleted.mkdir(exist_ok=True)
            path.rename(deleted / project)

    def create_project(self, name, draft=None):
        key = uuid4().hex
        metadata = {"id": key, "name": name, "created_at": utc_now()}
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

    def runs(self, project):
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

    def draft(self, project):
        record = read_json(self.project(project) / "draft.json")
        # Retain editable projects created before the distance grid became adaptive.
        # A subsequent save writes the canonical schema. Saved runs have their own version gate.
        settings = record.get("settings", {})
        settings.pop("step_m", None)
        settings.pop("placement", None)
        if "use_route_targets" in settings:
            settings.setdefault("use_speed_targets", settings.pop("use_route_targets"))
        return Draft.model_validate(record)

    def save_draft(self, project, draft):
        with self.lock:
            vehicle = self.vehicle(draft.vehicle_id)
            validate_first_stop(simulated_route(draft), vehicle, draft.settings)
            atomic_json(
                self.project(project) / "draft.json", draft.model_dump(mode="json")
            )
        return draft

    def use_run(self, project, run):
        request = read_json(self.run_folder(project, run) / "request.json")
        draft = Draft.model_validate(request["draft"])
        original = parse_vehicle(request["vehicle"])
        with self.lock:
            try:
                exact = self.vehicle(draft.vehicle_id) == original
            except FileNotFoundError:
                exact = False
            if not exact:
                recovered = self.save_vehicle(original)
                draft.vehicle_id = recovered["id"]
            return self.save_draft(project, draft)

    def save_import(self, route, raw):
        """Keep an imported route and its raw provider responses locally."""
        key = f"{datetime.now(timezone.utc):%Y%m%dT%H%M%SZ}-{uuid4().hex[:8]}"
        folder = self.imports_root / key
        atomic_json(folder / "route.json", route_data(route))
        atomic_json(folder / "providers.json", raw)
        return key

    def cached_overpass(self, annotation):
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

    def vehicle(self, key):
        if key in BUILTIN_VEHICLES:
            return read_vehicle(
                DATA.joinpath(f"{key}.yaml").read_text(encoding="utf-8")
            )
        path = self.profiles_root / f"{self._id(key)}.yaml"
        return read_vehicle(path.read_text(encoding="utf-8"))

    def vehicles(self):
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

    def save_vehicle(self, vehicle, key=None):
        estimate_curve(vehicle.engine)
        if key is None:
            key = uuid4().hex
        else:
            self._id(key)
            if not (self.profiles_root / f"{key}.yaml").is_file():
                raise FileNotFoundError("Custom vehicle profile was not found.")
        atomic_text(
            self.profiles_root / f"{key}.yaml",
            yaml.safe_dump(
                vehicle.model_dump(mode="json", exclude_none=True),
                sort_keys=False,
                allow_unicode=True,
            ),
        )
        return {"id": key, "builtin": False, "vehicle": vehicle}

    @staticmethod
    def set_status(folder, status, phase, message=None, progress=None):
        record = {
            **status,
            "status": phase,
            "updated_at": utc_now(),
            "message": message,
        }
        record.pop("progress", None)
        if progress is not None:
            record["progress"] = progress
        atomic_json(folder / "status.json", record)
        return record

    def submit(self, project, draft):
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

    def execute(self, project, run):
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

    def __init__(self, store, folder, status):
        self.store = store
        self.folder = folder
        self.status = status
        self.stage = None
        self.written = None

    def __call__(self, stage, done, total):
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
    def __init__(self, store):
        self.store = store
        self.slots = BoundedSemaphore(5)
        self.executor = ThreadPoolExecutor(max_workers=1)

    def submit(self, project, draft):
        if not self.slots.acquire(blocking=False):
            raise ValueError("The local run queue is full.")
        try:
            status = self.store.submit(project, draft)
            future = self.executor.submit(self.store.execute, project, status["id"])
        except BaseException:
            self.slots.release()
            raise

        def release(done):
            self.slots.release()
            if not done.cancelled() and (error := done.exception()):
                LOGGER.error(
                    "The run worker could not persist status for %s",
                    status["id"],
                    exc_info=error,
                )

        future.add_done_callback(release)
        return status

    def close(self):
        self.executor.shutdown(wait=True, cancel_futures=True)
