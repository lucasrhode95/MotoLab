export type Objective = "economy" | "performance" | "balanced";
export type Stage = "queued" | "running" | "completed" | "infeasible" | "failed" | "interrupted";
export type SpeedField = "min_speed_mps" | "reference_speed_mps" | "max_speed_mps";
export type Field = SpeedField | "elevation_m" | "temperature_k" | "headwind_mps" | "curvature_per_m";
type Conditions = Partial<Record<Field, number | null>> & {
  pressure_pa?: number | null; sea_level_pressure_pa?: number | null;
};
export type RoadCondition = "dry" | "wet";
/** Where a point switches its speed target off: before it, after it, or nowhere (null). */
export type TargetOff = "before" | "after";
export type SpeedOffField = "min_speed_off" | "reference_speed_off" | "max_speed_off";
export type Point = Conditions & Partial<Record<SpeedOffField, TargetOff | null>> & {
  distance_m: number;
  /** Dry or wet from this point until the next one that sets it; the first also covers the start. */
  road_condition?: RoadCondition | null;
  /** Hours since rain on a wet point; blank is 0, fully wet. */
  rain_age_hours?: number | null;
};
export type Track = [number, number, number][];
export type RouteEvent = {
  distance_m: number; kind: "traffic_light" | "stop_sign" | "give_way" | "level_crossing";
  mode?: "probabilistic" | "open" | "closed";
  cycle_s?: number | null; green_share?: number | null;
  probability_closed?: number | null;
  amber_s?: number | null; countdown?: boolean;
  wait_s?: number | null; wave?: string | null; source: string;
};
/** Lights timed so a rider at speed_mps meets green after the head light. */
export type Wave = { name: string; speed_mps: number };
/** A stop chosen on the map, at its distance along the track. A 0 s wait passes through. */
export type Waypoint = { distance_m: number; wait_s: number };
export type Route = {
  osm_data_status?: "live" | "cached" | "unavailable" | null;
  /** Dry or wet for the whole route, in place of the points' road condition. */
  road_condition_override?: RoadCondition | null;
  /** Hours since rain for a wet override; blank is 0, fully wet. */
  rain_age_override_hours?: number | null;
  schema_version: 1;
  name?: string | null;
  length_m: number;
  time_goal_s?: number | null;
  defaults: Conditions;
  points: Point[];
  events: RouteEvent[];
  waves?: Wave[];
  /** The map stops in route order; the map page reopens with them. */
  waypoints?: Waypoint[];
  /** The share of each mapped limit that became a minimum speed; the map page reopens with it. */
  min_speed_fraction?: number | null;
  usual_speed_fraction?: number | null;
  source?: string;
  track?: Track;
};
export type Settings = {
  objective: Objective;
  step_min_m: number;
  step_max_m: number;
  interval_budget: number | null;
  launch_release_time_s: number | null;
  launch_max_accel_mps2: number | null;
  start_speed_mps: number;
  finish: "rolling" | "stop" | "start_speed";
  speed_step_mps: number;
  clutch_penalty_ml: number;
  brake_threshold: number | null;
  corner_threshold: number | null;
  high_rpm_threshold: number;
  lug_ceiling_fraction: number | null;
  lug_load_threshold: number;
  wet_grip_multiplier: number;
  drying_time_hours: number;
  event_visibility_m: number;
  signal_bucket_s: number;
  stop_deceleration_mps2: number;
  signal_state_limit: number;
  signal_draws: number;
  signal_seed: number;
  traffic_light_cycle_s: number;
  traffic_light_green_share: number;
  traffic_light_wait_s: number;
  stop_sign_wait_s: number;
  payload_kg: number;
  initial_fuel_l: number | null;
  cold_start_m: number | null;
  use_speed_targets: boolean;
  use_events: boolean;
  fuel_weight: number;
  below_weight: number;
  above_weight: number;
  reference_weight: number;
  reference_deadband: number;
};

export const speedFields = ["min_speed_mps", "reference_speed_mps", "max_speed_mps"] as const;
export const isSpeedField = (field: string): field is SpeedField => (speedFields as readonly string[]).includes(field);
export const offField = (field: SpeedField) => field.replace(/_mps$/, "_off") as SpeedOffField;

/** The points that set one speed target, in route order. */
function targetPoints(route: Route, field: SpeedField) {
  return route.points.filter(point => point[field] != null);
}

/**
 * A speed target's value at a distance, or null where it is unset or switched off.
 * A value holds until the next point, and the first value also covers the stretch before it.
 */
export function speedTargetAt(route: Route, field: SpeedField, distance: number): number | null {
  const points = targetPoints(route, field);
  if (!points.length) return null;
  const off = offField(field);
  const index = points.findLastIndex(point => point.distance_m <= distance);
  if (index < 0) return points[0][off] === "before" ? null : points[0][field]!;
  if (points[index][off] === "after" || points[index + 1]?.[off] === "before") return null;
  return points[index][field]!;
}

/** Step samples of one speed target in km/h, with NaN where it is switched off. */
export function speedTargetValues(route: Route, field: SpeedField): [number, number][] {
  const points = targetPoints(route, field);
  if (!points.length) return [];
  const off = offField(field);
  const kmh = (point: Point, isOff: boolean) => isOff ? NaN : point[field]! * 3.6;
  const values: [number, number][] = [];
  if (points[0].distance_m > 0) values.push([0, kmh(points[0], points[0][off] === "before")]);
  points.forEach((point, index) => values.push([point.distance_m, kmh(point, point[off] === "after" || points[index + 1]?.[off] === "before")]));
  if (points.at(-1)!.distance_m < route.length_m) values.push([route.length_m, values.at(-1)![1]]);
  return values;
}

/** Route distance (m) where a speed target applies. */
export function speedTargetCoverage(route: Route, field: SpeedField) {
  const values = speedTargetValues(route, field);
  return values.reduce((total, [distance, value], index) =>
    total + (Number.isFinite(value) && index + 1 < values.length ? values[index + 1][0] - distance : 0), 0);
}

export type Draft = { route: Route; vehicle_id: string; settings: Settings };
export type Project = { id: string; name: string; created_at: string; vehicle_name: string | null };
export type RunProgress = { stage: string; done: number; total: number };
export type Run = {
  id: string; number: number; status: Stage; objective: Objective; created_at: string; message: string | null;
  progress?: RunProgress | null;
};
export type ImportStepState = "pending" | "running" | "done" | "skipped" | "failed";
export type ImportStepKey = "route" | "map" | "elevation" | "weather" | "assemble";
type ImportStep = {
  key: ImportStepKey; state: ImportStepState;
  done: number | null; total: number | null; note: string | null;
};
export type ImportJob = {
  status: "running" | "completed" | "failed";
  steps: ImportStep[];
  result: { route: Route; import_id: string; event_import_warning?: string | null } | null;
  error: string | null;
};
export type ProjectDetail = {
  project: Project; draft: Draft; runs: Run[];
  /** The newest run used exactly this draft, so replacing the draft loses nothing. */
  draft_was_run: boolean;
};
export type PowerUnit = "cv" | "kW" | "hp";
export type TorqueUnit = "kgf_m" | "Nm";
type Drivability = {
  lug_ceiling_fraction: number; tip_in_cycles: number; tip_in_lag_s: number; tip_in_enrichment: number;
  idle_blend_air: number; enrich_above_air: number;
};
export type FuelSystem = Drivability & ({
  kind: "carburetor"; part_load_equivalence: number; idle_equivalence: number;
  full_load_equivalence: number; jetting_air_density_kg_m3: number;
} | {
  kind: "injection"; part_load_equivalence: number; idle_equivalence: number;
  full_load_equivalence: number; fuel_cut_rpm: number | null;
});
type Gearing = {
  primary_ratio: number; final_ratio: number; gears: number[]; efficiency: number; drag_nm: number; drag_nm_per_krpm: number;
};
export type Gearbox = Gearing & ({
  kind: "manual"; shift_time_s: number; click_time_s: number; clutch_capacity_nm: number; clutch_engage_s: number; clutch_sync_max_s: number;
} | {
  kind: "automatic"; stall_rpm: number; stall_torque_ratio: number; lockup_rpm: number; lockup_from_gear: number;
  converter: { speed_ratio: number; gain_share: number; engine_speed: number }[];
  shift_map: { pedal: number; up: number; down: number }[];
  upshift_redline_share: number; pedal_at_no_load: number;
});
export type Vehicle = {
  schema_version: 4;
  kind: "motorcycle" | "car";
  name: string;
  description: string;
  engine: {
    displacement_cc: number; cylinders: number; compression_ratio: number; idle_rpm: number; redline_rpm: number; fuel_system: FuelSystem;
    indicated_efficiency: number | null; closed_pumping_mep_bar: number; crank_inertia_kg_m2: number; accessory_power_w: number;
    wall_heat_share: number; limiter_range_rpm: number; lowest_pull_rpm: number | null;
    catalog_curve: { idle_torque_share: number; redline_torque_share: number; redline_power_share: number };
    cold_start: { extra_fuel_at_0c: number; no_extra_at_c: number; warm_after_km: number };
    friction: { constant_bar: number; per_krpm_bar: number; per_krpm2_bar: number };
    peak_power: { value: number; unit: PowerUnit; rpm: number } | null;
    peak_torque: { value: number; unit: TorqueUnit; rpm: number } | null;
    samples: { rpm: number; torque_nm?: number | null; power_w?: number | null }[];
  };
  drivetrain: Gearbox;
  chassis: {
    reference_mass_kg: number; mass_basis: "running_order" | "dry"; reference_fuel_l: number;
    operating_fluids_kg: number; tank_l: number; wheel_inertia_kg_m2: number; wheel_radius_m: number; drag_area_m2: number;
    rolling_coefficient: number; grip_coefficient: number; brake_limit_mps2: number;
    rear_share: number; cg_height_m: number; wheelbase_m: number;
    drive_axle?: "front" | "rear" | "all";
  };
  fuel: { name: string; density_kg_l: number; lower_heating_value_mj_kg: number };
  start_stop: { enabled: boolean; minimum_stop_s: number; restart_fuel_idle_s: number };
  sources: string;
};
/** Vehicles and parts a new profile starts from. */
export type Starters = { vehicles: Vehicle[]; fuel_systems: FuelSystem[]; gearboxes: Gearbox[] };
export type Profile = { id: string; builtin: boolean; vehicle: Vehicle; error?: never } | { id: string; vehicle?: never; error: string };
type RunRequest = { draft: Draft; vehicle: Vehicle; assumptions: string[]; effective_route: Route; effective_settings: { initial_fuel_l: number | null } };
export type RunInfo = { status: Run; request: RunRequest };
export type Sample = {
  distance_m: number; time_s: number; speed_mps: number; gear: number; fuel_kg: number;
  rpm: number; load: number; brake: number; fuel_kg_s: number; clutch: boolean; shifting: boolean;
  lateral_accel_mps2: number; lateral_grip_fraction: number; combined_grip_fraction: number;
  /** Missing while the vehicle waits at a stop. */
  wet_road?: boolean; effective_grip_coefficient?: number;
};
type SignalColour = "green" | "amber" | "red";
type SignalTimeline = {
  distance_m: number; arrival_s: number; departure_s: number; arrival_colour: SignalColour;
  changes: [number, SignalColour][];
};
type SignalStatistics = { travel_time_s: number; fuel_l: number; score: number };
type Goal = { target_s: number; difference_s: number };
export type SignalSpread = { draws: number; mean: SignalStatistics; p10: SignalStatistics; p90: SignalStatistics };
/** One complete trip along the route. */
export type Trip = {
  feasible: true;
  solver: {
    name: string; status: "optimal" | "feasible"; objective: number; best_bound?: number | null;
    control_intervals: number; detail?: string;
    /** Speed step near the best plan, when finer steps improved it. */
    finest_speed_step_mps?: number;
  };
  summary: {
    distance_m: number; travel_time_s: number; fuel_l: number; max_speed_mps: number;
    finish_speed_mps: number; acceleration_to_50_kph_s: number | null;
    clutch_slip_s: number; clutch_slip_j: number; unlocked_time_s: number; clutch_engagements: number;
    event_wait_s: number; engine_off_wait_s: number; start_stop_restarts: number; restart_fuel_l: number;
    launch_rpm: number | null;
  };
  telemetry: Sample[];
  rpm_trace: Pick<Sample, "distance_m" | "time_s" | "speed_mps" | "rpm" | "clutch">[];
  shifts: { time_s: number; distance_m: number; gear: number }[];
  /** Only on a long trip that burns more than it starts with. */
  fuel_stop?: { needed_l: number; start_l: number };
  /** Only with speed targets. */
  speed_tracking?: {
    below_s: number; above_s: number; max_below_mps: number; max_above_mps: number; reference_rmse_mps: number;
  };
  /** Only with an arrival target. */
  goal?: Goal;
  /** Only on routes with traffic lights. */
  signal_seed?: number;
  signal_timeline?: SignalTimeline[];
};
export type NoTrip = { feasible: false; reason: string };
export type Scenario = "sampled" | "all_green" | "worst";
/** What a route with traffic lights adds: many trips instead of one. */
export type SignalResult = {
  expected: { travel_time_s: number; fuel_l: number; score: number; evaluation: string; goal?: Goal };
  scenarios: Record<Scenario, Trip | NoTrip>;
  signal_spread: SignalSpread;
};
export type Result = { request: RunRequest } & (NoTrip | Trip & Partial<SignalResult>);
export const objectiveLabel: Record<Objective, string> = { economy: "Economy", performance: "Performance", balanced: "Balanced" };
export const isPending = (stage: Stage) => stage === "queued" || stage === "running";
export const projectPath = (id: string) => `/projects/${id}`;
export const runPath = (id: string, run: string) => `${projectPath(id)}/runs/${run}`;
export const number = (value: number, digits = 1) => new Intl.NumberFormat(undefined, { maximumFractionDigits: digits }).format(value);
export const bounds = (value: number, low: number, high: number) => Math.min(high, Math.max(value, low));

export async function api<T>(path: string, method = "GET", body?: unknown, signal?: AbortSignal): Promise<T> {
  const response = await fetch(`/api${path}`, {
    method, signal, cache: "no-store",
    headers: body === undefined ? undefined : { "Content-Type": "application/json" },
    body: body === undefined ? undefined : JSON.stringify(body),
  });
  const json = await response.json();
  if (!response.ok) {
    const message = Array.isArray(json.detail)
      ? json.detail.map((issue: {loc: string[]; msg: string}) => `${issue.loc.slice(1).join(".")} — ${issue.msg}`).join("\n")
      : json.detail ?? response.statusText;
    throw new Error(message);
  }
  return json as T;
}

export function downloadRoute(route: Route) {
  const file = new Blob([JSON.stringify(route, null, 2) + "\n"], { type: "application/json" });
  const url = URL.createObjectURL(file);
  const link = document.createElement("a");
  link.href = url;
  link.download = "motor-lab-route.json";
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 500);
}
