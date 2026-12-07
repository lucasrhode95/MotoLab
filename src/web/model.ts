export type Objective = "economy" | "performance" | "balanced";
export type Stage = "queued" | "running" | "completed" | "infeasible" | "failed" | "interrupted";
export type SpeedField = "min_speed_mps" | "reference_speed_mps" | "max_speed_mps";
export type Field = SpeedField | "elevation_m" | "temperature_k" | "headwind_mps" | "curvature_per_m";
export type Conditions = Partial<Record<Field, number | null>> & {
  pressure_pa?: number | null; sea_level_pressure_pa?: number | null;
  rain_age_hours?: number | null;
};
export type RoadCondition = "forecast" | "dry" | "wet";
export type RoadConditionOverride = { start_m: number; end_m: number; condition: "dry" | "wet" };
export type MinSpeedOverride = { start_m: number; end_m: number; min_speed_mps: number };
export type Point = Conditions & { distance_m: number };
export type Track = [number, number, number][];
export type MappedSpeedLimit = { distance_m: number; max_speed_mps?: number | null; reverse_max_speed_mps?: number | null };
export type RouteEvent = {
  distance_m: number; kind: "traffic_light" | "stop_sign" | "give_way" | "level_crossing";
  mode?: "probabilistic" | "open" | "closed" | null;
  closed_s?: number | null; open_s?: number | null; probability_closed?: number | null;
  amber_s?: number | null; countdown?: boolean;
  wait_s?: number | null; source: string;
};
export type Route = {
  osm_data_status?: "live" | "cached" | "unavailable" | null;
  road_condition?: RoadCondition;
  road_condition_overrides?: RoadConditionOverride[];
  min_speed_overrides?: MinSpeedOverride[];
  schema_version: 1;
  name?: string | null;
  length_m: number;
  time_goal_s?: number | null;
  defaults: Conditions;
  points: Point[];
  events: RouteEvent[];
  source?: string;
  track?: Track;
  min_speed_fraction: number;
  speed_limits?: MappedSpeedLimit[];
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
  rain_lookback_hours: number;
  continuous_speeds: "auto" | "on" | "off";
  event_visibility_m: number;
  signal_bucket_s: number;
  stop_deceleration_mps2: number;
  signal_state_limit: number;
  signal_draws: number;
  signal_seed: number;
  traffic_light_closed_s: number;
  traffic_light_open_s: number;
  traffic_light_probability_closed: number;
  traffic_light_wait_s: number;
  stop_sign_wait_s: number;
  payload_kg: number;
  initial_fuel_l: number | null;
  use_speed_targets: boolean;
  fuel_weight: number;
  below_weight: number;
  above_weight: number;
  reference_weight: number;
  reference_deadband: number;
};

export function mappedLimitValues(route: Route, ratio: number): [number, number][] {
  const entries = route.speed_limits ?? [];
  if (!entries.length) return [];
  const values: [number, number][] = entries.map(entry =>
    [entry.distance_m, entry.max_speed_mps == null ? NaN : entry.max_speed_mps * 3.6 * ratio]);
  values.push([route.length_m, values.at(-1)![1]]);
  return values;
}

/** One minimum-speed section per run of mapped limits at or above a threshold. */
export function sectionsFromLimits(route: Route, limitKmh: number, minimumKmh: number): MinSpeedOverride[] {
  const entries = route.speed_limits ?? [];
  const threshold = limitKmh / 3.6;
  const minimum = minimumKmh / 3.6;
  const runs: MinSpeedOverride[] = [];
  for (let index = 0; index < entries.length; index++) {
    const start = entries[index].distance_m;
    const end = entries[index + 1]?.distance_m ?? route.length_m;
    const limit = entries[index].max_speed_mps;
    if (limit == null || limit < threshold || end <= start) continue;
    const last = runs.at(-1);
    if (last && last.end_m === start) last.end_m = end;
    else runs.push({ start_m: start, end_m: end, min_speed_mps: minimum });
  }
  return runs;
}

function mappedLimitAt(route: Route, distance: number): number | null {
  let value: number | null = null;
  for (const entry of route.speed_limits ?? []) if (entry.distance_m <= distance) value = entry.max_speed_mps ?? null; else break;
  return value;
}

function speedSteps(route: Route, field: "min_speed_mps" | "max_speed_mps"): [number, number][] {
  const values = new Map<number, number>();
  const baseline = route.defaults[field];
  if (baseline != null) values.set(0, baseline);
  for (const point of route.points) if (point[field] != null) values.set(point.distance_m, point[field]!);
  const sorted = [...values].sort((left, right) => left[0] - right[0]);
  const last = sorted.at(-1);
  if (last && !values.has(route.length_m)) sorted.push([route.length_m, last[1]]);
  return sorted;
}

function stepValue(samples: [number, number][], distance: number): number | null {
  let value: number | null = null;
  for (const [x, y] of samples) if (x <= distance) value = y; else break;
  return value;
}

/** Effective minimum speed (km/h): a section's value capped at the local maximum, else the usual minimum. */
export function effectiveMinimumValues(route: Route): [number, number][] {
  const limits = route.speed_limits ?? [];
  const sections = route.min_speed_overrides ?? [];
  const edges = new Set<number>([0, route.length_m]);
  for (const entry of limits) edges.add(entry.distance_m);
  for (const section of sections) { edges.add(section.start_m); edges.add(section.end_m); }
  if (!limits.length) for (const point of route.points) edges.add(point.distance_m);
  const minima = speedSteps(route, "min_speed_mps");
  const maxima = speedSteps(route, "max_speed_mps");
  return [...edges].sort((left, right) => left - right).map((distance): [number, number] => {
    const maximum = limits.length ? mappedLimitAt(route, distance) : stepValue(maxima, distance);
    const section = sections.find(item => item.start_m <= distance && distance < item.end_m);
    if (section) return [distance, (maximum == null ? section.min_speed_mps : Math.min(section.min_speed_mps, maximum)) * 3.6];
    const minimum = limits.length ? (maximum == null ? NaN : maximum * route.min_speed_fraction) : stepValue(minima, distance);
    return [distance, minimum == null ? NaN : minimum * 3.6];
  });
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
export type ImportStep = {
  key: ImportStepKey; state: ImportStepState;
  done: number | null; total: number | null; note: string | null;
};
export type ImportJob = {
  status: "running" | "completed" | "failed";
  steps: ImportStep[];
  result: { route: Route; import_id: string; event_import_warning?: string | null } | null;
  error: string | null;
};
export type ProjectDetail = { project: Project; draft: Draft; runs: Run[] };
export type PowerUnit = "cv" | "kW" | "hp";
export type TorqueUnit = "kgf_m" | "Nm";
type Drivability = {
  lug_ceiling_fraction: number; tip_in_cycles: number; tip_in_lag_s: number; tip_in_enrichment: number;
};
export type FuelSystem = Drivability & ({
  kind: "carburetor"; part_load_equivalence: number; idle_equivalence: number;
  full_load_equivalence: number; jetting_air_density_kg_m3: number;
} | {
  kind: "injection"; part_load_equivalence: number; idle_equivalence: number;
  full_load_equivalence: number; fuel_cut_rpm: number | null;
});
export type Vehicle = {
  schema_version: 3;
  kind: "motorcycle" | "car";
  name: string;
  description: string;
  engine: {
    displacement_cc: number; idle_rpm: number; redline_rpm: number; fuel_system: FuelSystem;
    indicated_efficiency: number; closed_pumping_mep_bar: number; crank_inertia_kg_m2: number; accessory_power_w: number;
    friction: { constant_bar: number; per_krpm_bar: number; per_krpm2_bar: number };
    peak_power: { value: number; unit: PowerUnit; rpm: number } | null;
    peak_torque: { value: number; unit: TorqueUnit; rpm: number } | null;
    samples: { rpm: number; torque_nm?: number | null; power_w?: number | null }[];
  };
  drivetrain: {
    primary_ratio: number; final_ratio: number; gears: number[]; efficiency: number; shift_time_s: number; click_time_s: number; clutch_capacity_nm: number; clutch_engage_s: number;
  };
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
export type Profile = { id: string; builtin: boolean; vehicle: Vehicle; error?: never } | { id: string; error: string };
export type RunRequest = { draft: Draft; vehicle: Vehicle; assumptions: string[]; effective_route: Route; effective_settings: { initial_fuel_l: number | null } };
export type RunInfo = { status: Run; request: RunRequest };
export type Sample = {
  distance_m: number; time_s: number; speed_mps: number; gear: number; fuel_kg: number;
  rpm?: number; load?: number; throttle?: number; brake?: number; fuel_kg_s?: number; clutch?: boolean;
  lateral_accel_mps2?: number; lateral_grip_fraction?: number; combined_grip_fraction?: number;
  wet_road?: boolean; effective_grip_coefficient?: number;
};
export type SignalColour = "green" | "amber" | "red";
export type SignalTimeline = {
  distance_m: number; arrival_s: number; departure_s: number; arrival_colour: SignalColour;
  changes: [number, SignalColour][];
};
type SignalStatistics = { travel_time_s: number; fuel_l: number; score: number };
export type ScenarioTrace = {
  signal_spread?: Result["signal_spread"];
  feasible: boolean; reason?: string | null; expected_weight?: number;
  signal_seed?: number; signal_timeline?: SignalTimeline[];
  summary?: {
    distance_m: number; travel_time_s: number; fuel_kg?: number; fuel_l: number;
    max_speed_mps: number; finish_speed_mps: number; event_wait_s?: number;
    engine_off_wait_s?: number; event_stops?: number; start_stop_restarts?: number;
    restart_fuel_l?: number; acceleration_to_50_kph_s: number | null;
    clutch_slip_s: number; clutch_slip_j: number; declutched_time_s?: number;
    clutch_engagements?: number; launch_rpm: number | null;
  };
  solver?: { name: string; status: "optimal" | "feasible" | "infeasible"; objective?: number; best_bound?: number; control_intervals?: number; interval_budget?: number; speed_step_mps?: number; detail?: string };
  plan?: Record<string, unknown>[]; telemetry?: Sample[];
  rpm_trace?: (Pick<Sample, "distance_m" | "time_s" | "speed_mps"> & { rpm: number; clutch: boolean })[];
  shifts?: { time_s: number; distance_m: number; gear: number }[];
  speed_tracking?: Result["speed_tracking"];
  goal?: Result["goal"];
};
export type Result = {
  request: RunRequest;
  feasible: boolean;
  reason: string | null;
  solver?: {
    name: string;
    status: "optimal" | "feasible" | "infeasible";
    objective?: number;
    best_bound?: number;
    control_intervals?: number;
    interval_budget?: number;
    speed_step_mps?: number;
    detail?: string;
  };
  summary?: {
    distance_m: number; travel_time_s: number; fuel_l: number; max_speed_mps: number;
    finish_speed_mps: number; acceleration_to_50_kph_s: number | null;
    clutch_slip_s: number; clutch_slip_j: number; declutched_time_s?: number; clutch_engagements?: number;
    event_wait_s?: number; engine_off_wait_s?: number; event_stops?: number;
    start_stop_restarts?: number; restart_fuel_l?: number;
    launch_rpm: number | null;
  };
  speed_tracking?: {
    below_s: number; above_s: number; max_below_mps: number; max_above_mps: number; reference_rmse_mps: number;
  } | null;
  goal?: { target_s: number; difference_s: number } | null;
  telemetry?: Sample[];
  rpm_trace?: (Pick<Sample, "distance_m" | "time_s" | "speed_mps"> & { rpm: number; clutch: boolean })[];
  shifts?: { time_s: number; distance_m: number; gear: number }[];
  expected?: { travel_time_s: number | null; fuel_kg: number | null; fuel_l: number | null; score: number | null; evaluation: string; goal?: { target_s: number; difference_s: number } };
  scenarios?: Record<"all_open" | "all_closed" | "most_likely", ScenarioTrace>;
  signal_spread?: { draws: number; mean: SignalStatistics; p10: SignalStatistics; p90: SignalStatistics };
};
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
  link.download = "motolab-route.json";
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 500);
}
