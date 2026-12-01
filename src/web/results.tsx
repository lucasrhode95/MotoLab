import { useEffect, useState } from "react";
import { Balloon, Numeric } from "./inputs";
import { customized, simulationGroups } from "./advanced";
import { RouteMap } from "./routemap";
import { Axis, Chart, chartColors, percentIn, useZoom, visibleIn, ZoomBar, ZoomControls } from "./chart";
import type { Detail, Series, View } from "./chart";
import { api, bounds, effectiveMinimumValues, isPending, mappedLimitValues, number, objectiveLabel, runPath } from "./model";
import type { Project, Result, Run, RunProgress, Sample, ScenarioTrace, Settings } from "./model";

function elapsed(value: number) {
  const seconds = Math.round(value);
  return `${Math.floor(seconds / 60)}m ${seconds % 60}s`;
}

const stageLabels: Record<string, string> = {
  graph: "Building route graph",
  glides: "Precomputing glides",
  path: "Finding the best path",
  pricing: "Fitting time and fuel limits",
  policy: "Planning for traffic lights",
  refine: "Refining speeds",
  draws: "Sampling trips",
};

/** What the solver is doing right now, and how far it has got. */
function RunProgressBar({ progress }: { progress?: RunProgress | null }) {
  if (!progress) return null;
  const label = stageLabels[progress.stage] ?? progress.stage;
  const { done, total } = progress;
  if (total <= 1) return <div className="run-progress">
    <p><strong>{label}</strong></p>
    <div className="progress-track indeterminate" role="progressbar" aria-label={label} />
  </div>;
  const percent = Math.round(100 * bounds(done / total, 0, 1));
  return <div className="run-progress">
    <p><strong>{label} · {percent}%</strong></p>
    <div className="progress-track" role="progressbar" aria-label={label}
      aria-valuemin={0} aria-valuemax={total} aria-valuenow={done}>
      <div className="progress-fill" style={{ width: `${percent}%` }} />
    </div>
  </div>;
}

/** Converts a position between the distance and time axes along the plan. */
function convert(samples: Pick<Sample, "distance_m" | "time_s" | "speed_mps">[], position: number, toTime: boolean) {
  const from = (s: typeof samples[number]) => toTime ? s.distance_m : s.time_s;
  const to = (s: typeof samples[number]) => toTime ? s.time_s : s.distance_m;
  let low = 0, high = samples.length;
  while (low < high) {
    const middle = (low + high) >>> 1;
    if (from(samples[middle]) < position) low = middle + 1;
    else high = middle;
  }
  const index = low;
  if (index === 0) return to(samples[0]);
  if (index === samples.length) return to(samples.at(-1)!);
  const [a, b] = [samples[index - 1], samples[index]];
  const share = from(b) === from(a) ? 0 : (position - from(a)) / (from(b) - from(a));
  if (!toTime && a.speed_mps + b.speed_mps > 0) {
    const distanceShare = share * (2 * a.speed_mps + share * (b.speed_mps - a.speed_mps)) / (a.speed_mps + b.speed_mps);
    return a.distance_m + distanceShare * (b.distance_m - a.distance_m);
  }
  return to(a) + share * (to(b) - to(a));
}

/** Three evenly spaced round ticks covering the values visible in a zoomed view. */
function fitTicks(series: Series[], [start, end]: View, fallback: number[]) {
  let low = Infinity;
  let high = -Infinity;
  for (const line of series) line.values.forEach(([x, y], i, values) => {
    if (!Number.isFinite(y)) return;
    // Include the neighbours just outside the view so edge segments stay inside the plot.
    if (x >= start && x <= end || values[i + 1]?.[0] > start && x < start || values[i - 1]?.[0] < end && x > end) {
      low = Math.min(low, y);
      high = Math.max(high, y);
    }
  });
  if (!Number.isFinite(low)) return fallback;
  const spread = Math.max(high - low, Math.abs(high) * 0.02, 1e-6);
  const magnitude = 10 ** Math.floor(Math.log10(spread / 2));
  for (const factor of [1, 2, 2.5, 5, 10, 20]) {
    const step = factor * magnitude;
    const first = Math.floor(low / step) * step;
    if (first + 2 * step >= high) return [first, first + step, first + 2 * step];
  }
  return fallback;
}

type Phase = { kind: string; start: number; end: number; distance: number; seconds: number; fuel: number };

/** What the rider is doing over one control interval. */
function riding(sample: Sample) {
  if (sample.clutch === false) return "Gliding, declutched";
  if ((sample.brake ?? 0) > 1e-3) return "Braking";
  if ((sample.load ?? sample.throttle ?? 1) <= 1e-3) return sample.fuel_kg_s === 0 ? "Coasting in gear, fuel cut" : "Coasting in gear";
  return "Powered";
}

/** Merges consecutive intervals with the same riding mode into phases. */
function phases(samples: Sample[], byTime: boolean): Phase[] {
  const x = (s: Sample) => byTime ? s.time_s : s.distance_m;
  const result: Phase[] = [];
  for (let i = 0; i + 1 < samples.length; i++) {
    const [a, b] = [samples[i], samples[i + 1]];
    const kind = riding(a);
    const step = { distance: b.distance_m - a.distance_m, seconds: b.time_s - a.time_s, fuel: b.fuel_kg - a.fuel_kg };
    const last = result.at(-1);
    if (last?.kind === kind) {
      last.end = x(b); last.distance += step.distance; last.seconds += step.seconds; last.fuel += step.fuel;
    } else result.push({ kind, start: x(a), end: x(b), ...step });
  }
  return result;
}

function yTicks(max: number) {
  const magnitude = 10 ** Math.floor(Math.log10(Math.max(1, max) / 2));
  const step = ([1, 2, 2.5, 5, 10].find(factor => 2 * magnitude * factor >= max) ?? 10) * magnitude;
  return [0, step, step * 2];
}

export function Results({ project, run, result, defaults, edit }: { project: Project; run?: Run; result?: Result; defaults: Settings; edit: () => void }) {
  const [cursor, setCursor] = useState<number | null>(null);
  const [byTime, setByTime] = useState(false);
  const [scenario, setScenario] = useState<"most_likely" | "all_open" | "all_closed">("most_likely");
  const [draw, setDraw] = useState<{ runId: string; index: number; trace: ScenarioTrace }>();
  const [drawing, setDrawing] = useState(false);
  const [drawError, setDrawError] = useState("");
  const [sampleCount, setSampleCount] = useState<number>();
  const [sampleSeed, setSampleSeed] = useState<number>();
  const cycleRun = Boolean(result?.signal_spread);
  useEffect(() => { setScenario("most_likely"); setDraw(undefined); setDrawError(""); setSampleCount(undefined); setSampleSeed(undefined); }, [run?.id]);
  useEffect(() => { if (cycleRun) setByTime(true); }, [cycleRun, run?.id]);
  const activeDraw = draw && draw.runId === run?.id ? draw : undefined;
  const selected = (scenario === "most_likely" ? activeDraw?.trace : undefined)
    ?? result?.scenarios?.[scenario] ?? result;
  const summaryLength = selected?.summary ? (byTime ? selected.summary.travel_time_s : selected.summary.distance_m) : 1;
  const zoom = useZoom(summaryLength);
  if (!run) return <div className="workspace empty-state"><div className="panel">
    <h2>No simulation results yet</h2><p>Set up a fixed route and run a simulation to see a riding plan here.</p>
    <button className="primary" onClick={edit}>Open route settings</button>
  </div></div>;
  const href = `/api${runPath(project.id, run.id)}`;
  if (isPending(run.status)) return <div className="workspace empty-state"><div className="panel" role="status">
    <h2><span className="spinner" />{run.status === "queued" ? "Simulation queued" : "Computing riding plan"}</h2>
    <p>Run {run.number} · {objectiveLabel[run.objective]}</p>
    {run.status === "queued" ? <p>Waiting in the queue</p> : <RunProgressBar progress={run.progress} />}
    <a href={`${href}/route`}>Export as JSON</a>
  </div></div>;
  if (run.status !== "completed") return <div className="workspace empty-state"><div className="panel">
    <h2>{run.status === "infeasible" ? "No feasible riding plan" : run.status === "interrupted" ? "Simulation interrupted" : "Simulation failed"}</h2>
    <p>{run.message ?? result?.reason}</p>
    <div className="actions"><a href={`${href}/route`}>Export as JSON</a>{result && <a href={`${href}/result`} download="motolab-result.json">Download result</a>}</div>
  </div></div>;
  if (!result) return <div className="workspace empty-state"><div className="panel" role="status"><h2>Loading saved result</h2></div></div>;
  const scenarioResult = selected ?? result;
  const bankSize = result.signal_spread?.draws ?? 0;
  const firstSeed = result.request.draft.settings.signal_seed;
  const selectedSeed = sampleSeed ?? activeDraw?.trace.signal_seed ?? firstSeed;
  const selectedIndex = (selectedSeed - firstSeed + 2 ** 32) % (2 ** 32);
  const draws = sampleCount ?? bankSize;
  const spread = activeDraw?.trace.signal_spread ?? result.signal_spread;
  const openSample = async (index: number) => {
    if (index < 0 || index >= bankSize) return;
    setDrawing(true);
    setDrawError("");
    try {
      const trace = await api<ScenarioTrace>(`${runPath(project.id, run.id)}/signal-draw/${index}?draws=${draws}`);
      setDraw({ runId: run.id, index, trace });
      setSampleSeed(undefined);
      setCursor(null);
    } catch (error) {
      setDrawError(error instanceof Error ? error.message : "The sampled trip could not be opened.");
    } finally {
      setDrawing(false);
    }
  };
  const redraw = () => {
    if (bankSize < 2) return;
    return openSample(((activeDraw?.index ?? 0) + 1 + Math.floor(Math.random() * (bankSize - 1))) % bankSize);
  };
  const signalLabel = (key: typeof scenario) => cycleRun
    ? key === "all_open" ? "All green on arrival" : key === "all_closed" ? "Worst sampled" : "Sampled trip"
    : key === "all_open" ? "All open" : key === "all_closed" ? "All closed" : "Most likely";
  if (!scenarioResult.feasible) return <div className="workspace empty-state"><div className="panel">
    <h2>No feasible plan for this signal scenario</h2>
    <label>Traffic signal scenario<select value={scenario} onChange={event => setScenario(event.target.value as typeof scenario)}>
      {(["most_likely", "all_open", "all_closed"] as const).map(key => <option key={key} value={key}>{signalLabel(key)}</option>)}
    </select></label>
    <p>{scenarioResult.reason ?? "The selected outcome does not meet the current hard limits."}</p>
  </div></div>;
  if (!scenarioResult.summary || !scenarioResult.telemetry) return <div className="workspace empty-state"><div className="panel" role="status"><h2>Loading saved result</h2></div></div>;
  const { summary, goal, speed_tracking: tracking, telemetry, shifts } = scenarioResult;
  const length = byTime ? summary.travel_time_s : summary.distance_m;
  const density = result.request.vehicle.fuel.density_kg_l;
  const x = (sample: Pick<Sample, "time_s" | "distance_m">) => byTime ? sample.time_s : sample.distance_m;
  const data = (key: string, label: string, index: number, value: (sample: Sample) => number | undefined, step?: boolean): Series => ({
    key, label, color: chartColors[index], step,
    values: telemetry.flatMap(sample => { const y = value(sample); return y === undefined ? [] : [[x(sample), y]]; }),
  });
  const gear: Series = {
    key: "gear", label: "Gear", color: chartColors[1], step: true,
    values: [[0, telemetry[0].gear], ...(shifts ?? []).map(shift => [x(shift), shift.gear] as [number, number]), [length, telemetry.at(-1)!.gear]],
  };
  const rides = phases(telemetry, byTime);
  const phaseAt = (position: number) => rides.find(phase => position >= phase.start && position <= phase.end);
  const sampleAt = (position: number) => {
    let index = telemetry.findIndex(sample => x(sample) > position) - 1;
    if (index < 0) index = position <= x(telemetry[0]) ? 0 : telemetry.length - 2;
    return telemetry[Math.min(index, telemetry.length - 2)];
  };
  const economy = (km: number, litres: number) => litres > 1e-9 ? `${number(km / litres)} km/L` : "no fuel";
  const fuelDetails = (position: number): Detail[] => {
    const sample = sampleAt(position);
    const rows: Detail[] = [];
    if (sample.fuel_kg_s !== undefined) {
      const litresPerHour = sample.fuel_kg_s / density * 3600;
      rows.push({ label: "Fuel flow", value: `${number(litresPerHour, 2)} L/h` });
      rows.push({ label: "Instant economy", value: economy(sample.speed_mps * 3.6, litresPerHour) });
    }
    const phase = phaseAt(position);
    if (phase) {
      const litres = phase.fuel / density;
      rows.push({ label: phase.kind, value: `${number(phase.distance)} m · ${number(phase.seconds)} s` });
      rows.push({ label: "Phase fuel", value: `${number(litres * 1000, 2)} mL · ${economy(phase.distance / 1000, litres)}` });
    }
    return rows;
  };
  const fit = (series: Series[], fallback: number[]) => zoom.zoomed ? fitTicks(series, zoom.view, fallback) : fallback;
  const rpmTrace = scenarioResult.rpm_trace ?? [];
  const route = result.request.effective_route;
  const savedSettings = result.request.draft.settings;
  const roadCondition = route.road_condition === "wet" ? "wet" : route.road_condition === "forecast"
    ? telemetry.some(sample => sample.wet_road) ? "wet from forecast"
      : route.points.some(point => point.rain_age_hours != null) || route.defaults.rain_age_hours != null ? "dry from forecast" : "dry assumption (forecast unavailable)"
    : "dry";
  const runConfiguration = [
    objectiveLabel[savedSettings.objective],
    `rider: ${customized(savedSettings, defaults, simulationGroups.Rider) ? "custom" : "default"}`,
    route.road_condition_overrides?.length ? `${roadCondition} · section overrides` : roadCondition,
    `solver: ${customized(savedSettings, defaults, simulationGroups.Solver) ? "custom" : "defaults"}`,
  ].join(" · ");
  const speedSeries: Series[] = [{ key: "v", label: "Speed", color: chartColors[0],
    values: rpmTrace.map(sample => [x(sample), sample.speed_mps * 3.6]) }];
  const guidelineFields = ["min_speed_mps", "reference_speed_mps", "max_speed_mps"] as const;
  const guidelineNames = ["Minimum", "Average", "Maximum"];
  const sections = route.min_speed_overrides ?? [];
  const speedGuidelines: Series[] = guidelineFields.flatMap((field, index) => {
    const mapped = !!route.speed_limits?.length && field !== "reference_speed_mps";
    const values = new Map<number, number>(mapped
      ? index === 0 ? effectiveMinimumValues(route) : mappedLimitValues(route, 1) : []);
    const baseline = route.defaults[field];
    if (!mapped) {
      if (index === 0 && sections.length) {
        for (const [distance, speed] of effectiveMinimumValues(route)) values.set(distance, speed);
      } else {
        if (baseline != null) values.set(0, baseline * 3.6);
        for (const point of route.points) {
          const value = point[field];
          if (value != null) values.set(point.distance_m, value * 3.6);
        }
      }
    }
    if (!values.size) return [];
    const last = [...values.values()].at(-1)!;
    if (!values.has(route.length_m)) values.set(route.length_m, last);
    return [{
      key: `target-${field}`, label: mapped ? index === 0 ? `Minimum (${Math.round(100 * route.min_speed_fraction)}% of the limit${sections.length ? ", or your section" : ""})` : "Mapped speed limit" : `${guidelineNames[index]} target`,
      color: chartColors[index === 1 ? 0 : index === 0 ? 1 : 2], opacity: 0.38,
      dash: index !== 1, step: true,
      values: [...values].map(([distance, speed]) => [byTime ? convert(telemetry, distance, true) : distance, speed] as [number, number]),
    }];
  });
  const rpmSeries: Series[] = [{ key: "rpm", label: "RPM", color: chartColors[2],
    values: rpmTrace.map(sample => [x(sample), sample.rpm]) }];
  const fuelSeries = [data("fuel", "Accumulated fuel", 3, s => s.fuel_kg / density * 1000)];
  const timeline = "signal_timeline" in scenarioResult ? scenarioResult.signal_timeline : undefined;
  // Gear and control percentages keep fixed scales; continuous traces rescale to the zoomed view.
  const charts: [string, string, number[], Series[]][] = [
    ["Speed", "km/h", fit([...speedSeries, ...speedGuidelines], yTicks(summary.max_speed_mps * 3.6)), [...speedSeries, ...speedGuidelines]],
    ["Gear", "", [...result.request.vehicle.drivetrain.gears.keys()].map(i => i + 1).filter((_, i, gears) => gears.length <= 6 || i % 2 === 0 || i === gears.length - 1), [gear]],
    ["Engine speed", "RPM", fit(rpmSeries, yTicks(result.request.vehicle.engine.redline_rpm)), rpmSeries],
    ["Controls", "%", [0, 50, 100], [
      data("load", "Engine load", 0, s => { const load = s.load ?? s.throttle; return load === undefined ? undefined : load * 100; }, true),
      data("brk", "Brake", 2, s => s.brake === undefined ? undefined : s.brake * 100, true),
      { key: "clutch", label: "Clutch fully engaged", color: chartColors[3], step: true, dash: true,
        values: rpmTrace.map(sample => [x(sample), Number(sample.clutch) * 100]) },
    ]],
    ["Fuel used", "mL", fit(fuelSeries, yTicks(summary.fuel_l * 1000)), fuelSeries],
  ];
  if (telemetry.some(sample => (sample.lateral_accel_mps2 ?? 0) > 0)) {
    const lateral = [data("lateral", "Estimated lateral acceleration", 0, s => s.lateral_accel_mps2, true)];
    charts.splice(1, 0,
      ["Lateral acceleration", "m/s²", fit(lateral, [0, 2, 4]), lateral],
      ["Estimated grip use", "%", [0, 25, 50, 75, 100], [
        data("lateral-grip", "Lateral", 1, s => (s.lateral_grip_fraction ?? 0) * 100, true),
        data("combined-grip", "Combined", 2, s => s.combined_grip_fraction === undefined ? undefined : s.combined_grip_fraction * 100, true),
      ]],
    );
  }
  if (telemetry.some(sample => sample.wet_road)) {
    const grip = [data("grip-coefficient", "Effective grip coefficient", 2, s => s.effective_grip_coefficient, true)];
    charts.push(["Available grip", "", fit(grip, [0, 0.5, 1]), grip]);
  }
  if (byTime && timeline?.length) charts.splice(1, 0, ["Signal colours", "", [0, timeline.length], []]);
  const track = route.track;
  const mapDistance = cursor === null ? null : byTime ? convert(rpmTrace.length ? rpmTrace : telemetry, cursor, false) : cursor;
  const mapRange: View = byTime
    ? zoom.view.map(position => convert(telemetry, position, false)) as View
    : zoom.view;
  return <div className="workspace split">
    <aside className="workspace-sidebar results-sidebar">
      <section className="panel map-panel">
        <h2>Map</h2>
        {track?.length ? <RouteMap label="Results route map" track={track} distance={mapDistance} distanceRange={mapRange} events={route.events} />
          : <p>This route has no map track.</p>}
      </section>
      <details className="panel riding-plan">
        <summary><h2>Riding plan</h2></summary>
        <div className="controls">
          <span className="section-label">Run {run.number} · {objectiveLabel[run.objective]}</span>
          <span className="status completed">Completed</span>
          {scenarioResult.solver && <Balloon label="Solver details" trigger={scenarioResult.solver.status === "optimal" ? "Optimal on solver grid" : "Feasible solver plan"}>
            <p>{scenarioResult.solver.name}{scenarioResult.solver.control_intervals === undefined ? "" : ` · ${number(scenarioResult.solver.control_intervals, 0)} control intervals`}</p>
            {scenarioResult.solver.status === "feasible" && scenarioResult.solver.objective !== undefined && scenarioResult.solver.best_bound !== undefined && <p>
              Score {number(scenarioResult.solver.objective, 4)} · Lower bound {number(scenarioResult.solver.best_bound, 4)}
            </p>}
            {scenarioResult.solver.detail && <p>{scenarioResult.solver.detail}</p>}
          </Balloon>}
          <dl className="stats">
            <div><dt>Travel time</dt><dd>{elapsed(summary.travel_time_s)}</dd></div>
            <div><dt>Fuel used</dt><dd>{number(summary.fuel_l * 1000)} mL</dd></div>
            <div><dt>Consumption</dt><dd>{number(summary.fuel_l * 100000 / summary.distance_m, 2)} L/100 km</dd></div>
            <div><dt>Fuel economy</dt><dd>{summary.fuel_l > 0 ? `${number(summary.distance_m / 1000 / summary.fuel_l, 2)} km/L` : "—"}</dd></div>
            <div><dt>Average speed</dt><dd>{summary.travel_time_s > 0 ? `${number(summary.distance_m / summary.travel_time_s * 3.6)} km/h` : "—"}</dd></div>
            <div><dt>Peak speed</dt><dd>{number(summary.max_speed_mps * 3.6)} km/h</dd></div>
            <div><dt>Finish speed</dt><dd>{number(summary.finish_speed_mps * 3.6)} km/h</dd></div>
            {summary.event_wait_s !== undefined && summary.event_wait_s > 0 && <div><dt>Waiting at events</dt><dd>{number(summary.event_wait_s)} s</dd></div>}
            {summary.engine_off_wait_s !== undefined && summary.engine_off_wait_s > 0 && <div><dt>Engine off at stops</dt><dd>{number(summary.engine_off_wait_s)} s</dd></div>}
            {summary.restart_fuel_l !== undefined && (summary.start_stop_restarts ?? 0) > 0 && <div><dt>Restart fuel</dt><dd>{number(summary.restart_fuel_l * 1000, 2)} mL</dd></div>}
            {summary.declutched_time_s !== undefined && <div><dt>Declutched (gliding)</dt><dd>{number(100 * summary.declutched_time_s / summary.travel_time_s)}% of time</dd></div>}
            {summary.clutch_engagements !== undefined && <div><dt>Clutch cycles</dt><dd>{summary.clutch_engagements} ({number(summary.clutch_engagements / summary.travel_time_s * 60)}/min)</dd></div>}
            <div><dt>Clutch slip time</dt><dd>{number(summary.clutch_slip_s, 2)} s</dd></div>
            {summary.launch_rpm !== null && <div><dt>Launch RPM</dt><dd>{number(summary.launch_rpm, 0)} RPM</dd></div>}
            <div><dt>Clutch slip energy</dt><dd>{number(summary.clutch_slip_j / 1000, 2)} kJ</dd></div>
            {summary.acceleration_to_50_kph_s !== null && <div><dt>First 50 km/h</dt><dd>{number(summary.acceleration_to_50_kph_s)} s</dd></div>}
          </dl>
          {goal && <p>Arrives {goal.difference_s > 0 ? `${elapsed(goal.difference_s)} late` : `${elapsed(-goal.difference_s)} early`} against the {elapsed(goal.target_s)} arrival target.</p>}
          {result.expected && <section className="scenario-totals">
            <h3>Expected trip</h3>
            <dl className="stats">
              <div><dt>Travel time</dt><dd>{result.expected.travel_time_s === null ? "Unavailable" : elapsed(result.expected.travel_time_s)}</dd></div>
              {result.expected.goal && <div><dt>Against arrival target</dt><dd>{result.expected.goal.difference_s > 0 ? `${elapsed(result.expected.goal.difference_s)} late` : `${elapsed(-result.expected.goal.difference_s)} early`}</dd></div>}
              <div><dt>Fuel</dt><dd>{result.expected.fuel_l === null ? "Unavailable" : `${number(result.expected.fuel_l * 1000)} mL`}</dd></div>
              <div><dt>Score</dt><dd>{result.expected.score === null ? "Unavailable" : number(result.expected.score, 4)}</dd></div>
            </dl>
            {spread && <dl className="stats">
              <div><dt>Sampled trips</dt><dd>{spread.draws}</dd></div>
              <div><dt>Time P10–P90</dt><dd>{elapsed(spread.p10.travel_time_s)} – {elapsed(spread.p90.travel_time_s)}</dd></div>
              <div><dt>Fuel P10–P90</dt><dd>{number(spread.p10.fuel_l * 1000)} – {number(spread.p90.fuel_l * 1000)} mL</dd></div>
              <div><dt>Score P10–P90</dt><dd>{number(spread.p10.score, 3)} – {number(spread.p90.score, 3)}</dd></div>
            </dl>}
            <small>{result.expected.evaluation}</small>
          </section>}
          {result.scenarios && <Balloon label="Scenario totals" trigger="Signal outcome totals">
            <table className="scenario-table"><thead><tr><th>Signal outcome</th><th>Time</th><th>Fuel</th><th>Score</th></tr></thead><tbody>
              {(["all_open", "all_closed", "most_likely"] as const).map(key => {
                const scenarioData = key === "most_likely" ? activeDraw?.trace ?? result.scenarios![key] : result.scenarios![key];
                return <tr key={key}><th>{signalLabel(key)}</th>
                  <td>{scenarioData.summary ? elapsed(scenarioData.summary.travel_time_s) : "—"}</td>
                  <td>{scenarioData.summary ? `${number(scenarioData.summary.fuel_l * 1000)} mL` : "—"}</td>
                  <td>{scenarioData.solver?.objective === undefined ? "—" : number(scenarioData.solver.objective, 4)}</td></tr>;
              })}
            </tbody></table>
          </Balloon>}
          {tracking && <Balloon label="Speed tracking" trigger="Speed tracking"><dl className="stats diagnostics">
            <div><dt>Below minimum</dt><dd>{number(tracking.below_s)} s</dd></div>
            <div><dt>Largest shortfall</dt><dd>{number(tracking.max_below_mps * 3.6)} km/h</dd></div>
            <div><dt>Above maximum</dt><dd>{number(tracking.above_s)} s</dd></div>
            <div><dt>Largest excess</dt><dd>{number(tracking.max_above_mps * 3.6)} km/h</dd></div>
            <div><dt>Average-speed error (RMSE)</dt><dd>{number(tracking.reference_rmse_mps * 3.6)} km/h</dd></div>
          </dl></Balloon>}
          <Balloon label="Gear changes" trigger={`Gear changes (${shifts?.length ?? 0})`}>
            {shifts?.length ? <div className="shift-list"><table><thead><tr><th>Distance</th><th>Time</th><th>Gear</th></tr></thead>
              <tbody>{shifts.map(shift => <tr key={shift.time_s}><td>{number(shift.distance_m / 1000, 3)} km</td>
                <td>{number(shift.time_s)} s</td><td>{shift.gear}</td></tr>)}</tbody></table></div> : <p>No shifts in this plan.</p>}
          </Balloon>
          <Balloon label="Model assumptions" trigger="Model assumptions"><ul>{result.request.assumptions.map(item => <li key={item}>{item}</li>)}</ul></Balloon>
          <div className="actions"><a href={`${href}/route`}>Export as JSON</a><a href={`${href}/result`} download="motolab-result.json">Download result</a></div>
        </div>
      </details>
    </aside>
    <div className="panel charts-panel">
      <p className="muted run-configuration">{runConfiguration}</p>
      <div className="chart-toolbar"><h2>Simulation traces</h2>
        {result.scenarios && <label>Signal outcome<select value={scenario} onChange={event => { setScenario(event.target.value as typeof scenario); setCursor(null); }}>
          {(["most_likely", "all_open", "all_closed"] as const).map(key => <option key={key} value={key}>{signalLabel(key)}</option>)}
        </select></label>}
        {cycleRun && "signal_seed" in scenarioResult && <small>Seed {scenarioResult.signal_seed}</small>}
        {cycleRun && scenario === "most_likely" && <Balloon label="Sampling settings" trigger="Sampling settings">
          <form className="controls" onSubmit={event => { event.preventDefault(); void openSample(selectedIndex); }}>
            <Numeric label="Seed" value={selectedSeed} min={0} max={4294967295} step={1} disabled={drawing}
              change={value => { if (value !== null) setSampleSeed(value); }} />
            <Numeric label="Sampled trips" value={draws} min={1} max={bankSize} step={1} disabled={drawing}
              change={value => { if (value !== null) setSampleCount(value); }} />
            <small>This run saved {bankSize} consecutive seeds starting at {firstSeed}.</small>
            {selectedIndex >= bankSize && <small className="error">That seed is outside this run's saved bank.</small>}
            <button type="submit" disabled={drawing || selectedIndex >= bankSize}>Apply sampling</button>
          </form>
        </Balloon>}
        {cycleRun && scenario === "most_likely" && <button type="button" disabled={drawing} onClick={() => void redraw()}>
          {drawing ? "Opening trip…" : "Draw again"}
        </button>}
        {drawError && <small className="error" role="alert">{drawError}</small>}
        <label>Horizontal axis<select value={byTime ? "time" : "distance"} onChange={event => {
          const toTime = event.target.value === "time";
          setCursor(null);
          if (zoom.zoomed) {
            // Keep the same stretch of the ride in view on the other axis.
            const view = zoom.view.map(position => convert(telemetry, position, toTime)) as View;
            zoom.set(view, toTime ? summary.travel_time_s : summary.distance_m);
          }
          setByTime(toTime);
        }}>
          <option value="distance">Distance</option><option value="time">Time</option>
        </select></label>
        <ZoomControls zoom={zoom} /></div>
      <div className="graph-stack">{charts.map(([name, unit, ticks, series]) => <Chart key={name} title={name} unit={unit} series={series} ticks={ticks}
        range={[ticks[0] - (name === "Gear" ? .25 : 0), ticks.at(-1)! + (name === "Gear" ? .25 : 0)]} length={length}
        cursor={cursor} move={setCursor} clear={() => setCursor(null)} zoom={zoom}
        details={name === "Fuel used" ? fuelDetails : undefined}
        highlight={name === "Fuel used" ? position => { const phase = phaseAt(position); return phase ? [phase.start, phase.end] : null; } : undefined}>
        {name === "Gear" && shifts?.filter(shift => visibleIn(byTime ? shift.time_s : shift.distance_m, zoom.view)).map(shift => <span key={shift.time_s} className="shift-marker" style={{ left: `${percentIn(byTime ? shift.time_s : shift.distance_m, zoom.view)}%` }}
          title={`Shift to gear ${shift.gear} at ${number(shift.distance_m / 1000, 3)} km`} />)}
        {name === "Signal colours" && timeline?.flatMap((signal, lane) => signal.changes.map(([start, colour], index) => {
          const end = signal.changes[index + 1]?.[0] ?? signal.departure_s;
          const left = Math.max(0, percentIn(start, zoom.view));
          const right = Math.min(100, percentIn(end, zoom.view));
          return right > left ? <span key={`${lane}:${index}`} className={`signal-phase ${colour}`}
            style={{ left: `${left}%`, width: `${right - left}%`, top: `${(lane + .5) / timeline.length * 100}%` }}
            title={`${colour} at ${number(signal.distance_m / 1000, 3)} km · ${elapsed(start)} – ${elapsed(end)}`} /> : null;
        }))}
      </Chart>)}</div>
      <Axis length={length} cursor={cursor} duration={byTime} view={zoom.view} />
      <ZoomBar zoom={zoom} />
    </div>
  </div>;
}
