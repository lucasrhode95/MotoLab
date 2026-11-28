import { useState } from "react";
import { Axis, Chart, chartColors } from "./chart";
import type { Series } from "./chart";
import { isPending, number, objectiveLabel, runPath } from "./model";
import type { Project, Result, Run, Sample } from "./model";

function elapsed(value: number) {
  const seconds = Math.round(value);
  return `${Math.floor(seconds / 60)}m ${seconds % 60}s`;
}

function yTicks(max: number) {
  const magnitude = 10 ** Math.floor(Math.log10(Math.max(1, max) / 2));
  const step = ([1, 2, 2.5, 5, 10].find(factor => 2 * magnitude * factor >= max) ?? 10) * magnitude;
  return [0, step, step * 2];
}

export function Results({ project, run, result, edit }: { project: Project; run?: Run; result?: Result; edit: () => void }) {
  const [cursor, setCursor] = useState<number | null>(null);
  const [byTime, setByTime] = useState(false);
  if (!run) return <div className="workspace empty-state"><div className="panel">
    <h2>No simulation results yet</h2><p>Set up a fixed route and run a simulation to see a riding plan here.</p>
    <button className="primary" onClick={edit}>Open route settings</button>
  </div></div>;
  const href = `/api${runPath(project.id, run.id)}`;
  if (isPending(run.status)) return <div className="workspace empty-state"><div className="panel" role="status">
    <h2><span className="spinner" />{run.status === "queued" ? "Simulation queued" : "Computing riding plan"}</h2>
    <p>Run {run.number} · {objectiveLabel[run.objective]}</p>
    <a href={`${href}/route`}>Download route</a>
  </div></div>;
  if (run.status !== "completed") return <div className="workspace empty-state"><div className="panel">
    <h2>{run.status === "infeasible" ? "No feasible riding plan" : run.status === "interrupted" ? "Simulation interrupted" : "Simulation failed"}</h2>
    <p>{run.message ?? result?.reason}</p>
    <div className="actions"><a href={`${href}/route`}>Download route</a>{result && <a href={`${href}/result`} download="motolab-result.json">Download result</a>}</div>
  </div></div>;
  if (!result?.summary || !result.telemetry) return <div className="workspace empty-state"><div className="panel" role="status"><h2>Loading saved result</h2></div></div>;
  const { summary, goal, speed_tracking: tracking, telemetry, shifts } = result;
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
  const charts: [string, string, number[], Series[]][] = [
    ["Speed", "km/h", yTicks(summary.max_speed_mps * 3.6), [data("v", "Speed", 0, s => s.speed_mps * 3.6)]],
    ["Gear", "", [...result.request.vehicle.drivetrain.gears.keys()].map(i => i + 1).filter((_, i, gears) => gears.length <= 6 || i % 2 === 0 || i === gears.length - 1), [gear]],
    ["Engine speed", "RPM", yTicks(result.request.vehicle.engine.redline_rpm), [data("rpm", "RPM", 2, s => s.rpm)]],
    ["Controls", "%", [0, 50, 100], [
      data("load", "Engine load", 0, s => { const load = s.load ?? s.throttle; return load === undefined ? undefined : load * 100; }, true),
      data("brk", "Brake", 2, s => s.brake === undefined ? undefined : s.brake * 100, true),
      { ...data("clutch", "Clutch fully engaged", 3, s => s.clutch === undefined ? undefined : Number(s.clutch) * 100, true), dash: true },
    ]],
    ["Fuel used", "mL", yTicks(summary.fuel_l * 1000), [data("fuel", "Accumulated fuel", 3, s => s.fuel_kg / density * 1000)]],
  ];
  return <div className="workspace split">
    <aside className="panel controls">
      <div><span className="section-label">Run {run.number} · {objectiveLabel[run.objective]}</span><h2>Riding plan</h2></div>
      <span className="status completed">Completed</span>
      {result.solver && <details><summary>{result.solver.status === "optimal" ? "Optimal on solver grid" : "Feasible solver plan"}</summary>
        <p>{result.solver.name}{result.solver.control_step_m === undefined ? "" : ` · ${number(result.solver.control_step_m)} m control grid`}</p>
        {result.solver.status === "feasible" && result.solver.objective !== undefined && result.solver.best_bound !== undefined && <p>
          Score {number(result.solver.objective, 4)} · Lower bound {number(result.solver.best_bound, 4)}
        </p>}
        {result.solver.detail && <p>{result.solver.detail}</p>}
      </details>}
      <dl className="stats">
        <div><dt>Travel time</dt><dd>{elapsed(summary.travel_time_s)}</dd></div>
        <div><dt>Fuel used</dt><dd>{number(summary.fuel_l * 1000)} mL</dd></div>
        <div><dt>Consumption</dt><dd>{number(summary.fuel_l * 100000 / summary.distance_m, 2)} L/100 km</dd></div>
        <div><dt>Fuel economy</dt><dd>{summary.fuel_l > 0 ? `${number(summary.distance_m / 1000 / summary.fuel_l, 2)} km/L` : "—"}</dd></div>
        <div><dt>Average speed</dt><dd>{summary.travel_time_s > 0 ? `${number(summary.distance_m / summary.travel_time_s * 3.6)} km/h` : "—"}</dd></div>
        <div><dt>Peak speed</dt><dd>{number(summary.max_speed_mps * 3.6)} km/h</dd></div>
        <div><dt>Finish speed</dt><dd>{number(summary.finish_speed_mps * 3.6)} km/h</dd></div>
        {summary.declutched_time_s !== undefined && <div><dt>Declutched (gliding)</dt><dd>{number(100 * summary.declutched_time_s / summary.travel_time_s)}% of time</dd></div>}
        <div><dt>Clutch slip time</dt><dd>{number(summary.clutch_slip_s, 2)} s</dd></div>
        <div><dt>Clutch slip energy</dt><dd>{number(summary.clutch_slip_j / 1000, 2)} kJ</dd></div>
        {summary.acceleration_to_50_kph_s !== null && <div><dt>First 50 km/h</dt><dd>{number(summary.acceleration_to_50_kph_s)} s</dd></div>}
      </dl>
      {goal && <p>{goal.difference_s > 0 ? `${elapsed(goal.difference_s)} over` : `${elapsed(-goal.difference_s)} under`} the {elapsed(goal.target_s)} goal.</p>}
      {tracking && <details><summary>Speed tracking</summary><dl className="stats diagnostics">
        <div><dt>Below minimum</dt><dd>{number(tracking.below_s)} s</dd></div>
        <div><dt>Largest shortfall</dt><dd>{number(tracking.max_below_mps * 3.6)} km/h</dd></div>
        <div><dt>Above maximum</dt><dd>{number(tracking.above_s)} s</dd></div>
        <div><dt>Largest excess</dt><dd>{number(tracking.max_above_mps * 3.6)} km/h</dd></div>
        <div><dt>Average-speed error (RMSE)</dt><dd>{number(tracking.reference_rmse_mps * 3.6)} km/h</dd></div>
      </dl></details>}
      <details><summary>Gear changes ({shifts?.length ?? 0})</summary>
        {shifts?.length ? <div className="shift-list"><table><thead><tr><th>Distance</th><th>Time</th><th>Gear</th></tr></thead>
          <tbody>{shifts.map(shift => <tr key={shift.time_s}><td>{number(shift.distance_m / 1000, 3)} km</td>
            <td>{number(shift.time_s)} s</td><td>{shift.gear}</td></tr>)}</tbody></table></div> : <p>No shifts in this plan.</p>}
      </details>
      <details><summary>Model assumptions</summary><ul>{result.request.assumptions.map(item => <li key={item}>{item}</li>)}</ul></details>
      <div className="actions"><a href={`${href}/route`}>Download route</a><a href={`${href}/result`} download="motolab-result.json">Download result</a></div>
    </aside>
    <div className="panel charts-panel">
      <div className="chart-toolbar"><h2>Simulation traces</h2>
        <label>Horizontal axis<select value={byTime ? "time" : "distance"} onChange={event => { setCursor(null); setByTime(event.target.value === "time"); }}>
          <option value="distance">Distance</option><option value="time">Time</option>
        </select></label></div>
      <div className="graph-stack">{charts.map(([name, unit, ticks, series]) => <Chart key={name} title={name} unit={unit} series={series} ticks={ticks}
        range={[ticks[0] - (name === "Gear" ? .25 : 0), ticks.at(-1)! + (name === "Gear" ? .25 : 0)]} length={length}
        cursor={cursor} move={setCursor} clear={() => setCursor(null)}>
        {name === "Gear" && shifts?.map(shift => <span key={shift.time_s} className="shift-marker" style={{ left: `${100 * (byTime ? shift.time_s : shift.distance_m) / length}%` }}
          title={`Shift to gear ${shift.gear} at ${number(shift.distance_m / 1000, 3)} km`} />)}
      </Chart>)}</div>
      <Axis length={length} cursor={cursor} duration={byTime} />
    </div>
  </div>;
}
