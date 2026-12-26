import { Balloon } from "../inputs";
import { number, objectiveLabel } from "../model";
import type { NoTrip, Result, Run, SignalSpread, Trip } from "../model";
import { elapsed, scenarioLabels, scenarios, volume } from "./format";

/** Every figure of the shown trip, folded under the map. */
export function DrivingPlan({ run, trip, selected, sampled, spread, href }: {
  run: Run; trip: Result & Trip;
  /** The trip on screen, and the sampled one, which Draw again replaces. */
  selected: Trip; sampled: Trip | NoTrip; spread?: SignalSpread; href: string;
}) {
  const { summary, speed_tracking: tracking, shifts } = selected;
  const { request } = trip;
  const automatic = request.vehicle.drivetrain.kind === "automatic";
  return <details className="panel driving-plan">
    <summary><h2>Driving plan</h2></summary>
    <div className="controls">
      <span className="section-label">Run {run.number} · {objectiveLabel[run.objective]}</span>
      <span className="status completed">Completed</span>
      <Balloon label="Solver details" trigger={selected.solver.finest_speed_step_mps ? "Refined solver plan"
        : selected.solver.status === "optimal" ? "Optimal on solver grid" : "Feasible solver plan"}>
        <p>{selected.solver.name} · {number(selected.solver.control_intervals, 0)} control intervals</p>
        {selected.solver.status === "feasible" && selected.solver.best_bound != null && <p>
          Score {number(selected.solver.objective, 4)} · Lower bound {number(selected.solver.best_bound, 4)}
        </p>}
        {selected.solver.finest_speed_step_mps && <p>
          Best plan found on the whole speed grid, then improved in steps of {number(selected.solver.finest_speed_step_mps * 3.6, 2)} km/h around it.
        </p>}
        {selected.solver.detail && <p>{selected.solver.detail}</p>}
      </Balloon>
      <dl className="stats">
        <div><dt>Average speed</dt><dd>{summary.travel_time_s > 0 ? `${number(summary.distance_m / summary.travel_time_s * 3.6)} km/h` : "—"}</dd></div>
        <div><dt>Peak speed</dt><dd>{number(summary.max_speed_mps * 3.6)} km/h</dd></div>
        <div><dt>Finish speed</dt><dd>{number(summary.finish_speed_mps * 3.6)} km/h</dd></div>
        {summary.event_wait_s > 0 && <div><dt>Waiting at events</dt><dd>{number(summary.event_wait_s)} s</dd></div>}
        {summary.engine_off_wait_s > 0 && <div><dt>Engine off at stops</dt><dd>{number(summary.engine_off_wait_s)} s</dd></div>}
        {summary.start_stop_restarts > 0 && <div><dt>Restart fuel</dt><dd>{number(summary.restart_fuel_l * 1000, 2)} mL</dd></div>}
        <div><dt>{automatic ? "Converter slipping" : "Declutched (gliding)"}</dt><dd>{number(100 * summary.unlocked_time_s / summary.travel_time_s)}% of time</dd></div>
        {!automatic && <>
          <div><dt>Clutch cycles</dt><dd>{summary.clutch_engagements} ({number(summary.clutch_engagements / summary.travel_time_s * 60)}/min)</dd></div>
          <div><dt>Clutch slip time</dt><dd>{number(summary.clutch_slip_s, 2)} s</dd></div>
        </>}
        {summary.launch_rpm !== null && <div><dt>Launch RPM</dt><dd>{number(summary.launch_rpm, 0)} RPM</dd></div>}
        <div><dt>{automatic ? "Heat in the converter" : "Clutch slip energy"}</dt><dd>{number(summary.clutch_slip_j / 1000, 2)} kJ</dd></div>
        {summary.acceleration_to_50_kph_s !== null && <div><dt>First 50 km/h</dt><dd>{number(summary.acceleration_to_50_kph_s)} s</dd></div>}
      </dl>
      {trip.expected && <section className="scenario-totals">
        <h3>Expected trip</h3>
        <dl className="stats">
          <div><dt>Score</dt><dd>{number(trip.expected.score, 4)}</dd></div>
        </dl>
        {spread && <dl className="stats">
          <div><dt>Sampled trips</dt><dd>{spread.draws}</dd></div>
          <div><dt>Score P10–P90</dt><dd>{number(spread.p10.score, 3)} – {number(spread.p90.score, 3)}</dd></div>
        </dl>}
        <small>{trip.expected.evaluation}</small>
      </section>}
      {trip.scenarios && <Balloon label="Scenario totals" trigger="Signal outcome totals">
        <table className="scenario-table"><thead><tr><th>Signal outcome</th><th>Time</th><th>Fuel</th><th>Score</th></tr></thead><tbody>
          {scenarios.map(key => {
            const item = key === "sampled" ? sampled : trip.scenarios![key];
            return <tr key={key}><th>{scenarioLabels[key]}</th>{item.feasible
              ? <><td>{elapsed(item.summary.travel_time_s)}</td><td>{volume(item.summary.fuel_l)}</td><td>{number(item.solver.objective, 4)}</td></>
              : <><td>—</td><td>—</td><td>—</td></>}</tr>;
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
      <Balloon label="Gear changes" trigger={`Gear changes (${shifts.length})`}>
        {shifts.length ? <div className="shift-list"><table><thead><tr><th>Distance</th><th>Time</th><th>Gear</th></tr></thead>
          <tbody>{shifts.map(shift => <tr key={shift.time_s}><td>{number(shift.distance_m / 1000, 3)} km</td>
            <td>{number(shift.time_s)} s</td><td>{shift.gear}</td></tr>)}</tbody></table></div> : <p>No shifts in this plan.</p>}
      </Balloon>
      <Balloon label="Model assumptions" trigger="Model assumptions"><ul>{request.assumptions.map(item => <li key={item}>{item}</li>)}</ul></Balloon>
      <div className="actions"><a href={`${href}/route`}>Export as JSON</a><a href={`${href}/result`} download="motor-lab-result.json">Download result</a></div>
    </div>
  </details>;
}
