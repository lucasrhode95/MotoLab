import { useState } from "react";
import { customized, simulationGroups } from "../advanced";
import { Axis, Chart, percentIn, useCursor, useZoom, visibleIn, ZoomBar, ZoomControls } from "../chart";
import type { View, Zoom } from "../chart";
import { Info } from "../inputs";
import { number, objectiveLabel } from "../model";
import type { Result, Run, Scenario, Settings, Trip } from "../model";
import { CursorMap } from "../routemap";
import { convert, fitTicks } from "./axis";
import { elapsed, scenarioHelp, scenarioLabels, scenarios } from "./format";
import { KeyNumbers } from "./numbers";
import { DrivingPlan } from "./plan";
import { Sampling } from "./sampling";
import type { SampledTrip } from "./sampling";
import { fuelReadout, tripTraces } from "./traces";

function ScenarioPicker({ label, scenario, pick }: { label: string; scenario: Scenario; pick: (scenario: Scenario) => void }) {
  return <>
    <label>{label}<select value={scenario} onChange={event => pick(event.target.value as Scenario)}>
      {scenarios.map(key => <option key={key} value={key}>{scenarioLabels[key]}</option>)}
    </select></label>
    <Info label={label} help={scenarioHelp} />
  </>;
}

/** One line on what the run was set up with. */
function configuration({ draft: { settings }, effective_route: route }: Result["request"], defaults: Settings) {
  return [
    objectiveLabel[settings.objective],
    `driver: ${customized(settings, defaults, simulationGroups.Driver) ? "custom" : "default"}`,
    route.road_condition_override ? `${route.road_condition_override} (override)`
      : route.points.some(point => point.road_condition === "wet") ? "wet stretches" : "dry",
    `${settings.cold_start_m === null ? "warm" : "cold"} engine`,
    `solver: ${customized(settings, defaults, simulationGroups.Solver) ? "custom" : "defaults"}`,
  ].join(" · ");
}

function ShiftMarkers({ shifts, byTime, zoom }: { shifts: Trip["shifts"]; byTime: boolean; zoom: Zoom }) {
  return <>{shifts.map(shift => {
    const at = byTime ? shift.time_s : shift.distance_m;
    return visibleIn(at, zoom.view) && <span key={shift.time_s} className="shift-marker" style={{ left: `${percentIn(at, zoom.view)}%` }}
      title={`Shift to gear ${shift.gear} at ${number(shift.distance_m / 1000, 3)} km`} />;
  })}</>;
}

/** One lane per traffic light, coloured as the light changes. */
function SignalLanes({ timeline, zoom }: { timeline: NonNullable<Trip["signal_timeline"]>; zoom: Zoom }) {
  return <>{timeline.flatMap((signal, lane) => signal.changes.map(([start, colour], index) => {
    const end = signal.changes[index + 1]?.[0] ?? signal.departure_s;
    const left = Math.max(0, percentIn(start, zoom.view));
    const right = Math.min(100, percentIn(end, zoom.view));
    return right > left && <span key={`${lane}:${index}`} className={`signal-phase ${colour}`}
      style={{ left: `${left}%`, width: `${right - left}%`, top: `${(lane + .5) / timeline.length * 100}%` }}
      title={`${colour} at ${number(signal.distance_m / 1000, 3)} km · ${elapsed(start)} – ${elapsed(end)}`} />;
  }))}</>;
}

/** A completed run: key numbers, map, plan and charts. */
export function TripView({ path, run, trip, defaults, byTime, setByTime }: {
  path: string; run: Run; trip: Result & Trip; defaults: Settings; byTime: boolean; setByTime: (byTime: boolean) => void;
}) {
  const cursor = useCursor();
  const [scenario, setScenario] = useState<Scenario>("sampled");
  const [drawn, setDrawn] = useState<SampledTrip>();
  const { request } = trip;
  const sampled = drawn ?? trip.scenarios?.sampled ?? trip;
  const spread = (drawn ?? trip).signal_spread;
  const selected = scenario === "sampled" ? sampled : trip.scenarios?.[scenario] ?? trip;
  const length = !selected.feasible ? 1 : byTime ? selected.summary.travel_time_s : selected.summary.distance_m;
  const zoom = useZoom(length);
  if (!selected.feasible) return <div className="workspace empty-state"><div className="panel">
    <h2>No feasible plan for this signal scenario</h2>
    <ScenarioPicker label="Traffic signal scenario" scenario={scenario} pick={setScenario} />
    <p>{selected.reason}</p>
  </div></div>;

  const { telemetry, rpm_trace, signal_timeline } = selected;
  const route = request.effective_route;
  const fuel = fuelReadout(selected, request, byTime);
  const mapRange = byTime ? zoom.view.map(position => convert(telemetry, position, false)) as View : zoom.view;

  function changeAxis(toTime: boolean) {
    cursor.set(null);
    if (zoom.zoomed && selected.feasible) {
      // Keep the same stretch of the ride in view on the other axis.
      const view = zoom.view.map(position => convert(telemetry, position, toTime)) as View;
      zoom.set(view, toTime ? selected.summary.travel_time_s : selected.summary.distance_m);
    }
    setByTime(toTime);
  }

  return <div className="workspace split">
    <KeyNumbers trip={selected} result={trip} spread={spread} />
    <aside className="workspace-sidebar results-sidebar">
      <section className="panel map-panel">
        <h2>Map</h2>
        {route.track?.length ? <CursorMap label="Results route map" track={route.track} cursor={cursor} events={route.events} distanceRange={mapRange}
          distanceAt={byTime ? time => convert(rpm_trace, time, false) : undefined} />
          : <p>This route has no map track.</p>}
      </section>
      <DrivingPlan run={run} trip={trip} selected={selected} sampled={sampled} spread={spread} href={`/api${path}`} />
    </aside>
    <div className="panel charts-panel">
      <p className="muted run-configuration">{configuration(request, defaults)}</p>
      <div className="chart-toolbar"><h2>Simulation traces</h2>
        {trip.scenarios && <ScenarioPicker label="Signal outcome" scenario={scenario} pick={next => { setScenario(next); cursor.set(null); }} />}
        {selected.signal_seed !== undefined && <small>Seed {selected.signal_seed}</small>}
        {trip.signal_spread && scenario === "sampled" && <Sampling path={path} bankSize={trip.signal_spread.draws}
          firstSeed={request.draft.settings.signal_seed} shown={drawn} open={next => { setDrawn(next); cursor.set(null); }} />}
        <label>Horizontal axis<select value={byTime ? "time" : "distance"} onChange={event => changeAxis(event.target.value === "time")}>
          <option value="distance">Distance</option><option value="time">Time</option>
        </select></label>
        <ZoomControls zoom={zoom} /></div>
      <div className="graph-stack">{tripTraces(selected, request, byTime).map(({ name, unit, ticks: full, series, fits }) => {
        const ticks = fits && zoom.zoomed ? fitTicks(series, zoom.view, full) : full;
        const margin = name === "Gear" ? .25 : 0;
        return <Chart key={name} title={name} unit={unit} series={series} ticks={ticks} range={[ticks[0] - margin, ticks.at(-1)! + margin]}
          length={length} cursor={cursor} zoom={zoom} {...(name === "Fuel used" ? fuel : {})}>
          {name === "Gear" && <ShiftMarkers shifts={selected.shifts} byTime={byTime} zoom={zoom} />}
          {name === "Signal colours" && signal_timeline && <SignalLanes timeline={signal_timeline} zoom={zoom} />}
        </Chart>;
      })}</div>
      <Axis length={length} cursor={cursor} duration={byTime} view={zoom.view} />
      <ZoomBar zoom={zoom} />
    </div>
  </div>;
}
