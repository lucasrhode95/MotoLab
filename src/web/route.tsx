import { useCallback, useEffect, useRef, useState } from "react";
import type { CSSProperties, FormEvent, KeyboardEvent as ReactKeyboardEvent, MutableRefObject, PointerEvent } from "react";
import { Axis, Chart, chartColors, chartRange, percentIn, useZoom, visibleIn, zeroBasedTicks, ZoomBar, ZoomControls } from "./chart";
import type { Series } from "./chart";
import { Balloon, Check, Field as InputField, Info, Notice, Numeric } from "./inputs";
import { RouteMap } from "./routemap";
import { api, bounds, downloadRoute, isSpeedField, number, offField, speedFields, speedTargetAt, speedTargetValues } from "./model";
import type { Draft, Field, Point, RoadCondition, Route, RouteEvent, Settings, SpeedField, TargetOff, Wave } from "./model";

/** A point's measurements and speed-target switches, without its distance. */
type Values = Omit<Point, "distance_m">;
type Conditions = Values;
const defaultValues: Conditions = {
  elevation_m: 0, temperature_k: 293.15, headwind_mps: 0, curvature_per_m: 0,
};
type Group = { title: string; unit: string; fields: readonly Field[]; names?: string[]; padding: number };
const groups: Group[] = [
  { title: "Speed targets", unit: "km/h", fields: speedFields, names: ["Minimum", "Average", "Maximum"], padding: 4 },
  { title: "Altitude", unit: "m", fields: ["elevation_m"], padding: 10 },
  { title: "Temperature", unit: "°C", fields: ["temperature_k"], padding: 2 },
  { title: "Headwind", unit: "km/h", fields: ["headwind_mps"], padding: 5 },
  { title: "Curvature", unit: "1/km", fields: ["curvature_per_m"], padding: 2 },
];
/** One group per speed target, so editing or dragging a marker changes only its own line. */
const speedFieldGroup = (index: number): Group => ({ ...groups[0], fields: [speedFields[index]], names: [groups[0].names![index]] });
const speedFieldGroups: Record<SpeedField, Group> = {
  min_speed_mps: speedFieldGroup(0), reference_speed_mps: speedFieldGroup(1), max_speed_mps: speedFieldGroup(2),
};
const fieldBounds: Record<Field, [number, number]> = {
  min_speed_mps: [0, 300], reference_speed_mps: [0.00001, 300], max_speed_mps: [0.00001, 500],
  elevation_m: [-500, 5000], temperature_k: [233.15, 333.15], headwind_mps: [-60, 60],
  curvature_per_m: [0, 1],
};
const measurementHelp: Record<Field, string> = {
  min_speed_mps: "Preferred lower speed. Staying below it adds a penalty that grows with the shortfall and time spent there. Leave blank for no minimum point here.",
  reference_speed_mps: "Preferred cruising speed. Deviations outside the average speed tolerance in Simulation → Rider add a penalty. Leave blank for no average point here.",
  max_speed_mps: "Preferred upper speed. Staying above it adds a penalty that grows with the excess and time spent there. Leave blank for no maximum point here.",
  elevation_m: "Height above sea level. Changes in altitude determine the road slope. Altitude also affects estimated air pressure.",
  temperature_k: "Outside air temperature. It affects air density, aerodynamic drag, and the engine's available torque.",
  headwind_mps: "Wind along the route. Positive values blow against the motorcycle. Negative values are a tailwind.",
  curvature_per_m: "Radius in metres. Smaller radii mean tighter turns. Enter 0 for a straight road. Curvature blends between adjacent points.",
};
const chartHelp: Partial<Record<Field, string>> = {
  elevation_m: "Height along the route, from the terrain model at import. Climbs and descents set the road slope. Click the chart or use Add point to change it.",
  temperature_k: "Air temperature along the route, from the weather forecast at import. Without a forecast it is 20 °C. Click the chart or use Add point to change it.",
  headwind_mps: "Wind against the rider, from the weather forecast at import. Negative values are a tailwind. Click the chart or use Add point to change it.",
};
const speedHelp = "Minimum, average and maximum are separate lines. Each value holds until that line's next point; the first value also covers the start. A gap means no target there, so no penalty. Turn the switch off to keep the values and ignore them during simulation.";
const offOptions: [TargetOff | null, string, string][] = [
  ["before", "No target before this point", "M1 6h7"],
  [null, "Normal: the value holds until the next point", ""],
  ["after", "No target after this point", "M16 6h7"],
];

/** Three-way switch: no target before the point, the normal step, or no target after it. */
function TargetOffSwitch({ label, value, disabled, change }: {
  label: string; value: TargetOff | null; disabled: boolean; change: (value: TargetOff | null) => void;
}) {
  return <div className="target-off">
    <span>{label}</span>
    <div role="radiogroup" aria-label={label} className="target-off-options">{offOptions.map(([option, text, gap]) =>
      <button key={String(option)} type="button" role="radio" aria-checked={value === option} aria-label={text} title={text}
        disabled={disabled} onClick={() => change(option)}>
        <svg viewBox="0 0 24 12" aria-hidden="true">
          <path d={["M1 6h7", "M16 6h7"].filter(part => part !== gap).join("")} />
          {gap && <path d={gap} strokeDasharray="1.5 2" opacity={0.55} />}
          <circle cx="12" cy="6" r="2.6" />
        </svg>
      </button>)}</div>
  </div>;
}
/** Smallest change a drag or click makes to a value, in the units the chart shows. */
type StepField = Field | "road_condition";
const fieldStep: Record<StepField, number> = {
  min_speed_mps: 0.1, reference_speed_mps: 0.1, max_speed_mps: 0.1, elevation_m: 0.1, temperature_k: 0.1,
  headwind_mps: 0.1, curvature_per_m: 0.01, road_condition: 1,
};
const snap = (field: StepField, value: number) => Math.round(value / fieldStep[field]) * fieldStep[field];
const ui = (field: Field, value: number) => field.endsWith("_mps") ? value * 3.6 : field === "temperature_k" ? value - 273.15 : field === "curvature_per_m" ? value * 1000 : value;
const si = (field: Field, value: number) => field.endsWith("_mps") ? value / 3.6 : field === "temperature_k" ? value + 273.15 : field === "curvature_per_m" ? value / 1000 : value;
const rounded = (value: number) => Number(value.toFixed(6));

function fieldSamples(route: Route, field: Field): [number, number][] {
  const baseline = route.defaults[field] ?? defaultValues[field];
  const values = new Map<number, number>();
  if (baseline != null) values.set(0, baseline);
  for (const point of route.points) if (point[field] != null) values.set(point.distance_m, point[field]!);
  const last = [...values].at(-1)?.[1];
  if (!values.has(route.length_m) && last != null) {
    const endpoint = speedFields.some(key => key === field) ? last : baseline;
    if (endpoint != null) values.set(route.length_m, endpoint);
  }
  return [...values];
}

function valueAt(route: Route, field: Field, distance: number) {
  const values = fieldSamples(route, field);
  const index = values.findIndex(([x]) => x > distance);
  const end = values.at(-1);
  if (index <= 0) return (index === 0 ? values[0]?.[1] : end?.[1]) ?? 101325;
  const [a, left] = values[index - 1];
  const [b, right] = values[index];
  if (speedFields.some(key => key === field)) return left;
  return left + (right - left) * (distance - a) / (b - a);
}

function editedRoute(route: Route, fields: readonly Field[], original: number | null, destination: number, values: Conditions | null): Route {
  const table = new Map<number, Point>(route.points.map(point => [point.distance_m, { ...point }]));
  if (original !== null) {
    const old = table.get(original);
    if (old) {
      for (const field of fields) {
        delete old[field];
        if (isSpeedField(field)) delete old[offField(field)];
      }
      if (Object.keys(old).filter(key => old[key as keyof Point] != null).length <= 1) table.delete(original);
    }
  }
  if (values) {
    const point = table.get(destination) ?? { distance_m: destination };
    for (const field of fields) if (values[field] != null) {
      point[field] = values[field];
      if (isSpeedField(field) && values[offField(field)]) point[offField(field)] = values[offField(field)];
    }
    table.set(destination, point);
  }
  return { ...route, points: [...table.values()].sort((a, b) => a.distance_m - b.distance_m) };
}

/** A speed target's runs in the reversed direction: [start, value, switched off]. */
function reversedTarget(route: Route, field: SpeedField): [number, number, boolean][] {
  const points = route.points.filter(point => point[field] != null);
  if (!points.length) return [];
  const off = offField(field);
  const runs = [
    { start: 0, end: points[0].distance_m, value: points[0][field]!, off: points[0][off] === "before" },
    ...points.map((point, index) => ({
      start: point.distance_m, end: points[index + 1]?.distance_m ?? route.length_m, value: point[field]!,
      off: point[off] === "after" || points[index + 1]?.[off] === "before",
    })),
  ];
  const result: [number, number, boolean][] = [];
  for (const run of runs.filter(item => item.end > item.start).reverse()) {
    const last = result.at(-1);
    if (last && (run.off ? last[2] : !last[2] && last[1] === run.value)) continue;
    result.push([route.length_m - run.end, run.value, run.off]);
  }
  return result;
}

function reversedRoute(route: Route): Route {
  const reverseWind = (value: number | null | undefined) => value == null ? value : -value;
  const points = new Map<number, Point>(route.points.map(point => {
    const distance = route.length_m - point.distance_m;
    const reversed = { ...point, distance_m: distance };
    delete reversed.road_condition; delete reversed.rain_age_hours;
    for (const field of speedFields) { delete reversed[field]; delete reversed[offField(field)]; }
    if (point.headwind_mps != null) reversed.headwind_mps = -point.headwind_mps;
    return [distance, reversed];
  }));
  // Each condition holds until the next point, so a run [start, end) starts at length - end when reversed.
  const conditions = route.points.filter(point => point.road_condition);
  for (const [i, point] of conditions.entries()) {
    const start = i === 0 ? 0 : point.distance_m;
    const end = conditions[i + 1]?.distance_m ?? route.length_m;
    if (end <= start) continue;
    const distance = route.length_m - end;
    points.set(distance, { ...points.get(distance), distance_m: distance, road_condition: point.road_condition,
      ...(point.rain_age_hours != null ? { rain_age_hours: point.rain_age_hours } : {}) });
  }
  for (const field of speedFields) {
    for (const [distance, value, off] of reversedTarget(route, field)) {
      points.set(distance, { ...points.get(distance), distance_m: distance, [field]: value, ...(off ? { [offField(field)]: "after" } : {}) });
    }
  }
  return {
    ...route,
    defaults: { ...route.defaults, headwind_mps: reverseWind(route.defaults.headwind_mps) },
    points: [...points.values()]
      .filter(point => Object.entries(point).some(([key, value]) => key !== "distance_m" && value != null))
      .sort((left, right) => left.distance_m - right.distance_m),
    waypoints: route.waypoints?.map(waypoint => ({ ...waypoint, distance_m: route.length_m - waypoint.distance_m })).reverse(),
    track: route.track?.map(([distance, latitude, longitude]) => [
      route.length_m - distance, latitude, longitude,
    ] as [number, number, number]).reverse(),
  };
}

function routeError(route: Route) {
  const elevation = fieldSamples(route, "elevation_m");
  for (let i = 1; i < elevation.length; i++) {
    if (Math.abs(elevation[i][1] - elevation[i - 1][1]) >= elevation[i][0] - elevation[i - 1][0]) {
      return `Altitude changes must be smaller than the road distance near ${number(elevation[i - 1][0])} m.`;
    }
  }
  const positions = new Set([0, ...route.points.filter(point => speedFields.some(field => point[field] != null)).map(point => point.distance_m)]);
  for (const x of positions) {
    const min = speedTargetAt(route, "min_speed_mps", x), max = speedTargetAt(route, "max_speed_mps", x);
    if (min !== null && max !== null && min > max) return `The minimum speed must not exceed the maximum at ${number(x)} m.`;
  }
  return "";
}

const roadRange: [number, number] = [-0.3, 1.3];
const roadLabel = (value: number) => value >= 0.5 ? "Wet" : "Dry";
const roadValue = (condition: RoadCondition) => condition === "wet" ? 1 : 0;
const roadHelp = "Dry or wet road, as forecast at import. Each point holds until the next one; the first also covers the start. With no points the road is dry. A wet point's rain age is the hours since the rain stopped: blank means it is still raining. Grip recovers linearly over the drying time in Simulation → Road & weather. The override applies one condition to the whole route.";

/** The road condition as a 0 (dry) / 1 (wet) step line across the route. */
function roadConditionValues(route: Route): [number, number][] {
  const points = route.points.filter(point => point.road_condition);
  const values = new Map<number, number>([[0, points.length ? roadValue(points[0].road_condition!) : 0]]);
  for (const point of points) values.set(point.distance_m, roadValue(point.road_condition!));
  values.set(route.length_m, [...values.values()].at(-1)!);
  return [...values];
}

type RoadPoint = { distance: number; condition: RoadCondition; age: number | null };

/** Move, change or delete (`next` null) the road condition point at `original`, or add one when it is null. */
function editedRoadPoint(route: Route, original: number | null, next: RoadPoint | null): Route {
  const table = new Map<number, Point>(route.points.map(point => [point.distance_m, { ...point }]));
  if (original !== null) {
    const old = table.get(original);
    if (old) {
      delete old.road_condition; delete old.rain_age_hours;
      if (!Object.entries(old).some(([key, value]) => key !== "distance_m" && value != null)) table.delete(original);
    }
  }
  if (next) {
    const point = table.get(next.distance) ?? { distance_m: next.distance };
    point.road_condition = next.condition;
    if (next.condition === "wet" && next.age != null) point.rain_age_hours = next.age;
    else delete point.rain_age_hours;
    table.set(next.distance, point);
  }
  return { ...route, points: [...table.values()].sort((a, b) => a.distance_m - b.distance_m) };
}

function RoadConditionChart({ route, readonly, cursor, move, clear, zoom, change }: {
  route: Route; readonly: boolean; cursor: number | null; move: (distance: number) => void; clear: () => void;
  zoom: ReturnType<typeof useZoom>; change: (route: Route) => void;
}) {
  const [form, setForm] = useState<RoadPoint & { original: number | null; anchor: Anchor } | null>(null);
  const [drag, setDrag] = useState<{ original: number; to: RoadPoint } | null>(null);
  const [issue, setIssue] = useState("");
  const override = route.road_condition_override ?? null;
  const editable = !readonly && !override;
  const points = route.points.filter(point => point.road_condition);

  const apply = (original: number | null, next: RoadPoint | null) => {
    if (next && next.distance !== original && points.some(point => point.distance_m === next.distance)) {
      setIssue("The road condition already has a point at that distance. Select its marker to edit it.");
      return false;
    }
    change(editedRoadPoint(route, original, next));
    setIssue("");
    return true;
  };
  const setOverride = (value: string) => {
    const next: Route = { ...route, road_condition_override: value === "dry" || value === "wet" ? value : null };
    if (next.road_condition_override !== "wet") next.rain_age_override_hours = null;
    setForm(null);
    change(next);
  };

  function down(event: PointerEvent<HTMLDivElement>) {
    if (event.button !== 0 || !event.isPrimary) return;
    const plot = event.currentTarget;
    const box = plot.getBoundingClientRect();
    const marker = (event.target as HTMLElement).closest<HTMLButtonElement>("[data-distance]");
    marker?.focus({ preventScroll: true });
    const original = marker ? Number(marker.dataset.distance) : null;
    const point = points.find(item => item.distance_m === original);
    const [start, end] = zoom.view;
    const x0 = event.clientX, y0 = event.clientY;
    const target = (current: globalThis.PointerEvent): RoadPoint => {
      const distance = Math.abs(current.clientX - x0) >= 4 || !point
        ? bounds(rounded(start + (end - start) * bounds((current.clientX - box.left) / box.width, 0, 1)), 0, route.length_m)
        : point.distance_m;
      const y = bounds((current.clientY - box.top) / box.height, 0, 1);
      const shown = snap("road_condition", roadRange[1] - y * (roadRange[1] - roadRange[0]));
      const condition: RoadCondition = !point || Math.abs(current.clientY - y0) >= 4 ? (bounds(shown, 0, 1) === 1 ? "wet" : "dry") : point.road_condition!;
      return { distance, condition, age: condition === "wet" ? point?.rain_age_hours ?? null : null };
    };
    plot.setPointerCapture(event.pointerId);
    const moved = (current: globalThis.PointerEvent) => Math.hypot(current.clientX - x0, current.clientY - y0) >= 4;
    const moveHandler = (current: globalThis.PointerEvent) => {
      if (original !== null && moved(current)) setDrag({ original, to: target(current) });
    };
    const up = (current: globalThis.PointerEvent) => {
      cleanup();
      setDrag(null);
      const anchor = { x: current.clientX, y: current.clientY };
      if (original !== null && point && moved(current)) {
        const to = target(current);
        if (original === 0) to.distance = 0;
        apply(original, to);
      } else if (point) {
        setIssue("");
        setForm({ distance: point.distance_m, condition: point.road_condition!, age: point.rain_age_hours ?? null, original, anchor });
      } else {
        setIssue("");
        setForm({ ...target(current), original: null, anchor });
      }
    };
    const cancel = () => { cleanup(); setDrag(null); };
    const cleanup = () => {
      plot.removeEventListener("pointermove", moveHandler);
      plot.removeEventListener("pointerup", up);
      plot.removeEventListener("pointercancel", cancel);
      plot.removeEventListener("lostpointercapture", cancel);
    };
    plot.addEventListener("pointermove", moveHandler);
    plot.addEventListener("pointerup", up);
    plot.addEventListener("pointercancel", cancel);
    plot.addEventListener("lostpointercapture", cancel);
  }

  const shownRoute = drag ? editedRoadPoint(route, drag.original, drag.to) : route;
  const series: Series[] = [{ key: "road", label: "Road", color: chartColors[1], step: true, values: roadConditionValues(shownRoute) }];
  const overrideControls = <div className="road-override">
    <label>Override:<select value={override ?? "off"} disabled={readonly} onChange={event => setOverride(event.target.value)}>
      <option value="off">Off</option><option value="dry">Dry</option><option value="wet">Wet</option>
    </select></label>
    <Info label="Override" help="One road condition for the whole route, in place of the points on the chart. Off uses the points. Wet can add a rain age." />
    <RainAgeInput label="Rain age (h)" value={route.rain_age_override_hours ?? null} disabled={readonly || override !== "wet"}
      change={value => change({ ...route, rain_age_override_hours: value })} />
  </div>;
  return <div className="road-condition-editor">
    <Chart title="Road condition" unit="" series={series} range={roadRange} ticks={[0, 1]} tickLabel={roadLabel} length={route.length_m}
      help={roadHelp} disabled={!!override} actions={overrideControls}
      cursor={cursor} move={move} clear={() => { if (!drag) clear(); }} zoom={zoom}
      pointerDown={editable ? down : undefined}>
      {editable && points.map(point => {
        const dragged = drag?.original === point.distance_m ? drag.to : null;
        const distance = dragged ? dragged.distance : point.distance_m;
        const value = roadValue(dragged ? dragged.condition : point.road_condition!);
        if (!visibleIn(distance, zoom.view)) return null;
        return <button type="button" key={point.distance_m}
          className={`marker ${form?.original === point.distance_m ? "selected" : ""}`} data-distance={point.distance_m}
          style={{ left: `${percentIn(distance, zoom.view)}%`, top: `${100 * (roadRange[1] - value) / (roadRange[1] - roadRange[0])}%`, "--marker": chartColors[1] } as CSSProperties}
          aria-label={`Edit road condition at ${number(point.distance_m, 3)} m`}
          onClick={event => {
            if (event.detail !== 0) return;
            const box = event.currentTarget.getBoundingClientRect();
            setForm({ distance: point.distance_m, condition: point.road_condition!, age: point.rain_age_hours ?? null,
              original: point.distance_m, anchor: { x: box.left, y: box.bottom } });
          }} />;
      })}
    </Chart>
    {issue && !form && <p role="alert" className="error">{issue}</p>}
    {form && editable && <form className="point-editor panel" style={{
      left: Math.max(8, Math.min(form.anchor.x + 12, window.innerWidth - 300)),
      "--point-top": `${Math.max(8, Math.min(form.anchor.y + 10, window.innerHeight - 360))}px`,
    } as CSSProperties} onSubmit={event => {
      event.preventDefault();
      if (apply(form.original, form)) setForm(null);
    }}>
      <div className="heading"><h3>{form.original === null ? "Add road condition" : "Edit road condition"}</h3>
        <button type="button" className="icon-button" aria-label="Close road condition editor" onClick={() => { setForm(null); setIssue(""); }}>×</button></div>
      <Numeric label="Distance (m)" value={form.distance} min={0} max={route.length_m} disabled={form.original === 0}
        help="Where this road condition starts, in metres from the start of the route. It holds until the next point. The first point is always at 0."
        change={distance => { if (distance !== null) setForm({ ...form, distance }); }} />
      <InputField label="Road condition" help="Dry or wet from this point on. A wet road lowers grip, which limits braking and cornering. Set the wet grip in Simulation → Road & weather."><select value={form.condition} onChange={event => {
        const condition = event.target.value as RoadCondition;
        setForm({ ...form, condition, age: condition === "wet" ? form.age : null });
      }}><option value="dry">Dry</option><option value="wet">Wet</option></select></InputField>
      <RainAgeInput label="Rain age (h)" value={form.age} disabled={form.condition !== "wet"} change={age => setForm({ ...form, age })} />
      {issue && <p role="alert" className="error">{issue}</p>}
      <div className="actions">
        {form.original !== null && <button type="button" className="danger" onClick={() => { if (apply(form.original, null)) setForm(null); }}>Delete</button>}
        <button className="primary" type="submit">Apply point</button>
      </div>
    </form>}
  </div>;
}

function RainAgeInput({ label, value, disabled, change }: {
  label: string; value: number | null; disabled: boolean; change: (value: number | null) => void;
}) {
  return <Numeric label={label} value={value} min={0} max={168} dismiss disabled={disabled} change={change}
    help="Hours since the rain stopped. Blank or 0 means the road is fully wet. Grip comes back in a straight line over the drying time in Simulation → Road & weather." />;
}

/** Amber time from the posted limit, as the solver takes it: 3 s up to 40 km/h, 4 s to 60, 5 s above. */
const amberFromLimit = (limit: number | null) =>
  limit == null || limit <= 40 / 3.6 ? 3 : limit <= 60 / 3.6 ? 4 : 5;

/** A light whose colour is only known on seeing it. */
const isUncertain = (event: RouteEvent) => event.kind === "traffic_light" && event.mode === "probabilistic";

const waveColors = ["#a78bfa", "#60a5fa", "#e879f9", "#38bdf8", "#c084fc"];

/** The lights of one wave in route order. */
const waveMembers = (events: RouteEvent[], name: string) =>
  events
    .map((item, index) => ({ item, index }))
    .filter(entry => entry.item.wave === name)
    .sort((left, right) => left.item.distance_m - right.item.distance_m);

/** Two lights of one wave must sit more than 30 m apart. */
const waveSpacingOk = (events: RouteEvent[], name: string) =>
  waveMembers(events, name).every(
    (entry, index, members) => index === 0 || entry.item.distance_m - members[index - 1].item.distance_m > 30,
  );

/** Which member carries the wave's timing: the head, if anyone does. */
function retimeWaves(events: RouteEvent[]) {
  const carries = (item: RouteEvent) =>
    item.cycle_s != null || item.green_share != null || item.amber_s != null ||
    (item.countdown ?? false) || item.probability_closed != null;
  let next = events;
  for (const name of new Set(events.flatMap(item => (item.wave ? [item.wave] : [])))) {
    const members = waveMembers(next, name);
    if (members.length < 2) continue;
    const carrier = members.find(entry => carries(entry.item));
    const timing = carrier && {
      cycle_s: carrier.item.cycle_s,
      green_share: carrier.item.green_share,
      amber_s: carrier.item.amber_s,
      countdown: carrier.item.countdown ?? false,
      probability_closed: carrier.item.probability_closed ?? null,
    };
    next = next.map(item => {
      if (item.wave !== name) return item;
      if (item === members[0].item) {
        return timing ? { ...item, ...timing } : { ...item, cycle_s: null, green_share: null, amber_s: null, countdown: false, probability_closed: null };
      }
      return { ...item, cycle_s: null, green_share: null, amber_s: null, countdown: false, probability_closed: null };
    });
  }
  return next;
}

/**
 * Take one light out of its wave. The timing follows the head: a non-head
 * keeps a copy, and when the head leaves the next member takes it over. A
 * wave with fewer than two lights disappears.
 */
function leaveWave(events: RouteEvent[], waves: Wave[], index: number) {
  const name = events[index].wave;
  if (!name) return { events, waves };
  const members = waveMembers(events, name);
  const head = members[0];
  const timing = {
    cycle_s: head.item.cycle_s,
    green_share: head.item.green_share,
    amber_s: head.item.amber_s,
    countdown: head.item.countdown ?? false,
    probability_closed: head.item.probability_closed ?? null,
  };
  let next = events.map((item, i) => {
    if (i === index) {
      return head.index === index
        ? { ...item, wave: null }
        : { ...item, wave: null, ...timing };
    }
    if (head.index === index && i === members[1].index) return { ...item, ...timing };
    return item;
  });
  if (waveMembers(next, name).length < 2) {
    next = next.map(item => (item.wave === name ? { ...item, wave: null } : item));
    return { events: next, waves: waves.filter(wave => wave.name !== name) };
  }
  return { events: next, waves };
}

/** The three-colour timing bar: drag green and amber, red takes the rest. */
function LightTiming({ cycle, share, amber, change }: {
  cycle: number; share: number; amber: number;
  change: (next: { share?: number; amber?: number }) => void;
}) {
  const bar = useRef<HTMLDivElement>(null);
  const [dragging, setDragging] = useState<"green" | "amber" | null>(null);
  const green = share * cycle;
  const red = Math.max(0, cycle - green - amber);
  const widestGreen = Math.max(5, Math.floor(cycle - amber - 5));
  const widestAmber = Math.max(3, Math.min(6, cycle - green - 5));
  const setGreen = (seconds: number) =>
    change({ share: bounds(Math.round(seconds), 5, widestGreen) / cycle });
  const setAmber = (seconds: number) =>
    change({ amber: bounds(Math.round(seconds * 2) / 2, 3, widestAmber) });
  const secondsAt = (clientX: number) => {
    const plot = bar.current!.getBoundingClientRect();
    return bounds((clientX - plot.left) / plot.width, 0, 1) * cycle;
  };
  const width = (seconds: number) => (100 * seconds) / cycle + "%";
  const label = (seconds: number) => (seconds / cycle >= 0.12 ? `${Math.round(seconds)} s` : "");
  const handle = (which: "green" | "amber") => ({
    role: "slider" as const,
    tabIndex: 0,
    className: "light-handle",
    "aria-label": which === "green" ? "Green end" : "Amber end",
    "aria-valuemin": which === "green" ? 5 : 3,
    "aria-valuemax": which === "green" ? widestGreen : widestAmber,
    "aria-valuenow": Math.round((which === "green" ? green : amber) * 10) / 10,
    "aria-valuetext": `${(which === "green" ? green : amber).toFixed(which === "green" ? 0 : 1)} s`,
    style: { left: width(which === "green" ? green : green + amber) },
    onPointerDown: (pointer: PointerEvent<HTMLDivElement>) => {
      if (pointer.button !== 0) return;
      pointer.preventDefault();
      pointer.currentTarget.setPointerCapture(pointer.pointerId);
      setDragging(which);
    },
    onPointerMove: (pointer: PointerEvent<HTMLDivElement>) => {
      if (dragging !== which || !pointer.currentTarget.hasPointerCapture(pointer.pointerId)) return;
      const seconds = secondsAt(pointer.clientX);
      if (which === "green") setGreen(seconds); else setAmber(seconds);
    },
    onPointerUp: () => setDragging(null),
    onPointerCancel: () => setDragging(null),
    onKeyDown: (key: ReactKeyboardEvent<HTMLDivElement>) => {
      if (key.key !== "ArrowLeft" && key.key !== "ArrowRight") return;
      key.preventDefault();
      const step = key.key === "ArrowRight" ? 1 : -1;
      if (which === "green") setGreen(green + step); else setAmber(amber + step / 2);
    },
  });
  return <>
    <div className="light-bar" ref={bar}>
      <div className="light-segment green" style={{ width: width(green) }}>{label(green)}</div>
      <div className="light-segment amber" style={{ width: width(amber) }}>{label(amber)}</div>
      <div className="light-segment red" style={{ width: width(red) }}>{label(red)}</div>
      <div {...handle("green")} />
      <div {...handle("amber")} />
    </div>
    <div className="light-readout">
      <small>Green {Math.round(green)} s · Amber {Math.round(amber * 10) / 10} s · Red {Math.round(red)} s</small>
    </div>
  </>;
}

function eventLabel(event: RouteEvent) {
  return event.kind === "traffic_light" ? "Traffic light" : event.kind === "stop_sign" ? "Stop sign"
    : event.kind === "give_way" ? "Give way" : "Level crossing";
}

function eventSymbol(event: RouteEvent) {
  return event.kind === "traffic_light" ? "🚦" : event.kind === "stop_sign" ? "🛑"
    : event.kind === "give_way" ? "▽" : "🚧";
}

function stopAtEndpoint(event: RouteEvent, length: number) {
  return (event.distance_m <= 0 || event.distance_m >= length) &&
    (event.kind === "stop_sign" || event.kind === "traffic_light" && event.mode !== "open");
}

const eventCharts = [
  {
    title: "Traffic lights", add: "traffic_light",
    help: "Traffic lights along the route, mostly from OpenStreetMap at import. Yellow lights change colour, green ones are always open and red ones always stop the rider. The switch turns all events off for the simulation and keeps them in the route.",
  },
  {
    title: "Signs", add: "stop_sign",
    help: "Stop and give-way signs along the route, mostly from OpenStreetMap at import. The rider always stops at a stop sign. Give-way signs are kept for reference; the plan does not slow down for them yet.",
  },
] as const;

function EventsCharts({ route, settings, readonly: locked, cursor, move, clear, zoom, change, toggle, adder }: {
  route: Route; settings: Settings; readonly: boolean; cursor: number | null; move: (distance: number) => void; clear: () => void;
  zoom: ReturnType<typeof useZoom>; change: (route: Route) => void; toggle: () => void;
  adder: MutableRefObject<((anchor: Anchor) => void) | null>;
}) {
  const enabled = settings.use_events;
  // Switched-off events keep their values but cannot be edited.
  const readonly = locked || !enabled;
  const [editingIndex, setEditingIndex] = useState<number | null>(null);
  const [form, setForm] = useState<RouteEvent | null>(null);
  const [issue, setIssue] = useState("");
  const [anchor, setAnchor] = useState<Anchor>({ x: 8, y: 8 });
  const [drag, setDrag] = useState<{ index: number; distance: number } | null>(null);
  const [picked, setPicked] = useState<Set<number>>(new Set());
  const [waveSpeed, setWaveSpeed] = useState(50);
  const [waveIssue, setWaveIssue] = useState("");
  const [editWaveSpeed, setEditWaveSpeed] = useState(50);
  const dragMoved = useRef(false);
  // Indices shift with every edit, so a pick never outlives the event list.
  useEffect(() => { setPicked(new Set()); }, [route.events]);
  useEffect(() => {
    if (!picked.size) return;
    const escape = (event: KeyboardEvent) => {
      if (event.key === "Escape") setPicked(new Set());
    };
    window.addEventListener("keydown", escape);
    return () => window.removeEventListener("keydown", escape);
  }, [picked]);
  const editedMember = editingIndex !== null ? route.events[editingIndex] : null;
  const editedWave = editedMember?.wave ? (route.waves ?? []).find(wave => wave.name === editedMember.wave) : undefined;
  const editedMembers = editedWave ? waveMembers(route.events, editedWave.name) : [];
  const headDistance = editedMembers[0]?.item.distance_m ?? 0;
  const isHead = editedMember !== null && editedMembers[0]?.index === editingIndex;
  // A wave runs the timing of its head, so the other members have none to edit.
  const ownTiming = !editedMember?.wave || isHead;
  const waveColor = (name: string) => {
    const index = (route.waves ?? []).findIndex(wave => wave.name === name);
    return waveColors[Math.max(index, 0) % waveColors.length];
  };
  const waveHead = (name: string) => waveMembers(route.events, name)[0]?.item ?? null;
  const syncLights = () => {
    const chosen = [...picked]
      .map(index => ({ item: route.events[index], index }))
      .filter(entry => entry.item)
      .sort((left, right) => left.item.distance_m - right.item.distance_m);
    if (chosen.some((entry, index) => index > 0 && entry.item.distance_m - chosen[index - 1].item.distance_m <= 30)) {
      setWaveIssue("Lights in a wave must be more than 30 m apart.");
      return;
    }
    const name = [..."ABCDEFGHIJKLMNOPQRSTUVWXYZ"].find(letter => !(route.waves ?? []).some(wave => wave.name === letter));
    if (!name) {
      setWaveIssue("Every wave letter is in use.");
      return;
    }
    let events = route.events;
    let waves = route.waves ?? [];
    for (const entry of chosen) {
      if (events[entry.index].wave) ({ events, waves } = leaveWave(events, waves, entry.index));
    }
    events = events.map((item, index) => {
      if (!picked.has(index)) return item;
      if (index === chosen[0].index) return { ...item, wave: name };
      return { ...item, wave: name, cycle_s: null, green_share: null, amber_s: null, probability_closed: null, countdown: false };
    });
    change({ ...route, events, waves: [...waves, { name, speed_mps: bounds(waveSpeed, 5, 180) / 3.6 }] });
    setPicked(new Set());
    setWaveIssue("");
  };
  const defaultLight = (distance: number): RouteEvent => ({
    distance_m: distance, kind: "traffic_light", mode: "probabilistic",
    cycle_s: null, green_share: null, source: "",
  });
  const openNew = (kind: "traffic_light" | "stop_sign", distance: number, place: Anchor) => {
    const at = rounded(bounds(distance, 0, route.length_m));
    setEditingIndex(null);
    setForm(kind === "traffic_light" ? defaultLight(at) : { distance_m: at, kind, wait_s: settings.stop_sign_wait_s, source: "" });
    setIssue("");
    setAnchor(place);
    setPicked(new Set());
  };
  adder.current = readonly ? null : (place: Anchor) => openNew("stop_sign", cursor ?? (zoom.view[0] + zoom.view[1]) / 2, place);
  const save = (event: FormEvent) => {
    event.preventDefault();
    if (!form) return;
    let events = route.events;
    let waves = route.waves ?? [];
    const canJoin = isUncertain(form);
    let stored = form;
    if (editedMember?.wave && !canJoin) {
      // The light can no longer stay in its wave: leave first, keeping the timing.
      ({ events, waves } = leaveWave(events, waves, editingIndex!));
      const copy = events[editingIndex!];
      stored = {
        ...form, wave: null, cycle_s: copy.cycle_s, green_share: copy.green_share,
        amber_s: copy.amber_s, countdown: copy.countdown, probability_closed: copy.probability_closed,
      };
    }
    const list = events.map((item, index) => index === editingIndex ? stored : item);
    if (editingIndex === null) list.push(stored);
    list.sort((left, right) => left.distance_m - right.distance_m);
    if (list.some(item => item.distance_m < 0 || item.distance_m > route.length_m) ||
        list.some((item, index) => index > 0 && item.distance_m - list[index - 1].distance_m < 5)) {
      setIssue("Route events must be at least 5 m apart and within the route.");
      return;
    }
    if (stopAtEndpoint(stored, route.length_m)) {
      setIssue("Place this event between the start and finish so there is room to stop and continue.");
      return;
    }
    if (list.some(item => item.wave && !waveSpacingOk(list, item.wave))) {
      setIssue("Lights in a wave must be more than 30 m apart.");
      return;
    }
    if (isUncertain(stored)) {
      const cycle = stored.cycle_s ?? settings.traffic_light_cycle_s;
      const share = stored.green_share ?? settings.traffic_light_green_share;
      const amber = stored.amber_s ?? amberFromLimit(speedTargetAt(route, "max_speed_mps", stored.distance_m));
      if (share * cycle < 5 || cycle - share * cycle - amber < 5) {
        setIssue("A light needs at least 5 s of green and 5 s of red.");
        return;
      }
    }
    if (editedMember?.wave && canJoin) {
      waves = waves.map(wave => wave.name === editedMember.wave
        ? { ...wave, speed_mps: bounds(editWaveSpeed, 5, 180) / 3.6 }
        : wave);
    }
    change({ ...route, events: retimeWaves(list), waves });
    setForm(null); setEditingIndex(null); setIssue(""); setPicked(new Set());
  };
  const remove = () => {
    if (editingIndex === null) return;
    let events = route.events;
    let waves = route.waves ?? [];
    if (events[editingIndex].wave) {
      const left = leaveWave(events, waves, editingIndex);
      events = left.events;
      waves = left.waves;
    }
    change({ ...route, events: events.filter((_, index) => index !== editingIndex), waves });
    setForm(null); setEditingIndex(null); setIssue("");
  };
  /** Move an event; the event being edited follows to its new place in the sorted list. */
  const moveEvent = (index: number, distance: number) => {
    const moved = { ...route.events[index], distance_m: rounded(distance) };
    const events = route.events.map((event, i) => i === index ? moved : event)
      .sort((left, right) => left.distance_m - right.distance_m);
    if (events.some((event, i) => stopAtEndpoint(event, route.length_m) ||
        i > 0 && event.distance_m - events[i - 1].distance_m < 5)) return;
    if (moved.wave && !waveSpacingOk(events, moved.wave)) {
      if (editingIndex === index) setIssue("Lights in a wave must be more than 30 m apart.");
      return;
    }
    const settled = retimeWaves(events);
    change({ ...route, events: settled });
    if (editingIndex === index) {
      const place = settled.findIndex(item => item.distance_m === moved.distance_m);
      const current = settled[place];
      setEditingIndex(place);
      setForm(previous => previous && {
        ...previous, distance_m: current.distance_m, cycle_s: current.cycle_s,
        green_share: current.green_share, amber_s: current.amber_s,
        countdown: current.countdown, probability_closed: current.probability_closed,
      });
    }
  };
  const distanceAt = (clientX: number, plot: DOMRect) =>
    zoom.view[0] + bounds((clientX - plot.left) / plot.width, 0, 1) * (zoom.view[1] - zoom.view[0]);
  return <div className="route-events-editor" onKeyDown={event => {
    if (readonly || editingIndex === null || !["ArrowLeft", "ArrowRight"].includes(event.key) ||
        (event.target as HTMLElement).matches("input,select,textarea")) return;
    event.preventDefault();
    const step = (event.key === "ArrowRight" ? 1 : -1) * settings.step_min_m;
    moveEvent(editingIndex, bounds(route.events[editingIndex].distance_m + step, 0, route.length_m));
  }}>
    {picked.size >= 2 && <div className="wave-bar">
      <span>{picked.size} lights picked</span>
      <Numeric label="Wave speed (km/h)" value={waveSpeed} min={5} max={180} step={1} change={value => value !== null && setWaveSpeed(value)} />
      <button type="button" className="primary" onClick={syncLights}>Sync lights</button>
      <button type="button" onClick={() => { setPicked(new Set()); setWaveIssue(""); }}>Clear</button>
      {waveIssue && <p className="error" role="alert">{waveIssue}</p>}
    </div>}
    {eventCharts.map((chart, chartIndex) => <Chart key={chart.title} title={chart.title} unit="" series={[]} range={[0, 1]} ticks={[]}
      length={route.length_m} help={chart.help} disabled={!enabled}
      cursor={cursor} move={move} clear={() => { if (!drag) clear(); }} zoom={zoom}
      pointerDown={readonly ? undefined : event => {
        if (event.button !== 0 || !event.isPrimary) return;
        openNew(chart.add, distanceAt(event.clientX, event.currentTarget.getBoundingClientRect()), { x: event.clientX, y: event.clientY });
      }}
      headingAction={chartIndex === 0 ? <button type="button" role="switch" aria-label="Use events" aria-checked={enabled} disabled={locked}
        className="speed-switch" onClick={() => { setForm(null); setEditingIndex(null); setIssue(""); setPicked(new Set()); toggle(); }} /> : undefined}>
      {chartIndex === 0 && (route.waves ?? []).map(wave => {
        const members = waveMembers(route.events, wave.name);
        if (members.length < 2) return null;
        const places = members.map(entry => bounds(percentIn(entry.item.distance_m, zoom.view), 0, 100));
        const left = Math.min(...places);
        const width = Math.max(Math.max(...places) - left, 0.1);
        return <div key={"wave:" + wave.name} className="wave-bracket" aria-hidden="true"
          style={{ left: left + "%", width: width + "%", "--wave-color": waveColor(wave.name) } as CSSProperties}>
          <span className="wave-label">Wave {wave.name} · {Math.round(wave.speed_mps * 3.6)} km/h</span>
          {places.map((place, order) => <i key={order} className="wave-tick" style={{ left: ((place - left) / width) * 100 + "%" }} />)}
        </div>;
      })}
      {route.events.map((item, index) => {
        if ((item.kind === "traffic_light") !== (chart.add === "traffic_light")) return null;
        const distance = drag?.index === index ? drag.distance : item.distance_m;
        if (!visibleIn(distance, zoom.view)) return null;
        const color = item.kind === "traffic_light" ? item.mode === "open" ? "#39bd8b" : item.mode === "closed" ? "#ef6868" : "#f2b84b"
          : item.kind === "stop_sign" ? "#ef6868" : "#a7b4c0";
        const wave = item.wave ? waveColor(item.wave) : undefined;
        const member = item.wave !== null && item.wave !== undefined && item !== waveHead(item.wave);
        return <button key={item.source + ":" + index} type="button"
          className={`route-event-marker${editingIndex === index ? " selected" : ""}${picked.has(index) ? " picked" : ""}${member ? " wave-member" : ""}`}
          style={{ left: percentIn(distance, zoom.view) + "%", top: "50%", "--event-color": color, "--wave-color": wave } as CSSProperties}
          aria-label={eventLabel(item) + " at " + number(distance) + " m" + (item.wave ? ", wave " + item.wave : "") + (item.source ? ", " + item.source : "")}
          onPointerDown={eventPointer => {
            if (readonly || eventPointer.button !== 0) return;
            // The chart behind adds a new event on every press that reaches it.
            eventPointer.stopPropagation();
            if (eventPointer.ctrlKey || eventPointer.metaKey) return;
            eventPointer.preventDefault();
            eventPointer.currentTarget.setPointerCapture(eventPointer.pointerId);
            eventPointer.currentTarget.focus();
            dragMoved.current = false; setDrag({ index, distance });
          }} onPointerMove={eventPointer => {
            if (drag?.index !== index || !eventPointer.currentTarget.hasPointerCapture(eventPointer.pointerId)) return;
            eventPointer.stopPropagation();
            const next = distanceAt(eventPointer.clientX, eventPointer.currentTarget.parentElement!.getBoundingClientRect());
            if (Math.abs(next - item.distance_m) > 1) dragMoved.current = true;
            setDrag({ index, distance: next }); move(next);
          }} onPointerUp={() => {
            if (drag?.index === index) { if (dragMoved.current) moveEvent(index, drag.distance); setDrag(null); }
          }} onPointerCancel={() => setDrag(null)} onClick={click => {
            if (readonly || dragMoved.current) { dragMoved.current = false; return; }
            if (click.ctrlKey || click.metaKey) {
              if (!isUncertain(item)) return;
              setPicked(previous => {
                const next = new Set(previous);
                if (next.has(index)) next.delete(index); else next.add(index);
                return next;
              });
              return;
            }
            setEditingIndex(index); setForm({ ...item }); setIssue("");
            setAnchor({ x: click.clientX, y: click.clientY });
            setEditWaveSpeed(item.wave ? Math.round(((route.waves ?? []).find(wave => wave.name === item.wave)?.speed_mps ?? 12.5) * 3.6) : 50);
            setPicked(new Set());
          }}>
          {eventSymbol(item)}
          {item.wave && <span className="wave-badge">{item.wave}</span>}
        </button>;
      })}
    </Chart>)}
    {form && <form className="panel controls event-editor" onSubmit={save}
      style={{
        // Open beside the click, like the point editor, and stay on screen.
        left: Math.max(8, Math.min(anchor.x + 12, window.innerWidth - 320)),
        "--event-top": `${Math.max(8, Math.min(anchor.y + 10, window.innerHeight - 480))}px`,
      } as CSSProperties}>
      <div className="heading"><h3>{editingIndex === null ? "Add route event" : eventLabel(form)}</h3>
        <button type="button" className="icon-button" aria-label="Close event editor" onClick={() => { setForm(null); setIssue(""); }}>×</button></div>
      <Numeric label="Distance (m)" value={form.distance_m} min={0} max={route.length_m} help="Where the event sits, in metres from the start of the route." change={value => {
        if (value !== null) setForm({ ...form, distance_m: value });
      }} />
      <InputField label="Event type" help="Traffic light: the rider may have to stop, depending on its colour. Stop sign: the rider always stops for its wait. Give way: kept for reference; the plan does not slow down for it yet."><select value={form.kind} onChange={event => {
        const kind = event.target.value as RouteEvent["kind"];
        // Back to a light: the edited one returns with its timing and its wave.
        const light = editedMember?.kind === "traffic_light" ? { ...editedMember, distance_m: form.distance_m } : defaultLight(form.distance_m);
        const next: RouteEvent = kind === "traffic_light" ? light
          : { distance_m: form.distance_m, kind, wait_s: kind === "stop_sign" ? settings.stop_sign_wait_s : 0, source: form.source };
        setForm(next);
      }}><option value="traffic_light">Traffic light</option><option value="stop_sign">Stop sign</option><option value="give_way">Give way</option></select></InputField>
      {form.kind === "traffic_light" && <>
        <InputField label="Signal state" help="Probabilistic: the light cycles green, amber, red, and the rider only learns its colour on seeing it. The plan prepares for every colour, weighted by how long each lasts. Always open: the rider never stops here. Always closed: the rider always stops and waits."><select value={form.mode} onChange={event => setForm({ ...form, mode: event.target.value as RouteEvent["mode"] })}>
          <option value="probabilistic">Probabilistic</option><option value="open">Always open</option><option value="closed">Always closed</option>
        </select></InputField>
        {editedWave && <>
          <p className="muted">{isHead
            ? `Head of wave ${editedWave.name} with ${editedMembers.length} lights. Its timing applies to all of them.`
            : `In wave ${editedWave.name}. It runs the timing of the head light at ${number(headDistance)} m.`}</p>
          <Numeric label="Wave speed (km/h)" value={editWaveSpeed} min={5} max={180} step={1}
            help="The speed a rider holds to meet green at every light of the wave after the head light."
            change={value => value !== null && setEditWaveSpeed(value)} />
        </>}
        {isUncertain(form) && ownTiming && <div className="form-grid">
          <Numeric label="Cycle (s)" help="The whole cycle: green, then amber, then red." value={form.cycle_s ?? settings.traffic_light_cycle_s} min={30} max={300}
            change={value => value !== null && setForm({ ...form, cycle_s: value, probability_closed: null })} />
          <Check label="Countdown display" checked={form.countdown ?? false}
            help="The light shows the seconds left in its colour. The rider then knows exactly when it will change and can time the arrival. Without it the rider sees only the colour."
            change={countdown => setForm({ ...form, countdown })} />
        </div>}
        {isUncertain(form) && ownTiming && <>
          <InputField label="Timing" help="Drag the two handles to set how long the light is green and amber. Red is the rest of the cycle. Amber blank follows the speed limit. Arriving at a random moment, the chance of red is the share that is not green.">
            <LightTiming
              cycle={form.cycle_s ?? settings.traffic_light_cycle_s}
              share={form.green_share ?? settings.traffic_light_green_share}
              amber={form.amber_s ?? amberFromLimit(speedTargetAt(route, "max_speed_mps", form.distance_m))}
              change={next => setForm({
                ...form,
                ...(next.share !== undefined ? { green_share: next.share } : { amber_s: next.amber }),
                probability_closed: null,
              })} />
          </InputField>
          {form.amber_s != null && <div className="light-action">
            <button type="button" onClick={() => setForm({ ...form, amber_s: null })}>Auto amber</button>
          </div>}
        </>}
        {form.mode === "closed" && <Numeric label="Wait if closed (s)" help="Seconds the rider waits at this light before riding on. The default is half of the time that is not green." value={form.wait_s ?? (form.cycle_s != null ? form.cycle_s * (1 - (form.green_share ?? settings.traffic_light_green_share)) / 2 : settings.traffic_light_wait_s)} min={0} max={600} change={value => value !== null && setForm({ ...form, wait_s: value })} />}
      </>}
      {form.kind === "stop_sign" && <Numeric label="Wait (s)" help="Seconds stopped at this sign before riding on." value={form.wait_s ?? settings.stop_sign_wait_s} min={0} max={600}
        change={value => value !== null && setForm({ ...form, wait_s: value })} />}
      {form.source && <small>Source {form.source}</small>}
      {issue && <p className="error" role="alert">{issue}</p>}
      <div className="actions">{editingIndex !== null && <button type="button" className="danger" onClick={remove}>Delete</button>}
        {editedMember?.wave && <button type="button" onClick={() => {
          const left = leaveWave(route.events, route.waves ?? [], editingIndex!);
          change({ ...route, events: left.events, waves: left.waves });
          setForm(null); setEditingIndex(null); setIssue(""); setPicked(new Set());
        }}>Leave wave</button>}
        <button type="submit" className="primary">Apply event</button></div>
    </form>}
  </div>;
}

type Anchor = { x: number; y: number };
type Selection = { distance: number; values: Conditions; anchor?: Anchor } & (
  { original: null; group?: never } | { original: number; group: Group }
);
type Gesture = { group: Group; original: number | null; x: number; y: number; bounds: DOMRect; range: [number, number]; hovered: Field };

const profileTabs = ["Speed", "Terrain", "Events", "Weather"] as const;
type ProfileTab = typeof profileTabs[number];

export function RouteEditor({ draft, readonly, change, openMap }: {
  draft: Draft; readonly: boolean; change: (draft: Draft) => void;
  /** Open the map page to build or change the route. */
  openMap: () => void;
}) {
  const { route, settings } = draft;
  const [cursor, setCursor] = useState<number | null>(null);
  const zoom = useZoom(route.length_m);
  const [selection, select] = useState<Selection | null>(null);
  const [preview, setPreview] = useState<{ group: Group; original: number; field: Field; distance: number; value: number | null } | null>(null);
  const [error, setError] = useState("");
  const [tab, setTab] = useState<ProfileTab>("Speed");
  const gesture = useRef<Gesture | null>(null);
  const fileInput = useRef<HTMLInputElement>(null);
  const pointForm = useRef<HTMLFormElement>(null);
  const addButton = useRef<HTMLButtonElement>(null);
  const eventAdder = useRef<((anchor: Anchor) => void) | null>(null);
  const routeRef = useRef(route);
  routeRef.current = route;
  const speedEnabled = settings.use_speed_targets;
  const [speedGroup, altitude, temperature, headwind, curvature] = groups;
  const visibleGroups = tab === "Speed" ? [speedGroup] : tab === "Terrain" ? [altitude, curvature] : tab === "Weather" ? [temperature, headwind] : [];
  const editableGroups = visibleGroups.filter(group => group !== speedGroup || speedEnabled);
  const mapped = !!route.track?.length;
  const pointOpen = selection !== null;
  const adding = selection?.original === null;

  const closePoint = useCallback(() => {
    if (pointForm.current?.contains(document.activeElement)) addButton.current?.focus({ preventScroll: true });
    select(null);
    setError("");
  }, []);

  useEffect(() => {
    if (!pointOpen) return;
    const escape = (event: KeyboardEvent) => {
      if (event.key === "Escape") { event.preventDefault(); closePoint(); }
    };
    window.addEventListener("keydown", escape);
    return () => window.removeEventListener("keydown", escape);
  }, [pointOpen, closePoint]);

  useEffect(() => {
    if (adding) pointForm.current?.focus({ preventScroll: true });
  }, [adding]);

  function applyRoute(next: Route) {
    const issue = routeError(next);
    if (issue) { setError(issue); return false; }
    change({ ...draft, route: next });
    setError("");
    return true;
  }

  function addPoint(distance: number, anchor: Anchor, clicked?: { field: Field; value: number }) {
    const values: Values = {};
    if (clicked) values[clicked.field] = rounded(bounds(clicked.value, ...fieldBounds[clicked.field]));
    setError("");
    select({ distance, original: null, values, anchor });
  }

  function openPoint(group: Group, distance: number, anchor?: Anchor) {
    const values: Values = {};
    const point = route.points.find(item => item.distance_m === distance);
    for (const field of group.fields) {
      if (!isSpeedField(field)) values[field] = valueAt(route, field, distance);
      else { values[field] = point?.[field] ?? null; values[offField(field)] = point?.[offField(field)] ?? null; }
    }
    setError("");
    select({ group, distance, original: distance, values, anchor });
  }

  function setDistance(next: number) {
    if (next === route.length_m) return;
    if (route.points.some(p => p.distance_m !== route.length_m && p.distance_m >= next)) {
      setError("Move or delete custom points at or beyond the new endpoint before shortening the route.");
      return;
    }
    if (applyRoute({ ...route, length_m: next,
      points: route.points.map(p => p.distance_m === route.length_m ? { ...p, distance_m: next } : p) })) select(null);
  }

  function savePoint(event: FormEvent) {
    event.preventDefault();
    if (!selection) return;
    const { group, original, distance, values } = selection;
    const fields = group?.fields ?? editableGroups.flatMap(item => item.fields).filter(field => values[field] != null);
    if (!fields.length) {
      setError("Change at least one measurement to add a point.");
      return;
    }
    if (distance !== original && route.points.some(p => p.distance_m === distance && fields.some(f => p[f] != null))) {
      setError("A measurement you changed already has a point at that distance. Select its marker to edit it.");
      return;
    }
    if (applyRoute(editedRoute(route, fields, original, distance, values))) closePoint();
  }

  /** Move a point along the route and, with `set`, give one of its measurements a new value. */
  function movePoint(group: Group, original: number, distance: number, anchor?: Anchor, set?: { field: Field; value: number }) {
    const endpoint = original === 0 || original === route.length_m;
    const to = endpoint ? original : distance;
    if (to === original && !set) return;
    if (to !== original && route.points.some(p => p.distance_m === to && group.fields.some(f => p[f] != null))) {
      setError("This chart already has a point at that distance.");
      return;
    }
    const values: Values = {};
    const point = route.points.find(p => p.distance_m === original);
    for (const field of group.fields) {
      const value = point?.[field];
      if (value != null) values[field] = value;
      if (isSpeedField(field) && point?.[offField(field)]) values[offField(field)] = point[offField(field)];
    }
    if (set) values[set.field] = set.value;
    if (applyRoute(editedRoute(route, group.fields, original, to, values))) {
      for (const f of group.fields) if (!isSpeedField(f)) values[f] ??= valueAt(route, f, original);
      select({ group, original: to, distance: to, values, anchor });
    }
  }

  function importRoute(file: File) {
    const previous = route;
    void (async () => {
      try {
        if (file.size > 6_000_000) throw new Error("Route JSON must be smaller than 6 MB.");
        const content = JSON.parse((await file.text()).replace(/^\uFEFF/, ""));
        const next = await api<Route>("/routes/validate", "POST", content);
        if (routeRef.current !== previous) throw new Error("The route changed during import. Import the file again to replace it.");
        if (window.confirm("Replace the current draft route with this file? Saved runs will keep their original route.")) {
          change({ ...draft, route: next }); select(null); setError("");
        }
      } catch (problem) { setError((problem as Error).message); }
    })();
  }

  function toggleSpeed() {
    change({ ...draft, settings: { ...settings, use_speed_targets: !speedEnabled } });
    closePoint();
  }

  function down(event: PointerEvent<HTMLDivElement>, group: Group, range: [number, number]) {
    if (event.button !== 0 || !event.isPrimary) return;
    const marker = (event.target as HTMLElement).closest<HTMLButtonElement>("[data-distance]");
    marker?.focus({ preventScroll: true });
    const markerField = marker?.dataset.field;
    if (markerField && isSpeedField(markerField)) group = speedFieldGroups[markerField];
    const plot = event.currentTarget;
    gesture.current = {
      group, original: marker?.dataset.distance === undefined ? null : Number(marker.dataset.distance),
      x: event.clientX, y: event.clientY, bounds: plot.getBoundingClientRect(), range,
      hovered: (marker?.dataset.field as Field | undefined) ?? group.fields[0],
    };
    plot.setPointerCapture(event.pointerId);
    const [start, end] = zoom.view;
    const distanceAt = (clientX: number, box: DOMRect) => {
      if (clientX <= box.left) return start;
      if (clientX >= box.right) return end;
      return bounds(rounded(start + (end - start) * (clientX - box.left) / box.width), 0, route.length_m);
    };
    // A drag moves freely. Shift keeps only the direction that moved further. Each direction
    // needs 4 px before it counts, so a nearly straight drag does not nudge the other value.
    const dragTarget = (current: globalThis.PointerEvent, item: Gesture & { original: number }) => {
      const across = current.clientX - item.x;
      const vertical = current.clientY - item.y;
      const lock = current.shiftKey ? (Math.abs(across) >= Math.abs(vertical) ? "distance" : "value") : null;
      const field = item.hovered;
      let value: number | null = null;
      if (lock !== "distance" && Math.abs(vertical) >= 4) {
        const y = bounds((current.clientY - item.bounds.top) / item.bounds.height, 0, 1);
        const shown = item.range[1] - y * (item.range[1] - item.range[0]);
        value = rounded(bounds(si(field, snap(field, shown)), ...fieldBounds[field]));
      }
      const distance = lock !== "value" && Math.abs(across) >= 4 ? distanceAt(current.clientX, item.bounds) : item.original;
      return { distance, value, field };
    };
    const up = (current: globalThis.PointerEvent) => {
      const item = gesture.current;
      cleanup();
      setPreview(null);
      if (!item) return;
      const x = distanceAt(current.clientX, item.bounds);
      const anchor = { x: current.clientX, y: current.clientY };
      if (item.original !== null && Math.hypot(current.clientX - item.x, current.clientY - item.y) >= 4) {
        const { distance, value, field } = dragTarget(current, { ...item, original: item.original });
        movePoint(item.group, item.original, distance, anchor, value === null ? undefined : { field, value });
      } else if (item.original !== null) openPoint(item.group, item.original, anchor);
      else {
        const y = bounds((current.clientY - item.bounds.top) / item.bounds.height, 0, 1);
        const value = si(item.hovered, snap(item.hovered, item.range[1] - y * (item.range[1] - item.range[0])));
        addPoint(x, anchor, item.group.fields.length === 1 ? { field: item.hovered, value } : undefined);
      }
      if (current.clientX < item.bounds.left || current.clientX > item.bounds.right ||
          current.clientY < item.bounds.top || current.clientY > item.bounds.bottom) setCursor(null);
    };
    const move = (current: globalThis.PointerEvent) => {
      const item = gesture.current;
      if (!item || item.original === null) return;
      if (Math.hypot(current.clientX - item.x, current.clientY - item.y) < 4) return;
      setPreview({ group, original: item.original, ...dragTarget(current, { ...item, original: item.original }) });
    };
    const cancel = () => { cleanup(); setPreview(null); setCursor(null); };
    const cleanup = () => {
      gesture.current = null;
      plot.removeEventListener("pointerup", up);
      plot.removeEventListener("pointermove", move);
      plot.removeEventListener("pointercancel", cancel);
      plot.removeEventListener("lostpointercapture", cancel);
    };
    plot.addEventListener("pointerup", up);
    plot.addEventListener("pointermove", move);
    plot.addEventListener("pointercancel", cancel);
    plot.addEventListener("lostpointercapture", cancel);
  }

  const panelStyle = selection?.anchor ? {
    left: Math.max(8, Math.min(selection.anchor.x + 12, window.innerWidth - (adding ? 408 : 300))),
    "--point-top": `${Math.max(8, Math.min(selection.anchor.y + 10, window.innerHeight - (adding ? 470 : 360)))}px`,
  } as CSSProperties : undefined;

  return <div className="workspace split">
    <aside className="workspace-sidebar">
      <section className="panel map-panel">
        <div className="heading"><h2>Map</h2>
          {mapped && !readonly && <button type="button" onClick={openMap}>Change from map</button>}
        </div>
        {mapped ? <RouteMap track={route.track} distance={cursor} events={route.events} />
          : readonly ? <p>This route has no map path.</p>
          : <button type="button" className="map-cta" onClick={openMap}>
            <svg viewBox="0 0 64 64" aria-hidden="true"><path d="M10 52c14 0 8-20 22-20s8-20 22-20" fill="none" stroke="currentColor" strokeWidth="4" strokeDasharray="1 7" strokeLinecap="round" />
              <circle cx="10" cy="52" r="6" fill="currentColor" /><circle cx="54" cy="12" r="6" fill="none" stroke="currentColor" strokeWidth="4" /></svg>
            <strong>Route from map</strong>
            <span>Pick a start, a destination and any stops. MotoLab adds the roads, elevation, weather and traffic controls.</span>
            <small>Or skip this and enter the route by hand with the charts.</small>
          </button>}
      </section>
      <section className="panel controls">
        <div className="heading"><h2>Route</h2>
          <Balloon label="Route actions" trigger="⋯" className="icon-button" dismissOnAction>
            <div className="balloon-actions">
              {!readonly && <button type="button" onClick={() => {
                if (applyRoute(reversedRoute(route))) {
                  select(null); setCursor(null); setError(""); zoom.reset();
                }
              }}>Reverse route direction</button>}
              {!readonly && <button type="button" onClick={() => fileInput.current?.click()}>Import from JSON</button>}
              <button type="button" onClick={() => downloadRoute(route)}>Export as JSON</button>
            </div>
          </Balloon>
        </div>
        <Numeric label="Route length (km)" help={mapped ? "The distance follows the mapped road path." : "Total distance along the route. Editing this value moves the endpoint."}
          value={rounded(route.length_m / 1000)} min={1} max={250} disabled={readonly || mapped} change={v => { if (v !== null) setDistance(rounded(v * 1000)); }} />
        <Numeric label="Arrival target (min)"
          help="Optional. Arriving later than this adds a penalty in every objective. Leave blank to let the objective decide."
          value={route.time_goal_s == null ? null : route.time_goal_s / 60} min={0.001} max={1440} disabled={readonly}
          dismiss change={value => change({ ...draft, route: { ...route, time_goal_s: value === null ? null : value * 60 } })} />
        {route.osm_data_status === "unavailable" && <Notice title="Traffic controls and speed limits unavailable"
          action={!readonly && <button type="button" onClick={openMap}>Rebuild from map</button>}>
          <small>OpenStreetMap could not be reached at import.</small>
        </Notice>}
        {route.osm_data_status === "cached" && <Notice title="Traffic controls and speed limits from a previous lookup"
          action={!readonly && <button type="button" onClick={openMap}>Rebuild from map</button>}>
          <small>OpenStreetMap could not be reached at import, so a saved lookup for this route was used.</small>
        </Notice>}
        <input ref={fileInput} type="file" accept=".json,application/json" hidden onChange={e => {
          const file = e.target.files?.[0]; e.target.value = ""; if (file) importRoute(file);
        }} />
      </section>
    </aside>
    <div className="panel charts-panel" onKeyDown={event => {
      if (readonly || !selection || selection.original === null || !["ArrowLeft", "ArrowRight"].includes(event.key) ||
          (event.target as HTMLElement).matches("input,select,textarea")) return;
      event.preventDefault();
      movePoint(selection.group, selection.original, bounds(selection.original + (event.key === "ArrowRight" ? 1 : -1) * settings.step_min_m, 0, route.length_m), selection.anchor);
    }}>
      <div className="chart-toolbar"><div className="profile-heading"><h2>Route profile</h2>
        <div role="tablist" aria-label="Route profile charts" className="profile-tabs">
          {profileTabs.map(name => <button key={name} type="button" role="tab" aria-selected={tab === name}
            onClick={() => { if (name !== tab) { closePoint(); setPreview(null); setTab(name); } }}>{name}</button>)}
        </div></div>
        {!readonly && <button ref={addButton} disabled={tab === "Events" ? !settings.use_events : !editableGroups.length} onClick={event => {
          const box = event.currentTarget.getBoundingClientRect();
          if (tab === "Events") { eventAdder.current?.({ x: box.left, y: box.bottom }); return; }
          addPoint(rounded(cursor ?? (zoom.view[0] + zoom.view[1]) / 2), { x: box.left, y: box.bottom });
        }}>Add point</button>}
        <ZoomControls zoom={zoom} select={false} />
      </div>
      {!readonly && <small className="muted">Click to add or edit. Drag a point to move it. Hold Shift to move in one direction only. Use the arrow keys to nudge a selected point.</small>}
      {error && !selection && <p role="alert" className="error">{error}</p>}
      <div className="graph-stack" role="tabpanel" aria-label={`${tab} charts`}>
        {visibleGroups.map(group => {
          const isSpeed = group === speedGroup;
          const disabled = isSpeed && !speedEnabled;
          const editable = !readonly && editableGroups.includes(group);
          const series: Series[] = group.fields.map((field, i) => ({
            key: field, label: group.names?.[i] ?? group.title,
            color: isSpeed ? chartColors[i === 1 ? 0 : i === 0 ? 1 : 2] : chartColors[0], dash: isSpeed && i !== 1,
            step: isSpeed, values: isSpeedField(field) ? speedTargetValues(route, field) : fieldSamples(route, field).map(([x, y]) => [x, ui(field, y)]),
          }));
          // Speed starts at 0 with round ticks; an empty chart shows 0–100 km/h.
          const speeds = series.flatMap(line => line.values.map(([, value]) => value)).filter(Number.isFinite);
          const speedTicks = isSpeed ? zeroBasedTicks(speeds.length ? Math.max(...speeds) * 1.08 : 100) : undefined;
          const range: [number, number] = speedTicks ? [0, speedTicks.at(-1)!] : chartRange(series, group.padding);
          return <Chart key={group.title} title={group.title} unit={group.unit} series={series} range={range} length={route.length_m}
            ticks={speedTicks}
            help={group.fields[0] === "curvature_per_m" ? "How sharply the road turns, estimated from the map at import. Tighter turns limit cornering speed. Click a point to set its radius in metres." : isSpeed
              ? speedHelp : chartHelp[group.fields[0]]} disabled={disabled}
            headingAction={isSpeed ? <button type="button" role="switch" aria-label="Use speed targets"
              aria-checked={speedEnabled} disabled={readonly} className="speed-switch" onClick={toggleSpeed} /> : undefined}
            cursor={cursor} move={setCursor} clear={() => { if (!gesture.current) setCursor(null); }}
            pointerDown={editable ? event => down(event, group, range) : undefined} zoom={zoom}>
            {editable && route.points.flatMap(point => group.fields.flatMap((field, i) => {
              if (point[field] == null) return [];
              const owner = isSpeedField(field) ? speedFieldGroups[field] : group;
              const dragged = preview?.group === owner && preview.original === point.distance_m ? preview : null;
              const distance = dragged ? dragged.distance : point.distance_m;
              const shown = dragged?.field === field && dragged.value !== null ? dragged.value : point[field]!;
              if (!visibleIn(distance, zoom.view)) return [];
              return <button type="button" className={`marker ${selection?.group === owner && selection.original === point.distance_m ? "selected" : ""}`}
                key={`${point.distance_m}:${field}`} data-distance={point.distance_m} data-field={field}
                style={{ left: `${percentIn(distance, zoom.view)}%`, top: `${100 * (range[1] - ui(field, shown)) / (range[1] - range[0])}%`, "--marker": series[i].color } as React.CSSProperties}
                aria-label={`Edit ${group.names?.[i] ?? group.title} at ${number(point.distance_m, 3)} m`}
                onClick={event => { if (event.detail === 0) openPoint(owner, point.distance_m); }} />;
            }))}
          </Chart>;
        })}
        {tab === "Weather" && <RoadConditionChart route={route} readonly={readonly} cursor={cursor} move={setCursor}
          clear={() => setCursor(null)} zoom={zoom} change={next => change({ ...draft, route: next })} />}
        {tab === "Events" && <EventsCharts route={route} settings={settings} readonly={readonly} cursor={cursor} move={setCursor} clear={() => setCursor(null)} zoom={zoom}
          change={next => change({ ...draft, route: next })} adder={eventAdder}
          toggle={() => change({ ...draft, settings: { ...settings, use_events: !settings.use_events } })} />}
      </div>
      <Axis length={route.length_m} cursor={cursor} view={zoom.view} />
      <ZoomBar zoom={zoom} />
      {selection && !readonly && <form ref={pointForm} tabIndex={-1} aria-labelledby="point-editor-title"
        className={`point-editor panel${adding ? " add-point" : ""}`} onSubmit={savePoint} style={panelStyle}>
        <div className="heading"><h3 id="point-editor-title">{adding ? "Add point" : "Edit point"}</h3>
          <button type="button" className="icon-button" aria-label="Close point editor" onClick={closePoint}>×</button></div>
        <Numeric label="Distance (m)" help="Distance along the road where the measurement applies. The solver keeps this distance exactly."
          value={selection.distance} min={0} max={route.length_m}
          disabled={selection.original === 0 || selection.original === route.length_m}
          change={distance => { if (distance !== null) select({ ...selection, distance }); }} />
        {adding && <small>Change the measurements you want to set at this distance.</small>}
        <div className={adding ? "form-grid" : "point-measurements"}>{(selection.group ? [selection.group] : editableGroups).flatMap(group => group.fields.map((field, i) => {
          if (field === "curvature_per_m") {
            const curvature = selection.values[field] ?? valueAt(route, field, selection.distance);
            return <Numeric key={field} label="Corner radius (m)" help={measurementHelp[field]}
              value={curvature ? rounded(1 / curvature) : 0} min={0}
              change={v => { if (v !== null) select({ ...selection, values: { ...selection.values, [field]: v === 0 ? 0 : 1 / Math.max(1, v) } }); }} />;
          }
          if (isSpeedField(field)) {
            const value = selection.values[field];
            return <Numeric key={field} dismiss label={`${group.names?.[i] ?? group.title} (${group.unit})`} help={measurementHelp[field]}
              value={value == null ? null : rounded(ui(field, value))}
              min={ui(field, fieldBounds[field][0])} max={ui(field, fieldBounds[field][1])}
              change={v => select({ ...selection, values: { ...selection.values, [field]: v === null ? null : si(field, v) } })} />;
          }
          return <Numeric key={field}
          label={`${group.names?.[i] ?? group.title} (${group.unit})`} help={measurementHelp[field]}
          value={rounded(ui(field, selection.values[field] ?? valueAt(route, field, selection.distance)))}
          min={ui(field, fieldBounds[field][0])} max={ui(field, fieldBounds[field][1])}
          change={v => { if (v !== null) select({ ...selection, values: { ...selection.values, [field]: si(field, v) } }); }} />;
        }))}</div>
        {(() => {
          const shown = (selection.group ? [selection.group] : editableGroups).flatMap(group =>
            group.fields.flatMap((field, i) => isSpeedField(field) ? [[field, group.names?.[i] ?? group.title] as const] : []));
          if (!shown.length) return null;
          return <details className="point-advanced" open={shown.some(([field]) => !!selection.values[offField(field)])}>
            <summary>Advanced</summary>
            <small>Switch a target off before or after this point, for example to cap the speed only on one stretch.</small>
            {shown.map(([field, name]) => <TargetOffSwitch key={field} label={`${name} target`}
              value={selection.values[offField(field)] ?? null} disabled={selection.values[field] == null}
              change={off => select({ ...selection, values: { ...selection.values, [offField(field)]: off } })} />)}
          </details>;
        })()}
        {error && <p role="alert" className="error">{error}</p>}
        <div className="actions">
          {selection.original !== null && <button type="button" className="danger" onClick={() => {
            if (applyRoute(editedRoute(route, selection.group.fields, selection.original, selection.distance, null))) closePoint();
          }}>Delete</button>}
          <button className="primary" type="submit">Apply point</button>
        </div>
      </form>}
    </div>
  </div>;
}
