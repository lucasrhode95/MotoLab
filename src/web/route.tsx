import { useCallback, useEffect, useRef, useState } from "react";
import type { CSSProperties, FormEvent, PointerEvent } from "react";
import { Axis, Chart, chartColors, chartRange, percentIn, useZoom, visibleIn, ZoomBar, ZoomControls } from "./chart";
import type { Series } from "./chart";
import { Balloon, Check, Field as InputField, Numeric, RoadConditionInput } from "./inputs";
import { RouteMap } from "./routemap";
import { api, bounds, downloadRoute, effectiveMinimumValues, mappedLimitValues, number, sectionsFromLimits } from "./model";
import type { Conditions, Draft, Field, MinSpeedOverride, Point, RoadConditionOverride, Route, RouteEvent, Settings } from "./model";

const speedFields = ["min_speed_mps", "reference_speed_mps", "max_speed_mps"] as const;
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
const mappedSpeedGroup: Group = {
  ...groups[0], fields: ["reference_speed_mps"], names: ["Average (routing estimate)"],
};
const fieldBounds: Record<Field, [number, number]> = {
  min_speed_mps: [0, 300], reference_speed_mps: [0.00001, 300], max_speed_mps: [0.00001, 500],
  elevation_m: [-500, 5000], temperature_k: [233.15, 333.15], headwind_mps: [-60, 60],
  curvature_per_m: [0, 1],
};
const measurementHelp: Record<Field, string> = {
  min_speed_mps: "Preferred lower speed. Staying below it adds a penalty that grows with the shortfall and time spent there.",
  reference_speed_mps: "Preferred cruising speed. Deviations outside the average speed tolerance in Simulation → Rider add a penalty.",
  max_speed_mps: "Preferred upper speed. Staying above it adds a penalty that grows with the excess and time spent there.",
  elevation_m: "Height above sea level. Changes in altitude determine the road slope. Altitude also affects estimated air pressure.",
  temperature_k: "Outside air temperature. It affects air density, aerodynamic drag, and the engine's available torque.",
  headwind_mps: "Wind along the route. Positive values blow against the motorcycle. Negative values are a tailwind.",
  curvature_per_m: "Radius in metres. Smaller radii mean tighter turns. Enter 0 for a straight road. Curvature blends between adjacent points.",
};
const speedHelp = "The solid line is the cruising target. The dashed lines show the preferred band. Turn the switch off to keep the values and ignore them during simulation.";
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
      for (const field of fields) delete old[field];
      if (Object.keys(old).filter(key => old[key as keyof Point] != null).length <= 1) table.delete(original);
    }
  }
  if (values) {
    const point = table.get(destination) ?? { distance_m: destination };
    for (const field of fields) if (values[field] != null) point[field] = values[field];
    table.set(destination, point);
  }
  return { ...route, points: [...table.values()].sort((a, b) => a.distance_m - b.distance_m) };
}

function reversedRoute(route: Route): Route {
  const reverseWind = (value: number | null | undefined) => value == null ? value : -value;
  const mapped = !!route.speed_limits?.length;
  const points = new Map<number, Point>(route.points.map(point => {
    const distance = route.length_m - point.distance_m;
    const reversed = { ...point, distance_m: distance };
    delete reversed.rain_age_hours;
    if (mapped) delete reversed.reference_speed_mps;
    if (point.headwind_mps != null) reversed.headwind_mps = -point.headwind_mps;
    return [distance, reversed];
  }));
  const rainSamples = route.points.flatMap(point => point.rain_age_hours == null ? [] : [[point.distance_m, point.rain_age_hours] as const]);
  if (rainSamples.length) {
    const rain = new Map<number, number>([[0, route.defaults.rain_age_hours ?? 168], ...rainSamples]);
    const ages = [...rain];
    for (const [i, [start, age]] of ages.entries()) {
      const end = ages[i + 1]?.[0] ?? route.length_m;
      if (start === end) continue;
      const distance = route.length_m - end;
      points.set(distance, { ...points.get(distance), distance_m: distance, rain_age_hours: age });
    }
  }
  if (mapped) {
    const pace = fieldSamples(route, "reference_speed_mps");
    for (let i = 0; i + 1 < pace.length; i++) {
      const distance = route.length_m - pace[i + 1][0];
      points.set(distance, { ...points.get(distance), distance_m: distance, reference_speed_mps: pace[i][1] });
    }
  }
  return {
    ...route,
    defaults: { ...route.defaults, headwind_mps: reverseWind(route.defaults.headwind_mps) },
    points: [...points.values()].sort((left, right) => left.distance_m - right.distance_m),
    road_condition_overrides: route.road_condition_overrides?.map(section => ({
      ...section, start_m: route.length_m - section.end_m, end_m: route.length_m - section.start_m,
    })).reverse(),
    min_speed_overrides: route.min_speed_overrides?.map(section => ({
      ...section, start_m: route.length_m - section.end_m, end_m: route.length_m - section.start_m,
    })).reverse(),
    speed_limits: route.speed_limits?.map((entry, index, entries) => ({
      distance_m: route.length_m - (entries[index + 1]?.distance_m ?? route.length_m),
      max_speed_mps: entry.reverse_max_speed_mps,
      reverse_max_speed_mps: entry.max_speed_mps,
    })).reverse(),
    track: route.track?.map(([distance, latitude, longitude]) => [
      route.length_m - distance, latitude, longitude,
    ] as [number, number, number]).reverse(),
  };
}

function routeError(route: Route) {
  let previousEnd = 0;
  for (const section of route.road_condition_overrides ?? []) {
    if (section.start_m < previousEnd || section.end_m <= section.start_m || section.end_m > route.length_m)
      return "Road condition overrides must fit within the route and cannot overlap.";
    previousEnd = section.end_m;
  }
  previousEnd = 0;
  for (const section of route.min_speed_overrides ?? []) {
    if (section.start_m < previousEnd || section.end_m <= section.start_m || section.end_m > route.length_m)
      return "Minimum-speed sections must fit within the route and cannot overlap.";
    previousEnd = section.end_m;
  }
  const elevation = fieldSamples(route, "elevation_m");
  for (let i = 1; i < elevation.length; i++) {
    if (Math.abs(elevation[i][1] - elevation[i - 1][1]) >= elevation[i][0] - elevation[i - 1][0]) {
      return `Altitude changes must be smaller than the road distance near ${number(elevation[i - 1][0])} m.`;
    }
  }
  const speed = speedFields.map(field => fieldSamples(route, field));
  if (!route.speed_limits?.length && speed.some(series => series.length)) {
    if (speed.some(series => series[0]?.[0] !== 0)) return "The speed profile needs all three values at the start.";
    const positions = new Set(speed.flatMap(series => series.map(([x]) => x)));
    for (const x of positions) {
      const min = valueAt(route, speedFields[0], x), max = valueAt(route, speedFields[2], x);
      if (!(min < max)) return `Minimum must be below maximum at ${number(x)} m.`;
    }
  }
  return "";
}

function wetRoadSeries(route: Route, settings: Settings): Series[] {
  const overrides = route.road_condition_overrides ?? [];
  const rain = new Map([[0, route.defaults.rain_age_hours ?? 168]]);
  for (const point of route.points) if (point.rain_age_hours != null) rain.set(point.distance_m, point.rain_age_hours);
  const distance = [...new Set([0, route.length_m, ...rain.keys(), ...overrides.flatMap(section => [section.start_m, section.end_m])])].sort((a, b) => a - b);
  let rainAge = 168;
  let overrideIndex = 0;
  const values: [number, number][] = [];
  for (const x of distance.slice(0, -1)) {
    rainAge = rain.get(x) ?? rainAge;
    while ((overrides[overrideIndex]?.end_m ?? Infinity) <= x) overrideIndex++;
    const section = overrides[overrideIndex];
    const wet = section && section.start_m <= x ? section.condition === "wet"
      : route.road_condition === "wet" || route.road_condition === "forecast" && rainAge <= settings.rain_lookback_hours;
    if (values.at(-1)?.[1] !== Number(wet)) values.push([x, Number(wet)]);
  }
  values.push([route.length_m, values.at(-1)?.[1] ?? 0]);
  return [{ key: "wet", label: "Wet (1) / Dry (0)", color: chartColors[1], values, step: true }];
}

function RoadOverrides({ route, readonly, apply }: { route: Route; readonly: boolean; apply: (route: Route) => boolean }) {
  const sections = route.road_condition_overrides ?? [];
  const [editing, edit] = useState<number>();
  const [section, setSection] = useState<RoadConditionOverride>({ start_m: 0, end_m: 0, condition: "wet" });
  const start = (index: number) => {
    edit(index);
    setSection(sections[index] ?? { start_m: 0, end_m: 0, condition: "wet" });
  };
  return <details className="road-overrides">
    <summary>Road condition overrides {sections.length ? `(${sections.length})` : ""}</summary>
    <div className="controls">
      {sections.map((item, index) => <div className="heading" key={item.start_m}>
        <span>{number(item.start_m)}–{number(item.end_m)} m · {item.condition === "wet" ? "Wet" : "Dry"}</span>
        {!readonly && <button type="button" onClick={() => start(index)}>Edit</button>}
      </div>)}
      {!readonly && editing === undefined && <button type="button" disabled={sections.length >= 200} onClick={() => start(sections.length)}>Add section</button>}
      {!readonly && editing !== undefined && <form className="controls" onSubmit={event => {
        event.preventDefault();
        const next = sections.filter((_, index) => index !== editing);
        next.push(section);
        next.sort((a, b) => a.start_m - b.start_m);
        if (apply({ ...route, road_condition_overrides: next })) edit(undefined);
      }}>
        <Numeric label="Section start (m)" min={0} max={route.length_m} value={section.start_m} change={value => { if (value !== null) setSection({ ...section, start_m: value }); }} />
        <Numeric label="Section end (m)" min={0} max={route.length_m} value={section.end_m} change={value => { if (value !== null) setSection({ ...section, end_m: value }); }} />
        <InputField label="Section condition"><select value={section.condition} onChange={e => setSection({ ...section, condition: e.target.value as RoadConditionOverride["condition"] })}>
          <option value="wet">Wet</option><option value="dry">Dry</option>
        </select></InputField>
        <div className="actions">
          {editing < sections.length && <button type="button" className="danger" onClick={() => {
            if (apply({ ...route, road_condition_overrides: sections.filter((_, index) => index !== editing) })) edit(undefined);
          }}>Remove</button>}
          <button type="button" onClick={() => edit(undefined)}>Cancel</button><button type="submit">Apply section</button>
        </div>
      </form>}
    </div>
  </details>;
}

function MinimumSpeedSections({ route, readonly, apply }: { route: Route; readonly: boolean; apply: (route: Route) => boolean }) {
  const sections = route.min_speed_overrides ?? [];
  const [editing, edit] = useState<number>();
  const [section, setSection] = useState<MinSpeedOverride>({ start_m: 0, end_m: 0, min_speed_mps: 60 / 3.6 });
  const [limitKmh, setLimitKmh] = useState(80);
  const [minimumKmh, setMinimumKmh] = useState(60);
  const mapped = !!route.speed_limits?.length;
  const start = (index: number) => {
    edit(index);
    setSection(sections[index] ?? { start_m: 0, end_m: 0, min_speed_mps: minimumKmh / 3.6 });
  };
  return <details className="road-overrides">
    <summary>Minimum speed sections {sections.length ? `(${sections.length})` : ""}</summary>
    <div className="controls">
      <small>Raise the minimum speed on stretches where traffic expects more, for example a highway.
        The plan is penalized for riding below it. It cannot exceed the speed limit.</small>
      {sections.map((item, index) => <div className="heading" key={item.start_m}>
        <span>{number(item.start_m)}–{number(item.end_m)} m · {number(item.min_speed_mps * 3.6, 0)} km/h</span>
        {!readonly && <button type="button" onClick={() => start(index)}>Edit</button>}
      </div>)}
      {!readonly && editing === undefined && <button type="button" disabled={sections.length >= 200} onClick={() => start(sections.length)}>Add section</button>}
      {!readonly && editing !== undefined && <form className="controls" onSubmit={event => {
        event.preventDefault();
        const next = sections.filter((_, index) => index !== editing);
        next.push(section);
        next.sort((a, b) => a.start_m - b.start_m);
        if (apply({ ...route, min_speed_overrides: next })) edit(undefined);
      }}>
        <Numeric label="Section start (m)" min={0} max={route.length_m} value={section.start_m} change={value => { if (value !== null) setSection({ ...section, start_m: value }); }} />
        <Numeric label="Section end (m)" min={0} max={route.length_m} value={section.end_m} change={value => { if (value !== null) setSection({ ...section, end_m: value }); }} />
        <Numeric label="Minimum speed (km/h)" min={0} max={1080} value={Math.round(section.min_speed_mps * 3.6 * 100) / 100}
          change={value => { if (value !== null) setSection({ ...section, min_speed_mps: value / 3.6 }); }} />
        <div className="actions">
          {editing < sections.length && <button type="button" className="danger" onClick={() => {
            if (apply({ ...route, min_speed_overrides: sections.filter((_, index) => index !== editing) })) edit(undefined);
          }}>Remove</button>}
          <button type="button" onClick={() => edit(undefined)}>Cancel</button><button type="submit">Apply section</button>
        </div>
      </form>}
      {!readonly && mapped && <div className="form-grid">
        <Numeric label="Roads with a limit of at least (km/h)" min={0} max={300} value={limitKmh}
          change={value => { if (value !== null) setLimitKmh(value); }} />
        <Numeric label="get a minimum of (km/h)" min={0} max={300} value={minimumKmh}
          change={value => { if (value !== null) setMinimumKmh(value); }} />
        <button type="button" disabled={editing !== undefined} onClick={() => {
          if (apply({ ...route, min_speed_overrides: sectionsFromLimits(route, limitKmh, minimumKmh) })) edit(undefined);
        }}>Fill from speed limits</button>
      </div>}
    </div>
  </details>;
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

function EventsChart({ route, settings, readonly, cursor, move, clear, zoom, change }: {
  route: Route; settings: Settings; readonly: boolean; cursor: number | null; move: (distance: number) => void; clear: () => void;
  zoom: ReturnType<typeof useZoom>; change: (route: Route) => void;
}) {
  const [editingIndex, setEditingIndex] = useState<number | null>(null);
  const [form, setForm] = useState<RouteEvent | null>(null);
  const [issue, setIssue] = useState("");
  const [anchorY, setAnchorY] = useState(8);
  const [drag, setDrag] = useState<{ index: number; distance: number } | null>(null);
  const dragMoved = useRef(false);
  const defaultLight = (distance: number): RouteEvent => ({
    distance_m: distance, kind: "traffic_light", mode: "probabilistic",
    closed_s: settings.traffic_light_closed_s, open_s: settings.traffic_light_open_s,
    probability_closed: settings.traffic_light_probability_closed,
    wait_s: settings.traffic_light_wait_s, source: "",
  });
  const addEvent = (anchor: number) => {
    const distance = rounded(bounds(cursor ?? (zoom.view[0] + zoom.view[1]) / 2, 0, route.length_m));
    setEditingIndex(null);
    setForm({ distance_m: distance, kind: "stop_sign", wait_s: settings.stop_sign_wait_s, source: "" });
    setIssue("");
    setAnchorY(anchor);
  };
  const save = (event: FormEvent) => {
    event.preventDefault();
    if (!form) return;
    const events = route.events.map((item, index) => index === editingIndex ? form : item);
    if (editingIndex === null) events.push(form);
    events.sort((left, right) => left.distance_m - right.distance_m);
    if (events.some(item => item.distance_m < 0 || item.distance_m > route.length_m) ||
        events.some((item, index) => index > 0 && item.distance_m - events[index - 1].distance_m < 5)) {
      setIssue("Route events must be at least 5 m apart and within the route.");
      return;
    }
    if (stopAtEndpoint(form, route.length_m)) {
      setIssue("Place this event between the start and finish so there is room to stop and continue.");
      return;
    }
    change({ ...route, events });
    setForm(null); setEditingIndex(null); setIssue("");
  };
  const remove = () => {
    if (editingIndex === null) return;
    change({ ...route, events: route.events.filter((_, index) => index !== editingIndex) });
    setForm(null); setEditingIndex(null); setIssue("");
  };
  const moveEvent = (index: number, distance: number) => {
    const events = route.events.map((event, i) => i === index ? { ...event, distance_m: rounded(distance) } : event)
      .sort((left, right) => left.distance_m - right.distance_m);
    if (events.some((event, i) => stopAtEndpoint(event, route.length_m) ||
        i > 0 && event.distance_m - events[i - 1].distance_m < 5)) return;
    change({ ...route, events });
  };
  return <div className="route-events-editor">
    <Chart title="Events" unit="" series={[]} range={[0, 1]} ticks={[0, 0.5, 1]} length={route.length_m}
      cursor={cursor} move={move} clear={() => { if (!drag) clear(); }} zoom={zoom}
      headingAction={!readonly ? <button type="button" onClick={event => addEvent(event.currentTarget.getBoundingClientRect().bottom)}>Add event</button> : undefined}>
      {route.events.map((item, index) => {
        const distance = drag?.index === index ? drag.distance : item.distance_m;
        if (!visibleIn(distance, zoom.view)) return null;
        const color = item.kind === "traffic_light" ? item.mode === "open" ? "#39bd8b" : item.mode === "closed" ? "#ef6868" : "#f2b84b"
          : item.kind === "stop_sign" ? "#ef6868" : "#a7b4c0";
        return <button key={item.source + ":" + index} type="button" className="route-event-marker"
          style={{ left: percentIn(distance, zoom.view) + "%", top: "50%", "--event-color": color } as CSSProperties}
          aria-label={eventLabel(item) + " at " + number(distance) + " m" + (item.source ? ", " + item.source : "")}
          onPointerDown={eventPointer => {
            if (readonly || eventPointer.button !== 0) return;
            eventPointer.preventDefault(); eventPointer.stopPropagation();
            eventPointer.currentTarget.setPointerCapture(eventPointer.pointerId);
            dragMoved.current = false; setDrag({ index, distance });
          }} onPointerMove={eventPointer => {
            if (drag?.index !== index || !eventPointer.currentTarget.hasPointerCapture(eventPointer.pointerId)) return;
            eventPointer.stopPropagation();
            const plot = eventPointer.currentTarget.parentElement!.getBoundingClientRect();
            const next = bounds((eventPointer.clientX - plot.left) / plot.width, 0, 1) * route.length_m;
            if (Math.abs(next - item.distance_m) > 1) dragMoved.current = true;
            setDrag({ index, distance: next }); move(next);
          }} onPointerUp={() => {
            if (drag?.index === index) { moveEvent(index, drag.distance); setDrag(null); }
          }} onPointerCancel={() => setDrag(null)} onClick={click => {
            if (readonly || dragMoved.current) { dragMoved.current = false; return; }
            setEditingIndex(index); setForm({ ...item }); setIssue(""); setAnchorY(click.clientY);
          }}>
          {eventSymbol(item)}
        </button>;
      })}
    </Chart>
    {form && <form className="panel controls event-editor" onSubmit={save}
      style={{ "--event-top": `${Math.max(8, Math.min(anchorY + 10, window.innerHeight - 480))}px` } as CSSProperties}>
      <div className="heading"><h3>{editingIndex === null ? "Add route event" : eventLabel(form)}</h3>
        <button type="button" className="icon-button" aria-label="Close event editor" onClick={() => { setForm(null); setIssue(""); }}>×</button></div>
      <Numeric label="Distance (m)" value={form.distance_m} min={0} max={route.length_m} change={value => {
        if (value !== null) setForm({ ...form, distance_m: value });
      }} />
      <InputField label="Event type"><select value={form.kind} onChange={event => {
        const kind = event.target.value as RouteEvent["kind"];
        const next: RouteEvent = kind === "traffic_light" ? defaultLight(form.distance_m)
          : { distance_m: form.distance_m, kind, wait_s: kind === "stop_sign" ? settings.stop_sign_wait_s : 0, source: form.source };
        setForm(next);
      }}><option value="traffic_light">Traffic light</option><option value="stop_sign">Stop sign</option><option value="give_way">Give way</option></select></InputField>
      {form.kind === "traffic_light" && <>
        <InputField label="Signal state"><select value={form.mode ?? "probabilistic"} onChange={event => setForm({ ...form, mode: event.target.value as RouteEvent["mode"] })}>
          <option value="probabilistic">Probabilistic</option><option value="open">Always open</option><option value="closed">Always closed</option>
        </select></InputField>
        {(form.mode ?? "probabilistic") === "probabilistic" && <div className="form-grid">
          <Numeric label="Closed phase (s)" value={form.closed_s ?? settings.traffic_light_closed_s} min={1} max={600} change={value => value !== null && setForm({ ...form, closed_s: value })} />
          <Numeric label="Open phase (s)" value={form.open_s ?? settings.traffic_light_open_s} min={1} max={600} change={value => value !== null && setForm({ ...form, open_s: value })} />
          <Numeric label="Amber phase (s)" value={form.amber_s ?? null} min={0.1} max={60} dismiss
            help="Leave blank to estimate the amber duration from the route’s local maximum speed."
            change={value => setForm({ ...form, amber_s: value })} />
          <Check label="Countdown display" checked={form.countdown ?? false}
            help="The rider can see how much time remains in the current phase."
            change={countdown => setForm({ ...form, countdown })} />
        </div>}
        {form.mode === "closed" && <Numeric label="Wait if closed (s)" value={form.wait_s ?? settings.traffic_light_wait_s} min={0} max={600} change={value => value !== null && setForm({ ...form, wait_s: value })} />}
      </>}
      {form.kind === "stop_sign" && <Numeric label="Wait (s)" value={form.wait_s ?? settings.stop_sign_wait_s} min={0} max={600}
        change={value => value !== null && setForm({ ...form, wait_s: value })} />}
      {form.source && <small>Source {form.source}</small>}
      {issue && <p className="error" role="alert">{issue}</p>}
      <div className="actions">{editingIndex !== null && <button type="button" className="danger" onClick={remove}>Delete</button>}
        <button type="submit" className="primary">Apply event</button></div>
    </form>}
  </div>;
}

type Anchor = { x: number; y: number };
type Selection = { distance: number; values: Conditions; anchor?: Anchor } & (
  { original: null; group?: never } | { original: number; group: Group }
);
type Gesture = { group: Group; original: number | null; x: number; y: number; bounds: DOMRect; range: [number, number]; hovered: Field };

const profileTabs = ["Speed", "Terrain", "Weather"] as const;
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
  const routeRef = useRef(route);
  routeRef.current = route;
  const speedPresent = fieldSamples(route, speedFields[1]).length > 0;
  const speedEnabled = settings.use_speed_targets && speedPresent;
  const hasMappedLimits = !!route.speed_limits?.length;
  const speedGroup = hasMappedLimits ? mappedSpeedGroup : groups[0];
  const [, altitude, temperature, headwind, curvature] = groups;
  const visibleGroups = tab === "Speed" ? [speedGroup] : tab === "Terrain" ? [altitude, curvature] : [temperature, headwind];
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
    const values: Conditions = {};
    if (clicked) values[clicked.field] = rounded(bounds(clicked.value, ...fieldBounds[clicked.field]));
    setError("");
    select({ distance, original: null, values, anchor });
  }

  function openPoint(group: Group, distance: number, anchor?: Anchor) {
    const values: Conditions = {};
    for (const field of group.fields) values[field] = valueAt(route, field, distance);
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
    const values: Conditions = {};
    for (const field of group.fields) {
      const value = route.points.find(p => p.distance_m === original)?.[field];
      if (value != null) values[field] = value;
    }
    if (set) values[set.field] = set.value;
    if (applyRoute(editedRoute(route, group.fields, original, to, values))) {
      for (const f of group.fields) values[f] ??= valueAt(route, f, original);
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
    const next = speedPresent ? route : { ...route, defaults: {
      ...route.defaults, reference_speed_mps: 50 / 3.6,
      ...(hasMappedLimits ? {} : { min_speed_mps: 6 / 3.6, max_speed_mps: 80 / 3.6 }),
    } };
    change({ ...draft, route: next, settings: { ...settings, use_speed_targets: !speedEnabled } });
    closePoint();
  }

  function down(event: PointerEvent<HTMLDivElement>, group: Group, range: [number, number]) {
    if (event.button !== 0 || !event.isPrimary) return;
    const marker = (event.target as HTMLElement).closest<HTMLButtonElement>("[data-distance]");
    marker?.focus({ preventScroll: true });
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
        const step = field === "curvature_per_m" ? 100 : 10;
        value = rounded(bounds(si(field, Math.round(shown * step) / step), ...fieldBounds[field]));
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
        const value = si(item.hovered, item.range[1] - y * (item.range[1] - item.range[0]));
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
          value={route.length_m / 1000} min={1} max={250} disabled={readonly || mapped} change={v => { if (v !== null) setDistance(rounded(v * 1000)); }} />
        <Numeric label="Arrival target (min)"
          help="Optional. Arriving later than this adds a penalty in every objective. Leave blank to let the objective decide."
          value={route.time_goal_s == null ? null : route.time_goal_s / 60} min={0.001} max={1440} disabled={readonly}
          dismiss change={value => change({ ...draft, route: { ...route, time_goal_s: value === null ? null : value * 60 } })} />
        <RoadConditionInput value={route.road_condition ?? "dry"} disabled={readonly}
          forecast={route.points.some(point => point.rain_age_hours != null) || route.defaults.rain_age_hours != null}
          change={road_condition => change({ ...draft, route: { ...route, road_condition } })} />
        {route.osm_data_status === "unavailable" && <small className="error">OpenStreetMap traffic controls and speed limits were unavailable at import.</small>}
        {route.osm_data_status === "cached" && <small>Traffic controls and speed limits came from a previous lookup for this route.</small>}
        <input ref={fileInput} type="file" accept=".json,application/json" hidden onChange={e => {
          const file = e.target.files?.[0]; e.target.value = ""; if (file) importRoute(file);
        }} />
      </section>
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
        {!readonly && <button ref={addButton} disabled={!editableGroups.length} onClick={event => {
          const box = event.currentTarget.getBoundingClientRect();
          addPoint(rounded(cursor ?? (zoom.view[0] + zoom.view[1]) / 2), { x: box.left, y: box.bottom });
        }}>Add point</button>}
        <ZoomControls zoom={zoom} select={false} />
      </div>
      {!readonly && <small className="muted">Click to add or edit. Drag a point to move it. Hold Shift to move in one direction only. Use ← and → to nudge a selected point.</small>}
      {tab === "Speed" && <div className="profile-tools"><MinimumSpeedSections route={route} readonly={readonly} apply={applyRoute} /></div>}
      {tab === "Weather" && <div className="profile-tools"><RoadOverrides route={route} readonly={readonly} apply={applyRoute} /></div>}
      {error && !selection && <p role="alert" className="error">{error}</p>}
      <div className="graph-stack" role="tabpanel" aria-label={`${tab} charts`}>
        {visibleGroups.map(group => {
          const isSpeed = group === speedGroup;
          const disabled = isSpeed && !speedEnabled;
          const editable = !readonly && editableGroups.includes(group);
          const series: Series[] = group.fields.map((field, i) => ({
            key: field, label: group.names?.[i] ?? group.title,
            color: isSpeed && !hasMappedLimits ? chartColors[i === 1 ? 0 : i === 0 ? 1 : 2] : chartColors[0], dash: isSpeed && !hasMappedLimits && i !== 1,
            step: isSpeed, values: isSpeed && !hasMappedLimits && field === "min_speed_mps" && route.min_speed_overrides?.length
              ? effectiveMinimumValues(route) : fieldSamples(route, field).map(([x, y]) => [x, ui(field, y)]),
          }));
          if (isSpeed && hasMappedLimits) series.push(
            { key: "mapped-min", label: `Minimum (${Math.round(100 * route.min_speed_fraction)}% of the limit${route.min_speed_overrides?.length ? ", or your section" : ""})`, color: chartColors[1], step: true, dash: true, values: effectiveMinimumValues(route) },
            { key: "mapped-max", label: "Mapped speed limit", color: chartColors[2], step: true, dash: true, values: mappedLimitValues(route, 1) },
          );
          const range = chartRange(series, group.padding);
          return <Chart key={group.title} title={group.title} unit={group.unit} series={series} range={range} length={route.length_m}
            help={group.fields[0] === "curvature_per_m" ? "Curvature is estimated from the map at import. Click a point to set its radius in metres." : isSpeed ? hasMappedLimits
              ? "Dashed lines show the mapped speed limit and the minimum: the configured share of the limit, or the minimum-speed sections you added. Gaps indicate unknown limits. The solid average is an editable OSRM routing estimate."
              : speedHelp : undefined} disabled={disabled}
            headingAction={isSpeed ? <button type="button" role="switch" aria-label="Use speed targets"
              aria-checked={speedEnabled} disabled={readonly} className="speed-switch" onClick={toggleSpeed} /> : undefined}
            cursor={cursor} move={setCursor} clear={() => { if (!gesture.current) setCursor(null); }}
            pointerDown={editable ? event => down(event, group, range) : undefined} zoom={zoom}>
            {editable && route.points.flatMap(point => group.fields.flatMap((field, i) => {
              if (point[field] == null) return [];
              const dragged = preview?.group === group && preview.original === point.distance_m ? preview : null;
              const distance = dragged ? dragged.distance : point.distance_m;
              const shown = dragged?.field === field && dragged.value !== null ? dragged.value : point[field]!;
              if (!visibleIn(distance, zoom.view)) return [];
              return <button type="button" className={`marker ${selection?.group === group && selection.original === point.distance_m ? "selected" : ""}`}
                key={`${point.distance_m}:${field}`} data-distance={point.distance_m} data-field={field}
                style={{ left: `${percentIn(distance, zoom.view)}%`, top: `${100 * (range[1] - ui(field, shown)) / (range[1] - range[0])}%`, "--marker": series[i].color } as React.CSSProperties}
                aria-label={`Edit ${group.names?.[i] ?? group.title} at ${number(point.distance_m, 3)} m`}
                onClick={event => { if (event.detail === 0) openPoint(group, point.distance_m); }} />;
            }))}
          </Chart>;
        })}
        {tab === "Weather" && (route.road_condition !== undefined && route.road_condition !== "dry" || !!route.road_condition_overrides?.length) &&
          <Chart title="Road wetness" unit="" series={wetRoadSeries(route, settings)} range={[-0.1, 1.1]} ticks={[0, 1]}
            length={route.length_m} cursor={cursor} move={setCursor} clear={() => setCursor(null)} zoom={zoom} />}
        {tab === "Speed" && <EventsChart route={route} settings={settings} readonly={readonly} cursor={cursor} move={setCursor} clear={() => setCursor(null)} zoom={zoom}
          change={next => change({ ...draft, route: next })} />}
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
          return <Numeric key={field}
          label={`${group.names?.[i] ?? group.title} (${group.unit})`} help={measurementHelp[field]}
          value={rounded(ui(field, selection.values[field] ?? valueAt(route, field, selection.distance)))}
          min={ui(field, fieldBounds[field][0])} max={ui(field, fieldBounds[field][1])}
          change={v => { if (v !== null) select({ ...selection, values: { ...selection.values, [field]: si(field, v) } }); }} />;
        }))}</div>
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
