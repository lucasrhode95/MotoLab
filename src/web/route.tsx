import { useCallback, useEffect, useRef, useState } from "react";
import type { CSSProperties, FormEvent, PointerEvent } from "react";
import { Axis, Chart, chartColors, chartRange, percentIn, useZoom, visibleIn, ZoomBar, ZoomControls } from "./chart";
import type { Series } from "./chart";
import { Field as InputField, Numeric } from "./inputs";
import { MapImport } from "./mapimport";
import { api, bounds, downloadRoute, number } from "./model";
import type { Conditions, Draft, Field, Point, Profile, Route } from "./model";

const speedFields = ["min_speed_mps", "reference_speed_mps", "max_speed_mps"] as const;
const defaultValues: Conditions = {
  elevation_m: 0, temperature_k: 293.15, headwind_mps: 0,
};
type Group = { title: string; unit: string; fields: readonly Field[]; names?: string[]; padding: number };
const groups: Group[] = [
  { title: "Speed targets", unit: "km/h", fields: speedFields, names: ["Minimum", "Average", "Maximum"], padding: 4 },
  { title: "Altitude", unit: "m", fields: ["elevation_m"], padding: 10 },
  { title: "Temperature", unit: "°C", fields: ["temperature_k"], padding: 2 },
  { title: "Headwind", unit: "km/h", fields: ["headwind_mps"], padding: 5 },
  { title: "Pressure", unit: "hPa", fields: ["pressure_pa"], padding: 5 },
];
const fieldBounds: Record<Field, [number, number]> = {
  min_speed_mps: [0, 300], reference_speed_mps: [0.00001, 300], max_speed_mps: [0.00001, 500],
  elevation_m: [-500, 5000], temperature_k: [233.15, 333.15], headwind_mps: [-60, 60], pressure_pa: [50000, 110000],
};
const measurementHelp: Record<Field, string> = {
  min_speed_mps: "Preferred lower speed. Staying below it adds a penalty that grows with the shortfall and time spent there.",
  reference_speed_mps: "Preferred cruising speed. The optimizer penalizes deviations in either direction.",
  max_speed_mps: "Preferred upper speed. Staying above it adds a penalty that grows with the excess and time spent there.",
  elevation_m: "Height above sea level. Changes in altitude determine the road slope. Altitude also affects estimated air pressure.",
  temperature_k: "Outside air temperature. It affects air density, aerodynamic drag, and the engine's available torque.",
  headwind_mps: "Wind along the route. Positive values blow against the motorcycle. Negative values are a tailwind.",
  pressure_pa: "Local atmospheric pressure in hectopascals. An explicit pressure series overrides the estimate from altitude.",
};
const speedHelp = "The dashed lines mark the preferred speed band. Sustained departures cost more than short transients, such as accelerating from a stop. The solid line is the average traffic speed and sets the cruising target. It may lie outside the band, as in a jam or where traffic exceeds the limit; the band then stretches to include it, so riding with traffic is not penalized. The switch in Simulation (advanced) controls the speed targets and the optional Economy time goal.";
const ui = (field: Field, value: number) => field.endsWith("_mps") ? value * 3.6 : field === "temperature_k" ? value - 273.15 : field === "pressure_pa" ? value / 100 : value;
const si = (field: Field, value: number) => field.endsWith("_mps") ? value / 3.6 : field === "temperature_k" ? value + 273.15 : field === "pressure_pa" ? value * 100 : value;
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

function routeError(route: Route) {
  const elevation = fieldSamples(route, "elevation_m");
  for (let i = 1; i < elevation.length; i++) {
    if (Math.abs(elevation[i][1] - elevation[i - 1][1]) >= elevation[i][0] - elevation[i - 1][0]) {
      return `Altitude changes must be smaller than the road distance near ${number(elevation[i - 1][0])} m.`;
    }
  }
  const speed = speedFields.map(field => fieldSamples(route, field));
  if (speed.some(series => series.length)) {
    if (speed.some(series => series[0]?.[0] !== 0)) return "The speed profile needs all three values at the start.";
    const positions = new Set(speed.flatMap(series => series.map(([x]) => x)));
    for (const x of positions) {
      const [min, avg, max] = speedFields.map(field => valueAt(route, field, x));
      if (!(min < avg && avg < max)) return `Minimum must be less than average, and average less than maximum, at ${number(x)} m.`;
    }
  }
  const pressure = fieldSamples(route, "pressure_pa");
  if (pressure.length && (pressure[0][0] !== 0 || pressure.at(-1)?.[0] !== route.length_m)) {
    return "An explicit pressure series needs values at both endpoints.";
  }
  return "";
}

type Anchor = { x: number; y: number };
type Selection = { distance: number; values: Conditions; anchor?: Anchor } & (
  { original: null; group?: never } | { original: number; group: Group }
);
type Gesture = { group: Group; original: number | null; x: number; y: number; bounds: DOMRect; range: [number, number]; hovered: Field };

export function RouteEditor({ draft, profiles, readonly, change }: {
  draft: Draft; profiles: Profile[]; readonly: boolean; change: (draft: Draft) => void;
}) {
  const { route, settings } = draft;
  const [cursor, setCursor] = useState<number | null>(null);
  const zoom = useZoom(route.length_m);
  const [selection, select] = useState<Selection | null>(null);
  const [preview, setPreview] = useState<{ group: Group; original: number; distance: number } | null>(null);
  const [error, setError] = useState("");
  const [mapOpen, setMapOpen] = useState(false);
  const gesture = useRef<Gesture | null>(null);
  const fileInput = useRef<HTMLInputElement>(null);
  const pointForm = useRef<HTMLFormElement>(null);
  const addButton = useRef<HTMLButtonElement>(null);
  const routeRef = useRef(route);
  routeRef.current = route;
  const speedPresent = fieldSamples(route, speedFields[1]).length > 0;
  const pressurePresent = fieldSamples(route, "pressure_pa").length > 0;
  const visibleGroups = groups.filter(group => group !== groups[0] || settings.use_route_targets && speedPresent)
    .filter(group => group !== groups[4] || pressurePresent);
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
    const { group, original, distance, values, anchor } = selection;
    const fields = group?.fields ?? visibleGroups.flatMap(item => item.fields).filter(field => values[field] != null);
    if (!fields.length) {
      setError("Change at least one measurement to add a point.");
      return;
    }
    if (distance !== original && route.points.some(p => p.distance_m === distance && fields.some(f => p[f] != null))) {
      setError("A measurement you changed already has a point at that distance. Select its marker to edit it.");
      return;
    }
    if (applyRoute(editedRoute(route, fields, original, distance, values))) {
      if (group) select({ group, original: distance, distance, values, anchor });
      else closePoint();
    }
  }

  function movePoint(group: Group, original: number, distance: number, anchor?: Anchor) {
    if (original === 0 || original === route.length_m || original === distance) return;
    if (route.points.some(p => p.distance_m === distance && group.fields.some(f => p[f] != null))) {
      setError("This chart already has a point at that distance.");
      return;
    }
    const values: Conditions = {};
    for (const field of group.fields) {
      const value = route.points.find(p => p.distance_m === original)?.[field];
      if (value != null) values[field] = value;
    }
    if (applyRoute(editedRoute(route, group.fields, original, distance, values))) {
      for (const f of group.fields) values[f] ??= valueAt(route, f, original);
      select({ group, original: distance, distance, values, anchor });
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
    const defaults = { ...route.defaults };
    const points = route.points.map(point => ({ ...point }));
    if (speedPresent) {
      if (!window.confirm("Remove the speed profile from this draft route?")) return;
      for (const field of speedFields) {
        delete defaults[field];
        for (const point of points) delete point[field];
      }
    } else Object.assign(defaults, { min_speed_mps: 6 / 3.6, reference_speed_mps: 50 / 3.6, max_speed_mps: 80 / 3.6 });
    applyRoute({ ...route, defaults, points: points.filter(point => Object.values(point).filter(value => value != null).length > 1) });
    select(null);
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
    const up = (current: globalThis.PointerEvent) => {
      const item = gesture.current;
      cleanup();
      setPreview(null);
      if (!item) return;
      const x = distanceAt(current.clientX, item.bounds);
      const anchor = { x: current.clientX, y: current.clientY };
      if (item.original !== null && Math.hypot(current.clientX - item.x, current.clientY - item.y) >= 4) {
        movePoint(item.group, item.original, x, anchor);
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
      if (!item || item.original === null || item.original === 0 || item.original === route.length_m) return;
      if (Math.hypot(current.clientX - item.x, current.clientY - item.y) < 4) return;
      const x = distanceAt(current.clientX, item.bounds);
      setPreview({ group, original: item.original, distance: x });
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
    <aside className="panel controls">
      <div><span className="section-label">Route setup</span><h2>Static route</h2></div>
      <InputField label="Route name" help="A label for this route, included in the downloaded route file."><input value={route.name} maxLength={80} disabled={readonly} onChange={e => change({ ...draft, route: { ...route, name: e.target.value } })} /></InputField>
      <Numeric label="Route length (km)" help="Total distance along the road. Changing it moves the endpoint and keeps interior measurements at their current distances."
        value={route.length_m / 1000} min={1} max={250} disabled={readonly} change={v => { if (v !== null) setDistance(rounded(v * 1000)); }} />
      {settings.use_route_targets && <Numeric label="Travel-time goal (min)"
        help="An optional arrival-time target for Economy. Arriving later adds a penalty. The goal is saved with this route."
        value={route.time_goal_s == null ? null : route.time_goal_s / 60} min={0.001} max={1440} disabled={readonly}
        dismiss change={value => change({ ...draft, route: { ...route, time_goal_s: value === null ? null : value * 60 } })} />}
      <InputField label="Motorcycle" help="The vehicle profile whose engine, drivetrain, and chassis are used for this simulation."><select value={draft.vehicle_id} disabled={readonly} onChange={e => change({ ...draft, vehicle_id: e.target.value })}>
        {!profiles.some(profile => profile.id === draft.vehicle_id && "vehicle" in profile) && <option value={draft.vehicle_id}>Saved profile</option>}
        {profiles.flatMap(p => "vehicle" in p ? <option key={p.id} value={p.id}>{p.vehicle.name}</option> : [])}
      </select></InputField>
      <div className="actions">
        {!readonly && <button onClick={() => setMapOpen(true)}>Route from map</button>}
        {!readonly && <button onClick={() => fileInput.current?.click()}>Import JSON</button>}
        <button onClick={() => downloadRoute(route)}>Download route</button>
        <input ref={fileInput} type="file" accept=".json,application/json" hidden onChange={e => {
          const file = e.target.files?.[0]; e.target.value = ""; if (file) importRoute(file);
        }} />
      </div>
      {route.source && <small className="route-source">{route.source}</small>}
      <MapImport open={mapOpen} track={route.track ?? undefined} close={() => setMapOpen(false)} imported={next => {
        if (window.confirm("Replace the current draft route with the route from the map? Saved runs keep their original route.")) {
          change({ ...draft, route: next }); select(null); setError("");
        }
      }} />
      {!readonly && settings.use_route_targets && <button onClick={toggleSpeed}>{speedPresent ? "Remove speed profile" : "Add speed profile"}</button>}
      {!readonly && !pressurePresent && <button onClick={() => applyRoute({ ...route, defaults: { ...route.defaults, pressure_pa: 101325 } })}>
        Add pressure override
      </button>}
      {!readonly && pressurePresent && <button onClick={() => {
        if (!window.confirm("Remove the explicit pressure series and use altitude-based pressure?")) return;
        const { pressure_pa: _pressure, ...defaults } = route.defaults;
        const points = route.points.map(({ pressure_pa: _value, ...point }) => point)
          .filter(point => Object.values(point).filter(value => value != null).length > 1);
        if (applyRoute({ ...route, defaults, points })) select(null);
      }}>Use altitude-based pressure</button>}
    </aside>
    <div className="panel charts-panel" onKeyDown={event => {
      if (readonly || !selection || selection.original === null || !["ArrowLeft", "ArrowRight"].includes(event.key) ||
          (event.target as HTMLElement).matches("input,select,textarea")) return;
      event.preventDefault();
      movePoint(selection.group, selection.original, bounds(selection.original + (event.key === "ArrowRight" ? 1 : -1) * settings.step_m, 0, route.length_m), selection.anchor);
    }}>
      <div className="chart-toolbar"><div><h2>Route profile</h2>{!readonly && <small>Click to add or edit. Drag to move. Use ← and → to nudge a selected point.</small>}</div>
        {!readonly && <button ref={addButton} onClick={event => {
          const box = event.currentTarget.getBoundingClientRect();
          addPoint(rounded(cursor ?? (zoom.view[0] + zoom.view[1]) / 2), { x: box.left, y: box.bottom });
        }}>Add point</button>}
        <ZoomControls zoom={zoom} select={false} />
      </div>
      {error && !selection && <p role="alert" className="error">{error}</p>}
      <div className="graph-stack">
        {visibleGroups.map(group => {
          const isSpeed = group === groups[0];
          const series: Series[] = group.fields.map((field, i) => ({
            key: field, label: group.names?.[i] ?? group.title,
            color: isSpeed ? chartColors[i === 1 ? 0 : i === 0 ? 1 : 2] : chartColors[0], dash: isSpeed && i !== 1,
            step: isSpeed, values: fieldSamples(route, field).map(([x, y]) => [x, ui(field, y)]),
          }));
          const range = chartRange(series, group.padding);
          return <Chart key={group.title} title={group.title} unit={group.unit} series={series} range={range} length={route.length_m}
            help={isSpeed ? speedHelp : undefined}
            cursor={cursor} move={setCursor} clear={() => { if (!gesture.current) setCursor(null); }}
            pointerDown={readonly ? undefined : event => down(event, group, range)} zoom={zoom}>
            {!readonly && route.points.flatMap(point => group.fields.flatMap((field, i) => {
              if (point[field] == null) return [];
              const distance = preview?.group === group && preview.original === point.distance_m ? preview.distance : point.distance_m;
              if (!visibleIn(distance, zoom.view)) return [];
              return <button type="button" className={`marker ${selection?.group === group && selection.original === point.distance_m ? "selected" : ""}`}
                key={`${point.distance_m}:${field}`} data-distance={point.distance_m} data-field={field}
                style={{ left: `${percentIn(distance, zoom.view)}%`, top: `${100 * (range[1] - ui(field, point[field]!)) / (range[1] - range[0])}%`, "--marker": series[i].color } as React.CSSProperties}
                aria-label={`Edit ${group.names?.[i] ?? group.title} at ${number(point.distance_m, 3)} m`}
                onClick={event => { if (event.detail === 0) openPoint(group, point.distance_m); }} />;
            }))}
          </Chart>;
        })}
      </div>
      <Axis length={route.length_m} cursor={cursor} view={zoom.view} />
      <ZoomBar zoom={zoom} />
      {selection && !readonly && <form ref={pointForm} tabIndex={-1} aria-labelledby="point-editor-title"
        className={`point-editor panel${adding ? " add-point" : ""}`} onSubmit={savePoint} style={panelStyle}>
        <div className="heading"><h3 id="point-editor-title">{adding ? "Add point" : "Edit point"}</h3>
          <button type="button" className="icon-button" aria-label="Close point editor" onClick={closePoint}>×</button></div>
        <Numeric label="Distance (m)" help="Distance along the road where the measurement applies. The simulator snaps authored points to its spatial grid when it runs."
          value={selection.distance} min={0} max={route.length_m}
          disabled={selection.original === 0 || selection.original === route.length_m}
          change={distance => { if (distance !== null) select({ ...selection, distance }); }} />
        {adding && <small>Change the measurements you want to set at this distance.</small>}
        <div className={adding ? "form-grid" : "point-measurements"}>{(selection.group ? [selection.group] : visibleGroups).flatMap(group => group.fields.map((field, i) => <Numeric key={field}
          label={`${group.names?.[i] ?? group.title} (${group.unit})`} help={measurementHelp[field]}
          value={rounded(ui(field, selection.values[field] ?? valueAt(route, field, selection.distance)))}
          min={ui(field, fieldBounds[field][0])} max={ui(field, fieldBounds[field][1])}
          change={v => { if (v !== null) select({ ...selection, values: { ...selection.values, [field]: si(field, v) } }); }} />))}</div>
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
