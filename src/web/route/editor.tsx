import { useCallback, useEffect, useRef, useState } from "react";
import type { CSSProperties, FormEvent, PointerEvent } from "react";
import { Axis, Chart, chartColors, chartRange, percentIn, useCursor, useZoom, visibleIn, zeroBasedTicks, ZoomBar, ZoomControls } from "../chart";
import type { Series } from "../chart";
import { api, bounds, isSpeedField, number, offField, speedTargetValues } from "../model";
import type { Draft, Field, Route } from "../model";
import { editedRoute, fieldSamples, reversedRoute, routeError, valueAt } from "./edit";
import { EventsCharts } from "./events";
import { chartHelp, fieldBounds, groups, HANDLE_LIMIT, rounded, si, snap, speedFieldGroups, speedHelp, ui } from "./fields";
import type { Group, Values } from "./fields";
import { PointForm } from "./pointform";
import type { Selection } from "./pointform";
import { DRAG_PX, followPointer } from "./pointer";
import type { Anchor } from "./pointer";
import { RoadConditionChart } from "./road";
import { RouteSidebar } from "./sidebar";

/** What a drag would do to a point: a new distance, and a new value for one of its fields. */
type Target = { field: Field; distance: number; value: number | null };

const [speedGroup, altitude, temperature, headwind, curvature] = groups;
const profileTabs = { Speed: [speedGroup], Terrain: [altitude, curvature], Events: [], Weather: [temperature, headwind] } satisfies Record<string, Group[]>;
type ProfileTab = keyof typeof profileTabs;

export function RouteEditor({ draft, change, openMap }: {
  draft: Draft;
  /** Returns whether the change was kept. */
  change: (draft: Draft) => boolean;
  /** Open the map page to build or change the route. */
  openMap: () => void;
}) {
  const { route, settings } = draft;
  const cursor = useCursor();
  const zoom = useZoom(route.length_m);
  const [selection, select] = useState<Selection | null>(null);
  const [preview, setPreview] = useState<Target & { group: Group; original: number } | null>(null);
  const [error, setError] = useState("");
  const [tab, setTab] = useState<ProfileTab>("Speed");
  const pointForm = useRef<HTMLFormElement>(null);
  const addButton = useRef<HTMLButtonElement>(null);
  const eventAdder = useRef<((anchor: Anchor) => void) | null>(null);
  const routeRef = useRef(route);
  routeRef.current = route;
  const speedEnabled = settings.use_speed_targets;
  const visibleGroups: Group[] = profileTabs[tab];
  const editableGroups = visibleGroups.filter(group => group !== speedGroup || speedEnabled);
  const crowded = (group: Group) => group.fields.reduce((total, field) =>
    total + route.points.filter(point => point[field] != null && visibleIn(point.distance_m, zoom.view)).length, 0) > HANDLE_LIMIT;
  const pointOpen = selection !== null;
  const adding = selection?.original === null;
  const changeRoute = (next: Route) => change({ ...draft, route: next });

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
    if (!changeRoute(next)) return false;
    setError("");
    return true;
  }

  function addPoint(distance: number, anchor: Anchor, values: Values = {}) {
    setError("");
    select({ distance, original: null, values, anchor });
  }

  /** A point's own values. Measurements that blend between points also get a value where it has none. */
  function valuesAt(group: Group, distance: number): Values {
    const point = route.points.find(item => item.distance_m === distance);
    const values: Values = {};
    for (const field of group.fields) {
      if (!isSpeedField(field)) values[field] = valueAt(route, field, distance);
      else { values[field] = point?.[field] ?? null; values[offField(field)] = point?.[offField(field)] ?? null; }
    }
    return values;
  }

  function openPoint(group: Group, distance: number, anchor?: Anchor) {
    setError("");
    select({ group, distance, original: distance, values: valuesAt(group, distance), anchor });
  }

  function setLength(next: number) {
    if (next === route.length_m) return;
    if (route.points.some(point => point.distance_m !== route.length_m && point.distance_m >= next)) {
      setError("Move or delete custom points at or beyond the new endpoint before shortening the route.");
      return;
    }
    if (applyRoute({ ...route, length_m: next,
      points: route.points.map(point => point.distance_m === route.length_m ? { ...point, distance_m: next } : point) })) select(null);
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
    if (distance !== original && route.points.some(point => point.distance_m === distance && fields.some(field => point[field] != null))) {
      setError("A measurement you changed already has a point at that distance. Select its marker to edit it.");
      return;
    }
    if (applyRoute(editedRoute(route, fields, original, distance, values))) closePoint();
  }

  /** Move a point along the route and, with a value, change one of its measurements too. */
  function movePoint(group: Group, original: number, target: Omit<Target, "field"> & { field?: Field }, anchor?: Anchor) {
    const endpoint = original === 0 || original === route.length_m;
    const distance = endpoint ? original : target.distance;
    if (distance === original && target.value === null) return;
    if (distance !== original && route.points.some(point => point.distance_m === distance && group.fields.some(field => point[field] != null))) {
      setError("This chart already has a point at that distance.");
      return;
    }
    const values = valuesAt(group, original);
    if (target.field && target.value !== null) values[target.field] = target.value;
    if (applyRoute(editedRoute(route, group.fields, original, distance, values))) {
      select({ group, original: distance, distance, values, anchor });
    }
  }

  function importRoute(file: File) {
    const previous = route;
    void (async () => {
      try {
        if (file.size > 20_000_000) throw new Error("Route JSON must be smaller than 20 MB.");
        const content = JSON.parse((await file.text()).replace(/^\uFEFF/, ""));
        const next = await api<Route>("/routes/validate", "POST", content);
        if (routeRef.current !== previous) throw new Error("The route changed during import. Import the file again to replace it.");
        if (window.confirm("Replace the current draft route with this file? Saved runs will keep their original route.") &&
            changeRoute(next)) { select(null); setError(""); }
      } catch (problem) { setError((problem as Error).message); }
    })();
  }

  function toggleSpeed() {
    change({ ...draft, settings: { ...settings, use_speed_targets: !speedEnabled } });
    closePoint();
  }

  /** A press on a chart: a click opens or adds a point, a drag moves one. */
  function press(event: PointerEvent<HTMLDivElement>, chartGroup: Group, range: [number, number]) {
    if (event.button !== 0 || !event.isPrimary) return;
    const box = event.currentTarget.getBoundingClientRect();
    const from = { x: event.clientX, y: event.clientY };
    const [start, end] = zoom.view;
    const marker = (event.target as HTMLElement).closest<HTMLButtonElement>("[data-distance]");
    marker?.focus({ preventScroll: true });
    const original = marker ? Number(marker.dataset.distance) : null;
    const field = (marker?.dataset.field as Field | undefined) ?? chartGroup.fields[0];
    const group = marker && isSpeedField(field) ? speedFieldGroups[field] : chartGroup;

    const distanceAt = (x: number) => x <= box.left ? start : x >= box.right ? end
      : bounds(rounded(start + (end - start) * (x - box.left) / box.width), 0, route.length_m);
    const valueShown = (y: number) => {
      const shown = range[1] - bounds((y - box.top) / box.height, 0, 1) * (range[1] - range[0]);
      return rounded(bounds(si(field, snap(field, shown)), ...fieldBounds[field]));
    };
    const dragged = (current: globalThis.PointerEvent) => Math.hypot(current.clientX - from.x, current.clientY - from.y) >= DRAG_PX;
    // A drag moves freely. Shift keeps only the direction that moved further. Each direction
    // needs a few pixels before it counts, so a nearly straight drag does not nudge the other value.
    const target = (current: globalThis.PointerEvent, original: number): Target => {
      const across = Math.abs(current.clientX - from.x), vertical = Math.abs(current.clientY - from.y);
      const along = across >= DRAG_PX && !(current.shiftKey && vertical > across);
      const upDown = vertical >= DRAG_PX && !(current.shiftKey && across >= vertical);
      return { field, distance: along ? distanceAt(current.clientX) : original, value: upDown ? valueShown(current.clientY) : null };
    };

    followPointer(event, {
      move: current => {
        if (original !== null && dragged(current)) setPreview({ group, original, ...target(current, original) });
      },
      up: current => {
        setPreview(null);
        const anchor = { x: current.clientX, y: current.clientY };
        if (original === null) {
          addPoint(distanceAt(current.clientX), anchor, group.fields.length === 1 ? { [field]: valueShown(current.clientY) } : {});
        } else if (dragged(current)) movePoint(group, original, target(current, original), anchor);
        else openPoint(group, original, anchor);
        if (current.clientX < box.left || current.clientX > box.right || current.clientY < box.top || current.clientY > box.bottom) cursor.set(null);
      },
      cancel: () => { setPreview(null); cursor.set(null); },
    });
  }

  function chart(group: Group) {
    const isSpeed = group === speedGroup;
    const editable = editableGroups.includes(group);
    const series: Series[] = group.fields.map((field, i) => ({
      key: field, label: group.names?.[i] ?? group.title,
      color: isSpeed ? chartColors[[1, 0, 2][i]] : chartColors[0], dash: isSpeed && i !== 1,
      step: isSpeed, values: isSpeedField(field) ? speedTargetValues(route, field) : fieldSamples(route, field).map(([x, y]) => [x, ui(field, y)]),
    }));
    // Speed starts at 0 with round ticks; an empty chart shows 0–100 km/h.
    const speeds = series.flatMap(line => line.values.map(([, value]) => value)).filter(Number.isFinite);
    const ticks = isSpeed ? zeroBasedTicks(speeds.length ? Math.max(...speeds) * 1.08 : 100) : undefined;
    const range: [number, number] = ticks ? [0, ticks.at(-1)!] : chartRange(series, group.padding);
    return <Chart key={group.title} title={group.title} unit={group.unit} series={series} range={range} length={route.length_m} ticks={ticks}
      help={isSpeed ? speedHelp : chartHelp[group.fields[0]]} disabled={isSpeed && !speedEnabled} cursor={cursor} zoom={zoom}
      headingAction={isSpeed ? <button type="button" role="switch" aria-label="Use speed targets"
        aria-checked={speedEnabled} className="speed-switch" onClick={toggleSpeed} /> : undefined}
      pointerDown={editable ? event => press(event, group, range) : undefined}>
      {editable && !crowded(group) && route.points.flatMap(point => group.fields.flatMap((field, i) => {
        if (point[field] == null) return [];
        const owner = isSpeedField(field) ? speedFieldGroups[field] : group;
        const dragged = preview?.group === owner && preview.original === point.distance_m ? preview : null;
        const distance = dragged ? dragged.distance : point.distance_m;
        const shown = dragged?.field === field && dragged.value !== null ? dragged.value : point[field]!;
        if (!visibleIn(distance, zoom.view)) return [];
        return <button type="button" className={`marker ${selection?.group === owner && selection.original === point.distance_m ? "selected" : ""}`}
          key={`${point.distance_m}:${field}`} data-distance={point.distance_m} data-field={field}
          style={{ left: `${percentIn(distance, zoom.view)}%`, top: `${100 * (range[1] - ui(field, shown)) / (range[1] - range[0])}%`, "--marker": series[i].color } as CSSProperties}
          aria-label={`Edit ${group.names?.[i] ?? group.title} at ${number(point.distance_m, 3)} m`}
          onClick={event => { if (event.detail === 0) openPoint(owner, point.distance_m); }} />;
      }))}
    </Chart>;
  }

  return <div className="workspace split">
    <RouteSidebar route={route} cursor={cursor} openMap={openMap} change={changeRoute} setLength={setLength} importFile={importRoute}
      reverse={() => { if (applyRoute(reversedRoute(route))) { select(null); cursor.set(null); zoom.reset(); } }} />
    <div className="panel charts-panel" onKeyDown={event => {
      if (!selection || selection.original === null || !["ArrowLeft", "ArrowRight"].includes(event.key) ||
          (event.target as HTMLElement).matches("input,select,textarea")) return;
      event.preventDefault();
      const step = (event.key === "ArrowRight" ? 1 : -1) * settings.step_min_m;
      movePoint(selection.group, selection.original, { distance: bounds(selection.original + step, 0, route.length_m), value: null }, selection.anchor);
    }}>
      <div className="chart-toolbar"><div className="profile-heading"><h2>Route profile</h2>
        <div role="tablist" aria-label="Route profile charts" className="profile-tabs">
          {(Object.keys(profileTabs) as ProfileTab[]).map(name => <button key={name} type="button" role="tab" aria-selected={tab === name}
            onClick={() => { if (name !== tab) { closePoint(); setPreview(null); setTab(name); } }}>{name}</button>)}
        </div></div>
        <button ref={addButton} disabled={tab === "Events" ? !settings.use_events : !editableGroups.length} onClick={event => {
          const box = event.currentTarget.getBoundingClientRect();
          const anchor = { x: box.left, y: box.bottom };
          if (tab === "Events") eventAdder.current?.(anchor);
          else addPoint(rounded(cursor.get() ?? (zoom.view[0] + zoom.view[1]) / 2), anchor);
        }}>Add point</button>
        <ZoomControls zoom={zoom} select={false} />
      </div>
      <small className="muted">{editableGroups.some(crowded) ? "Too many points to show at once. Zoom in to see and edit them."
        : "Click to add or edit. Drag a point to move it. Hold Shift to move in one direction only. Use the arrow keys to nudge a selected point."}</small>
      {error && !selection && <p role="alert" className="error">{error}</p>}
      <div className="graph-stack" role="tabpanel" aria-label={`${tab} charts`}>
        {visibleGroups.map(chart)}
        {tab === "Weather" && <RoadConditionChart route={route} cursor={cursor} zoom={zoom} change={changeRoute} />}
        {tab === "Events" && <EventsCharts route={route} settings={settings} cursor={cursor} zoom={zoom} change={changeRoute} adder={eventAdder}
          toggle={() => change({ ...draft, settings: { ...settings, use_events: !settings.use_events } })} />}
      </div>
      <Axis length={route.length_m} cursor={cursor} view={zoom.view} />
      <ZoomBar zoom={zoom} />
      {selection && <PointForm route={route} selection={selection} select={select} groups={selection.group ? [selection.group] : editableGroups}
        error={error} form={pointForm} close={closePoint} save={savePoint} remove={() => {
          if (selection.group && applyRoute(editedRoute(route, selection.group.fields, selection.original, selection.distance, null))) closePoint();
        }} />}
    </div>
  </div>;
}
