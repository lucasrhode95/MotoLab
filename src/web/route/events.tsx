import { useEffect, useRef, useState } from "react";
import type { CSSProperties, MutableRefObject } from "react";
import { Chart, percentIn, visibleIn } from "../chart";
import type { Cursor, Zoom } from "../chart";
import { Numeric } from "../inputs";
import { bounds, number, speedTargetAt } from "../model";
import type { Route, RouteEvent, Settings, Wave } from "../model";
import { eventKinds, EventSign } from "../routemap";
import { EventForm, newLight } from "./eventform";
import type { EditedEvent } from "./eventform";
import { rounded } from "./fields";
import type { Anchor } from "./pointer";
import { amberFromLimit, isUncertain, joinWave, leaveWave, placementIssue, retimeWaves, waveColors, waveMembers } from "./waves";

const eventCharts = [
  {
    title: "Traffic lights", add: "traffic_light",
    help: "Traffic lights along the route, mostly from OpenStreetMap at import. Yellow lights change colour, green ones are always open and red ones always stop the driver. The switch turns all events off for the simulation and keeps them in the route.",
  },
  {
    title: "Signs", add: "stop_sign",
    help: "Stop and give-way signs along the route, mostly from OpenStreetMap at import. The driver always stops at a stop sign. Give-way signs are kept for reference; the plan does not slow down for them yet.",
  },
] as const;

const lightColors = { open: "#39bd8b", closed: "#ef6868", probabilistic: "#f2b84b" };
const markerColor = (item: RouteEvent) => item.kind === "traffic_light" ? lightColors[item.mode ?? "probabilistic"]
  : item.kind === "stop_sign" ? "#ef6868" : "#a7b4c0";
const waveStyle = (waves: Wave[], name: string) =>
  ({ "--wave-color": waveColors[Math.max(waves.findIndex(wave => wave.name === name), 0) % waveColors.length] }) as CSSProperties;

/** The line over a wave's lights, with a tick at each. */
function WaveBracket({ wave, route, zoom }: { wave: Wave; route: Route; zoom: Zoom }) {
  const places = waveMembers(route.events, wave.name).map(entry => bounds(percentIn(entry.item.distance_m, zoom.view), 0, 100));
  if (places.length < 2) return null;
  const left = places[0];
  const width = Math.max(places[places.length - 1] - left, 0.1);
  return <div className="wave-bracket" aria-hidden="true" style={{ left: left + "%", width: width + "%", ...waveStyle(route.waves ?? [], wave.name) }}>
    <span className="wave-label">Wave {wave.name} · {Math.round(wave.speed_mps * 3.6)} km/h</span>
    {places.map((place, order) => <i key={order} className="wave-tick" style={{ left: ((place - left) / width) * 100 + "%" }} />)}
  </div>;
}

/** Offers to tie the picked lights into a green wave. */
function WaveBar({ route, picked, change, clear }: { route: Route; picked: Set<number>; change: (route: Route) => void; clear: () => void }) {
  const [speed, setSpeed] = useState(50);
  const [issue, setIssue] = useState("");
  const waves = route.waves ?? [];
  function sync() {
    const name = [..."ABCDEFGHIJKLMNOPQRSTUVWXYZ"].find(letter => !waves.some(wave => wave.name === letter));
    if (!name) { setIssue("Every wave letter is in use."); return; }
    const next = joinWave(route.events, waves, [...picked], { name, speed_mps: bounds(speed, 5, 180) / 3.6 });
    const problem = placementIssue(next.events, route.length_m);
    if (problem) setIssue(problem);
    else change({ ...route, ...next });
  }
  return <div className="wave-bar">
    <span>{picked.size} lights picked</span>
    <Numeric label="Wave speed (km/h)" value={speed} min={5} max={180} step={1} change={value => value !== null && setSpeed(value)} />
    <button type="button" className="primary" onClick={sync}>Sync lights</button>
    <button type="button" onClick={clear}>Clear</button>
    {issue && <p className="error" role="alert">{issue}</p>}
  </div>;
}

export function EventsCharts({ route, settings, cursor, zoom, change, toggle, adder }: {
  route: Route; settings: Settings; cursor: Cursor; zoom: Zoom; change: (route: Route) => void; toggle: () => void;
  adder: MutableRefObject<((anchor: Anchor) => void) | null>;
}) {
  // Switched-off events keep their values but cannot be edited.
  const enabled = settings.use_events;
  const waves = route.waves ?? [];
  const [editing, setEditing] = useState<EditedEvent | null>(null);
  const [drag, setDrag] = useState<{ index: number; distance: number } | null>(null);
  const [picked, setPicked] = useState<Set<number>>(new Set());
  const dragMoved = useRef(false);
  const clearPicked = () => setPicked(new Set());
  // Indices shift with every edit, so a pick never outlives the event list.
  useEffect(clearPicked, [route.events]);
  useEffect(() => {
    if (!picked.size) return;
    const escape = (event: KeyboardEvent) => { if (event.key === "Escape") clearPicked(); };
    window.addEventListener("keydown", escape);
    return () => window.removeEventListener("keydown", escape);
  }, [picked]);

  function edit(index: number | null, form: RouteEvent, anchor: Anchor) {
    const speed = waves.find(wave => wave.name === form.wave)?.speed_mps ?? 50 / 3.6;
    setEditing({ index, form, anchor, waveSpeed: Math.round(speed * 3.6), issue: "" });
    clearPicked();
  }
  function openNew(kind: "traffic_light" | "stop_sign", distance: number, anchor: Anchor) {
    const at = rounded(bounds(distance, 0, route.length_m));
    edit(null, kind === "traffic_light" ? newLight(at) : { distance_m: at, kind, wait_s: settings.stop_sign_wait_s, source: "" }, anchor);
  }
  adder.current = !enabled ? null : anchor => openNew("stop_sign", cursor.get() ?? (zoom.view[0] + zoom.view[1]) / 2, anchor);

  function save({ index, form, waveSpeed }: EditedEvent) {
    let left = { events: route.events, waves };
    const member = index === null ? null : route.events[index];
    if (member?.wave && !isUncertain(form)) {
      // The light can no longer stay in its wave: leave first, keeping the timing.
      left = leaveWave(route.events, waves, index!);
      form = { ...left.events[index!], ...form, wave: null };
    }
    const events = index === null ? [...left.events, form] : left.events.with(index, form);
    events.sort((a, b) => a.distance_m - b.distance_m);
    const issue = placementIssue(events, route.length_m) || timingIssue(form);
    if (issue) { setEditing(previous => previous && { ...previous, issue }); return; }
    change({
      ...route, events: retimeWaves(events),
      waves: left.waves.map(wave => wave.name === form.wave ? { ...wave, speed_mps: bounds(waveSpeed, 5, 180) / 3.6 } : wave),
    });
    setEditing(null);
  }
  function timingIssue(light: RouteEvent) {
    if (!isUncertain(light)) return "";
    const cycle = light.cycle_s ?? settings.traffic_light_cycle_s;
    const green = cycle * (light.green_share ?? settings.traffic_light_green_share);
    const amber = light.amber_s ?? amberFromLimit(speedTargetAt(route, "max_speed_mps", light.distance_m));
    return green < 5 || cycle - green - amber < 5 ? "A light needs at least 5 s of green and 5 s of red." : "";
  }
  function leave(index: number, remove: boolean) {
    const left = leaveWave(route.events, waves, index);
    change({ ...route, waves: left.waves, events: remove ? left.events.toSpliced(index, 1) : left.events });
    setEditing(null);
  }
  /** Move an event; the event being edited follows to its new place in the sorted list. */
  function moveEvent(index: number, distance: number) {
    const moved = { ...route.events[index], distance_m: rounded(distance) };
    const events = route.events.with(index, moved).sort((a, b) => a.distance_m - b.distance_m);
    const issue = placementIssue(events, route.length_m);
    if (issue) {
      if (editing?.index === index) setEditing({ ...editing, issue });
      return;
    }
    const settled = retimeWaves(events);
    change({ ...route, events: settled });
    if (editing?.index === index) {
      const place = events.indexOf(moved);
      // The wave may have given the light another timing. Other unsaved edits stay.
      const { distance_m, cycle_s, green_share, amber_s, countdown, probability_closed } = settled[place];
      setEditing({ ...editing, index: place, issue: "", form: { ...editing.form, distance_m, cycle_s, green_share, amber_s, countdown, probability_closed } });
    }
  }

  const distanceAt = (clientX: number, plot: DOMRect) =>
    zoom.view[0] + bounds((clientX - plot.left) / plot.width, 0, 1) * (zoom.view[1] - zoom.view[0]);

  function marker(item: RouteEvent, index: number) {
    const distance = drag?.index === index ? drag.distance : item.distance_m;
    if (!visibleIn(distance, zoom.view)) return null;
    const follows = item.wave && waveMembers(route.events, item.wave)[0].index !== index;
    return <button key={item.source + ":" + index} type="button"
      className={["route-event-marker", editing?.index === index && "selected", picked.has(index) && "picked", follows && "wave-member"].filter(Boolean).join(" ")}
      style={{ left: percentIn(distance, zoom.view) + "%", top: "50%", "--event-color": markerColor(item), ...(item.wave ? waveStyle(waves, item.wave) : {}) } as CSSProperties}
      aria-label={eventKinds[item.kind].label + " at " + number(distance) + " m" + (item.wave ? ", wave " + item.wave : "") + (item.source ? ", " + item.source : "")}
      onPointerDown={press => {
        if (!enabled || press.button !== 0) return;
        // The chart behind adds a new event on every press that reaches it.
        press.stopPropagation();
        if (press.ctrlKey || press.metaKey) return;
        press.preventDefault();
        press.currentTarget.setPointerCapture(press.pointerId);
        press.currentTarget.focus();
        dragMoved.current = false; setDrag({ index, distance });
      }} onPointerMove={move => {
        if (drag?.index !== index || !move.currentTarget.hasPointerCapture(move.pointerId)) return;
        move.stopPropagation();
        const next = distanceAt(move.clientX, move.currentTarget.parentElement!.getBoundingClientRect());
        if (Math.abs(next - item.distance_m) > 1) dragMoved.current = true;
        setDrag({ index, distance: next }); cursor.set(next);
      }} onPointerUp={() => {
        if (drag?.index === index) { if (dragMoved.current) moveEvent(index, drag.distance); setDrag(null); }
      }} onPointerCancel={() => setDrag(null)} onClick={click => {
        if (!enabled || dragMoved.current) { dragMoved.current = false; return; }
        if (!click.ctrlKey && !click.metaKey) { edit(index, item, { x: click.clientX, y: click.clientY }); return; }
        if (isUncertain(item)) setPicked(previous => new Set(previous.has(index) ? [...previous].filter(other => other !== index) : [...previous, index]));
      }}>
      <EventSign kind={item.kind} />
      {item.wave && <span className="wave-badge">{item.wave}</span>}
    </button>;
  }

  return <div className="route-events-editor" onKeyDown={event => {
    if (!enabled || editing?.index == null || !["ArrowLeft", "ArrowRight"].includes(event.key) ||
        (event.target as HTMLElement).matches("input,select,textarea")) return;
    event.preventDefault();
    const step = (event.key === "ArrowRight" ? 1 : -1) * settings.step_min_m;
    moveEvent(editing.index, bounds(route.events[editing.index].distance_m + step, 0, route.length_m));
  }}>
    {picked.size >= 2 && <WaveBar route={route} picked={picked} change={change} clear={clearPicked} />}
    {eventCharts.map((chart, chartIndex) => <Chart key={chart.title} title={chart.title} unit="" series={[]} range={[0, 1]} ticks={[]}
      length={route.length_m} help={chart.help} disabled={!enabled} cursor={cursor} zoom={zoom}
      pointerDown={!enabled ? undefined : event => {
        if (event.button !== 0 || !event.isPrimary) return;
        openNew(chart.add, distanceAt(event.clientX, event.currentTarget.getBoundingClientRect()), { x: event.clientX, y: event.clientY });
      }}
      headingAction={chartIndex === 0 ? <button type="button" role="switch" aria-label="Use events" aria-checked={enabled}
        className="speed-switch" onClick={() => { setEditing(null); clearPicked(); toggle(); }} /> : undefined}>
      {chartIndex === 0 && waves.map(wave => <WaveBracket key={"wave:" + wave.name} wave={wave} route={route} zoom={zoom} />)}
      {route.events.map((item, index) => (item.kind === "traffic_light") === (chart.add === "traffic_light") ? marker(item, index) : null)}
    </Chart>)}
    {editing && <EventForm editing={editing} edit={setEditing} route={route} settings={settings} save={() => save(editing)}
      leaveWave={() => leave(editing.index!, false)} remove={() => leave(editing.index!, true)} />}
  </div>;
}
