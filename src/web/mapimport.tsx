import { useEffect, useMemo, useRef, useState } from "react";
import { AddressSearch } from "./addresssearch";
import type { Endpoint } from "./addresssearch";
import { Balloon, Check, Notice, Numeric } from "./inputs";
import { api, bounds, speedTargetCoverage } from "./model";
import type { ImportJob, ImportStepKey, ImportStepState, Route, RouteEvent, Track, Waypoint } from "./model";
import { PointBadge, RouteMap, pointKind, valueOnTrack } from "./routemap";
import type { MapClick, MapView, PointRef, Spot, StopSpot } from "./routemap";

const locationKey = "motolab.recentRouteArea";
const maxStops = 10;
const defaultWait = 60;

type StopPick = { point: Endpoint | null; wait: number };

const importSteps: { key: ImportStepKey; label: string }[] = [
  { key: "route", label: "Road route" },
  { key: "map", label: "Traffic lights and stop signs" },
  { key: "elevation", label: "Elevation" },
  { key: "weather", label: "Weather forecast" },
  { key: "assemble", label: "Building the route" },
];

function StepIcon({ state }: { state: ImportStepState }) {
  if (state === "running") return <span className="spinner step-icon" aria-hidden="true" />;
  return <span className={`step-icon ${state}`} aria-hidden="true">
    {state === "done" ? "✓" : state === "failed" ? "✕" : state === "skipped" ? "–" : "○"}
  </span>;
}

/** The five import steps, in the order the importer runs them. */
function ImportChecklist({ job }: { job: ImportJob }) {
  return <ol className="import-steps" aria-label="Import progress">
    {job.steps.map(step => {
      const label = importSteps.find(item => item.key === step.key)?.label ?? step.key;
      const counted = step.total !== null && step.total > 1;
      const done = step.done ?? 0;
      const percent = counted ? Math.round(100 * bounds(done / step.total!, 0, 1)) : 0;
      return <li key={step.key} className={`import-step ${step.state}`}>
        <StepIcon state={step.state} />
        <div>
          <span className="import-step-label">{label}{counted ? ` ${done}/${step.total}` : ""}</span>
          {counted && <div className="progress-track" role="progressbar" aria-label={`${label} progress`}
            aria-valuemin={0} aria-valuemax={step.total!} aria-valuenow={done}>
            <div className="progress-fill" style={{ width: `${percent}%` }} />
          </div>}
          {step.note && <small>{step.note}</small>}
        </div>
      </li>;
    })}
  </ol>;
}

function recentArea(): MapView | null {
  try {
    const value = JSON.parse(localStorage.getItem(locationKey) ?? "null");
    if (value && Number.isFinite(value.lat) && Number.isFinite(value.lng) &&
      Math.abs(value.lat) <= 90 && Math.abs(value.lng) <= 180)
      return { lat: value.lat, lng: value.lng, zoom: 9 };
  } catch { /* Storage can be unavailable. */ }
  return null;
}

const localNow = () => {
  const now = new Date();
  now.setMinutes(now.getMinutes() - now.getTimezoneOffset(), 0, 0);
  return now.toISOString().slice(0, 16);
};

/** Distance along the track of the track point nearest to a spot. */
function nearestDistance(track: Track, spot: Spot) {
  const scale = Math.cos(spot.lat * Math.PI / 180) ** 2;
  let best = Infinity;
  let at = 0;
  for (const [distance, lat, lng] of track) {
    const gap = (lat - spot.lat) ** 2 + scale * (((lng - spot.lng + 540) % 360) - 180) ** 2;
    if (gap < best) { best = gap; at = distance; }
  }
  return at;
}

function CogIcon() {
  return <svg width="16" height="16" viewBox="0 0 20 20" fill="none" aria-hidden="true">
    <circle cx="10" cy="10" r="2.6" stroke="currentColor" strokeWidth="1.6" />
    <path d="M10 2.5v2.2M10 15.3v2.2M2.5 10h2.2M15.3 10h2.2M4.7 4.7l1.6 1.6M13.7 13.7l1.6 1.6M4.7 15.3l1.6-1.6M13.7 6.3l1.6-1.6"
      stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" />
  </svg>;
}

/**
 * Full-page picker: choose a start, stops and a destination, then build a route from them.
 * It starts from the current route's endpoints and stops when the route has a map path.
 */
export function MapPage({ track, waypoints = [], leave, imported, building }: {
  track?: Track; waypoints?: Waypoint[];
  /** Go back to the route editor. */
  leave: () => void;
  imported: (route: Route) => void;
  /** Reports whether a built route is waiting to be used, so leaving can ask first. */
  building: (pending: boolean) => void;
}) {
  const hasTrack = !!track?.length;
  const fromRoute = (distance: number): Endpoint => {
    const spot = valueOnTrack(track!, distance);
    return { ...spot, label: `${spot.lat.toFixed(5)}, ${spot.lng.toFixed(5)}` };
  };
  const [start, setStart] = useState<Endpoint | null>(() => hasTrack ? fromRoute(track![0][0]) : null);
  const [end, setEnd] = useState<Endpoint | null>(() => hasTrack ? fromRoute(track![track!.length - 1][0]) : null);
  const [stops, setStops] = useState<StopPick[]>(() => hasTrack
    ? waypoints.map(waypoint => ({ point: fromRoute(waypoint.distance_m), wait: waypoint.wait_s }))
    : []);
  const [menu, setMenu] = useState<MapClick | null>(null);
  const [focused, setFocused] = useState<PointRef | null>(null);
  /** Focus handlers that highlight a point's pin while its fields have focus. */
  const focusOn = (point: PointRef) => (inside: boolean) =>
    setFocused(previous => inside ? point : previous === point ? null : previous);
  const [center, setCenter] = useState<MapView | null>(recentArea);
  const pendingLocation = useRef<AbortController | null>(null);
  const [locationStatus, setLocationStatus] = useState("");
  const [departure, setDeparture] = useState(localNow);
  const [weather, setWeather] = useState(true);
  const [minShare, setMinShare] = useState(50);
  // The current route stands in for the preview until the router answers for the same points.
  const [preview, setPreview] = useState<Track | undefined>(track);
  const firstPreview = useRef(true);
  const [built, setBuilt] = useState<{ route: Route; warning?: string | null }>();
  const [previewError, setPreviewError] = useState("");
  const buildRequest = useRef<AbortController | null>(null);
  const [job, setJob] = useState<ImportJob & { id: string }>();
  const [starting, setStarting] = useState(false);
  const busy = starting || job?.status === "running";
  const [error, setError] = useState("");
  const stopPoints = useMemo(() => stops.flatMap(stop => stop.point ? [stop.point] : []), [stops]);
  const stopPins = useMemo<StopSpot[]>(() => stops.flatMap((stop, index) =>
    stop.point ? [{ lat: stop.point.lat, lng: stop.point.lng, index, wait: stop.wait }] : []), [stops]);
  const stopsReady = stopPoints.length === stops.length;
  const stopKey = stopPoints.map(point => `${point.lat},${point.lng}`).join("|");
  const endpoints = start && end && stopsReady ? {
    start: { latitude: start.lat, longitude: start.lng },
    end: { latitude: end.lat, longitude: end.lng },
    stops: stops.map(({ point, wait }) => ({ latitude: point!.lat, longitude: point!.lng, wait_s: wait })),
  } : null;

  useEffect(() => building(!!built), [built]);

  useEffect(() => {
    if (!menu) return;
    const escape = (event: KeyboardEvent) => { if (event.key === "Escape") setMenu(null); };
    // A press anywhere else closes it; a click on the map then opens it at the new spot.
    const outside = (event: PointerEvent) => {
      if (!(event.target as Element).closest?.(".map-menu")) setMenu(null);
    };
    window.addEventListener("keydown", escape);
    document.addEventListener("pointerdown", outside);
    return () => { window.removeEventListener("keydown", escape); document.removeEventListener("pointerdown", outside); };
  }, [menu]);

  function locate(automatic = false) {
    pendingLocation.current?.abort();
    const controller = new AbortController();
    pendingLocation.current = controller;
    const unavailable = () => {
      if (!controller.signal.aborted) setLocationStatus(automatic ? "" :
        "Location is unavailable. Search an address or choose points on the map.");
    };
    if (!navigator.geolocation) { unavailable(); return; }
    if (!automatic) setLocationStatus("Finding your location…");
    navigator.geolocation.getCurrentPosition(({ coords }) => {
      if (controller.signal.aborted) return;
      const zoom = Math.max(3, Math.min(15, Math.floor(Math.log2(20_000_000 / Math.max(1, coords.accuracy)))));
      setCenter({ lat: coords.latitude, lng: coords.longitude, zoom });
      setLocationStatus("");
    }, unavailable, { timeout: 6000, maximumAge: 300_000 });
  }

  useEffect(() => {
    if (!hasTrack) locate(true);
    return () => {
      buildRequest.current?.abort();
      pendingLocation.current?.abort();
      building(false);
    };
  }, []); // Only center automatically when the page opens.

  useEffect(() => {
    if (!firstPreview.current) setPreview(undefined);
    firstPreview.current = false;
    setBuilt(undefined);
    setPreviewError("");
    if (!start || !end || !stopsReady) return;
    const request = new AbortController();
    api<{ track: Track }>("/routes/preview", "POST", {
      start: { latitude: start.lat, longitude: start.lng },
      end: { latitude: end.lat, longitude: end.lng },
      stops: stopPoints.map(point => ({ latitude: point.lat, longitude: point.lng })),
    }, request.signal)
      .then(reply => { if (!request.signal.aborted) setPreview(reply.track); })
      .catch(problem => { if (!request.signal.aborted) setPreviewError(problem.message); });
    return () => request.abort();
  }, [start, end, stopKey, stops.length]);

  useEffect(() => {
    if (job?.status !== "running" || !job.id) return;
    const controller = new AbortController();
    let timer = 0;
    const poll = async () => {
      try {
        const reply = await api<ImportJob>(`/routes/imports/${job.id}`, "GET", undefined, controller.signal);
        if (controller.signal.aborted) return;
        setJob({ ...reply, id: job.id });
        if (reply.status === "running") timer = window.setTimeout(poll, 500);
      } catch (problem) {
        if (!controller.signal.aborted) setError((problem as Error).message);
      }
    };
    timer = window.setTimeout(poll, 500);
    return () => { controller.abort(); window.clearTimeout(timer); };
  }, [job?.id, job?.status]);

  useEffect(() => {
    if (job?.status === "completed" && job.result)
      setBuilt({ route: job.result.route, warning: job.result.event_import_warning });
    if (job?.status === "failed") setError(job.error ?? "The route could not be imported.");
  }, [job]);

  async function build() {
    if (!endpoints || !preview || busy) return;
    const request = new AbortController();
    buildRequest.current = request;
    setStarting(true); setError(""); setBuilt(undefined);
    const withWeather = weather;
    setJob({
      id: "",
      status: "running",
      steps: importSteps.map(({ key }) => ({
        key, state: key === "weather" && !withWeather ? "skipped" : "pending",
        done: null, total: null, note: null,
      })),
      result: null, error: null,
    });
    try {
      const reply = await api<{ id: string }>("/routes/imports", "POST", {
        ...endpoints, departure: withWeather ? new Date(departure).toISOString() : null,
        min_speed_fraction: minShare / 100,
      }, request.signal);
      if (!request.signal.aborted) setJob(previous => previous && { ...previous, id: reply.id });
    } catch (problem) {
      if (!request.signal.aborted) { setError((problem as Error).message); setJob(undefined); }
    } finally {
      if (buildRequest.current === request) setStarting(false);
    }
  }

  function pickStop(index: number, endpoint: Endpoint, focus: boolean) {
    pendingLocation.current?.abort();
    setLocationStatus("");
    setPreview(undefined);
    setStops(previous => previous.map((stop, at) => at === index ? { ...stop, point: endpoint } : stop));
    if (focus) setCenter({ ...endpoint, zoom: 15 });
  }

  function changeStops(change: (previous: StopPick[]) => StopPick[]) {
    setPreview(undefined); setBuilt(undefined); setJob(undefined);
    setStops(change);
  }

  // The road path does not depend on the wait, so only a built route goes stale.
  function changeWait(index: number, wait: number) {
    setBuilt(undefined); setJob(undefined);
    setStops(previous => previous.map((stop, at) => at === index ? { ...stop, wait } : stop));
  }

  // Weather and the other options change the built route, not the road path.
  function changeOption(apply: () => void) {
    setBuilt(undefined); setJob(undefined);
    apply();
  }

  /** Add a stop where it falls along the current road path, or last when there is none. */
  function addStopAt(endpoint: Endpoint) {
    const path = preview ?? track;
    let index = stops.length;
    if (path?.length) {
      const at = nearestDistance(path, endpoint);
      const later = stops.findIndex(stop => stop.point && nearestDistance(path, stop.point) > at);
      if (later >= 0) index = later;
    }
    changeStops(previous => [...previous.slice(0, index), { point: endpoint, wait: defaultWait }, ...previous.slice(index)]);
  }

  function choose(action: "start" | "end" | "stop") {
    if (!menu) return;
    const endpoint = { lat: menu.lat, lng: menu.lng, label: `${menu.lat.toFixed(5)}, ${menu.lng.toFixed(5)}` };
    setMenu(null);
    if (action === "stop") addStopAt(endpoint);
    else pickEndpoint(action, endpoint, false);
  }

  function pickEndpoint(which: "start" | "end", endpoint: Endpoint, focus: boolean) {
    pendingLocation.current?.abort();
    setLocationStatus("");
    setPreview(undefined);
    if (which === "start") setStart(endpoint);
    else setEnd(endpoint);
    if (focus) setCenter({ ...endpoint, zoom: 15 });
    try {
      localStorage.setItem(locationKey, JSON.stringify({
        lat: Math.round(endpoint.lat * 10) / 10, lng: Math.round(endpoint.lng * 10) / 10,
      }));
    } catch { /* Storage can be unavailable. */ }
  }

  const near = start ?? stopPoints[0] ?? end ?? (track?.[0] ? { lat: track[0][1], lng: track[0][2] } : center);
  const eventCount = (kind: RouteEvent["kind"]) => built?.route.events.filter(event => event.kind === kind).length ?? 0;
  const knownLimitDistance = built ? speedTargetCoverage(built.route, "max_speed_mps") : 0;
  return <main className="map-page">
    <section className="map-page-form panel" aria-labelledby="map-page-title">
      <div className="map-page-head">
        <button type="button" onClick={leave}>← Back to route</button>
        <h1 id="map-page-title">Route from the map</h1>
      </div>
      <div className="map-page-scroll">
        <div className="map-points">
          <AddressSearch label="Start" icon={<PointBadge kind="start" />} focus={focusOn("start")} selected={start} near={near} disabled={busy} pick={point => pickEndpoint("start", point, true)} />
          {stops.map((stop, index) => <div className="stop-row" key={index} onFocus={() => focusOn(index)(true)}
            onBlur={event => { if (!event.currentTarget.contains(event.relatedTarget)) focusOn(index)(false); }}>
            <AddressSearch label={`Stop ${index + 1}`} icon={<PointBadge kind={pointKind(stop.wait)} />} selected={stop.point} near={near} disabled={busy}
              pick={point => pickStop(index, point, true)} />
            <Numeric label="Wait (s)" min={0} max={3600} step={1} value={stop.wait} disabled={busy}
              help="How long the trip halts here before it drives on. 0 passes through without stopping: use it to steer the road a different way."
              change={value => { if (value !== null) changeWait(index, value); }} />
            <button type="button" className="icon-button" disabled={busy} aria-label={`Remove stop ${index + 1}`}
              onClick={() => changeStops(previous => previous.filter((_, at) => at !== index))}>×</button>
          </div>)}
          <AddressSearch label="Destination" icon={<PointBadge kind="end" />} focus={focusOn("end")} selected={end} near={near} disabled={busy} pick={point => pickEndpoint("end", point, true)} />
          {stops.length < maxStops && <button type="button" disabled={busy}
            onClick={() => changeStops(previous => [...previous, { point: null, wait: defaultWait }])}>＋ Add stop</button>}
          <small className="muted">You can also click the map to set the start, the destination or a stop there, and drag a point to move it. A stop halts the trip for its wait time; with 0 s it only steers the road.</small>
        </div>
        <div className="map-options">
          <Check label="Include weather forecast" help="Temperature, air pressure, wind, and rain along the route. Without it, the route uses standard air and no wind."
            checked={weather} change={value => changeOption(() => setWeather(value))} />
          {weather && <label className="departure">Departure
            <input type="datetime-local" value={departure} disabled={busy}
              onChange={e => { const value = e.target.value; changeOption(() => setDeparture(value)); }} />
          </label>}
          <details className="map-advanced">
            <summary><CogIcon />Advanced</summary>
            <div className="controls">
              <Numeric label="Minimum speed (% of the limit)" min={0} max={100} step={1} value={minShare} disabled={busy}
                help="Slowest pace you expect in traffic, as a share of each road's speed limit. The route uses it as the minimum speed wherever the map gives a limit."
                change={value => { if (value !== null) changeOption(() => setMinShare(value)); }} />
            </div>
          </details>
        </div>
      </div>
      <div className="map-page-foot">
        {start && end && !stopsReady && <small role="status">Choose every stop, or remove it.</small>}
        {start && end && stopsReady && !preview && !previewError && <small role="status">Finding the road path…</small>}
        {previewError && <p className="error" role="alert">{previewError}</p>}
        {job && job.status !== "completed" && <ImportChecklist job={job} />}
        {built && built.route.osm_data_status === "unavailable" &&
          <Notice key={job?.id} title="Traffic controls and speed limits unavailable">
            {built.warning && <small>{built.warning}</small>}
            <small>Rebuild the route to try again.</small>
          </Notice>}
        {built && built.route.osm_data_status !== "unavailable" && <div className="route-event-summary" role="status">
          <strong>{eventCount("traffic_light")} traffic lights, {eventCount("stop_sign")} stop signs</strong>
          {eventCount("give_way") > 0 && <small>{eventCount("give_way")} give-way signs recorded for reference.</small>}
          <small>{Math.round(100 * knownLimitDistance / built.route.length_m)}% of the route has a mapped speed limit.</small>
        </div>}
        {built && built.route.osm_data_status === "cached" &&
          <Notice key={job?.id} title="Traffic controls and speed limits from a previous lookup">
            {built.warning && <small>{built.warning}</small>}
            <small>Rebuild the route to try for fresh data.</small>
          </Notice>}
        {error && <p className="error" role="alert">{error}</p>}
        <div className="actions">
          <Balloon label="Data sources" trigger="Sources" className="link-button">
            <p>Address search: <a href="https://github.com/komoot/photon" target="_blank" rel="noreferrer">Photon</a> with OpenStreetMap data.
              Road path and typical speeds: OpenStreetMap via OSRM. Elevation and weather: Open-Meteo (CC BY 4.0).
              Average speeds use routing estimates. Speed limits and traffic controls come from OpenStreetMap.</p>
          </Balloon>
          <button type="button" onClick={leave}>Cancel</button>
          {built && <button type="button" onClick={() => void build()}>Rebuild route</button>}
          {built
            ? <button type="button" className="primary" onClick={() => imported(built.route)}>Use this route</button>
            : <button type="button" className="primary" disabled={!preview || busy} onClick={() => void build()}>
              {starting ? "Starting import…" : busy ? "Building route…" : hasTrack ? "Rebuild route" : "Build route"}</button>}
        </div>
      </div>
    </section>
    <div className="map-page-map">
      <RouteMap label="Pick route points" track={built?.route.track ?? (start || end ? preview : track)} events={built?.route.events} start={start} end={end} stops={stopPins} highlight={focused}
        center={center} onDrag={() => { pendingLocation.current?.abort(); setLocationStatus(""); setMenu(null); }}
        pick={click => { if (!busy) setMenu(click); }}
        move={busy ? undefined : (point: PointRef, spot: Spot) => {
          const endpoint = { ...spot, label: `${spot.lat.toFixed(5)}, ${spot.lng.toFixed(5)}` };
          setMenu(null);
          if (typeof point === "number") pickStop(point, endpoint, false);
          else pickEndpoint(point, endpoint, false);
        }} />
      {menu && <div className="map-menu" role="menu" aria-label="Map point" style={{ left: menu.x, top: menu.y }}>
        <button type="button" role="menuitem" autoFocus onClick={() => choose("start")}>Start here</button>
        <button type="button" role="menuitem" onClick={() => choose("end")}>Destination here</button>
        <button type="button" role="menuitem" disabled={stops.length >= maxStops} onClick={() => choose("stop")}>Add stop here</button>
      </div>}
      <button type="button" className="map-locate" disabled={busy} onClick={() => locate()}>Use my location</button>
      {locationStatus && <small className={`map-status${locationStatus.startsWith("Location is unavailable") ? " warning" : ""}`} role="status">{locationStatus}</small>}
    </div>
  </main>;
}
