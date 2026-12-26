import { Plus } from "lucide-react";
import { useEffect, useMemo, useRef, useState } from "react";
import type { Endpoint } from "../addresssearch";
import { Balloon, Info } from "../inputs";
import { api } from "../model";
import type { Route, Track, Waypoint } from "../model";
import { RouteMap } from "../routemap";
import type { MapClick, MapView, PointRef, StopSpot } from "../routemap";
import { BuiltSummary } from "./built";
import { ImportChecklist } from "./checklist";
import { useImportJob } from "./importjob";
import { localNow, OptionFields } from "./options";
import type { ImportOptions } from "./options";
import { PointList } from "./pointlist";
import { asEndpoint, defaultWait, emptyRow, maxStops, onTrack, stopPlace } from "./points";
import type { Row } from "./points";
import { autoDrawStored, recentArea, storeArea, storeAutoDraw } from "./remembered";

const position = ({ point }: Row) => ({ latitude: point!.lat, longitude: point!.lng });

/** The points in order, without a name: what the road path depends on. */
const pathKey = (rows: Row[]) => rows.map(({ point }) => point && `${point.lat},${point.lng}`).join("|");

/**
 * Full-page picker: choose a start, stops and a destination, then build a route from them.
 * It starts from the current route's endpoints and stops when the route has a map path.
 */
export function MapPage({ track, waypoints = [], minSpeedFraction, usualSpeedFraction, leave, imported, building }: {
  track?: Track; waypoints?: Waypoint[];
  /** The shares of the speed limit the current route was built with. */
  minSpeedFraction?: number | null; usualSpeedFraction?: number | null;
  /** Go back to the route editor. */
  leave: () => void;
  imported: (route: Route) => void;
  /** Reports whether a built route is waiting to be used, so leaving can ask first. */
  building: (pending: boolean) => void;
}) {
  const [rows, setRows] = useState<Row[]>(() => !track?.length ? [emptyRow(), emptyRow()] : [
    { point: onTrack(track, track[0][0]), wait: defaultWait },
    ...waypoints.map(({ distance_m, wait_s }) => ({ point: onTrack(track, distance_m), wait: wait_s })),
    { point: onTrack(track, track[track.length - 1][0]), wait: defaultWait },
  ]);
  const [options, setOptions] = useState<ImportOptions>(() => ({
    weather: true, departure: localNow(),
    minShare: Math.round((minSpeedFraction ?? 0.5) * 100), usualShare: Math.round((usualSpeedFraction ?? 0.85) * 100),
  }));
  const [menu, setMenu] = useState<MapClick | null>(null);
  const [focused, setFocused] = useState<PointRef | null>(null);
  // Off: no road path previews, so the map shows only the points until Build route.
  const [autoDraw, setAutoDraw] = useState(autoDrawStored);
  const [center, setCenter] = useState<MapView | null>(recentArea);
  const [located, setLocated] = useState<"finding" | "failed">();
  const pendingLocation = useRef<AbortController | null>(null);
  // The current route stands in for the preview until the router answers for the same points.
  const [preview, setPreview] = useState<{ key: string; track?: Track; error?: string }>(() => ({ key: pathKey(rows), track }));
  const { job, error, running, start: startImport, clear } = useImportJob();

  const start = rows[0].point;
  const end = rows[rows.length - 1].point;
  const stops = rows.slice(1, -1);
  // The map redraws its pins when this list changes, so it must not change on every render.
  const stopPins = useMemo(() => rows.slice(1, -1).flatMap(({ point, wait }, index): StopSpot[] =>
    point ? [{ lat: point.lat, lng: point.lng, index, wait }] : []), [rows]);
  const key = pathKey(rows);
  const complete = rows.every(row => row.point);
  const path = preview.key === key ? preview.track : undefined;
  const pathError = preview.key === key ? preview.error : undefined;
  const built = job?.status === "completed" ? job.result : null;

  useEffect(() => building(!!built), [built]);
  useEffect(() => () => building(false), []);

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
    const { signal } = pendingLocation.current = new AbortController();
    const unavailable = () => { if (!signal.aborted) setLocated(automatic ? undefined : "failed"); };
    if (!navigator.geolocation) { unavailable(); return; }
    if (!automatic) setLocated("finding");
    navigator.geolocation.getCurrentPosition(({ coords }) => {
      if (signal.aborted) return;
      const zoom = Math.max(3, Math.min(15, Math.floor(Math.log2(20_000_000 / Math.max(1, coords.accuracy)))));
      setCenter({ lat: coords.latitude, lng: coords.longitude, zoom });
      setLocated(undefined);
    }, unavailable, { timeout: 6000, maximumAge: 300_000 });
  }
  function stopLocating() { pendingLocation.current?.abort(); setLocated(undefined); }

  // Only center automatically when the page opens.
  useEffect(() => {
    if (!track?.length) locate(true);
    return () => pendingLocation.current?.abort();
  }, []);

  useEffect(() => {
    if (!autoDraw || !complete) return;
    const request = new AbortController();
    api<{ track: Track }>("/routes/preview", "POST", { start: position(rows[0]), end: position(rows[rows.length - 1]), stops: stops.map(position) }, request.signal)
      .then(reply => setPreview({ key, track: reply.track }))
      .catch(problem => { if (!request.signal.aborted) setPreview(previous => ({ track: previous.key === key ? previous.track : undefined, key, error: problem.message })); });
    return () => request.abort();
  }, [key, autoDraw]);

  // Any change makes a built route stale.
  function changeRows(next: Row[]) { clear(); setRows(next); }

  function pick(at: number, point: Endpoint, focus: boolean) {
    stopLocating();
    changeRows(rows.with(at, { ...rows[at], point }));
    if (focus) setCenter({ ...point, zoom: 15 });
    if (at === 0 || at === rows.length - 1) storeArea(point);
  }

  function reorder(from: number, to: number) {
    setMenu(null); setFocused(null);
    const moved = rows.toSpliced(from, 1).toSpliced(to, 0, rows[from]);
    // Only stops wait, so the ends forget what a stop had.
    changeRows(moved.map((row, at) => at === 0 || at === rows.length - 1 ? { ...row, wait: defaultWait } : row));
  }

  function choose(action: "start" | "end" | "stop") {
    const point = asEndpoint(menu!);
    setMenu(null);
    if (action === "stop") changeRows(rows.toSpliced(stopPlace(rows, point, path ?? track), 0, { point, wait: defaultWait }));
    else pick(action === "start" ? 0 : rows.length - 1, point, false);
  }

  function build() {
    void startImport({
      start: position(rows[0]), end: position(rows[rows.length - 1]), stops: stops.map(row => ({ ...position(row), wait_s: row.wait })),
      departure: options.weather ? new Date(options.departure).toISOString() : null,
      min_speed_fraction: options.minShare / 100, usual_speed_fraction: options.usualShare / 100,
    });
  }

  const near = rows.find(row => row.point)?.point ?? center;
  return <main className="map-page">
    <section className="map-page-form panel" aria-label="Route points">
      <div className="map-page-scroll">
        <div className="map-points">
          <PointList rows={rows} near={near} disabled={running} focus={setFocused} reorder={reorder}
            pick={(at, point) => pick(at, point, true)}
            wait={(at, wait) => changeRows(rows.with(at, { ...rows[at], wait }))}
            remove={at => changeRows(rows.toSpliced(at, 1))} />
          <div className="point-actions">
            {stops.length < maxStops && <button type="button" disabled={running}
              onClick={() => changeRows(rows.toSpliced(-1, 0, emptyRow()))}><Plus aria-hidden="true" />Add stop</button>}
            <Info label="route points" help={<>
              <p>Click the map to set the start, the destination or a stop there. Drag a point on the map to move it.</p>
              <p>Drag the handles to reorder the points.</p>
              <p>A stop halts the trip for its wait time. With 0 s it only steers the road.</p>
            </>} />
          </div>
        </div>
        <OptionFields options={options} disabled={running} change={values => { clear(); setOptions({ ...options, ...values }); }} />
      </div>
      <div className="map-page-foot">
        {start && end && !complete && <small role="status">Choose every stop, or remove it.</small>}
        {autoDraw && complete && !path && !pathError && <small role="status">Finding the road path…</small>}
        {pathError && <p className="error" role="alert">{pathError}</p>}
        {job && job.status !== "completed" && <ImportChecklist job={job} />}
        {built && <BuiltSummary key={job!.id} route={built.route} warning={built.event_import_warning} />}
        {error && <p className="error" role="alert">{error}</p>}
        <div className="actions">
          <Balloon label="Data sources" trigger="Sources" className="link-button">
            <p>Address search: <a href="https://github.com/komoot/photon" target="_blank" rel="noreferrer">Photon</a> with OpenStreetMap data.
              Road path and typical speeds: OpenStreetMap via OSRM. Elevation and weather: Open-Meteo (CC BY 4.0).
              Average speeds are a share of the speed limit, or an estimate by type of road where the map has no limit.
              Speed limits and traffic controls come from OpenStreetMap.</p>
          </Balloon>
          <button type="button" onClick={leave}>Cancel</button>
          {built && <button type="button" onClick={build}>Rebuild route</button>}
          {built
            ? <button type="button" className="primary" onClick={() => imported(built.route)}>Use this route</button>
            : <button type="button" className="primary" disabled={!complete || running} onClick={build}>
              {running ? "Building route…" : track?.length ? "Rebuild route" : "Build route"}</button>}
        </div>
      </div>
    </section>
    <div className="map-page-map">
      <RouteMap label="Pick route points" track={built?.route.track ?? (autoDraw && (start || end) ? path : undefined)} events={built?.route.events}
        start={start} end={end} stops={stopPins} highlight={focused} center={center}
        onDrag={() => { stopLocating(); setMenu(null); }}
        pick={click => { if (!running) setMenu(click); }}
        move={running ? undefined : (point, spot) => {
          setMenu(null);
          pick(point === "start" ? 0 : point === "end" ? rows.length - 1 : point + 1, asEndpoint(spot), false);
        }} />
      {menu && <div className="map-menu" role="menu" aria-label="Map point" style={{ left: menu.x, top: menu.y }}>
        <button type="button" role="menuitem" autoFocus onClick={() => choose("start")}>Start here</button>
        <button type="button" role="menuitem" onClick={() => choose("end")}>Destination here</button>
        <button type="button" role="menuitem" disabled={stops.length >= maxStops} onClick={() => choose("stop")}>Add stop here</button>
      </div>}
      <div className="map-tools">
        <label className="map-autodraw" title="Draw the road path as you change the points. Turn it off to draw it only when you build the route.">
          Auto-draw route
          <button type="button" role="switch" aria-checked={autoDraw} className="speed-switch"
            onClick={() => { storeAutoDraw(!autoDraw); setAutoDraw(!autoDraw); }} />
        </label>
        <button type="button" disabled={running} onClick={() => locate()}>Use my location</button>
      </div>
      {located && <small className={`map-status${located === "failed" ? " warning" : ""}`} role="status">{located === "finding"
        ? "Finding your location…" : "Location is unavailable. Search an address or choose points on the map."}</small>}
    </div>
  </main>;
}
