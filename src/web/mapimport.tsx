import { useEffect, useRef, useState } from "react";
import { Check, Field } from "./inputs";
import { api } from "./model";
import type { Route, Track } from "./model";
import { RouteMap } from "./routemap";
import type { Spot } from "./routemap";

const localNow = () => {
  const now = new Date();
  now.setMinutes(now.getMinutes() - now.getTimezoneOffset(), 0, 0);
  return now.toISOString().slice(0, 16);
};

/** Pick a start and a destination on the map and build a route from them. */
export function MapImport({ open, track, close, imported }: {
  open: boolean; track?: Track; close: () => void; imported: (route: Route) => void;
}) {
  const dialog = useRef<HTMLDialogElement>(null);
  const [start, setStart] = useState<Spot | null>(null);
  const [end, setEnd] = useState<Spot | null>(null);
  const [departure, setDeparture] = useState(localNow);
  const [weather, setWeather] = useState(true);
  const [preview, setPreview] = useState<Track>();
  const [previewError, setPreviewError] = useState("");
  const buildRequest = useRef<AbortController | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const endpoints = start && end ? {
    start: { latitude: start.lat, longitude: start.lng },
    end: { latitude: end.lat, longitude: end.lng },
  } : null;

  useEffect(() => {
    if (open) { dialog.current?.showModal(); setError(""); }
    else buildRequest.current?.abort();
    return () => buildRequest.current?.abort();
  }, [open]);

  useEffect(() => {
    setPreview(undefined);
    setPreviewError("");
    if (!open || !start || !end) return;
    const request = new AbortController();
    api<{ track: Track }>("/routes/preview", "POST", {
      start: { latitude: start.lat, longitude: start.lng },
      end: { latitude: end.lat, longitude: end.lng },
    }, request.signal)
      .then(reply => { if (!request.signal.aborted) setPreview(reply.track); })
      .catch(problem => { if (!request.signal.aborted) setPreviewError(problem.message); });
    return () => request.abort();
  }, [open, start, end]);

  async function build() {
    if (!endpoints || !preview || busy) return;
    const request = new AbortController();
    buildRequest.current = request;
    setBusy(true); setError("");
    try {
      const reply = await api<{ route: Route }>("/routes/import", "POST", {
        ...endpoints, departure: weather ? new Date(departure).toISOString() : null,
      }, request.signal);
      if (!request.signal.aborted) { imported(reply.route); dialog.current?.close(); }
    } catch (problem) {
      if (!request.signal.aborted) setError((problem as Error).message);
    } finally {
      if (buildRequest.current === request) setBusy(false);
    }
  }

  return <dialog ref={dialog} className="map-dialog" onClose={close}>
    <div className="heading"><h2>Route from the map</h2>
      <button type="button" className="icon-button" aria-label="Close" onClick={() => dialog.current?.close()}>×</button></div>
    <p className="muted">Click the start, then the destination. A third click starts again.</p>
    {open && <RouteMap label="Pick route endpoints" track={start ? preview : track} start={start} end={end}
      pick={spot => {
        if (busy) return;
        setPreview(undefined);
        if (!start || end) { setStart(spot); setEnd(null); }
        else setEnd(spot);
      }} />}
    {end && !preview && !previewError && <small role="status">Finding the road path…</small>}
    {previewError && <p className="error" role="alert">{previewError}</p>}
      <Field label="Departure" help="Selects the forecast hour at each point along the route, from the routing travel times. Forecasts reach about 16 days ahead.">
        <input type="datetime-local" value={departure} disabled={!weather} onChange={e => setDeparture(e.target.value)} /></Field>
    <Check label="Include weather forecast" help="Temperature, air pressure and wind along the route. Without it, the route uses standard air and no wind."
      checked={weather} change={setWeather} />
    <small>Road path and typical speeds: OpenStreetMap via OSRM. Elevation and weather: Open-Meteo (CC BY 4.0).
      Speed limits and live traffic are not included yet, so the speed band is estimated from typical road speeds.</small>
    {error && <p className="error" role="alert">{error}</p>}
    <div className="actions">
      <button type="button" onClick={() => dialog.current?.close()}>Cancel</button>
      <button type="button" className="primary" disabled={!preview || busy} onClick={() => void build()}>
        {busy ? "Building route…" : "Build route"}</button>
    </div>
  </dialog>;
}
