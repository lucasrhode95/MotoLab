import { useEffect, useRef, useState } from "react";
import L from "leaflet";
import "leaflet/dist/leaflet.css";
import { Check, Field } from "./inputs";
import { api } from "./model";
import type { Route } from "./model";

type Spot = { lat: number; lng: number };

const localNow = () => {
  const now = new Date();
  now.setMinutes(now.getMinutes() - now.getTimezoneOffset(), 0, 0);
  return now.toISOString().slice(0, 16);
};

/** Pick a start and a destination on the map and build a route from them. */
export function MapImport({ open, track, close, imported }: {
  open: boolean; track?: [number, number, number][]; close: () => void; imported: (route: Route) => void;
}) {
  const dialog = useRef<HTMLDialogElement>(null);
  const holder = useRef<HTMLDivElement>(null);
  const map = useRef<L.Map | null>(null);
  const layer = useRef<L.LayerGroup | null>(null);
  const [start, setStart] = useState<Spot | null>(null);
  const [end, setEnd] = useState<Spot | null>(null);
  const [departure, setDeparture] = useState(localNow);
  const [weather, setWeather] = useState(true);
  const [name, setName] = useState("");
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState("");
  const picks = useRef({ start, end });
  picks.current = { start, end };
  const trackRef = useRef(track);
  trackRef.current = track;

  useEffect(() => {
    if (!open) return;
    dialog.current?.showModal();
    setError("");
    if (!map.current && holder.current) {
      map.current = L.map(holder.current).setView([-15.8, -47.9], 4);
      L.tileLayer("https://tile.openstreetmap.org/{z}/{x}/{y}.png", {
        maxZoom: 19, attribution: "© OpenStreetMap contributors",
      }).addTo(map.current);
      layer.current = L.layerGroup().addTo(map.current);
      map.current.on("click", event => {
        const spot = { lat: event.latlng.lat, lng: event.latlng.lng };
        const current = picks.current;
        if (!current.start || current.end) { setStart(spot); setEnd(null); }
        else setEnd(spot);
      });
    }
    // The map measures its container only once the dialog is visible.
    setTimeout(() => {
      map.current?.invalidateSize();
      const shown = trackRef.current;
      if (shown?.length && map.current) {
        map.current.fitBounds(L.latLngBounds(shown.map(([, lat, lon]) => [lat, lon])), { padding: [24, 24] });
      }
    }, 0);
  }, [open]);

  useEffect(() => {
    const group = layer.current;
    if (!group) return;
    group.clearLayers();
    if (track?.length) L.polyline(track.map(([, lat, lon]) => [lat, lon]), { color: "#7ea6ff", weight: 4, opacity: 0.8 }).addTo(group);
    if (start) L.circleMarker(start, { radius: 8, color: "#40d4b5", fillOpacity: 1 }).bindTooltip("Start").addTo(group);
    if (end) L.circleMarker(end, { radius: 8, color: "#fbb36a", fillOpacity: 1 }).bindTooltip("Destination").addTo(group);
  }, [start, end, track, open]);

  async function build() {
    if (!start || !end) return;
    setBusy(true); setError("");
    try {
      const reply = await api<{ route: Route; import_id: string }>("/routes/import", "POST", {
        start: { latitude: start.lat, longitude: start.lng },
        end: { latitude: end.lat, longitude: end.lng },
        departure: weather ? new Date(departure).toISOString() : null,
        name: name.trim() || null,
      });
      imported(reply.route);
      dialog.current?.close();
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }

  return <dialog ref={dialog} className="map-dialog" onClose={close}>
    <div className="heading"><h2>Route from the map</h2>
      <button type="button" className="icon-button" aria-label="Close" onClick={() => dialog.current?.close()}>×</button></div>
    <p className="muted">Click the start, then the destination. A third click starts again.</p>
    <div className="map-holder" ref={holder} />
    <div className="form-grid">
      <Field label="Route name"><input value={name} maxLength={80} placeholder="Optional" onChange={e => setName(e.target.value)} /></Field>
      <Field label="Departure" help="Selects the forecast hour at each point along the route, from the routing travel times. Forecasts reach about 16 days ahead.">
        <input type="datetime-local" value={departure} disabled={!weather} onChange={e => setDeparture(e.target.value)} /></Field>
    </div>
    <Check label="Include weather forecast" help="Temperature, air pressure and wind along the route. Without it, the route uses standard air and no wind."
      checked={weather} change={setWeather} />
    <small>Road path and typical speeds: OpenStreetMap via OSRM. Elevation and weather: Open-Meteo (CC BY 4.0).
      Speed limits and live traffic are not included yet, so the speed band is estimated from typical road speeds.</small>
    {error && <p className="error" role="alert">{error}</p>}
    <div className="actions">
      <button type="button" onClick={() => dialog.current?.close()}>Cancel</button>
      <button type="button" className="primary" disabled={!start || !end || busy} onClick={() => void build()}>
        {busy ? "Building route…" : "Build route"}</button>
    </div>
  </dialog>;
}
