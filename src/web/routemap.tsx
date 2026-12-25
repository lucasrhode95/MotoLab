import { useEffect, useRef } from "react";
import L from "leaflet";
import "leaflet/dist/leaflet.css";
import { useCursorPosition } from "./chart";
import type { Cursor } from "./chart";
import type { RouteEvent, Track } from "./model";

export type Spot = { lat: number; lng: number };
export type MapView = Spot & { zoom: number };
/** Where a click landed: the map spot and its pixel position inside the map. */
export type MapClick = Spot & { x: number; y: number };
/** A route point on the map: the start, the destination, or a stop by its index. */
export type PointRef = "start" | "end" | number;
const emptyTrack: Track = [];

export function valueOnTrack(track: Track, distance: number): Spot {
  let low = 0;
  let high = track.length - 1;
  while (low < high) {
    const middle = (low + high) >>> 1;
    if (track[middle][0] < distance) low = middle + 1;
    else high = middle;
  }
  const [to, lat, lng] = track[low];
  if (low === 0) return { lat, lng };
  const [from, startLat, startLng] = track[low - 1];
  const share = Math.min(1, (distance - from) / (to - from));
  const deltaLng = ((lng - startLng + 540) % 360) - 180;
  return { lat: startLat + (lat - startLat) * share, lng: startLng + deltaLng * share };
}

const octagon = "M7.6 2h8.8L22 7.6v8.8L16.4 22H7.6L2 16.4V7.6z";
/** Name and road sign of each route event, shared by the map and the charts. */
export const eventKinds: Record<RouteEvent["kind"], { label: string; sign: string }> = {
  traffic_light: { label: "Traffic light", sign: '<rect x="6" y="1" width="12" height="22" rx="4" fill="#26343e" stroke="#fff"/><circle cx="12" cy="6" r="2.7" fill="#f0605a"/><circle cx="12" cy="12" r="2.7" fill="#f2b84b"/><circle cx="12" cy="18" r="2.7" fill="#39bd8b"/>' },
  stop_sign: { label: "Stop sign", sign: `<path d="${octagon}" fill="#d23b35" stroke="#fff" stroke-width="1.5"/><path d="M6.5 12h11" stroke="#fff" stroke-width="3"/>` },
  give_way: { label: "Give way", sign: '<path d="M2.5 4h19L12 21z" fill="#fff" stroke="#d23b35" stroke-width="3" stroke-linejoin="round"/>' },
  level_crossing: { label: "Level crossing", sign: '<path d="M4 5l16 14M20 5L4 19" stroke="#d23b35" stroke-width="6.5"/><path d="M4 5l16 14M20 5L4 19" stroke="#fff" stroke-width="3.5"/>' },
};
const eventSign = (kind: RouteEvent["kind"]) => `<svg class="event-sign" viewBox="0 0 24 24" fill="none" aria-hidden="true">${eventKinds[kind].sign}</svg>`;

export function EventSign({ kind }: { kind: RouteEvent["kind"] }) {
  return <span aria-hidden="true" className="event-sign-holder" dangerouslySetInnerHTML={{ __html: eventSign(kind) }} />;
}

/** A stop on the map: its index in the stop list and its wait, where 0 passes through. */
export type StopSpot = Spot & { index: number; wait: number };
const noSpots: StopSpot[] = [];

/** How a route point looks: play for the start, pause for a stop, a dot to pass through, a square to finish. */
export type PointKind = "start" | "stop" | "through" | "end";
const pointColors: Record<PointKind, string> = { start: "#187361", stop: "#5b4bb7", through: "#5b4bb7", end: "#9c4b08" };
const glyphs: Record<PointKind, string> = {
  start: '<path d="M6.2 4.2v7.6l6-3.8z"/>',
  stop: '<rect x="4.6" y="4.2" width="2.4" height="7.6" rx=".6"/><rect x="9" y="4.2" width="2.4" height="7.6" rx=".6"/>',
  through: "",
  end: '<rect x="4.6" y="4.6" width="6.8" height="6.8" rx="1"/>',
};
export const pointKind = (wait: number): PointKind => wait > 0 ? "stop" : "through";

/**
 * The badge as HTML, shared by the map pins and the labels beside the inputs. A stop shows
 * its number: filled with a pause mark when it halts, hollow when it passes through.
 */
function pointBadge(kind: PointKind, number?: number, mark = true) {
  const color = pointColors[kind];
  if (number !== undefined) {
    const pause = kind === "stop" && mark
      ? `<span class="route-point-pause"><svg viewBox="0 0 16 16" fill="white" aria-hidden="true">${glyphs.stop}</svg></span>` : "";
    const style = kind === "stop" ? `background:${color}` : `color:${color};border-color:${color}`;
    return `<span class="route-point numbered ${kind}" style="${style}">${number}${pause}</span>`;
  }
  return `<span class="route-point ${kind}" style="background:${color}">` +
    (glyphs[kind] ? `<svg viewBox="0 0 16 16" fill="white" aria-hidden="true">${glyphs[kind]}</svg>` : "") + "</span>";
}

export function PointBadge({ kind, number }: { kind: PointKind; number?: number }) {
  return <span className="route-point-label" aria-hidden="true" dangerouslySetInnerHTML={{ __html: pointBadge(kind, number, false) }} />;
}

/** A route map with a dot at the hovered position; `distanceAt` turns that position into metres. */
export function CursorMap({ cursor, distanceAt = position => position, ...map }: {
  label?: string; track?: Track; cursor: Cursor; distanceAt?: (position: number) => number;
  distanceRange?: [number, number]; events: RouteEvent[];
}) {
  const position = useCursorPosition(cursor);
  return <RouteMap {...map} distance={position === null ? null : distanceAt(position)} />;
}

export function RouteMap({ label = "Route map", track = emptyTrack, distance = null, distanceRange, events = [], start, end, stops = noSpots, pick, move, highlight = null, center, onDrag }: {
  label?: string; track?: Track; distance?: number | null; start?: Spot | null; end?: Spot | null; stops?: StopSpot[];
  distanceRange?: [number, number]; events?: RouteEvent[]; pick?: (click: MapClick) => void; center?: MapView | null; onDrag?: () => void;
  /** Makes the start, destination and stops draggable, and reports where one was dropped. */
  move?: (point: PointRef, spot: Spot) => void;
  /** The route point whose field has focus, drawn larger on the map. */
  highlight?: PointRef | null;
}) {
  const holder = useRef<HTMLDivElement>(null);
  const map = useRef<L.Map | null>(null);
  const route = useRef<L.LayerGroup | null>(null);
  const picks = useRef<L.LayerGroup | null>(null);
  const eventMarkers = useRef<L.LayerGroup | null>(null);
  const marker = useRef<L.CircleMarker | null>(null);
  const onPick = useRef(pick);
  onPick.current = pick;
  const pins = useRef(new Map<PointRef, L.Marker>());
  const onMove = useRef(move);
  onMove.current = move;
  const draggable = !!move;
  const onDragStart = useRef(onDrag);
  onDragStart.current = onDrag;

  useEffect(() => {
    if (!holder.current) return;
    const view = L.map(holder.current).setView([0, 0], 2);
    map.current = view;
    L.tileLayer("https://tile.openstreetmap.org/{z}/{x}/{y}.png", {
      maxZoom: 19, attribution: '© <a href="https://www.openstreetmap.org/copyright">OpenStreetMap contributors</a>',
    }).addTo(view);
    route.current = L.layerGroup().addTo(view);
    picks.current = L.layerGroup().addTo(view);
    eventMarkers.current = L.layerGroup().addTo(view);
    view.on("click", event => {
      const spot = view.wrapLatLng(event.latlng);
      onPick.current?.({ lat: spot.lat, lng: spot.lng, x: event.containerPoint.x, y: event.containerPoint.y });
    });
    view.on("dragstart", () => onDragStart.current?.());
    const size = new ResizeObserver(() => view.invalidateSize());
    size.observe(holder.current);
    return () => { size.disconnect(); marker.current = null; view.remove(); };
  }, []);

  useEffect(() => {
    if (center) map.current?.setView([center.lat, center.lng], center.zoom);
  }, [center]);

  useEffect(() => {
    route.current?.clearLayers();
    if (!map.current || !route.current || !track.length) return;
    const coordinates: L.LatLngTuple[] = track.map(([, lat, lon]) => [lat, lon]);
    L.polyline(coordinates, { color: "#1764c3", weight: 5, interactive: false }).addTo(route.current);
    const frame = requestAnimationFrame(() => {
      map.current?.invalidateSize();
      map.current?.fitBounds(L.latLngBounds(coordinates), { padding: [20, 20], maxZoom: 17 });
    });
    return () => cancelAnimationFrame(frame);
  }, [track]);

  useEffect(() => {
    if (!map.current || !track.length || !distanceRange) return;
    const [start, end] = distanceRange;
    const coordinates: L.LatLngTuple[] = [];
    if (start <= 0 && end >= track.at(-1)![0]) {
      coordinates.push(...track.map(([, lat, lng]) => [lat, lng] as L.LatLngTuple));
    } else {
      const first = valueOnTrack(track, start);
      coordinates.push([first.lat, first.lng]);
      for (const [distance, lat, lng] of track) {
        if (distance > start && distance < end) coordinates.push([lat, lng]);
      }
      const last = valueOnTrack(track, end);
      coordinates.push([last.lat, last.lng]);
    }
    const frame = requestAnimationFrame(() => {
      map.current?.invalidateSize();
      map.current?.fitBounds(L.latLngBounds(coordinates), { padding: [20, 20], maxZoom: 17 });
    });
    return () => cancelAnimationFrame(frame);
  }, [track, distanceRange?.[0], distanceRange?.[1]]);

  useEffect(() => {
    const group = picks.current;
    if (!group) return;
    group.clearLayers();
    pins.current.clear();
    const marks: [Spot | null | undefined, string, PointKind, PointRef][] = [
      [start, "Start", "start", "start"],
      ...stops.map((stop): [Spot, string, PointKind, PointRef] => [
        stop, `Stop ${stop.index + 1} · ${stop.wait > 0 ? `waits ${stop.wait} s` : "passes through"}`, pointKind(stop.wait), stop.index,
      ]),
      [end, "Destination", "end", "end"],
    ];
    for (const [point, text, kind, ref] of marks) {
      if (!point) continue;
      const size = kind === "through" ? 18 : 22;
      const number = typeof ref === "number" ? ref + 1 : undefined;
      const pin = L.marker(point, {
        draggable, keyboard: false, title: draggable ? `${text}: drag to move` : text,
        // Pass-through dots sit under the stops and ends, so those stay easy to grab.
        zIndexOffset: kind === "through" ? 0 : 500,
        icon: L.divIcon({ className: `route-pick${draggable ? " draggable" : ""}`, html: pointBadge(kind, number), iconSize: [size, size], iconAnchor: [size / 2, size / 2] }),
      }).addTo(group).bindTooltip(text);
      pins.current.set(ref, pin);
      if (!draggable) continue;
      // A click, or a jitter of a few pixels, leaves the point and its address as they are.
      pin.on("dragend", () => {
        const view = map.current!;
        if (view.latLngToContainerPoint(point).distanceTo(view.latLngToContainerPoint(pin.getLatLng())) < 4) {
          pin.setLatLng(point);
          return;
        }
        const spot = view.wrapLatLng(pin.getLatLng());
        onMove.current?.(ref, { lat: spot.lat, lng: spot.lng });
      });
    }
  }, [start, end, stops, draggable]);

  // A class toggle rather than new markers, so a drag that blurs the field keeps going.
  useEffect(() => {
    for (const [ref, pin] of pins.current) {
      const on = ref === highlight;
      pin.getElement()?.classList.toggle("highlighted", on);
      pin.setZIndexOffset(on ? 1000 : pin.getElement()?.querySelector(".through") ? 0 : 500);
    }
  }, [highlight, start, end, stops, draggable]);

  useEffect(() => {
    const group = eventMarkers.current;
    if (!group) return;
    group.clearLayers();
    for (const event of events) {
      const spot = valueOnTrack(track, event.distance_m);
      L.marker([spot.lat, spot.lng], {
        icon: L.divIcon({ className: "route-event-pin", html: eventSign(event.kind), iconSize: [26, 26], iconAnchor: [13, 13] }),
      }).addTo(group).bindTooltip(() => {
        const tooltip = document.createElement("span");
        tooltip.textContent = eventKinds[event.kind].label + (event.source ? " · " + event.source : "");
        return tooltip;
      });
    }
  }, [events, track]);

  useEffect(() => {
    if (!map.current) return;
    if (distance === null || !track.length) { marker.current?.remove(); return; }
    const position = valueOnTrack(track, distance);
    marker.current ??= L.circleMarker(position, {
      radius: 8, color: "white", weight: 3, fillColor: "#ec6d27", fillOpacity: 1,
      className: "route-chart-position", interactive: false,
    });
    marker.current.setLatLng(position).addTo(map.current).bringToFront();
  }, [distance, track]);

  return <div className="map-holder" role="region" aria-label={label} ref={holder} />;
}
