import type { Endpoint } from "../addresssearch";
import type { Track } from "../model";
import { valueOnTrack } from "../routemap";
import type { Spot } from "../routemap";

/** A row of the point list. The first is the start, the last the destination, the others stops. */
export type Row = { point: Endpoint | null; wait: number };
export const defaultWait = 60;
export const maxStops = 10;
export const emptyRow = (): Row => ({ point: null, wait: defaultWait });

export const asEndpoint = ({ lat, lng }: Spot): Endpoint => ({ lat, lng, label: `${lat.toFixed(5)}, ${lng.toFixed(5)}` });
export const onTrack = (track: Track, distance: number) => asEndpoint(valueOnTrack(track, distance));

/** Distance along the track of the track point nearest to a spot. */
export function nearestDistance(track: Track, spot: Spot) {
  const scale = Math.cos(spot.lat * Math.PI / 180) ** 2;
  let best = Infinity;
  let at = 0;
  for (const [distance, lat, lng] of track) {
    const gap = (lat - spot.lat) ** 2 + scale * (((lng - spot.lng + 540) % 360) - 180) ** 2;
    if (gap < best) { best = gap; at = distance; }
  }
  return at;
}

/** The place of a new stop: where it falls along the road path, or last when there is none. */
export function stopPlace(rows: Row[], spot: Spot, path?: Track) {
  if (!path?.length) return rows.length - 1;
  const at = nearestDistance(path, spot);
  const later = rows.findIndex((row, index) => index > 0 && row.point && nearestDistance(path, row.point) > at);
  return later < 0 ? rows.length - 1 : later;
}
