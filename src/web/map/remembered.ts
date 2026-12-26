import type { Endpoint } from "../addresssearch";
import type { MapView } from "../routemap";

const areaKey = "motor-lab.recentRouteArea";
const autoDrawKey = "motor-lab.autoDrawRoute";

// The browser may refuse storage. Then nothing is remembered.
function read(key: string) {
  try { return localStorage.getItem(key); } catch { return null; }
}
function write(key: string, value: string) {
  try { localStorage.setItem(key, value); } catch { /* Nothing to do. */ }
}

export const autoDrawStored = () => read(autoDrawKey) !== "off";
export const storeAutoDraw = (on: boolean) => write(autoDrawKey, on ? "on" : "off");

/** The area of the last point picked, to about 10 km. */
export function recentArea(): MapView | null {
  const area = JSON.parse(read(areaKey) ?? "null");
  return area && { ...area, zoom: 9 };
}
export const storeArea = ({ lat, lng }: Endpoint) =>
  write(areaKey, JSON.stringify({ lat: Math.round(lat * 10) / 10, lng: Math.round(lng * 10) / 10 }));
