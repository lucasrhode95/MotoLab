import { isSpeedField, number, offField, speedFields, speedTargetValues } from "../model";
import type { Field, Point, Route, SpeedField } from "../model";
import { defaultValues } from "./fields";
import type { Values } from "./fields";
import { retimeWaves } from "./waves";

export function fieldSamples(route: Route, field: Field): [number, number][] {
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

export function valueAt(route: Route, field: Field, distance: number) {
  const values = fieldSamples(route, field);
  const index = values.findIndex(([x]) => x > distance);
  const end = values.at(-1);
  if (index <= 0) return index === 0 ? values[0][1] : end![1];
  const [a, left] = values[index - 1];
  const [b, right] = values[index];
  if (speedFields.some(key => key === field)) return left;
  return left + (right - left) * (distance - a) / (b - a);
}

export function editedRoute(route: Route, fields: readonly Field[], original: number | null, destination: number, values: Values | null): Route {
  const table = new Map<number, Point>(route.points.map(point => [point.distance_m, { ...point }]));
  if (original !== null) {
    const old = table.get(original);
    if (old) {
      for (const field of fields) {
        delete old[field];
        if (isSpeedField(field)) delete old[offField(field)];
      }
      if (Object.keys(old).filter(key => old[key as keyof Point] != null).length <= 1) table.delete(original);
    }
  }
  if (values) {
    const point = table.get(destination) ?? { distance_m: destination };
    for (const field of fields) if (values[field] != null) {
      point[field] = values[field];
      if (isSpeedField(field) && values[offField(field)]) point[offField(field)] = values[offField(field)];
    }
    table.set(destination, point);
  }
  return { ...route, points: [...table.values()].sort((a, b) => a.distance_m - b.distance_m) };
}

/** A speed target's runs in the reversed direction: [start, value, switched off]. */
function reversedTarget(route: Route, field: SpeedField): [number, number, boolean][] {
  const points = route.points.filter(point => point[field] != null);
  if (!points.length) return [];
  const off = offField(field);
  const runs = [
    { start: 0, end: points[0].distance_m, value: points[0][field]!, off: points[0][off] === "before" },
    ...points.map((point, index) => ({
      start: point.distance_m, end: points[index + 1]?.distance_m ?? route.length_m, value: point[field]!,
      off: point[off] === "after" || points[index + 1]?.[off] === "before",
    })),
  ];
  const result: [number, number, boolean][] = [];
  for (const run of runs.filter(item => item.end > item.start).reverse()) {
    const last = result.at(-1);
    if (last && (run.off ? last[2] : !last[2] && last[1] === run.value)) continue;
    result.push([route.length_m - run.end, run.value, run.off]);
  }
  return result;
}

export function reversedRoute(route: Route): Route {
  const reverseWind = (value: number | null | undefined) => value == null ? value : -value;
  const points = new Map<number, Point>(route.points.map(point => {
    const distance = route.length_m - point.distance_m;
    const reversed = { ...point, distance_m: distance };
    delete reversed.road_condition; delete reversed.rain_age_hours;
    for (const field of speedFields) { delete reversed[field]; delete reversed[offField(field)]; }
    if (point.headwind_mps != null) reversed.headwind_mps = -point.headwind_mps;
    return [distance, reversed];
  }));
  // Each condition holds until the next point, so a run [start, end) starts at length - end when reversed.
  const conditions = route.points.filter(point => point.road_condition);
  for (const [i, point] of conditions.entries()) {
    const start = i === 0 ? 0 : point.distance_m;
    const end = conditions[i + 1]?.distance_m ?? route.length_m;
    if (end <= start) continue;
    const distance = route.length_m - end;
    points.set(distance, { ...points.get(distance), distance_m: distance, road_condition: point.road_condition,
      ...(point.rain_age_hours != null ? { rain_age_hours: point.rain_age_hours } : {}) });
  }
  for (const field of speedFields) {
    for (const [distance, value, off] of reversedTarget(route, field)) {
      points.set(distance, { ...points.get(distance), distance_m: distance, [field]: value, ...(off ? { [offField(field)]: "after" } : {}) });
    }
  }
  return {
    ...route,
    defaults: { ...route.defaults, headwind_mps: reverseWind(route.defaults.headwind_mps) },
    points: [...points.values()]
      .filter(point => Object.entries(point).some(([key, value]) => key !== "distance_m" && value != null))
      .sort((left, right) => left.distance_m - right.distance_m),
    // In a wave the timing belongs to the light the trip meets first.
    events: retimeWaves(route.events.map(event => ({ ...event, distance_m: route.length_m - event.distance_m })).reverse()),
    waypoints: route.waypoints?.map(waypoint => ({ ...waypoint, distance_m: route.length_m - waypoint.distance_m })).reverse(),
    track: route.track?.map(([distance, latitude, longitude]) => [
      route.length_m - distance, latitude, longitude,
    ] as [number, number, number]).reverse(),
  };
}

export function routeError(route: Route) {
  const elevation = fieldSamples(route, "elevation_m");
  for (let i = 1; i < elevation.length; i++) {
    if (Math.abs(elevation[i][1] - elevation[i - 1][1]) >= elevation[i][0] - elevation[i - 1][0]) {
      return `Altitude changes must be smaller than the road distance near ${number(elevation[i - 1][0])} m.`;
    }
  }
  const lowest = speedTargetValues(route, "min_speed_mps"), highest = speedTargetValues(route, "max_speed_mps");
  let [low, high] = [0, 0];
  // Both lines hold their value until their next point, so only the points can start a clash.
  for (const [x] of [...lowest, ...highest].sort(([left], [right]) => left - right)) {
    while (lowest[low + 1]?.[0] <= x) low++;
    while (highest[high + 1]?.[0] <= x) high++;
    if (lowest[low]?.[1] > highest[high]?.[1]) return `The minimum speed must not exceed the maximum at ${number(x)} m.`;
  }
  return "";
}
