import { speedFields } from "../model";
import type { Field, Point, SpeedField } from "../model";

/** A point's measurements and speed-target switches, without its distance. */
export type Values = Omit<Point, "distance_m">;
export const defaultValues: Values = {
  elevation_m: 0, temperature_k: 293.15, headwind_mps: 0, curvature_per_m: 0,
};
export type Group = { title: string; unit: string; fields: readonly Field[]; names?: string[]; padding: number };
export const groups: Group[] = [
  { title: "Speed targets", unit: "km/h", fields: speedFields, names: ["Minimum", "Average", "Maximum"], padding: 4 },
  { title: "Altitude", unit: "m", fields: ["elevation_m"], padding: 10 },
  { title: "Temperature", unit: "°C", fields: ["temperature_k"], padding: 2 },
  { title: "Headwind", unit: "km/h", fields: ["headwind_mps"], padding: 5 },
  { title: "Curvature", unit: "1/km", fields: ["curvature_per_m"], padding: 2 },
];
/** Above this many point handles in view they overlap, so a chart hides them until you zoom in. */
export const HANDLE_LIMIT = 200;
/** One group per speed target, so editing or dragging a marker changes only its own line. */
const speedFieldGroup = (index: number): Group => ({ ...groups[0], fields: [speedFields[index]], names: [groups[0].names![index]] });
export const speedFieldGroups: Record<SpeedField, Group> = {
  min_speed_mps: speedFieldGroup(0), reference_speed_mps: speedFieldGroup(1), max_speed_mps: speedFieldGroup(2),
};
export const fieldBounds: Record<Field, [number, number]> = {
  min_speed_mps: [0, 300], reference_speed_mps: [0.00001, 300], max_speed_mps: [0.00001, 500],
  elevation_m: [-500, 5000], temperature_k: [233.15, 333.15], headwind_mps: [-60, 60],
  curvature_per_m: [0, 1],
};
export const measurementHelp: Record<Field, string> = {
  min_speed_mps: "Preferred lower speed. Staying below it adds a penalty that grows with the shortfall and time spent there. Leave blank for no minimum point here.",
  reference_speed_mps: "Preferred cruising speed. Deviations outside the average speed tolerance in Simulation → Driver add a penalty. Leave blank for no average point here.",
  max_speed_mps: "Preferred upper speed. Staying above it adds a penalty that grows with the excess and time spent there. Leave blank for no maximum point here.",
  elevation_m: "Height above sea level. Changes in altitude determine the road slope. Altitude also affects estimated air pressure.",
  temperature_k: "Outside air temperature. It affects air density, aerodynamic drag, and the engine's available torque.",
  headwind_mps: "Wind along the route. Positive values blow against the vehicle. Negative values are a tailwind.",
  curvature_per_m: "Radius in metres. Smaller radii mean tighter turns. Enter 0 for a straight road. Curvature blends between adjacent points.",
};
export const chartHelp: Partial<Record<Field, string>> = {
  elevation_m: "Height along the route, from the terrain model at import. Climbs and descents set the road slope. Click the chart or use Add point to change it.",
  temperature_k: "Air temperature along the route, from the weather forecast at import. Without a forecast it is 20 °C. Click the chart or use Add point to change it.",
  headwind_mps: "Wind against the vehicle, from the weather forecast at import. Negative values are a tailwind. Click the chart or use Add point to change it.",
  curvature_per_m: "How sharply the road turns, estimated from the map at import. Tighter turns limit cornering speed. Click a point to set its radius in metres.",
};
export const speedHelp = "Minimum, average and maximum are separate lines. Each value holds until that line's next point; the first value also covers the start. A gap means no target there, so no penalty. Turn the switch off to keep the values and ignore them during simulation.";

/** Smallest change a drag or click makes to a value, in the units the chart shows. */
type StepField = Field | "road_condition";
const fieldStep: Record<StepField, number> = {
  min_speed_mps: 0.1, reference_speed_mps: 0.1, max_speed_mps: 0.1, elevation_m: 0.1, temperature_k: 0.1,
  headwind_mps: 0.1, curvature_per_m: 0.01, road_condition: 1,
};
export const snap = (field: StepField, value: number) => Math.round(value / fieldStep[field]) * fieldStep[field];
export const ui = (field: Field, value: number) => field.endsWith("_mps") ? value * 3.6 : field === "temperature_k" ? value - 273.15 : field === "curvature_per_m" ? value * 1000 : value;
export const si = (field: Field, value: number) => field.endsWith("_mps") ? value / 3.6 : field === "temperature_k" ? value + 273.15 : field === "curvature_per_m" ? value / 1000 : value;
export const rounded = (value: number) => Number(value.toFixed(6));
