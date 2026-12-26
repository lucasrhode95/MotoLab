import { number } from "../model";
import type { Scenario } from "../model";

export function elapsed(value: number) {
  const seconds = Math.round(value);
  const minutes = Math.floor(seconds / 60);
  const rest = `${minutes % 60}m ${seconds % 60}s`;
  return minutes < 60 ? rest : `${Math.floor(minutes / 60)}h ${rest}`;
}

/** Millilitres for a short trip, litres for a long one. */
export function volume(litres: number) {
  return litres < 1 ? `${number(litres * 1000)} mL` : `${number(litres, 2)} L`;
}

export function lateness(seconds: number) {
  return `${elapsed(Math.abs(seconds))} ${seconds > 0 ? "late" : "early"}`;
}

export const scenarioLabels: Record<Scenario, string> = {
  sampled: "Sampled trip", all_green: "All green on arrival", worst: "Worst sampled",
};
export const scenarios = Object.keys(scenarioLabels) as Scenario[];
export const scenarioHelp = "Which trip to show. Sampled trip: one replay with random light timings; Draw again picks another. All green on arrival: a replay that met every light on green. Worst sampled: the costliest of the saved replays.";
