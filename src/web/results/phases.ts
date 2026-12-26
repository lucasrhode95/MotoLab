import type { Sample, Vehicle } from "../model";

export type Phase = { kind: string; start: number; end: number; distance: number; seconds: number; fuel: number };

/** How the vehicle moves over one control interval. */
function drivingMode(sample: Sample, vehicle: Vehicle) {
  const automatic = vehicle.drivetrain.kind === "automatic";
  if (sample.speed_mps === 0 && sample.load === 0) return "Stopped";
  if (sample.shifting) return "Changing gear";
  if (!sample.clutch && !automatic) return "Gliding, declutched";
  if (sample.brake > 1e-3) return "Braking";
  if (automatic && !sample.clutch && sample.rpm <= vehicle.engine.idle_rpm) return "Rolling at idle";
  if (sample.load <= 1e-3) return sample.fuel_kg_s === 0 ? "Coasting in gear, fuel cut" : "Coasting in gear";
  return "Powered";
}

/** Merges consecutive intervals with the same driving mode into phases. */
export function phases(samples: Sample[], vehicle: Vehicle, byTime: boolean): Phase[] {
  const x = (s: Sample) => byTime ? s.time_s : s.distance_m;
  const result: Phase[] = [];
  for (let i = 0; i + 1 < samples.length; i++) {
    const [a, b] = [samples[i], samples[i + 1]];
    const kind = drivingMode(a, vehicle);
    const step = { distance: b.distance_m - a.distance_m, seconds: b.time_s - a.time_s, fuel: b.fuel_kg - a.fuel_kg };
    const last = result.at(-1);
    if (last?.kind === kind) {
      last.end = x(b); last.distance += step.distance; last.seconds += step.seconds; last.fuel += step.fuel;
    } else result.push({ kind, start: x(a), end: x(b), ...step });
  }
  return result;
}
