import { chartColors } from "../chart";
import type { Detail, Series } from "../chart";
import { number, speedFields, speedTargetValues } from "../model";
import type { Result, Route, Sample, Trip } from "../model";
import { convert, yTicks } from "./axis";
import { phases } from "./phases";

/** One chart. `fits` rescales its axis to the zoomed view. */
export type Trace = { name: string; unit: string; ticks: number[]; series: Series[]; fits?: boolean };

const position = (byTime: boolean) => (sample: Pick<Sample, "time_s" | "distance_m">) => byTime ? sample.time_s : sample.distance_m;

function speedGuidelines(route: Route, telemetry: Sample[], byTime: boolean): Series[] {
  return speedFields.flatMap((field, index) => {
    const values = speedTargetValues(route, field);
    if (!values.length) return [];
    return [{
      key: `target-${field}`, label: `${["Minimum", "Average", "Maximum"][index]} target`,
      color: chartColors[[1, 0, 2][index]], opacity: 0.38, dash: index !== 1, step: true,
      values: values.map(([distance, speed]) => [byTime ? convert(telemetry, distance, true) : distance, speed] as [number, number]),
    }];
  });
}

/** Every chart of a trip, top to bottom. */
export function tripTraces(trip: Trip, { vehicle, effective_route }: Result["request"], byTime: boolean): Trace[] {
  const { summary, telemetry, shifts, rpm_trace, signal_timeline } = trip;
  const density = vehicle.fuel.density_kg_l;
  const x = position(byTime);
  const length = byTime ? summary.travel_time_s : summary.distance_m;
  const line = (key: string, label: string, color: number, value: (sample: Sample) => number | undefined, step?: boolean): Series => ({
    key, label, color: chartColors[color], step,
    values: telemetry.flatMap(sample => { const y = value(sample); return y === undefined ? [] : [[x(sample), y]]; }),
  });
  const gearCount = vehicle.drivetrain.gears.length;
  const gearTicks = Array.from({ length: gearCount }, (_, i) => i + 1).filter(gear => gearCount <= 6 || gear % 2 === 1 || gear === gearCount);
  const [fuelUnit, perLitre] = summary.fuel_l < 1 ? ["mL", 1000] : ["L", 1];
  const sharpest = telemetry.reduce((most, sample) => Math.max(most, sample.lateral_accel_mps2), 0);
  const cornering: Trace[] = sharpest > 0 ? [
    { name: "Lateral acceleration", unit: "m/s²", ticks: yTicks(Math.max(4, sharpest)), fits: true,
      series: [line("lateral", "Estimated lateral acceleration", 0, s => s.lateral_accel_mps2, true)] },
    { name: "Estimated grip use", unit: "%", ticks: [0, 25, 50, 75, 100], series: [
      line("lateral-grip", "Lateral", 1, s => s.lateral_grip_fraction * 100, true),
      line("combined-grip", "Combined", 2, s => s.combined_grip_fraction * 100, true),
    ] },
  ] : [];
  const wet: Trace[] = telemetry.some(sample => sample.wet_road) ? [
    { name: "Available grip", unit: "", ticks: [0, 0.5, 1], fits: true,
      series: [line("grip-coefficient", "Effective grip coefficient", 2, s => s.effective_grip_coefficient, true)] },
  ] : [];
  const signals: Trace[] = byTime && signal_timeline?.length
    ? [{ name: "Signal colours", unit: "", ticks: [0, signal_timeline.length], series: [] }] : [];
  return [
    { name: "Speed", unit: "km/h", ticks: yTicks(summary.max_speed_mps * 3.6), fits: true, series: [
      { key: "v", label: "Speed", color: chartColors[0], values: rpm_trace.map(sample => [x(sample), sample.speed_mps * 3.6]) },
      ...speedGuidelines(effective_route, telemetry, byTime),
    ] },
    ...signals,
    ...cornering,
    { name: "Gear", unit: "", ticks: gearTicks, series: [{
      key: "gear", label: "Gear", color: chartColors[1], step: true,
      values: [[0, telemetry[0].gear], ...shifts.map(shift => [x(shift), shift.gear] as [number, number]), [length, telemetry.at(-1)!.gear]],
    }] },
    { name: "Engine speed", unit: "RPM", ticks: yTicks(vehicle.engine.redline_rpm), fits: true,
      series: [{ key: "rpm", label: "RPM", color: chartColors[2], values: rpm_trace.map(sample => [x(sample), sample.rpm]) }] },
    { name: "Controls", unit: "%", ticks: [0, 50, 100], series: [
      line("load", "Engine load", 0, s => s.load * 100, true),
      line("brk", "Brake", 2, s => s.brake * 100, true),
      { key: "clutch", label: vehicle.drivetrain.kind === "automatic" ? "Converter locked" : "Clutch fully engaged",
        color: chartColors[3], step: true, dash: true, values: rpm_trace.map(sample => [x(sample), Number(sample.clutch) * 100]) },
    ] },
    { name: "Fuel used", unit: fuelUnit, ticks: yTicks(summary.fuel_l * perLitre), fits: true,
      series: [line("fuel", "Accumulated fuel", 3, s => s.fuel_kg / density * perLitre)] },
    ...wet,
  ];
}

const economy = (km: number, litres: number) => litres > 1e-9 ? `${number(km / litres)} km/L` : "no fuel";

/** What the fuel chart says about the place under the cursor. */
export function fuelReadout({ telemetry }: Trip, { vehicle }: Result["request"], byTime: boolean) {
  const x = position(byTime);
  const density = vehicle.fuel.density_kg_l;
  const rides = phases(telemetry, vehicle, byTime);
  const phaseAt = (at: number) => rides.find(phase => at >= phase.start && at <= phase.end);
  const sampleAt = (at: number) => {
    const next = telemetry.findIndex(sample => x(sample) > at);
    const last = telemetry.length - 2;
    return telemetry[next < 0 ? last : Math.min(Math.max(next - 1, 0), last)];
  };
  return {
    details(at: number): Detail[] {
      const sample = sampleAt(at);
      const litresPerHour = sample.fuel_kg_s / density * 3600;
      const rows = [
        { label: "Fuel flow", value: `${number(litresPerHour, 2)} L/h` },
        { label: "Instant economy", value: economy(sample.speed_mps * 3.6, litresPerHour) },
      ];
      const phase = phaseAt(at);
      if (!phase) return rows;
      const litres = phase.fuel / density;
      return [...rows,
        { label: phase.kind, value: `${number(phase.distance)} m · ${number(phase.seconds)} s` },
        { label: "Phase fuel", value: `${number(litres * 1000, 2)} mL · ${economy(phase.distance / 1000, litres)}` }];
    },
    highlight(at: number): [number, number] | null {
      const phase = phaseAt(at);
      return phase ? [phase.start, phase.end] : null;
    },
  };
}
