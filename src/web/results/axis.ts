import type { Series, View } from "../chart";
import type { Sample } from "../model";

/** Converts a position between the distance and time axes along the plan. */
export function convert(samples: Pick<Sample, "distance_m" | "time_s" | "speed_mps">[], position: number, toTime: boolean) {
  const from = (s: typeof samples[number]) => toTime ? s.distance_m : s.time_s;
  const to = (s: typeof samples[number]) => toTime ? s.time_s : s.distance_m;
  let low = 0, high = samples.length;
  while (low < high) {
    const middle = (low + high) >>> 1;
    if (from(samples[middle]) < position) low = middle + 1;
    else high = middle;
  }
  const index = low;
  if (index === 0) return to(samples[0]);
  if (index === samples.length) return to(samples.at(-1)!);
  const [a, b] = [samples[index - 1], samples[index]];
  const share = from(b) === from(a) ? 0 : (position - from(a)) / (from(b) - from(a));
  if (!toTime && a.speed_mps + b.speed_mps > 0) {
    const distanceShare = share * (2 * a.speed_mps + share * (b.speed_mps - a.speed_mps)) / (a.speed_mps + b.speed_mps);
    return a.distance_m + distanceShare * (b.distance_m - a.distance_m);
  }
  return to(a) + share * (to(b) - to(a));
}

/** Three evenly spaced round ticks covering the values visible in a zoomed view. */
export function fitTicks(series: Series[], [start, end]: View, fallback: number[]) {
  let low = Infinity;
  let high = -Infinity;
  for (const line of series) line.values.forEach(([x, y], i, values) => {
    if (!Number.isFinite(y)) return;
    // Include the neighbours just outside the view so edge segments stay inside the plot.
    if (x >= start && x <= end || values[i + 1]?.[0] > start && x < start || values[i - 1]?.[0] < end && x > end) {
      low = Math.min(low, y);
      high = Math.max(high, y);
    }
  });
  if (!Number.isFinite(low)) return fallback;
  const spread = Math.max(high - low, Math.abs(high) * 0.02, 1e-6);
  const magnitude = 10 ** Math.floor(Math.log10(spread / 2));
  for (const factor of [1, 2, 2.5, 5, 10, 20]) {
    const step = factor * magnitude;
    const first = Math.floor(low / step) * step;
    if (first + 2 * step >= high) return [first, first + step, first + 2 * step];
  }
  return fallback;
}

/** Ticks from zero to a round number above `max`. */
export function yTicks(max: number) {
  const magnitude = 10 ** Math.floor(Math.log10(Math.max(1, max) / 2));
  const step = ([1, 2, 2.5, 5, 10].find(factor => 2 * magnitude * factor >= max) ?? 10) * magnitude;
  return [0, step, step * 2];
}
