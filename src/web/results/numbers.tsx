import { number } from "../model";
import type { SignalResult, SignalSpread, Trip } from "../model";
import { elapsed, lateness, volume } from "./format";

/** The numbers a run is for: how long the trip takes and what it burns. */
export function KeyNumbers({ trip, result, spread }: { trip: Trip; result: Trip & Partial<SignalResult>; spread?: SignalSpread }) {
  const { summary, goal } = trip;
  const { expected } = result;
  return <section className="panel key-numbers" aria-label="Key numbers"><dl>
    <div><dt>Travel time</dt><dd>{elapsed(summary.travel_time_s)}</dd>
      {goal && <dd className="key-note">{lateness(goal.difference_s)} for the {elapsed(goal.target_s)} target</dd>}
      {expected && <dd className="key-note">On average {elapsed(expected.travel_time_s)}{expected.goal && ` (${lateness(expected.goal.difference_s)})`}</dd>}
      {spread && <dd className="key-note">8 in 10 trips: {elapsed(spread.p10.travel_time_s)} – {elapsed(spread.p90.travel_time_s)}</dd>}</div>
    <div><dt>Fuel used</dt><dd>{volume(summary.fuel_l)}</dd>
      {expected && <dd className="key-note">On average {volume(expected.fuel_l)}</dd>}
      {spread && <dd className="key-note">8 in 10 trips: {volume(spread.p10.fuel_l)} – {volume(spread.p90.fuel_l)}</dd>}
      {result.fuel_stop && <dd className="key-note warning">
        More than the {number(result.fuel_stop.start_l)} L at the start: plan a fuel stop, which this trip leaves out.
      </dd>}</div>
    <div><dt>Fuel economy</dt><dd>{summary.fuel_l > 0 ? `${number(summary.distance_m / 1000 / summary.fuel_l)} km/L` : "—"}</dd>
      <dd className="key-note">{number(summary.fuel_l * 100000 / summary.distance_m, 2)} L/100 km</dd></div>
  </dl></section>;
}
