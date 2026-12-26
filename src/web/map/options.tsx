import { Settings2 } from "lucide-react";
import { Check, Field, Numeric } from "../inputs";

export type ImportOptions = { weather: boolean; departure: string; minShare: number; usualShare: number };

export function localNow() {
  const now = new Date();
  now.setMinutes(now.getMinutes() - now.getTimezoneOffset(), 0, 0);
  return now.toISOString().slice(0, 16);
}

/** Weather, departure time and the speeds expected in traffic. */
export function OptionFields({ options, change, disabled }: {
  options: ImportOptions; change: (values: Partial<ImportOptions>) => void; disabled: boolean;
}) {
  const { weather, departure, minShare, usualShare } = options;
  return <div className="map-options">
    <Check label="Include weather forecast" help="Temperature, air pressure, wind, and rain along the route. Without it, the route uses standard air and no wind."
      checked={weather} disabled={disabled} change={weather => change({ weather })} />
    {weather && <Field label="Departure"
      help="When the trip starts, in your local time. Each point on the route takes the forecast for the hour the vehicle gets there. The forecast reaches about 16 days ahead.">
      <input type="datetime-local" value={departure} disabled={disabled}
        onChange={event => change({ departure: event.target.value })} />
    </Field>}
    <details className="map-advanced">
      <summary><Settings2 aria-hidden="true" />Advanced</summary>
      <div className="controls">
        <Numeric label="Minimum speed (% of the limit)" min={0} max={100} step={1} value={minShare} disabled={disabled}
          help="Slowest pace you expect in traffic, as a share of each road's speed limit. The route uses it as the minimum speed wherever the map gives a limit."
          change={value => { if (value !== null) change({ minShare: value }); }} />
        <Numeric label="Average speed (% of the limit)" min={30} max={100} step={1} value={usualShare} disabled={disabled}
          help="How fast traffic usually drives, as a share of each road's speed limit. About 90 fits an empty road, 85 a good day and 80 a busy one. Roads without a mapped limit keep an estimate by type of road."
          change={value => { if (value !== null) change({ usualShare: value }); }} />
      </div>
    </details>
  </div>;
}
