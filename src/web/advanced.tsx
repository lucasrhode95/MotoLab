import { Field, Numeric } from "./inputs";
import { objectiveLabel } from "./model";
import type { Objective, Settings } from "./model";

const numericHelp: Partial<Record<keyof Settings, string>> = {
  payload_kg: "Combined mass of the rider, passengers, and cargo. The motorcycle and starting fuel are counted separately.",
  below_weight: "How strongly the optimizer avoids speeds below the route minimum. Larger values make a shortfall more costly.",
  above_weight: "How strongly the optimizer avoids speeds above the route maximum. Larger values make an excess more costly.",
  reference_weight: "How strongly the optimizer follows the route's average speed. Larger values make deviations in either direction more costly.",
};

export function Advanced({ settings, readonly, tankCapacity, update }: {
  settings: Settings; readonly: boolean; tankCapacity?: number; update: (settings: Settings) => void;
}) {
  const set = <K extends keyof Settings>(key: K, value: Settings[K]) => update({ ...settings, [key]: value });
  const numeric = (key: "payload_kg" | "below_weight" | "above_weight" | "reference_weight" | "signal_bucket_s" | "stop_deceleration_mps2" | "signal_state_limit" | "signal_draws" | "signal_seed", label: string, min: number, max: number, disable = false) =>
    <Numeric label={label} help={numericHelp[key]} value={settings[key]} min={min} max={max} disabled={readonly || disable} change={v => { if (v !== null) set(key, v); }} />;
  return <div className="workspace advanced">
    <div className="page-heading"><h2>Simulation (advanced)</h2></div>
    <div className="cards">
      <section className="panel controls">
        <h3>Spatial grid</h3>
        <Numeric label="Minimum distance step (m)" help="Smallest regular control interval. Launch and stop areas use shorter intervals."
          min={0.5} max={Math.min(50, settings.step_max_m)} step={0.5} value={settings.step_min_m} disabled={readonly}
          change={v => { if (v !== null) set("step_min_m", v); }} />
        <Numeric label="Maximum distance step (m)" help="Largest control interval. Route points and important grade or speed changes can require closer spacing."
          min={Math.max(2, settings.step_min_m)} max={250} step={0.5} value={settings.step_max_m} disabled={readonly}
          change={v => { if (v !== null) set("step_max_m", v); }} />
        <Numeric label="Interval budget" help="Target maximum number of control intervals. Leave blank to estimate the budget from route length and solver workload. Exact route points and launch detail can require more."
          min={20} max={20000} step={1} value={settings.interval_budget} dismiss disabled={readonly}
          change={v => set("interval_budget", v)} />
        <Numeric label="Speed step (km/h)" help="Spacing of the optimizer's speed grid. Finer steps resolve pulse-and-glide cycles more accurately and increase the problem size about fourfold per halving. 1.8 km/h (0.5 m/s) is within about 1% of finer grids on the bundled cases."
          min={0.36} max={18} value={Math.round(settings.speed_step_mps * 3.6 * 100) / 100} disabled={readonly}
          change={v => { if (v !== null) set("speed_step_mps", v / 3.6); }} />
        <Field label="Continuous speeds" help="After the grid search picks gears and clutch, a linear program can set exact continuous speeds for that sequence. Automatic runs it when a long route needs a coarser speed grid, where it typically recovers 2–3%; on short routes it adds little."><select value={settings.continuous_speeds} disabled={readonly} onChange={e => set("continuous_speeds", e.target.value as Settings["continuous_speeds"])}>
          <option value="auto">Automatic (long routes)</option><option value="on">Always</option><option value="off">Off</option>
        </select></Field>
        <small>Route points keep their exact distances. The reported interval count includes required breakpoints.</small>
      </section>
      <section className="panel controls">
        <h3>Initial and finish state</h3>
        <Numeric label="Starting speed (km/h)" help="The motorcycle's speed at the beginning of the route. Enter zero for a standing start."
          value={settings.start_speed_mps * 3.6} min={0} max={288} disabled={readonly}
          change={v => { if (v !== null) set("start_speed_mps", v / 3.6); }} />
        <Field label="Finish" help="A rolling finish lets the motorcycle cross the endpoint in motion. A stopped finish makes the optimizer plan to stop there."><select value={settings.finish} disabled={readonly} onChange={e => set("finish", e.target.value as Settings["finish"])}>
          <option value="rolling">Rolling finish</option><option value="start_speed">Finish at starting speed</option><option value="stop">Stopped finish</option>
        </select></Field>
        <Numeric label="Maximum travel time (s)" help="A hard limit on travel time. With Economy, it fixes the average speed, so riding strategies can be compared fairly. Combine it with Finish at starting speed so no plan gains from shedding kinetic energy."
          value={settings.max_time_s} min={1} max={86400} dismiss disabled={readonly}
          change={v => set("max_time_s", v)} />
        <Numeric label="Minimum launch clutch release time (s)" help="Optional rider preference for the duration of launch slip. Leave blank to let the solver choose."
          min={0.1} max={10} step={0.1} value={settings.launch_release_time_s} dismiss disabled={readonly}
          change={v => set("launch_release_time_s", v)} />
        <Numeric label="Comfortable launch acceleration (m/s²)" help="Optional acceleration limit during launch slip. Leave blank to use the vehicle limits."
          min={0.1} max={20} step={0.1} value={settings.launch_max_accel_mps2} dismiss disabled={readonly}
          change={v => set("launch_max_accel_mps2", v)} />
        <div className="form-grid">{numeric("payload_kg", "Rider and cargo (kg)", 0, 350)}<Numeric label="Starting fuel (L)" help="Leave blank to omit fuel mass and the fuel budget. Values above the tank capacity use the full tank."
          value={settings.initial_fuel_l} min={0.001} max={80} dismiss disabled={readonly}
          change={v => set("initial_fuel_l", v)} /></div>
        {tankCapacity !== undefined && (settings.initial_fuel_l ?? 0) > tankCapacity &&
          <small>The simulation uses the {tankCapacity} L tank capacity.</small>}
      </section>
      <section className="panel controls">
        <h3>Objective</h3>
        <Field label="Objective" help="Economy favors lower fuel use. Performance favors shorter travel time. Balanced uses the fuel weight to trade off those two goals."><select value={settings.objective} disabled={readonly} onChange={e => set("objective", e.target.value as Objective)}>
          {Object.entries(objectiveLabel).map(([value, label]) => <option key={value} value={value}>{label}</option>)}
        </select></Field>
        {settings.objective === "balanced" && <Numeric label="Fuel weight (%)" help="The share of the Balanced score assigned to fuel use. The remaining share goes to travel time."
          value={settings.fuel_weight * 100} min={0} max={100} disabled={readonly}
          change={v => { if (v !== null) set("fuel_weight", v / 100); }} />}
        <Numeric label="Clutch cycle penalty (mL)" help="Fuel-equivalent cost of each declutch and re-engage, standing for rider effort and clutch wear. The physics already charges engagement time and slip energy. 0 optimizes fuel alone; about 0.1 mL roughly halves the clutch cycles of pulse and glide for about 2% more fuel; around 1 mL removes declutched gliding."
          value={settings.clutch_penalty_ml} min={0} max={50} disabled={readonly}
          change={v => { if (v !== null) set("clutch_penalty_ml", v); }} />
      </section>
      <section className="panel controls">
        <h3>Speed penalties</h3>
        {numeric("below_weight", "Below minimum", 0, 10000, !settings.use_speed_targets)}
        {numeric("above_weight", "Above maximum", 0, 10000, !settings.use_speed_targets)}
        {numeric("reference_weight", "Deviation from average", 0, 10000, !settings.use_speed_targets)}
        <small>Provisional weights. The cost grows with the severity and duration of the deviation.</small>
      </section>
      <section className="panel controls">
        <h3>Route event defaults</h3>
        <Numeric label="Traffic signal visibility (m)" help="The riding plan can react at the first control point within this distance of each signal." value={settings.event_visibility_m} min={20} max={1000} disabled={readonly}
          change={v => { if (v !== null) set("event_visibility_m", v); }} />
        <div className="form-grid">
          {numeric("signal_bucket_s", "Signal time bucket (s)", 0.25, 5)}
          {numeric("stop_deceleration_mps2", "Comfortable braking at amber (m/s²)", 0.1, 10)}
          {numeric("signal_state_limit", "Maximum joint signal states", 16, 8192)}
          {numeric("signal_draws", "Sampled trips", 100, 5000)}
          {numeric("signal_seed", "Signal sampling seed", 0, 4294967295)}
          <Numeric label="Signal closed phase (s)" value={settings.traffic_light_closed_s} min={1} max={600} disabled={readonly}
            change={v => { if (v !== null) set("traffic_light_closed_s", v); }} />
          <Numeric label="Signal open phase (s)" value={settings.traffic_light_open_s} min={1} max={600} disabled={readonly}
            change={v => { if (v !== null) set("traffic_light_open_s", v); }} />
          <Numeric label="Binary fallback closed probability" value={settings.traffic_light_probability_closed} min={0} max={1} disabled={readonly}
            change={v => { if (v !== null) set("traffic_light_probability_closed", v); }} />
          <Numeric label="Fixed closed signal wait (s)" value={settings.traffic_light_wait_s} min={0} max={600} disabled={readonly}
            change={v => { if (v !== null) set("traffic_light_wait_s", v); }} />
          <Numeric label="Stop sign wait (s)" value={settings.stop_sign_wait_s} min={0} max={600} disabled={readonly}
            change={v => { if (v !== null) set("stop_sign_wait_s", v); }} />
        </div>
      </section>
    </div>
  </div>;
}
