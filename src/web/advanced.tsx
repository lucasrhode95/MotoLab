import { useState } from "react";
import type { ReactNode } from "react";
import { Field, Numeric } from "./inputs";
import { objectiveLabel } from "./model";
import type { Objective, Settings } from "./model";

export const simulationGroups = {
  Trip: ["objective", "fuel_weight", "start_speed_mps", "finish", "payload_kg", "initial_fuel_l"],
  Rider: ["launch_release_time_s", "launch_max_accel_mps2", "clutch_penalty_ml", "brake_threshold", "corner_threshold", "high_rpm_threshold", "lug_ceiling_fraction", "lug_load_threshold", "min_speed_fraction", "below_weight", "above_weight", "reference_weight", "reference_deadband"],
  "Road & weather": ["wet_grip_multiplier", "rain_lookback_hours"],
  "Traffic signals": ["event_visibility_m", "stop_deceleration_mps2", "traffic_light_closed_s", "traffic_light_open_s", "traffic_light_probability_closed", "traffic_light_wait_s", "stop_sign_wait_s"],
  Solver: ["step_min_m", "step_max_m", "interval_budget", "speed_step_mps", "continuous_speeds", "signal_bucket_s", "signal_state_limit", "signal_draws"],
} as const satisfies Record<string, readonly (keyof Settings)[]>;

export function customized(settings: Settings, defaults: Settings, keys: readonly (keyof Settings)[]) {
  return keys.some(key => settings[key] !== undefined && settings[key] !== defaults[key]);
}

type Section = keyof typeof simulationGroups;
type NumericKey = { [K in keyof Settings]: Settings[K] extends number | null ? K : never }[keyof Settings];

export function Advanced({ settings, defaults, readonly, tankCapacity, update }: {
  settings: Settings; defaults: Settings; readonly: boolean; tankCapacity?: number; update: (settings: Settings) => void;
}) {
  const [section, setSection] = useState<Section>("Trip");
  const set = <K extends keyof Settings>(key: K, value: Settings[K]) => update({ ...settings, [key]: value });
  const changed = (key: keyof Settings) => customized(settings, defaults, [key]);
  const field = (key: keyof Settings, label: string, input: ReactNode) =>
    <div className="setting-row">
      {input}
      {changed(key) && <div className="setting-change">
        <span title="Custom value" aria-label="Custom value">●</span>
        {!readonly && <button type="button" aria-label={`Reset ${label}`} title={`Reset ${label}`} onClick={() => set(key, defaults[key])}>↶</button>}
      </div>}
    </div>;
  const numeric = (key: NumericKey, label: string, min: number, max: number, options: {
    help?: string; optional?: boolean; scale?: number; step?: number; disabled?: boolean;
  } = {}) => {
    const { scale = 1, help, optional, step, disabled } = options;
    const value = settings[key] ?? (settings[key] === null ? null : defaults[key]);
    return field(key, label, <Numeric label={label} help={help} min={min} max={max} step={step} dismiss={optional}
      value={value === null ? null : Math.round(value * scale * 1e8) / 1e8} disabled={readonly || disabled}
      change={next => { if (next !== null || optional) set(key, (next === null ? null : next / scale) as Settings[typeof key]); }} />);
  };
  const resetSolver = () => {
    const next = { ...settings };
    for (const key of simulationGroups.Solver) Object.assign(next, { [key]: defaults[key] });
    update(next);
  };
  return <div className="workspace advanced">
    <nav className="tabs simulation-tabs" aria-label="Simulation settings">
      {(Object.keys(simulationGroups) as Section[]).map(label =>
        <button type="button" key={label} aria-current={section === label ? "page" : undefined} onClick={() => setSection(label)}>
          {label}{customized(settings, defaults, simulationGroups[label]) && <span className="custom-dot" title="Custom settings"> ●</span>}
        </button>)}
    </nav>
    <section className="panel controls simulation-configuration" aria-label={section}>
      {section === "Trip" && <>
        {field("objective", "Objective", <Field label="Objective" help="Economy favors fuel, Performance favors travel time, and Balanced combines them."><select value={settings.objective} disabled={readonly} onChange={e => set("objective", e.target.value as Objective)}>
          {Object.entries(objectiveLabel).map(([value, label]) => <option key={value} value={value}>{label}</option>)}
        </select></Field>)}
        {settings.objective === "balanced" && numeric("fuel_weight", "Fuel weight (%)", 0, 100, { scale: 100, help: "Share of the Balanced score assigned to fuel. The remaining share goes to travel time." })}
        <div className="form-grid">
          {numeric("start_speed_mps", "Starting speed (km/h)", 0, 288, { scale: 3.6 })}
          {field("finish", "Finish", <Field label="Finish"><select value={settings.finish} disabled={readonly} onChange={e => set("finish", e.target.value as Settings["finish"])}>
            <option value="rolling">Rolling finish</option><option value="start_speed">Finish at starting speed</option><option value="stop">Stopped finish</option>
          </select></Field>)}
          {numeric("payload_kg", "Rider and cargo (kg)", 0, 350, { help: "Combined mass of rider, passengers, and cargo." })}
          {numeric("initial_fuel_l", "Starting fuel (L)", 0.001, 80, { optional: true, help: "Leave blank to omit fuel mass and the fuel budget. Starting fuel is capped at the tank capacity." })}
        </div>
        {tankCapacity !== undefined && (settings.initial_fuel_l ?? 0) > tankCapacity && <small>The simulation uses the {tankCapacity} L tank capacity.</small>}
      </>}
      {section === "Rider" && <>
        <div className="form-grid">
          {numeric("launch_release_time_s", "Minimum launch clutch release time (s)", 0.1, 10, { optional: true, step: 0.1, help: "Leave blank to let the solver choose the launch slip duration." })}
          {numeric("launch_max_accel_mps2", "Comfortable launch acceleration (m/s²)", 0.1, 20, { optional: true, step: 0.1, help: "Optional acceleration limit during launch slip." })}
          {numeric("clutch_penalty_ml", "Clutch cycle penalty (mL)", 0, 50, { help: "Fuel-equivalent cost of each declutch and re-engage, reflecting rider effort and wear." })}
          {numeric("brake_threshold", "Braking penalty starts at (%)", 0, 100, { optional: true, scale: 100, help: "Share of available brake force. Blank uses 25% Economy, 30% Balanced, or 50% Performance." })}
          {numeric("corner_threshold", "Cornering penalty starts at (%)", 0, 100, { optional: true, scale: 100, help: "Share of lateral grip. Blank uses 25% Economy, 30% Balanced, or 45% Performance." })}
          {numeric("high_rpm_threshold", "High-RPM penalty starts at (% of redline)", 0, 100, { scale: 100, help: "Revving above this share of the redline adds a penalty that grows toward the redline." })}
          {numeric("lug_ceiling_fraction", "Lugging zone top (% of idle-to-rated span)", 0, 100, { optional: true, scale: 100, help: "Wide throttle is penalized from idle up to idle plus this share of the span to peak-power RPM, fading out toward the top. Blank uses the vehicle's fuel-system value." })}
          {numeric("lug_load_threshold", "Lugging penalty above throttle (%)", 0, 100, { scale: 100, help: "Throttle opening, as a share between closed and full load, above which the lugging penalty applies." })}
        </div>
        <h3>Speed penalties</h3>
        <div className="form-grid">
          {numeric("min_speed_fraction", "Minimum speed (% of the limit)", 0, 100, { scale: 100, disabled: !settings.use_speed_targets,
            help: "Assumed slowest traffic pace where a route uses mapped speed limits. The maximum is the mapped limit and the minimum is this share of it. Manually authored routes keep their own minimum." })}
          {numeric("below_weight", "Below minimum", 0, 10000, { disabled: !settings.use_speed_targets })}
          {numeric("above_weight", "Above maximum", 0, 10000, { disabled: !settings.use_speed_targets })}
          {numeric("reference_weight", "Deviation from average", 0, 10000, { disabled: !settings.use_speed_targets })}
          {numeric("reference_deadband", "Average speed tolerance (±%)", 0, 100, { scale: 100, disabled: !settings.use_speed_targets,
            help: "No average-speed penalty inside this range. At 50 km/h, 10% gives 45–55 km/h. The minimum and maximum penalties still apply." })}
        </div>
      </>}
      {section === "Road & weather" && <div className="form-grid">
        {numeric("wet_grip_multiplier", "Wet grip (% of dry)", 20, 100, { scale: 100, help: "Applied to tire grip on wet stretches. Choose the road condition in Route." })}
        {numeric("rain_lookback_hours", "Recent rain window (hours)", 0, 6, { help: "How long after forecast rain a stretch remains treated as wet." })}
      </div>}
      {section === "Traffic signals" && <div className="form-grid">
        {numeric("event_visibility_m", "Traffic signal visibility (m)", 20, 1000, { help: "Distance at which the rider can see a signal's colour." })}
        {numeric("stop_deceleration_mps2", "Comfortable braking at amber (m/s²)", 0.1, 10)}
        {numeric("traffic_light_closed_s", "Signal closed phase (s)", 1, 600)}
        {numeric("traffic_light_open_s", "Signal open phase (s)", 1, 600)}
        {numeric("traffic_light_probability_closed", "Binary fallback closed probability", 0, 1)}
        {numeric("traffic_light_wait_s", "Fixed closed signal wait (s)", 0, 600)}
        {numeric("stop_sign_wait_s", "Stop sign wait (s)", 0, 600)}
      </div>}
      {section === "Solver" && <>
        <p className="muted">Finer grids and more signal states can improve resolution and increase solve time. Route breakpoints keep their exact positions.</p>
        {!readonly && <button type="button" className="solver-reset" onClick={resetSolver} disabled={!customized(settings, defaults, simulationGroups.Solver)}>Reset to defaults</button>}
        <div className="form-grid">
          {numeric("step_min_m", "Minimum distance step (m)", 0.5, Math.min(50, settings.step_max_m), { step: 0.5 })}
          {numeric("step_max_m", "Maximum distance step (m)", Math.max(2, settings.step_min_m), 250, { step: 0.5 })}
          {numeric("interval_budget", "Interval budget", 20, 20000, { step: 1, optional: true, help: "Leave blank to estimate a budget from route length and solver workload." })}
          {numeric("speed_step_mps", "Speed step (km/h)", 0.36, 18, { scale: 3.6 })}
          {field("continuous_speeds", "Continuous speeds", <Field label="Continuous speeds" help="Refines speeds after the graph search picks gears and clutch states."><select value={settings.continuous_speeds} disabled={readonly} onChange={e => set("continuous_speeds", e.target.value as Settings["continuous_speeds"])}>
            <option value="auto">Automatic (long routes)</option><option value="on">Always</option><option value="off">Off</option>
          </select></Field>)}
          {numeric("signal_bucket_s", "Signal time bucket (s)", 0.25, 5)}
          {numeric("signal_state_limit", "Maximum joint signal states", 16, 8192, { step: 1 })}
          {numeric("signal_draws", "Default sampled trips", 100, 5000, { step: 1, help: "Number of trips saved in the sampling bank. Results can select which saved draws to use." })}
        </div>
      </>}
    </section>
  </div>;
}
