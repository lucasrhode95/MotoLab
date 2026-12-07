import { useState } from "react";
import type { ReactNode } from "react";
import { Field, Numeric } from "./inputs";
import { objectiveLabel } from "./model";
import type { Objective, Settings } from "./model";

export const simulationGroups = {
  Trip: ["objective", "fuel_weight", "start_speed_mps", "finish", "payload_kg", "initial_fuel_l"],
  Rider: ["launch_release_time_s", "launch_max_accel_mps2", "clutch_penalty_ml", "brake_threshold", "corner_threshold", "high_rpm_threshold", "lug_ceiling_fraction", "lug_load_threshold", "below_weight", "above_weight", "reference_weight", "reference_deadband"],
  "Road & weather": ["wet_grip_multiplier", "drying_time_hours"],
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
        {field("objective", "Objective", <Field label="Objective" help="What the plan minimizes. Economy: fuel. Performance: travel time. Balanced: a mix of both, set by the fuel weight."><select value={settings.objective} disabled={readonly} onChange={e => set("objective", e.target.value as Objective)}>
          {Object.entries(objectiveLabel).map(([value, label]) => <option key={value} value={value}>{label}</option>)}
        </select></Field>)}
        {settings.objective === "balanced" && numeric("fuel_weight", "Fuel weight (%)", 0, 100, { scale: 100, help: "How much of the Balanced score is fuel. The rest is travel time. 100% acts like Economy, 0% like Performance." })}
        <div className="form-grid">
          {numeric("start_speed_mps", "Starting speed (km/h)", 0, 288, { scale: 3.6, help: "Speed at the start of the route. 0 is a standing start in first gear. A higher value starts the trip already rolling." })}
          {field("finish", "Finish", <Field label="Finish" help="How the trip must end at the destination. Rolling: any speed, but at least the minimum speed target there. Finish at starting speed: at least the starting speed, so plans can't save fuel by slowing down before the line. Stopped: at a standstill."><select value={settings.finish} disabled={readonly} onChange={e => set("finish", e.target.value as Settings["finish"])}>
            <option value="rolling">Rolling finish</option><option value="start_speed">Finish at starting speed</option><option value="stop">Stopped finish</option>
          </select></Field>)}
          {numeric("payload_kg", "Rider and cargo (kg)", 0, 350, { help: "Everything carried besides the motorcycle and its fuel: rider, passenger and luggage." })}
          {numeric("initial_fuel_l", "Starting fuel (L)", 0.001, 80, { optional: true, help: "Fuel in the tank at the start. It adds mass, and the plan cannot burn more than this. Blank ignores fuel mass and the fuel limit. Values above the tank capacity use the capacity." })}
        </div>
        {tankCapacity !== undefined && (settings.initial_fuel_l ?? 0) > tankCapacity && <small>The simulation uses the {tankCapacity} L tank capacity.</small>}
      </>}
      {section === "Rider" && <>
        <div className="form-grid">
          {numeric("launch_release_time_s", "Minimum launch clutch release time (s)", 0.1, 10, { optional: true, step: 0.1, help: "From a standing start, the clutch slips for at least this long before it fully engages. Blank lets the solver pick the slip time." })}
          {numeric("launch_max_accel_mps2", "Comfortable launch acceleration (m/s²)", 0.1, 20, { optional: true, step: 0.1, help: "Highest acceleration while the clutch slips at a standing start, for a smooth take-off. Blank sets no extra limit." })}
          {numeric("clutch_penalty_ml", "Clutch cycle penalty (mL)", 0, 50, { help: "Cost added each time the clutch opens to coast and closes again, counted as if it burned this much fuel. It stands for rider effort and wear. Higher values mean fewer coast-and-pulse cycles. 0 makes cycling free." })}
          {numeric("brake_threshold", "Braking penalty starts at (%)", 0, 100, { optional: true, scale: 100, help: "Braking harder than this share of the brakes' full force counts against the plan, more the harder it brakes. It keeps the ride comfortable; it is not a limit. Blank uses 25% Economy, 30% Balanced or 50% Performance." })}
          {numeric("corner_threshold", "Cornering penalty starts at (%)", 0, 100, { optional: true, scale: 100, help: "Cornering faster than this share of the tires' sideways grip counts against the plan, more the closer it gets to the limit. Blank uses 25% Economy, 30% Balanced or 45% Performance." })}
          {numeric("high_rpm_threshold", "High-RPM penalty starts at (% of redline)", 0, 100, { scale: 100, help: "Revving above this share of the redline counts against the plan, more the closer it gets to the redline. 85% of a 9,500 RPM redline starts at about 8,100 RPM." })}
          {numeric("lug_ceiling_fraction", "Lugging zone top (% of idle-to-rated span)", 0, 100, { optional: true, scale: 100, help: "Lugging is opening the throttle wide at low RPM. This sets where low RPM ends: idle plus this share of the way from idle to peak-power RPM. The penalty is strongest at idle and fades to zero there. Blank uses 25% for a carburetor and 12.5% for injection; on the Haojue, 25% is about 3,350 RPM." })}
          {numeric("lug_load_threshold", "Lugging penalty above throttle (%)", 0, 100, { scale: 100, help: "Lugging counts only above this throttle opening, from 0% closed to 100% full load. Gentle throttle at low RPM stays free." })}
        </div>
        <h3>Speed penalties</h3>
        <div className="form-grid">
          {numeric("below_weight", "Below minimum", 0, 10000, { disabled: !settings.use_speed_targets, help: "How strongly riding slower than the minimum speed target counts against the plan. The cost grows with the square of the shortfall and with the time spent there. 0 ignores the minimum." })}
          {numeric("above_weight", "Above maximum", 0, 10000, { disabled: !settings.use_speed_targets, help: "How strongly riding faster than the maximum speed target counts against the plan. The cost grows with the square of the excess and with the time spent there. 0 ignores the maximum." })}
          {numeric("reference_weight", "Deviation from average", 0, 10000, { disabled: !settings.use_speed_targets, help: "How strongly straying from the average speed target, beyond the tolerance, counts against the plan. Keep it low so the plan can still pulse and glide around the average. 0 ignores the average." })}
          {numeric("reference_deadband", "Average speed tolerance (±%)", 0, 100, { scale: 100, disabled: !settings.use_speed_targets,
            help: "Speeds this close to the average speed target cost nothing. At 50 km/h, 10% gives 45–55 km/h. The minimum and maximum still count." })}
        </div>
      </>}
      {section === "Road & weather" && <div className="form-grid">
        {numeric("wet_grip_multiplier", "Wet grip (% of dry)", 20, 100, { scale: 100, help: "Tire grip on a road that is still wet, as a share of dry grip. It lowers the braking and cornering limits. Set where the road is wet in Route → Weather." })}
        {numeric("drying_time_hours", "Drying time (hours)", 0.1, 48, { help: "Hours after the rain stops until the road is dry again. Grip climbs in a straight line from the wet grip to full dry grip over this time." })}
      </div>}
      {section === "Traffic signals" && <div className="form-grid">
        {numeric("event_visibility_m", "Traffic signal visibility (m)", 20, 1000, { help: "How far before a traffic light the rider sees its colour. From there the plan reacts to what it shows: keep going, coast or brake. Longer distances let the plan adapt earlier but take longer to solve." })}
        {numeric("stop_deceleration_mps2", "Comfortable braking at amber (m/s²)", 0.1, 10, { help: "Braking the rider accepts when a light turns amber. If the motorcycle can stop before the line at this rate, it stops. If not, it goes on only if it can cross before red. 3 m/s² is firm but calm." })}
        {numeric("traffic_light_closed_s", "Signal closed phase (s)", 1, 600, { help: "Default red time of a traffic light, for lights that set none. A light cycles green, amber, red." })}
        {numeric("traffic_light_open_s", "Signal open phase (s)", 1, 600, { help: "Default green time of a traffic light, for lights that set none." })}
        {numeric("traffic_light_probability_closed", "Binary fallback closed probability", 0, 1, { help: "Chance a light is red, from 0 to 1, in the solver's simpler model: on arrival the light is either green or red, with no timing. The solver uses it when too many lights are in sight at once. Lights with red and green times use red ÷ (red + green) instead." })}
        {numeric("traffic_light_wait_s", "Fixed closed signal wait (s)", 0, 600, { help: "Seconds stopped at a red light in the simpler model, and at lights set to Always closed, when the light sets no wait and no red time. With a red time, the wait is half of it." })}
        {numeric("stop_sign_wait_s", "Stop sign wait (s)", 0, 600, { help: "Default seconds stopped at a stop sign, for signs that set none." })}
      </div>}
      {section === "Solver" && <>
        <p className="muted">Finer grids and more signal states can improve resolution and increase solve time. Events and speed-limit changes move to the nearest multiple of the minimum distance step.</p>
        {!readonly && <button type="button" className="solver-reset" onClick={resetSolver} disabled={!customized(settings, defaults, simulationGroups.Solver)}>Reset to defaults</button>}
        <div className="form-grid">
          {numeric("step_min_m", "Minimum distance step (m)", 0.5, Math.min(50, settings.step_max_m), { step: 0.5, help: "The solver splits the route into intervals and picks speed, gear and clutch for each one. Every interval boundary is a multiple of this step; events and speed-limit changes move to the nearest one. Shorter is more precise and slower to solve." })}
          {numeric("step_max_m", "Maximum distance step (m)", Math.max(2, settings.step_min_m), 250, { step: 0.5, help: "The longest interval, used on long steady stretches. Longer solves faster but can miss short speed changes." })}
          {numeric("interval_budget", "Interval budget", 20, 20000, { step: 1, optional: true, help: "Most intervals the route may be split into. The solver spreads them along the route: shorter where speed changes quickly, longer where it is steady, always between the minimum and maximum step. More intervals give a finer plan and a longer solve. Blank uses about one interval per 25 m, fewer when the solver would run out of room." })}
          {numeric("speed_step_mps", "Speed step (km/h)", 0.36, 18, { scale: 3.6, help: "Gap between the speeds the solver tries at each interval boundary. 1.8 km/h tries 0, 1.8, 3.6 km/h and so on. Smaller is more precise and slower to solve." })}
          {field("continuous_speeds", "Continuous speeds", <Field label="Continuous speeds" help="A second pass that frees speeds from the speed step. With gears and clutch use already chosen, it fine-tunes the speeds, and keeps the result only if it scores better in the full physics. Automatic runs it when a long route needed a coarser speed step."><select value={settings.continuous_speeds} disabled={readonly} onChange={e => set("continuous_speeds", e.target.value as Settings["continuous_speeds"])}>
            <option value="auto">Automatic (long routes)</option><option value="on">Always</option><option value="off">Off</option>
          </select></Field>)}
          {numeric("signal_bucket_s", "Signal time bucket (s)", 0.25, 5, { help: "Time step of the traffic-light clock. The solver tracks how much of the current green, amber or red is left in steps of this size. Smaller is more precise and slower to solve." })}
          {numeric("signal_state_limit", "Maximum joint signal states", 16, 8192, { step: 1, help: "Cap on the light combinations the solver tracks when several lights are in sight at once: each light's colour and time left, combined. Past the cap, farther lights use the simpler green-or-red model. Higher handles busy streets better and solves slower." })}
          {numeric("signal_draws", "Default sampled trips", 100, 5000, { step: 1, help: "After solving, the plan is replayed on this many simulated trips, each with random light timings. They give the fuel and time spread (P10–P90) and the sample trips in Results. More trips give a steadier spread and take longer." })}
        </div>
      </>}
    </section>
  </div>;
}
