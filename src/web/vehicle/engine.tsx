import { Check, Field, Numeric } from "../inputs";
import type { FuelSystem, Vehicle } from "../model";
import { Numbers, rounded } from "./fields";
import type { PartProps } from "./fields";

const powerUnits = { cv: 735.49875, kW: 1000, hp: 745.699872 };
const torqueUnits = { kgf_m: 9.80665, Nm: 1 };
const unitNames = { cv: "cv", kW: "kW", hp: "hp", kgf_m: "kgf·m", Nm: "N·m" };

/** A catalog peak: its value, unit and engine speed. */
function Peak<Unit extends keyof typeof unitNames>({ name, units, unitHelp, peak, starter, readOnly, change, preview }: {
  name: "power" | "torque"; units: { [unit in Unit]: number }; unitHelp: string;
  peak: { value: number; unit: Unit; rpm: number } | null; starter: { value: number; unit: Unit; rpm: number };
  readOnly: boolean; change: (peak: { value: number; unit: Unit; rpm: number }) => void;
  /** Show a fixed profile in another unit without changing it. */
  preview: (peak: { value: number; unit: Unit; rpm: number }) => void;
}) {
  const current = peak ?? starter;
  const title = `Peak ${name}`;
  return <div className="peak-row">
    <Numeric label={title} help={`Highest engine ${name} from the vehicle's specifications. Together with its RPM, it constrains the estimated torque curve.`}
      value={peak?.value ?? null} min={0.001} disabled={readOnly} change={value => { if (value !== null) change({ ...current, value }); }} />
    <Field label={`${name === "power" ? "Power" : "Torque"} unit`} help={unitHelp}>
      <select disabled={readOnly && !peak} value={current.unit} onChange={event => {
        const unit = event.target.value as Unit;
        (readOnly ? preview : change)({ ...current, unit, value: rounded(current.value * units[current.unit] / units[unit]) });
      }}>{(Object.keys(units) as Unit[]).map(unit => <option key={unit} value={unit}>{unitNames[unit]}</option>)}</select></Field>
    <Numeric label={`${title} RPM`} help={`Engine speed at which peak ${name} is reached. Use the RPM listed next to the published ${name}.`}
      value={peak?.rpm ?? null} min={1} disabled={readOnly} change={rpm => { if (rpm !== null) change({ ...current, rpm }); }} />
  </div>;
}

export function EnginePart({ vehicle, readOnly, starters, patch, patchVehicle, preview }: PartProps<"engine"> & {
  patchVehicle: (values: Partial<Vehicle>) => void; preview: (vehicle: Vehicle) => void;
}) {
  const { engine, start_stop, fuel } = vehicle;
  const system = engine.fuel_system;
  const starter = (starters.vehicles.find(item => item.kind === vehicle.kind) ?? starters.vehicles[0]).engine;
  const patchSystem = (values: object) => patch({ fuel_system: { ...system, ...values } as FuelSystem });
  return <>
    <Peak name="power" units={powerUnits} unitHelp="Match the specification sheet. cv is metric horsepower, kW is kilowatts, and hp is mechanical horsepower."
      peak={engine.peak_power} starter={starter.peak_power!} readOnly={readOnly} change={peak_power => patch({ peak_power })}
      preview={peak_power => preview({ ...vehicle, engine: { ...engine, peak_power } })} />
    <Peak name="torque" units={torqueUnits} unitHelp="Match the specification sheet. kgf·m is kilogram-force metres, and N·m is newton metres."
      peak={engine.peak_torque} starter={starter.peak_torque!} readOnly={readOnly} change={peak_torque => patch({ peak_torque })}
      preview={peak_torque => preview({ ...vehicle, engine: { ...engine, peak_torque } })} />
    {engine.samples.length > 0 && <small>{engine.samples.length} crankshaft samples included from the profile YAML.</small>}
    <div className="form-grid">
      <Numbers values={engine} readOnly={readOnly} change={patch} rows={[
        ["displacement_cc", "Displacement (cm³)", 20, 8500], ["cylinders", "Cylinders", 1, 16],
        ["compression_ratio", "Compression ratio (x:1)", 4, 18], ["idle_rpm", "Warm idle (RPM)", 400, 4000], ["redline_rpm", "Maximum RPM", 401, 24000],
      ]} />
    </div>
    <Field label="Fuel system" help="A carburetor meters fuel by air volume: it richens in thin air and keeps burning the idle mixture with a closed throttle. Fuel injection holds the mixture under closed-loop control and can cut fuel on a closed throttle.">
      <select value={system.kind} disabled={readOnly} onChange={event => patch({ fuel_system: starters.fuel_systems.find(part => part.kind === event.target.value) })}>
        <option value="carburetor">Carburetor</option><option value="injection">Electronic fuel injection</option>
      </select></Field>
    <div className="form-grid">
      <Numbers values={system} readOnly={readOnly} change={patchSystem} rows={[
        ["part_load_equivalence", "Part-load mixture (λ⁻¹)", 0.8, 1.6], ["idle_equivalence", "Idle mixture (λ⁻¹)", 0.8, 1.6],
        ["full_load_equivalence", "Full-load mixture (λ⁻¹)", 0.8, 1.6],
      ]} />
      {system.kind === "carburetor"
        ? <Numbers values={system} readOnly={readOnly} change={patchSystem} rows={[["jetting_air_density_kg_m3", "Jetting air density (kg/m³)", 0.6, 1.5]]} />
        : <Numbers values={system} readOnly={readOnly} change={patchSystem} rows={[["fuel_cut_rpm", "Fuel cut-off above (RPM)", 0, 24000, { optional: true }]]} />}
      <Numbers values={fuel} readOnly={readOnly} change={values => patchVehicle({ fuel: { ...fuel, ...values } })} rows={[
        ["density_kg_l", "Fuel density (kg/L)", 0.65, 0.9], ["lower_heating_value_mj_kg", "Fuel energy (MJ/kg)", 20, 50],
      ]} />
    </div>
    <Check label="Automatic engine stop at long waits" help="Turns the engine off during a qualifying stop, then adds an estimated restart fuel cost. Leave it off for a vehicle without a factory start-stop system."
      checked={start_stop.enabled} disabled={readOnly} change={enabled => patchVehicle({ start_stop: { ...start_stop, enabled } })} />
    {start_stop.enabled && <div className="form-grid">
      <Numbers values={start_stop} readOnly={readOnly} change={values => patchVehicle({ start_stop: { ...start_stop, ...values } })} rows={[
        ["minimum_stop_s", "Minimum stop before shutdown (s)", 0, 60], ["restart_fuel_idle_s", "Restart fuel (idle seconds)", 0, 60],
      ]} />
    </div>}
    <details><summary>Figures makers rarely publish</summary>
      <p>The starting values are estimates or measurements of other engines. The help of each field says which.</p>
      <h4>Losses</h4>
      <div className="form-grid">
        <Numbers values={engine.friction} readOnly={readOnly} change={values => patch({ friction: { ...engine.friction, ...values } })} rows={[
          ["constant_bar", "Friction constant (bar)", 0, 5], ["per_krpm_bar", "Friction per 1,000 RPM (bar)", 0, 1],
          ["per_krpm2_bar", "Friction per (1,000 RPM)² (bar)", 0, 0.2],
        ]} />
        <Numbers values={engine} readOnly={readOnly} change={patch} rows={[
          ["closed_pumping_mep_bar", "Closed-throttle pumping (bar)", 0, 1], ["accessory_power_w", "Alternator and lights (W)", 0, 5000],
          ["wall_heat_share", "Heat lost to the walls (%)", 0, 50, { scale: 100 }],
          ["indicated_efficiency", "Indicated efficiency", 0.15, 0.5, { optional: true }],
        ]} />
      </div>
      <h4>Torque curve and speeds</h4>
      <div className="form-grid">
        <Numbers values={engine.catalog_curve} readOnly={readOnly} change={values => patch({ catalog_curve: { ...engine.catalog_curve, ...values } })} rows={[
          ["idle_torque_share", "Torque at idle (% of peak)", 5, 100, { scale: 100 }],
          ["redline_torque_share", "Torque at maximum RPM (% of peak)", 5, 100, { scale: 100 }],
          ["redline_power_share", "Power at maximum RPM (% of peak)", 5, 100, { scale: 100 }],
        ]} />
        <Numbers values={engine} readOnly={readOnly} change={patch} rows={[
          ["limiter_range_rpm", "Rev limiter range (RPM)", 1, 3000], ["lowest_pull_rpm", "Lowest pulling speed (RPM)", 400, 8000, { optional: true }],
          ["crank_inertia_kg_m2", "Crank inertia (kg·m²)", 0.0001, 1],
        ]} />
      </div>
      <h4>Mixture changes</h4>
      <div className="form-grid">
        <Numbers values={system} readOnly={readOnly} change={patchSystem} rows={[
          ["idle_blend_air", "Idle mixture fades over (% of air)", 1, 100, { scale: 100 }], ["enrich_above_air", "Richer above (% of air)", 0, 99, { scale: 100 }],
        ]} />
      </div>
      {vehicle.drivetrain.kind === "manual" && <><h4>Drivability</h4>
        <div className="form-grid">
          <Numbers values={system} readOnly={readOnly} change={patchSystem} rows={[
            ["lug_ceiling_fraction", "Lugging zone top (% of idle-to-rated span)", 0, 100, { scale: 100 }],
            ["tip_in_cycles", "Throttle-opening delay (power cycles)", 0, 100], ["tip_in_lag_s", "Throttle-opening fixed lag (s)", 0, 2],
            ["tip_in_enrichment", "Throttle-opening extra fuel (%)", 0, 100, { scale: 100 }],
          ]} />
        </div></>}
      <h4>Cold start</h4>
      <div className="form-grid">
        <Numbers values={engine.cold_start} readOnly={readOnly} change={values => patch({ cold_start: { ...engine.cold_start, ...values } })} rows={[
          ["extra_fuel_at_0c", "Extra fuel setting off at 0 °C (%)", 0, 200, { scale: 100 }],
          ["no_extra_at_c", "No extra fuel at (°C)", 30, 200], ["warm_after_km", "Warm after (km)", 0.1, 100],
        ]} />
      </div>
    </details>
  </>;
}
