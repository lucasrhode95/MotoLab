import { Copy, Plus, X } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import car from "../../docs/wireframes/car.svg?no-inline";
import motorcycle from "../../docs/wireframes/motorcycle.svg?no-inline";
import { Check, Field, IconButton, Numeric } from "./inputs";
import { api } from "./model";
import type { FuelSystem, Gearbox, PowerUnit, Profile, TorqueUnit, Vehicle } from "./model";

type Area = "engine" | "drivetrain" | "chassis";
const sections: { key: Area; label: string }[] = [
  { key: "engine", label: "Engine" }, { key: "drivetrain", label: "Drivetrain" }, { key: "chassis", label: "Chassis" },
];
const power = { cv: 735.49875, kW: 1000, hp: 745.699872 };
const torque = { kgf_m: 9.80665, Nm: 1 };
const parameterHelp = {
  idle_rpm: "Engine speed in revolutions per minute at warm idle, such as when stopped with the clutch disengaged.",
  redline_rpm: "Upper engine speed used by the simulation. Gearing determines the road speed that corresponds to this RPM.",
  displacement_cc: "Swept volume of all cylinders. It converts mean effective pressures to torque for the friction, pumping and fuel model.",
  cylinders: "Number of cylinders. Small cylinders lose more heat to their walls, so they turn less of the fuel into work.",
  compression_ratio: "How far the engine squeezes the mixture, from the specification sheet. Enter 9.3 for 9.3:1. More compression turns more of the fuel into work.",
  indicated_efficiency: "Share of the fuel's energy that reaches the pistons, before friction and pumping losses. Leave it empty to estimate it from the compression ratio and the cylinder size.",
  closed_pumping_mep_bar: "Pumping loss with the throttle closed, as a mean effective pressure. It falls toward zero at full load and sets much of the light-load fuel penalty and engine braking.",
  accessory_power_w: "Mechanical power the crankshaft supplies to the alternator, ignition and lights whenever it turns. Small motorcycles with always-on headlights and shunt regulators draw roughly 80–150 W.",
  crank_inertia_kg_m2: "Rotating inertia of the crankshaft, flywheel and clutch referred to the crankshaft. It adds to acceleration effort in gear and to clutch re-engagement work.",
  friction_constant: "Constant term of the friction mean effective pressure, in bar.",
  friction_linear: "Friction mean effective pressure added per 1,000 RPM, in bar.",
  friction_quadratic: "Friction mean effective pressure added per (1,000 RPM)², in bar.",
  part_load_equivalence: "Fuel supplied relative to the chemically correct mixture at light and medium load. 1.0 is stoichiometric; carburetors often run slightly rich.",
  idle_equivalence: "Mixture richness near closed throttle and idle.",
  full_load_equivalence: "Mixture richness at full load, where engines enrich for power and cooling.",
  jetting_air_density_kg_m3: "Air density the carburetor is jetted for. In thinner air, fixed jets deliver a richer mixture.",
  fuel_cut_rpm: "Above this engine speed, a closed throttle cuts fuel completely. Leave empty for an injection system without fuel cut-off.",
  wheel_inertia_kg_m2: "Combined spin inertia of both wheels and tires. It adds to the effective mass during acceleration and braking.",
  primary_ratio: "Reduction from the crankshaft to the gearbox input. A higher ratio reduces shaft speed and multiplies torque. Cars have none: enter 1.",
  final_ratio: "Reduction from the gearbox output to the driven wheels. For a chain drive, divide the rear sprocket's tooth count by the front sprocket's.",
  efficiency: "Share of the torque that gets past the gears, chain and joints. For example, 0.91 means 91% reaches the wheel.",
  drag_nm: "Torque that oil and bearings take at the gearbox input at any load. About 1 N·m in a manual car. Leave 0 when the drive efficiency already covers it.",
  drag_nm_per_krpm: "Extra gearbox drag for every 1,000 RPM.",
  shift_time_s: "Time spent changing gears from the coupled state before clutch synchronization.",
  click_time_s: "Time for one adjacent gear-selection click with the clutch already open.",
  clutch_engage_s: "Fixed time of every clutch re-engagement, before the time the crank needs to match gearbox speed.",
  stall_rpm: "Engine speed at full throttle with the brakes holding the car still. A lower value means a tighter converter, with less slip.",
  stall_torque_ratio: "How much the converter multiplies the engine torque when the car starts to move. The effect fades as the car picks up speed.",
  lockup_rpm: "Gearbox input speed above which the converter locks, from second gear up. Locked, engine and gearbox turn together and nothing is lost to slip.",
  clutch_capacity_nm: "Maximum torque the clutch can transfer, on the crankshaft side.",
  rear_share: "Fraction of the static weight on the rear wheel with the driver on board.",
  cg_height_m: "Height of the combined center of gravity of the vehicle and its driver above the road.",
  wheelbase_m: "Distance between the front and rear tire contact patches.",
  reference_mass_kg: "Vehicle mass from a specification or measurement. Choose the matching mass basis and account for any included fuel.",
  tank_l: "Maximum volume of fuel the tank can hold.",
  reference_fuel_l: "Volume of fuel already included in the reference mass. Motor Lab subtracts it before adding the starting fuel for the run.",
  operating_fluids_kg: "Mass of oil, coolant, and other operating fluids to add to the dry vehicle mass. Enter starting fuel in Simulation → Trip.",
  wheel_radius_m: "Effective rolling radius of the driven wheel. It converts wheel rotation to road speed and wheel torque to driving force.",
  drag_area_m2: "Frontal area multiplied by the drag coefficient. Higher values increase aerodynamic resistance at the same speed.",
  rolling_coefficient: "Fraction of the normal load that resists tire rolling. A larger value increases the force needed to maintain speed.",
  grip_coefficient: "Ratio of available tire force to normal load. It limits how much driving and braking force reaches the road.",
  brake_limit_mps2: "Maximum deceleration available from the service brakes. Tire grip can lower the amount the model can apply.",
};
const carburetor: FuelSystem = { kind: "carburetor", part_load_equivalence: 1.08, idle_equivalence: 1.15,
  full_load_equivalence: 1.15, jetting_air_density_kg_m3: 1.225,
  lug_ceiling_fraction: 0.25, tip_in_cycles: 10, tip_in_lag_s: 0.1, tip_in_enrichment: 0.2 };
const injection: FuelSystem = { kind: "injection", part_load_equivalence: 1, idle_equivalence: 1,
  full_load_equivalence: 1.1, fuel_cut_rpm: 2000,
  lug_ceiling_fraction: 0.125, tip_in_cycles: 3, tip_in_lag_s: 0.05, tip_in_enrichment: 0.05 };
const clutch = { kind: "manual", shift_time_s: 0.4, click_time_s: 0.2, clutch_capacity_nm: 240, clutch_engage_s: 0.05 } as const;
const converter = { kind: "automatic", stall_rpm: 2300, stall_torque_ratio: 1.9, lockup_rpm: 1200 } as const;
/** The same ratios and losses behind another kind of gearbox. */
function withGearbox(former: Gearbox, kind: Gearbox["kind"]): Gearbox {
  const { primary_ratio, final_ratio, gears, efficiency, drag_nm, drag_nm_per_krpm } = former;
  return { primary_ratio, final_ratio, gears, efficiency, drag_nm, drag_nm_per_krpm, ...(kind === "manual" ? clutch : converter) };
}
/** The car drawing's view. Most of the weight on a driven rear axle means the engine sits behind it. */
function carView({ chassis, drivetrain }: Vehicle, area: Area) {
  const layout = chassis.drive_axle === "rear" && chassis.rear_share > 0.55 ? "back" : chassis.drive_axle;
  return `${layout}-${area}${drivetrain.kind === "automatic" ? "-automatic" : ""}`;
}
const chassisLimits = {
  motorcycle: { mass: [20, 1000], tank: 80, fluids: 20, cg: [0.1, 2.5], wheelbase: [0.5, 3], radius: [0.12, 0.6], drag: [0.1, 2] },
  car: { mass: [500, 4500], tank: 200, fluids: 100, cg: [0.3, 1.2], wheelbase: [1.8, 4], radius: [0.25, 0.5], drag: [0.4, 3] },
} as const;
const blank: Vehicle = {
  schema_version: 4, kind: "motorcycle", name: "", description: "",
  engine: { displacement_cc: 150, cylinders: 1, compression_ratio: 9.5, idle_rpm: 1800, redline_rpm: 9500, peak_power: null, peak_torque: null, samples: [],
    fuel_system: carburetor, indicated_efficiency: null, closed_pumping_mep_bar: 0.8, crank_inertia_kg_m2: 0.006, accessory_power_w: 100,
    friction: { constant_bar: 0.6, per_krpm_bar: 0.1, per_krpm2_bar: 0.012 } },
  drivetrain: { kind: "manual", primary_ratio: 3.3, final_ratio: 3, gears: [3, 1.9, 1.45, 1.17, 0.96], efficiency: 0.91, drag_nm: 0, drag_nm_per_krpm: 0, shift_time_s: 0.35, click_time_s: 0.25, clutch_capacity_nm: 16, clutch_engage_s: 0.28 },
  chassis: { reference_mass_kg: 125, mass_basis: "running_order", reference_fuel_l: 0, operating_fluids_kg: 0,
    tank_l: 9, wheel_inertia_kg_m2: 0.7, wheel_radius_m: 0.28, rear_share: 0.55, cg_height_m: 0.59, wheelbase_m: 1.285, drag_area_m2: 0.65, rolling_coefficient: 0.015, grip_coefficient: 0.75, brake_limit_mps2: 6 },
  fuel: { name: "Reference gasoline blend (assumed)", density_kg_l: 0.755, lower_heating_value_mj_kg: 38.4 }, sources: "",
  start_stop: { enabled: false, minimum_stop_s: 3, restart_fuel_idle_s: 5 },
};

export function Vehicles({ profiles, selected, snapshot, choose, saved, edit, dirty }: {
  profiles: Profile[]; selected: string; snapshot?: Vehicle; choose: (id: string) => void;
  saved: (profile: Profile) => void; edit: (dirty: boolean) => void; dirty: boolean;
}) {
  const found = profiles.find(item => item.id === selected);
  const profile = found?.vehicle ? found : undefined;
  const source = snapshot ?? profile?.vehicle;
  const [form, setForm] = useState<Vehicle | null>(null);
  const [creating, setCreating] = useState(false);
  const [area, setArea] = useState<Area>("engine");
  const [ratios, setRatios] = useState("");
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const vehicle = form ?? source;
  const limits = chassisLimits[vehicle?.kind ?? "motorcycle"];
  const readOnly = !creating && Boolean(snapshot || profile?.builtin);
  const savedGears = (vehicle: Vehicle | undefined) => vehicle?.drivetrain.gears.join(", ") ?? "";
  useEffect(() => {
    setForm(null); setCreating(false); setRatios(savedGears(source)); setError("");
  }, [selected, snapshot]);

  function patch<K extends Area>(key: K, values: Partial<Vehicle[K]>) {
    if (vehicle) { setForm({ ...vehicle, [key]: { ...vehicle[key], ...values } }); edit(true); }
  }

  function begin(copy: boolean) {
    if (dirty && !window.confirm("Discard unsaved vehicle profile changes?")) return;
    const draft = copy && source ? { ...source, name: `${source.name.slice(0, 70)} copy` } : structuredClone(blank);
    setForm(draft); setCreating(true); setRatios(savedGears(draft)); setError(""); edit(true);
  }

  async function save() {
    if (!vehicle) return;
    setBusy(true); setError("");
    try {
      const gears = ratios.split(",").map(ratio => Number(ratio.trim()));
      if (gears.some(gear => !Number.isFinite(gear) || !gear)) throw new Error("Enter positive gear ratios separated by commas.");
      const body = { ...vehicle, drivetrain: { ...vehicle.drivetrain, gears } };
      const record = await api<Profile>(creating ? "/vehicles" : `/vehicles/${selected}`, creating ? "POST" : "PUT", body);
      edit(false); setForm(null); setCreating(false); saved(record);
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }

  const sourcesDialog = useRef<HTMLDialogElement>(null);
  const sourcesLink = vehicle && (vehicle.sources || !readOnly) && <button type="button" className="link-button"
    onClick={() => sourcesDialog.current?.showModal()}>Sources</button>;

  return <div className="workspace vehicle-workspace">
    <div className="page-heading"><h2>Vehicle profiles</h2>
      <div className="actions"><button onClick={() => begin(false)}><Plus aria-hidden="true" />New profile</button>
      <button disabled={!source} onClick={() => begin(true)}><Copy aria-hidden="true" />Copy profile</button></div>
    </div>
    <div className="vehicle-layout">
      <section className="panel diagram">
        <Field label="Profile" help="Choose the vehicle for this project. Copy a profile to edit it as a separate vehicle."><select value={creating ? "new" : snapshot ? "run" : selected} onChange={event => {
          if (dirty && !window.confirm("Discard unsaved vehicle profile changes?")) return;
          edit(false); choose(event.target.value);
          if (event.target.value === selected) { setCreating(false); setForm(null); setRatios(savedGears(source)); }
        }}>
          {snapshot && <option value="run" disabled>{snapshot.name} (as it was in this run)</option>}
          {profiles.map(record =>
            <option key={record.id} value={record.id}>{record.vehicle ? record.vehicle.name : "Profile with invalid YAML"}</option>)}
          {creating && <option value="new" disabled>Unsaved profile</option>}
        </select></Field>
        {readOnly && vehicle && (vehicle.description || sourcesLink) && <small className="free-text">{vehicle.description}{vehicle.description && " "}{sourcesLink}</small>}
        <div className="bike">{vehicle?.kind === "car"
          ? <img src={`${car}#${carView(vehicle, area)}`} alt={`See-through car highlighting its ${area}`} />
          : <img src={`${motorcycle}#${area}`} alt={`Motorcycle schematic highlighting its ${area}`} />}</div>
        <div className="part-buttons" aria-label="Vehicle areas">{sections.map(section =>
          <button key={section.key} aria-pressed={section.key === area} onClick={() => setArea(section.key)}>{section.label}</button>)}</div>
      </section>
      <section className="panel controls vehicle-form">
      {vehicle ? <>
        <div className="heading"><h3>{sections.find(section => section.key === area)?.label}</h3>
          <span className="muted">{creating ? "New profile" : snapshot ? "As it was in this run" : profile?.builtin ? "Built-in profile" : "Custom profile"}</span></div>
        {!readOnly && <div className="form-grid">
          <Field label="Profile name" help="The vehicle name shown in the profile list and saved with the run."><input value={vehicle.name} maxLength={80} onChange={e => { setForm({ ...vehicle, name: e.target.value }); edit(true); }} /></Field>
          <Field label="Description" help="Free notes about this vehicle, such as model year or modifications. The simulation does not use it."><textarea rows={2} maxLength={2000} value={vehicle.description} onChange={e => {
            setForm({ ...vehicle, description: e.target.value }); edit(true);
          }} /></Field>
          <div className="sources-link">{sourcesLink}</div>
        </div>}
        {area === "engine" && <>
          <div className="peak-row">
            <Numeric label="Peak power" help="Maximum engine power from the vehicle's specifications. Together with its RPM, it constrains the estimated torque curve."
              value={vehicle.engine.peak_power?.value ?? null} min={0.001} disabled={readOnly} change={value => {
              if (value !== null) patch("engine", { peak_power: { unit: "cv", rpm: 8000, ...vehicle.engine.peak_power, value } });
            }} />
            <Field label="Power unit" help="Match the specification sheet. cv is metric horsepower, kW is kilowatts, and hp is mechanical horsepower."><select disabled={readOnly && !vehicle.engine.peak_power} value={vehicle.engine.peak_power?.unit ?? "cv"} onChange={e => {
              const unit = e.target.value as PowerUnit;
              const former = vehicle.engine.peak_power;
              const peak = { rpm: former?.rpm ?? 8000, value: former ? former.value * power[former.unit] / power[unit] : 1, unit };
              if (readOnly) setForm({ ...vehicle, engine: { ...vehicle.engine, peak_power: peak } });
              else patch("engine", { peak_power: peak });
            }}><option>cv</option><option>kW</option><option>hp</option></select></Field>
            <Numeric label="Peak power RPM" help="Engine speed at which peak power is reached. Use the RPM listed next to the published power."
              value={vehicle.engine.peak_power?.rpm ?? null} min={1} disabled={readOnly} change={rpm => {
              if (rpm !== null) patch("engine", { peak_power: { value: 1, unit: "cv", ...vehicle.engine.peak_power, rpm } });
            }} />
          </div>
          <div className="peak-row">
            <Numeric label="Peak torque" help="Maximum turning force at the crankshaft. Together with its RPM, it constrains the estimated torque curve."
              value={vehicle.engine.peak_torque?.value ?? null} min={0.001} disabled={readOnly} change={value => {
              if (value !== null) patch("engine", { peak_torque: { unit: "kgf_m", rpm: 6000, ...vehicle.engine.peak_torque, value } });
            }} />
            <Field label="Torque unit" help="Match the specification sheet. kgf·m is kilogram-force metres, and N·m is newton metres."><select disabled={readOnly && !vehicle.engine.peak_torque} value={vehicle.engine.peak_torque?.unit ?? "kgf_m"} onChange={e => {
              const unit = e.target.value as TorqueUnit;
              const former = vehicle.engine.peak_torque;
              const peak = { rpm: former?.rpm ?? 6000, value: former ? former.value * torque[former.unit] / torque[unit] : 1, unit };
              if (readOnly) setForm({ ...vehicle, engine: { ...vehicle.engine, peak_torque: peak } });
              else patch("engine", { peak_torque: peak });
            }}><option value="kgf_m">kgf·m</option><option value="Nm">N·m</option></select></Field>
            <Numeric label="Peak torque RPM" help="Engine speed at which peak torque is reached. Use the RPM listed next to the published torque."
              value={vehicle.engine.peak_torque?.rpm ?? null} min={1} disabled={readOnly} change={rpm => {
              if (rpm !== null) patch("engine", { peak_torque: { value: 1, unit: "kgf_m", ...vehicle.engine.peak_torque, rpm } });
            }} />
          </div>
          <div className="form-grid">
            {([
              ["displacement_cc", "Displacement (cm³)", 20, 8500], ["cylinders", "Cylinders", 1, 16], ["compression_ratio", "Compression ratio (x:1)", 4, 18],
              ["idle_rpm", "Warm idle (RPM)", 400, 4000],
              ["redline_rpm", "Maximum RPM", 401, 24000],
              ["closed_pumping_mep_bar", "Closed-throttle pumping (bar)", 0, 1], ["crank_inertia_kg_m2", "Crank inertia (kg·m²)", 0.0001, 1], ["accessory_power_w", "Alternator and lights (W)", 0, 5000],
            ] as const).map(([key, label, min, max]) => <Numeric key={key} label={label} help={parameterHelp[key]} value={vehicle.engine[key]} min={min} max={max} disabled={readOnly}
              change={value => { if (value !== null) patch("engine", { [key]: value }); }} />)}
            <Numeric label="Indicated efficiency" help={parameterHelp.indicated_efficiency} value={vehicle.engine.indicated_efficiency} min={0.15} max={0.5} dismiss disabled={readOnly}
              change={value => patch("engine", { indicated_efficiency: value })} />
            {([
              ["constant_bar", "Friction constant (bar)", "friction_constant", 0, 5], ["per_krpm_bar", "Friction per 1,000 RPM (bar)", "friction_linear", 0, 1],
              ["per_krpm2_bar", "Friction per (1,000 RPM)² (bar)", "friction_quadratic", 0, 0.2],
            ] as const).map(([key, label, help, min, max]) => <Numeric key={key} label={label} help={parameterHelp[help]} value={vehicle.engine.friction[key]} min={min} max={max} disabled={readOnly}
              change={value => { if (value !== null) patch("engine", { friction: { ...vehicle.engine.friction, [key]: value } }); }} />)}
          </div>
          <Field label="Fuel system" help="A carburetor meters fuel by air volume: it richens in thin air and keeps burning the idle mixture with a closed throttle. Fuel injection holds the mixture under closed-loop control and can cut fuel on a closed throttle."><select value={vehicle.engine.fuel_system.kind} disabled={readOnly} onChange={e => patch("engine", { fuel_system: e.target.value === "injection" ? injection : carburetor })}>
            <option value="carburetor">Carburetor</option><option value="injection">Electronic fuel injection</option>
          </select></Field>
          <Check label="Automatic engine stop at long waits" help="Turns the engine off during a qualifying stop, then adds an estimated restart fuel cost. Leave it off for a vehicle without a factory start-stop system." checked={vehicle.start_stop.enabled} disabled={readOnly}
            change={enabled => { setForm({ ...vehicle, start_stop: { ...vehicle.start_stop, enabled } }); edit(true); }} />
          {vehicle.start_stop.enabled && <div className="form-grid">
            <Numeric label="Minimum stop before shutdown (s)" help="The engine turns off only at stops at least this long. Shorter stops keep it idling." value={vehicle.start_stop.minimum_stop_s} min={0} max={60} disabled={readOnly}
              change={value => { if (value !== null) setForm({ ...vehicle, start_stop: { ...vehicle.start_stop, minimum_stop_s: value } }); edit(true); }} />
            <Numeric label="Restart fuel (idle seconds)" help="Estimated restart fuel expressed as the equivalent seconds of warm-idle fuel flow." value={vehicle.start_stop.restart_fuel_idle_s} min={0} max={60} disabled={readOnly}
              change={value => { if (value !== null) setForm({ ...vehicle, start_stop: { ...vehicle.start_stop, restart_fuel_idle_s: value } }); edit(true); }} />
          </div>}
          <div className="form-grid">
            {([
              ["part_load_equivalence", "Part-load mixture (λ⁻¹)"], ["idle_equivalence", "Idle mixture (λ⁻¹)"], ["full_load_equivalence", "Full-load mixture (λ⁻¹)"],
            ] as const).map(([key, label]) => <Numeric key={key} label={label} help={parameterHelp[key]} value={vehicle.engine.fuel_system[key]} min={0.8} max={1.6} disabled={readOnly}
              change={value => { if (value !== null) patch("engine", { fuel_system: { ...vehicle.engine.fuel_system, [key]: value } }); }} />)}
            {vehicle.engine.fuel_system.kind === "carburetor"
              ? <Numeric label="Jetting air density (kg/m³)" help={parameterHelp.jetting_air_density_kg_m3} value={vehicle.engine.fuel_system.jetting_air_density_kg_m3} min={0.6} max={1.5} disabled={readOnly}
                  change={value => { if (value !== null) patch("engine", { fuel_system: { ...vehicle.engine.fuel_system, jetting_air_density_kg_m3: value } as FuelSystem }); }} />
              : <Numeric label="Fuel cut-off above (RPM)" help={parameterHelp.fuel_cut_rpm} value={vehicle.engine.fuel_system.fuel_cut_rpm} min={0} max={24000} dismiss disabled={readOnly}
                  change={value => patch("engine", { fuel_system: { ...vehicle.engine.fuel_system, fuel_cut_rpm: value } as FuelSystem })} />}
          </div>
          {vehicle.drivetrain.kind === "manual" && <><h3>Drivability (provisional)</h3>
          <div className="form-grid">
            {([
              ["lug_ceiling_fraction", "Lugging zone top (% of idle-to-rated span)", 0, 100, 100, "Wide throttle below idle plus this share of the span from idle to peak-power RPM adds a lugging penalty. Typical defaults are 25% for a carburetor and 12.5% for fuel injection."],
              ["tip_in_cycles", "Throttle-opening delay (power cycles)", 0, 100, 1, "Power cycles of hesitation when a closed throttle opens fully, from slide lift and the fuel film. Fewer cycles pass each second at low RPM, so the delay is longer there."],
              ["tip_in_lag_s", "Throttle-opening fixed lag (s)", 0, 2, 1, "Fixed hesitation added to the cycle-based delay for a full opening."],
              ["tip_in_enrichment", "Throttle-opening extra fuel (%)", 0, 100, 100, "Extra fuel burned during the hesitation, as a share of the engine's fuel flow."],
            ] as const).map(([key, label, min, max, scale, help]) => <Numeric key={key} label={label} help={help} value={vehicle.engine.fuel_system[key] * scale} min={min} max={max} disabled={readOnly}
              change={value => { if (value !== null) patch("engine", { fuel_system: { ...vehicle.engine.fuel_system, [key]: value / scale } }); }} />)}
          </div></>}
          {vehicle.engine.samples.length > 0 && <small>{vehicle.engine.samples.length} crankshaft samples included from the profile YAML.</small>}
        </>}
        {area === "drivetrain" && <>
          {vehicle.kind === "car" && <Field label="Gearbox" help="Manual: the plan picks gears and works the clutch. Automatic: the gearbox picks its own gears from the accelerator and the speed, and a torque converter replaces the clutch."><select value={vehicle.drivetrain.kind} disabled={readOnly}
            onChange={e => { setForm({ ...vehicle, drivetrain: withGearbox(vehicle.drivetrain, e.target.value as Gearbox["kind"]) }); edit(true); }}>
            <option value="manual">Manual</option><option value="automatic">Automatic with torque converter</option>
          </select></Field>}
          <Field label="Gear ratios (first to highest)" help="Reduction ratios inside the gearbox, separated by commas. Enter them in order from first gear to the highest gear."><input value={ratios} disabled={readOnly} onChange={e => { setRatios(e.target.value); edit(true); }} /></Field>
          <div className="form-grid">{([
            ["primary_ratio", "Primary reduction", 0.1, 20], ["final_ratio", "Final drive ratio", 0.1, 20],
            ["efficiency", "Drive efficiency", 0.5, 1], ["drag_nm", "Gearbox drag (N·m)", 0, 50], ["drag_nm_per_krpm", "Drag per 1,000 RPM (N·m)", 0, 10],
          ] as const).map(([key, label, min, max]) => <Numeric key={key} label={label} help={parameterHelp[key]} value={vehicle.drivetrain[key]} min={min} max={max} disabled={readOnly}
            change={value => { if (value !== null) patch("drivetrain", { [key]: value }); }} />)}
          {(vehicle.drivetrain.kind === "manual" ? [
            ["shift_time_s", "Shift time (s)", vehicle.drivetrain.shift_time_s, 0.1, 2],
            ["click_time_s", "Open-clutch gear click (s)", vehicle.drivetrain.click_time_s, 0.05, 2],
            ["clutch_capacity_nm", "Clutch capacity (N·m)", vehicle.drivetrain.clutch_capacity_nm, 0.1, 3000],
            ["clutch_engage_s", "Clutch engagement (s)", vehicle.drivetrain.clutch_engage_s, 0, 1],
          ] as const : [
            ["stall_rpm", "Converter stall speed (RPM)", vehicle.drivetrain.stall_rpm, 1000, 5000],
            ["stall_torque_ratio", "Converter torque gain at rest", vehicle.drivetrain.stall_torque_ratio, 1, 3],
            ["lockup_rpm", "Converter locks above (RPM)", vehicle.drivetrain.lockup_rpm, 500, 5000],
          ] as const).map(([key, label, value, min, max]) => <Numeric key={key} label={label} help={parameterHelp[key]} value={value} min={min} max={max} disabled={readOnly}
            change={next => { if (next !== null) patch("drivetrain", { [key]: next }); }} />)}</div>
        </>}
        {area === "chassis" && <>
          <Field label="Reference mass basis" help="Running-order mass includes operating fluids and may include fuel. Dry mass needs operating fluids and starting fuel added."><select value={vehicle.chassis.mass_basis} disabled={readOnly} onChange={e => patch("chassis",
            e.target.value === "dry" ? { mass_basis: "dry", reference_fuel_l: 0 } : { mass_basis: "running_order", operating_fluids_kg: 0 })}>
            <option value="running_order">Running order</option><option value="dry">Dry mass</option>
          </select></Field>
          {vehicle.kind === "car" && <Field label="Driven axle" help="Which wheels the engine drives. Acceleration moves load to the rear, so a front-drive car loses traction as it accelerates."><select value={vehicle.chassis.drive_axle} disabled={readOnly} onChange={e => patch("chassis", { drive_axle: e.target.value as "front" | "rear" | "all" })}>
            <option value="front">Front</option><option value="rear">Rear</option><option value="all">All wheels</option>
          </select></Field>}
          <div className="form-grid">{([
            ["reference_mass_kg", "Reference mass (kg)", ...limits.mass], ["tank_l", "Tank capacity (L)", 0.001, limits.tank],
            ["wheel_inertia_kg_m2", "Wheel inertia, all wheels (kg·m²)", 0, 10],
            ["reference_fuel_l", "Fuel included in reference mass (L)", 0, limits.tank], ["operating_fluids_kg", "Operating fluids (kg)", 0, limits.fluids],
            ["rear_share", "Rear weight share", 0.1, 0.9], ["cg_height_m", "Center of gravity height (m)", ...limits.cg],
            ["wheelbase_m", "Wheelbase (m)", ...limits.wheelbase], ["wheel_radius_m", "Effective wheel radius (m)", ...limits.radius], ["drag_area_m2", "Drag area (m²)", ...limits.drag],
            ["rolling_coefficient", "Rolling resistance coefficient", 0.003, 0.2], ["grip_coefficient", "Grip coefficient", 0.1, 1.5],
            ["brake_limit_mps2", "Maximum braking (m/s²)", 0.001, 15],
          ] as const).map(([key, label, min, max]) => {
            if (key === "operating_fluids_kg" && vehicle.chassis.mass_basis !== "dry" ||
                key === "reference_fuel_l" && vehicle.chassis.mass_basis === "dry") return null;
            return <Numeric key={key} label={label} help={parameterHelp[key]} value={vehicle.chassis[key]} min={min} max={max} disabled={readOnly}
              change={value => { if (value !== null) patch("chassis", { [key]: value }); }} />;
          })}</div>
        </>}
        {!readOnly && <div className="actions"><button className="primary" disabled={!dirty || busy || !vehicle.name.trim()} onClick={() => void save()}>Save changes</button>
          {dirty && <button disabled={busy} onClick={() => {
            setForm(null); setCreating(false); setRatios(savedGears(source)); setError(""); edit(false);
          }}>Discard changes</button>}</div>}
      </> : <p>{found?.error ?? "Choose a vehicle profile."}</p>}
      {error && <p className="error" role="alert">{error}</p>}
      </section>
    </div>
    {vehicle && (vehicle.sources || !readOnly) && <dialog ref={sourcesDialog} className="sources-dialog"
      onClick={event => { if (event.target === event.currentTarget) sourcesDialog.current?.close(); }}>
      <div className="heading"><h2>Sources</h2>
        <IconButton icon={X} label="Close" onClick={() => sourcesDialog.current?.close()} /></div>
      {readOnly
        ? <p className="free-text">{vehicle.sources.split(/(https?:\/\/[^\s<>"']+)/g).map((part, index) => index % 2
          ? <a key={index} href={part} target="_blank" rel="noreferrer">{part}</a> : part)}</p>
        : <Field label="Where these values come from" help="Sources for this profile's numbers: spec sheets, manuals, measurements. Links become clickable. The simulation does not use it."><textarea rows={12} maxLength={20000} value={vehicle.sources} onChange={e => {
          setForm({ ...vehicle, sources: e.target.value }); edit(true);
        }} /></Field>}
    </dialog>}
  </div>;
}
