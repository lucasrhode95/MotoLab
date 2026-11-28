import { useEffect, useState } from "react";
import motorcycle from "../../docs/wireframes/motorcycle.svg?no-inline";
import { Field, Numeric } from "./inputs";
import { api } from "./model";
import type { PowerUnit, Profile, TorqueUnit, Vehicle } from "./model";

type Area = "engine" | "drivetrain" | "chassis";
const sections: { key: Area; label: string }[] = [
  { key: "engine", label: "Engine" }, { key: "drivetrain", label: "Drivetrain" }, { key: "chassis", label: "Chassis" },
];
const power = { cv: 735.49875, kW: 1000, hp: 745.699872 };
const torque = { kgf_m: 9.80665, Nm: 1 };
const parameterHelp = {
  idle_rpm: "Engine speed in revolutions per minute at warm idle, such as when stopped with the clutch disengaged.",
  redline_rpm: "Upper engine speed used by the simulation. Gearing determines the road speed that corresponds to this RPM.",
  idle_fuel_gps: "Grams of fuel burned per second at warm idle under reference air conditions.",
  base_bsfc_g_kwh: "Brake-specific fuel consumption is the fuel needed for one kilowatt-hour of mechanical work at the crankshaft, in grams. MotoLab adjusts this baseline for engine speed and load. A higher value increases estimated fuel use when the engine delivers power.",
  overrun_torque_nm: "Reference strength of engine braking when the throttle is closed and the clutch is engaged. Actual braking torque varies with RPM and air density.",
  primary_ratio: "Reduction from the crankshaft to the gearbox input. A higher ratio reduces shaft speed and multiplies torque.",
  final_ratio: "Reduction from the gearbox output to the rear wheel. For a chain drive, divide the rear sprocket's tooth count by the front sprocket's.",
  efficiency: "Fraction of mechanical power delivered through the drivetrain under acceleration. For example, 0.91 means 91% reaches the wheel.",
  shift_time_s: "Time the clutch is disengaged during a gear change in the model.",
  reference_mass_kg: "Motorcycle mass from a specification or measurement. Choose the matching mass basis and account for any included fuel.",
  tank_l: "Maximum volume of fuel the tank can hold.",
  reference_fuel_l: "Volume of fuel already included in the reference mass. MotoLab subtracts it before adding the starting fuel for the run.",
  operating_fluids_kg: "Mass of oil, coolant, and other operating fluids to add to the dry motorcycle mass. Enter starting fuel in Simulation (advanced).",
  wheel_radius_m: "Effective rolling radius of the driven wheel. It converts wheel rotation to road speed and wheel torque to driving force.",
  drag_area_m2: "Frontal area multiplied by the drag coefficient. Higher values increase aerodynamic resistance at the same speed.",
  rolling_coefficient: "Fraction of the normal load that resists tire rolling. A larger value increases the force needed to maintain speed.",
  grip_coefficient: "Ratio of available tire force to normal load. It limits how much driving and braking force reaches the road.",
  brake_limit_mps2: "Maximum deceleration available from the service brakes. Tire grip can lower the amount the model can apply.",
};
const blank: Vehicle = {
  schema_version: 1, name: "", market: "",
  engine: { idle_rpm: 1500, redline_rpm: 9500, peak_power: null, peak_torque: null, samples: [],
    idle_fuel_gps: 0.045, base_bsfc_g_kwh: 355, overrun_torque_nm: 1.8 },
  drivetrain: { primary_ratio: 3.3, final_ratio: 3, gears: [3, 1.9, 1.45, 1.17, 0.96], efficiency: 0.91, shift_time_s: 0.35 },
  chassis: { reference_mass_kg: 125, mass_basis: "running_order", reference_fuel_l: 0, operating_fluids_kg: 0,
    tank_l: 9, wheel_radius_m: 0.28, drag_area_m2: 0.65, rolling_coefficient: 0.015, grip_coefficient: 0.75, brake_limit_mps2: 6 },
  fuel: { name: "Reference gasoline blend (assumed)", density_kg_l: 0.755 }, provenance: {},
};

export function Vehicles({ profiles, selected, snapshot, choose, saved, edit, dirty }: {
  profiles: Profile[]; selected: string; snapshot?: Vehicle; choose: (id: string) => void;
  saved: (profile: Profile) => void; edit: (dirty: boolean) => void; dirty: boolean;
}) {
  const found = profiles.find(item => item.id === selected);
  const profile = found && "vehicle" in found ? found : undefined;
  const source = snapshot ?? profile?.vehicle;
  const [form, setForm] = useState<Vehicle | null>(null);
  const [creating, setCreating] = useState(false);
  const [area, setArea] = useState<Area>("engine");
  const [ratios, setRatios] = useState("");
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const vehicle = form ?? source;
  const readOnly = Boolean(snapshot || profile?.builtin && !creating);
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

  return <div className="workspace vehicle-workspace">
    <div className="page-heading"><h2>Vehicle profiles</h2>
      {!snapshot && <div className="actions"><button onClick={() => begin(false)}>New profile</button>
      <button disabled={!source} onClick={() => begin(true)}>Copy profile</button></div>}
    </div>
    <div className="vehicle-layout">
      <section className="panel diagram">
        <Field label="Profile" help="Choose the motorcycle data for this project. Copy a profile to edit it as a separate motorcycle."><select value={creating ? "new" : selected} disabled={!!snapshot} onChange={event => {
          if (dirty && !window.confirm("Discard unsaved vehicle profile changes?")) return;
          edit(false); choose(event.target.value);
          if (event.target.value === selected) { setCreating(false); setForm(null); setRatios(savedGears(source)); }
        }}>
          {snapshot ? <option value={selected}>{snapshot.name}</option> : profiles.map(record =>
            <option key={record.id} value={record.id}>{"vehicle" in record ? record.vehicle.name : "Profile with invalid YAML"}</option>)}
          {creating && <option value="new" disabled>Unsaved profile</option>}
        </select></Field>
        {readOnly && vehicle?.market && <small>{vehicle.market}</small>}
        <div className="bike"><img src={`${motorcycle}#${area}`} alt={`Motorcycle schematic highlighting its ${area}`} /></div>
        <div className="part-buttons" aria-label="Vehicle areas">{sections.map(section =>
          <button key={section.key} aria-pressed={section.key === area} onClick={() => setArea(section.key)}>{section.label}</button>)}</div>
      </section>
      <section className="panel controls vehicle-form">
      {vehicle ? <>
        <div className="heading"><h3>{sections.find(section => section.key === area)?.label}</h3>
          <span className="muted">{snapshot ? "Saved snapshot" : profile?.builtin && !creating ? "Built-in profile" : "Custom profile"}</span></div>
        {!readOnly && <div className="form-grid">
          <Field label="Profile name" help="The motorcycle name shown in the profile list and saved with the run."><input value={vehicle.name} maxLength={80} onChange={e => { setForm({ ...vehicle, name: e.target.value }); edit(true); }} /></Field>
          <Field label="Market or model year" help="Optional reference information to distinguish regional or model-year variants."><input value={vehicle.market} onChange={e => { setForm({ ...vehicle, market: e.target.value }); edit(true); }} /></Field>
        </div>}
        {area === "engine" && <>
          <div className="peak-row">
            <Numeric label="Peak power" help="Maximum engine power from the motorcycle's specifications. Together with its RPM, it constrains the estimated torque curve."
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
              ["idle_rpm", "Warm idle (RPM)", 400, 4000], ["redline_rpm", "Maximum RPM", 401, 24000],
              ["idle_fuel_gps", "Idle fuel (g/s)", 0.001, 2], ["base_bsfc_g_kwh", "Base BSFC (g/kWh)", 230, 800],
              ["overrun_torque_nm", "Overrun torque (N·m)", 0, 50],
            ] as const).map(([key, label, min, max]) => <Numeric key={key} label={label} help={parameterHelp[key]} value={vehicle.engine[key]} min={min} max={max} disabled={readOnly}
              change={value => { if (value !== null) patch("engine", { [key]: value }); }} />)}
          </div>
          {vehicle.engine.samples.length > 0 && <small>{vehicle.engine.samples.length} crankshaft samples included from the profile YAML.</small>}
        </>}
        {area === "drivetrain" && <>
          <Field label="Gear ratios (first to highest)" help="Reduction ratios inside the gearbox, separated by commas. Enter them in order from first gear to the highest gear."><input value={ratios} disabled={readOnly} onChange={e => { setRatios(e.target.value); edit(true); }} /></Field>
          <div className="form-grid">{([
            ["primary_ratio", "Primary reduction", 0.1, 20], ["final_ratio", "Final drive ratio", 0.1, 20],
            ["efficiency", "Drive efficiency", 0.5, 1], ["shift_time_s", "Shift time (s)", 0.1, 2],
          ] as const).map(([key, label, min, max]) => <Numeric key={key} label={label} help={parameterHelp[key]} value={vehicle.drivetrain[key]} min={min} max={max} disabled={readOnly}
            change={value => { if (value !== null) patch("drivetrain", { [key]: value }); }} />)}</div>
        </>}
        {area === "chassis" && <>
          <Field label="Reference mass basis" help="Running-order mass includes operating fluids and may include fuel. Dry mass needs operating fluids and starting fuel added."><select value={vehicle.chassis.mass_basis} disabled={readOnly} onChange={e => patch("chassis",
            e.target.value === "dry" ? { mass_basis: "dry", reference_fuel_l: 0 } : { mass_basis: "running_order", operating_fluids_kg: 0 })}>
            <option value="running_order">Running order</option><option value="dry">Dry mass</option>
          </select></Field>
          <div className="form-grid">{([
            ["reference_mass_kg", "Reference mass (kg)", 20, 1000], ["tank_l", "Tank capacity (L)", 0.001, 80],
            ["reference_fuel_l", "Fuel included in reference mass (L)", 0, 80], ["operating_fluids_kg", "Operating fluids (kg)", 0, 20],
            ["wheel_radius_m", "Effective wheel radius (m)", 0.12, 0.6], ["drag_area_m2", "Drag area (m²)", 0.1, 2],
            ["rolling_coefficient", "Rolling resistance coefficient", 0.003, 0.2], ["grip_coefficient", "Grip coefficient", 0.1, 1.5],
            ["brake_limit_mps2", "Maximum braking (m/s²)", 0.001, 15],
          ] as const).map(([key, label, min, max]) => {
            if (key === "operating_fluids_kg" && vehicle.chassis.mass_basis !== "dry" ||
                key === "reference_fuel_l" && vehicle.chassis.mass_basis === "dry") return null;
            return <Numeric key={key} label={label} help={parameterHelp[key]} value={vehicle.chassis[key]} min={min} max={max} disabled={readOnly}
              change={value => { if (value !== null) patch("chassis", { [key]: value }); }} />;
          })}</div>
        </>}
        {Object.keys(vehicle.provenance).length > 0 && <details><summary>Sources and estimates</summary>
          {!(profile?.builtin && !snapshot && !creating) && <p>Source notes describe the original values. Custom edits may differ.</p>}
          {Object.entries(vehicle.provenance).map(([key, note]) => <p key={key}><strong>{note.kind}</strong> · {note.note}
            {/^https?:\/\//.test(note.reference) && <> <a href={note.reference} target="_blank" rel="noreferrer">Source</a></>}</p>)}</details>}
        {!readOnly && <div className="actions"><button className="primary" disabled={!dirty || busy || !vehicle.name.trim()} onClick={() => void save()}>Save changes</button>
          {dirty && <button disabled={busy} onClick={() => {
            setForm(null); setCreating(false); setRatios(savedGears(source)); setError(""); edit(false);
          }}>Discard changes</button>}</div>}
      </> : <p>{found?.error ?? "Choose a vehicle profile."}</p>}
      {error && <p className="error" role="alert">{error}</p>}
      </section>
    </div>
  </div>;
}
