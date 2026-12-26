import { Copy, Plus, X } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import car from "../../../docs/wireframes/car.svg?no-inline";
import motorcycle from "../../../docs/wireframes/motorcycle.svg?no-inline";
import { Field, IconButton } from "../inputs";
import { api } from "../model";
import type { Profile, Starters, Vehicle } from "../model";
import { ChassisPart } from "./chassis";
import { DrivetrainPart } from "./drivetrain";
import { EnginePart } from "./engine";

type Area = "engine" | "drivetrain" | "chassis";
const sections: { key: Area; label: string }[] = [
  { key: "engine", label: "Engine" }, { key: "drivetrain", label: "Drivetrain" }, { key: "chassis", label: "Chassis" },
];
const savedGears = (vehicle?: Vehicle) => vehicle?.drivetrain.gears.join(", ") ?? "";

function Drawing({ vehicle, area }: { vehicle: Vehicle; area: Area }) {
  if (vehicle.kind === "motorcycle") return <img src={`${motorcycle}#${area}`} alt={`Motorcycle schematic highlighting its ${area}`} />;
  const { chassis, drivetrain } = vehicle;
  // Most of the weight on a driven rear axle means the engine sits behind it.
  const layout = chassis.drive_axle === "rear" && chassis.rear_share > 0.55 ? "back" : chassis.drive_axle;
  const view = `${layout}-${area}${drivetrain.kind === "automatic" ? "-automatic" : ""}`;
  return <img src={`${car}#${view}`} alt={`See-through car highlighting its ${area}`} />;
}

function Sources({ vehicle, readOnly, change }: { vehicle: Vehicle; readOnly: boolean; change: (sources: string) => void }) {
  const dialog = useRef<HTMLDialogElement>(null);
  if (readOnly && !vehicle.sources) return null;
  return <>
    <button type="button" className="link-button" onClick={() => dialog.current?.showModal()}>Sources</button>
    <dialog ref={dialog} className="sources-dialog" onClick={event => { if (event.target === event.currentTarget) dialog.current?.close(); }}>
      <div className="heading"><h2>Sources</h2><IconButton icon={X} label="Close" onClick={() => dialog.current?.close()} /></div>
      {readOnly
        ? <p className="free-text">{vehicle.sources.split(/(https?:\/\/[^\s<>"']+)/g).map((part, index) => index % 2
          ? <a key={index} href={part} target="_blank" rel="noreferrer">{part}</a> : part)}</p>
        : <Field label="Where these values come from" help="Sources for this profile's numbers: spec sheets, manuals, measurements. Links become clickable. The simulation does not use it.">
          <textarea rows={12} maxLength={20000} value={vehicle.sources} onChange={event => change(event.target.value)} /></Field>}
    </dialog>
  </>;
}

export function Vehicles({ profiles, selected, snapshot, choose, saved, edit, dirty }: {
  profiles: Profile[]; selected: string; snapshot?: Vehicle; choose: (id: string) => void;
  saved: (profile: Profile) => void; edit: (dirty: boolean) => void; dirty: boolean;
}) {
  const found = profiles.find(item => item.id === selected);
  const profile = found?.vehicle ? found : undefined;
  const source = snapshot ?? profile?.vehicle;
  const [starters, setStarters] = useState<Starters>();
  const [form, setForm] = useState<Vehicle | null>(null);
  const [creating, setCreating] = useState(false);
  const [area, setArea] = useState<Area>("engine");
  const [ratios, setRatios] = useState("");
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const vehicle = form ?? source;
  const readOnly = !creating && Boolean(snapshot || profile?.builtin);

  function reset() { setForm(null); setCreating(false); setRatios(savedGears(source)); setError(""); }
  useEffect(reset, [selected, snapshot]);
  useEffect(() => { api<Starters>("/vehicles/starters").then(setStarters, problem => setError((problem as Error).message)); }, []);

  function change(values: Partial<Vehicle>) {
    if (vehicle) { setForm({ ...vehicle, ...values }); edit(true); }
  }
  function patch<K extends Area>(key: K, values: Partial<Vehicle[K]>) {
    if (vehicle) change({ [key]: { ...vehicle[key], ...values } });
  }
  const mayDiscard = () => !dirty || window.confirm("Discard unsaved vehicle profile changes?");
  function begin(draft: Vehicle) { setForm(draft); setCreating(true); setRatios(savedGears(draft)); setError(""); edit(true); }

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

  const part = vehicle && starters && { vehicle, readOnly, starters };
  const sources = vehicle && <Sources vehicle={vehicle} readOnly={readOnly} change={sources => change({ sources })} />;

  return <div className="workspace vehicle-workspace">
    <div className="page-heading"><h2>Vehicle profiles</h2>
      <div className="actions">
        {starters?.vehicles.map(starter => <button key={starter.kind} onClick={() => { if (mayDiscard()) begin(starter); }}>
          <Plus aria-hidden="true" />{starter.name}</button>)}
        <button disabled={!source} onClick={() => { if (source && mayDiscard()) begin({ ...source, name: `${source.name.slice(0, 70)} copy` }); }}>
          <Copy aria-hidden="true" />Copy profile</button></div>
    </div>
    <div className="vehicle-layout">
      <section className="panel diagram">
        <Field label="Profile" help="Choose the vehicle for this project. Copy a profile to edit it as a separate vehicle."><select value={creating ? "new" : snapshot ? "run" : selected} onChange={event => {
          if (!mayDiscard()) return;
          edit(false); choose(event.target.value);
          if (event.target.value === selected) reset();
        }}>
          {snapshot && <option value="run" disabled>{snapshot.name} (as it was in this run)</option>}
          {profiles.map(record =>
            <option key={record.id} value={record.id}>{record.vehicle ? record.vehicle.name : "Profile with invalid YAML"}</option>)}
          {creating && <option value="new" disabled>Unsaved profile</option>}
        </select></Field>
        {readOnly && vehicle && (vehicle.description || vehicle.sources) && <small className="free-text">{vehicle.description}{vehicle.description && " "}{sources}</small>}
        <div className="bike">{vehicle && <Drawing vehicle={vehicle} area={area} />}</div>
        <div className="part-buttons" aria-label="Vehicle areas">{sections.map(section =>
          <button key={section.key} aria-pressed={section.key === area} onClick={() => setArea(section.key)}>{section.label}</button>)}</div>
      </section>
      <section className="panel controls vehicle-form">
        {!vehicle && <p>{found?.error ?? "Choose a vehicle profile."}</p>}
        {vehicle && part && <>
          <div className="heading"><h3>{sections.find(section => section.key === area)?.label}</h3>
            <span className="muted">{creating ? "New profile" : snapshot ? "As it was in this run" : profile?.builtin ? "Built-in profile" : "Custom profile"}</span></div>
          {!readOnly && <div className="form-grid">
            <Field label="Profile name" help="The vehicle name shown in the profile list and saved with the run.">
              <input value={vehicle.name} maxLength={80} onChange={event => change({ name: event.target.value })} /></Field>
            <Field label="Description" help="Free notes about this vehicle, such as model year or modifications. The simulation does not use it.">
              <textarea rows={2} maxLength={2000} value={vehicle.description} onChange={event => change({ description: event.target.value })} /></Field>
            <div className="sources-link">{sources}</div>
          </div>}
          {area === "engine" && <EnginePart {...part} patch={values => patch("engine", values)} patchVehicle={change} preview={setForm} />}
          {area === "drivetrain" && <DrivetrainPart {...part} patch={values => patch("drivetrain", values)} replace={drivetrain => change({ drivetrain })}
            ratios={ratios} setRatios={text => { setRatios(text); edit(true); }} />}
          {area === "chassis" && <ChassisPart {...part} patch={values => patch("chassis", values)} />}
          {!readOnly && <div className="actions"><button className="primary" disabled={!dirty || busy || !vehicle.name.trim()} onClick={() => void save()}>Save changes</button>
            {dirty && <button disabled={busy} onClick={() => { reset(); edit(false); }}>Discard changes</button>}</div>}
        </>}
        {error && <p className="error" role="alert">{error}</p>}
      </section>
    </div>
  </div>;
}
