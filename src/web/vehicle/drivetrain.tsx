import { Field } from "../inputs";
import type { Gearbox, Starters } from "../model";
import { Numbers, NumberTable } from "./fields";
import type { PartProps } from "./fields";

/** The same ratios and losses behind another kind of gearbox. */
function withGearbox(former: Gearbox, starters: Starters, kind: string): Gearbox {
  const { primary_ratio, final_ratio, gears, efficiency, drag_nm, drag_nm_per_krpm } = former;
  const part = starters.gearboxes.find(item => item.kind === kind)!;
  return { ...part, primary_ratio, final_ratio, gears, efficiency, drag_nm, drag_nm_per_krpm };
}

export function DrivetrainPart({ vehicle, readOnly, starters, patch, replace, ratios, setRatios }: PartProps<"drivetrain"> & {
  /** Put in another gearbox: the kinds have different fields, so nothing may be merged. */
  replace: (gearbox: Gearbox) => void;
  /** Gear ratios as typed. They are read when the profile is saved. */
  ratios: string; setRatios: (ratios: string) => void;
}) {
  const gearbox = vehicle.drivetrain;
  return <>
    {vehicle.kind === "car" && <Field label="Gearbox" help="Manual: the plan picks gears and works the clutch. Automatic: the gearbox picks its own gears from the accelerator and the speed, and a torque converter replaces the clutch.">
      <select value={gearbox.kind} disabled={readOnly} onChange={event => replace(withGearbox(gearbox, starters, event.target.value))}>
        <option value="manual">Manual</option><option value="automatic">Automatic with torque converter</option>
      </select></Field>}
    <Field label="Gear ratios (first to highest)" help="Reduction ratios inside the gearbox, separated by commas. Enter them in order from first gear to the highest gear.">
      <input value={ratios} disabled={readOnly} onChange={event => setRatios(event.target.value)} /></Field>
    <div className="form-grid">
      <Numbers values={gearbox} readOnly={readOnly} change={patch} rows={[
        ["primary_ratio", "Primary reduction", 0.1, 20], ["final_ratio", "Final drive ratio", 0.1, 20],
        ["efficiency", "Drive efficiency", 0.5, 1], ["drag_nm", "Gearbox drag (N·m)", 0, 50], ["drag_nm_per_krpm", "Drag per 1,000 RPM (N·m)", 0, 10],
      ]} />
      {gearbox.kind === "manual"
        ? <Numbers values={gearbox} readOnly={readOnly} change={patch} rows={[
          ["shift_time_s", "Shift time (s)", 0.1, 2], ["click_time_s", "Open-clutch gear click (s)", 0.05, 2],
          ["clutch_capacity_nm", "Clutch capacity (N·m)", 0.1, 3000], ["clutch_engage_s", "Clutch engagement (s)", 0, 1],
          ["clutch_sync_max_s", "Longest clutch slip (s)", 0, 5],
        ]} />
        : <Numbers values={gearbox} readOnly={readOnly} change={patch} rows={[
          ["stall_rpm", "Converter stall speed (RPM)", 1000, 5000], ["stall_torque_ratio", "Converter torque gain at rest", 1, 3],
          ["lockup_rpm", "Converter locks above (RPM)", 500, 5000], ["lockup_from_gear", "Converter locks from gear", 1, 10],
          ["upshift_redline_share", "Latest shift up (% of maximum RPM)", 50, 100, { scale: 100 }],
          ["pedal_at_no_load", "Accelerator to get going (%)", 0, 50, { scale: 100 }],
        ]} />}
    </div>
    {gearbox.kind === "automatic" && <details><summary>Shift map and converter curve</summary>
      <p>Makers rarely publish these. The starting values come from a GM 6T40 six-speed that EPA measured (SAE 2015-01-1140), scaled to this engine. Replace them if you have your car's.</p>
      <NumberTable title="Shift map" readOnly={readOnly} rows={gearbox.shift_map} change={shift_map => patch({ shift_map })}
        help="When the gearbox changes gear at each accelerator position, from 0 (released) to 1 (floored). The speeds are engine speeds with the converter locked, as a share of the RPM of peak power."
        columns={[["pedal", "Accelerator"], ["up", "Shift up at"], ["down", "Shift down below"]]} />
      <NumberTable title="Torque converter" readOnly={readOnly} rows={gearbox.converter} change={converter => patch({ converter })}
        help="How the converter behaves as the car picks up speed. Speed ratio: gearbox speed over engine speed. Torque gain: what is left of the extra torque at rest. Engine speed: compared with the car held still, for the same engine torque."
        columns={[["speed_ratio", "Speed ratio"], ["gain_share", "Torque gain left"], ["engine_speed", "Engine speed"]]} />
    </details>}
  </>;
}
