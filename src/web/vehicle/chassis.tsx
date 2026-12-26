import { Field } from "../inputs";
import type { Vehicle } from "../model";
import { Numbers } from "./fields";
import type { PartProps } from "./fields";

const limits = {
  motorcycle: { mass: [20, 1000], tank: 80, fluids: 20, cg: [0.1, 2.5], wheelbase: [0.5, 3], radius: [0.12, 0.6], drag: [0.1, 2] },
  car: { mass: [500, 4500], tank: 200, fluids: 100, cg: [0.3, 1.2], wheelbase: [1.8, 4], radius: [0.25, 0.5], drag: [0.4, 3] },
} as const;

export function ChassisPart({ vehicle, readOnly, patch }: PartProps<"chassis">) {
  const { chassis } = vehicle;
  const limit = limits[vehicle.kind];
  const dry = chassis.mass_basis === "dry";
  return <>
    <Field label="Reference mass basis" help="Running-order mass includes operating fluids and may include fuel. Dry mass needs operating fluids and starting fuel added.">
      <select value={chassis.mass_basis} disabled={readOnly} onChange={event => patch(
        event.target.value === "dry" ? { mass_basis: "dry", reference_fuel_l: 0 } : { mass_basis: "running_order", operating_fluids_kg: 0 })}>
        <option value="running_order">Running order</option><option value="dry">Dry mass</option>
      </select></Field>
    {vehicle.kind === "car" && <Field label="Driven axle" help="Which wheels the engine drives. Acceleration moves load to the rear, so a front-drive car loses traction as it accelerates.">
      <select value={chassis.drive_axle} disabled={readOnly} onChange={event => patch({ drive_axle: event.target.value as Vehicle["chassis"]["drive_axle"] })}>
        <option value="front">Front</option><option value="rear">Rear</option><option value="all">All wheels</option>
      </select></Field>}
    <div className="form-grid"><Numbers values={chassis} readOnly={readOnly} change={patch} rows={[
      ["reference_mass_kg", "Reference mass (kg)", ...limit.mass], ["tank_l", "Tank capacity (L)", 0.001, limit.tank],
      dry ? ["operating_fluids_kg", "Operating fluids (kg)", 0, limit.fluids] : ["reference_fuel_l", "Fuel included in reference mass (L)", 0, limit.tank],
      ["wheel_radius_m", "Effective wheel radius (m)", ...limit.radius], ["wheelbase_m", "Wheelbase (m)", ...limit.wheelbase],
      ["drag_area_m2", "Drag area (m²)", ...limit.drag], ["rolling_coefficient", "Rolling resistance coefficient", 0.003, 0.2],
      ["wheel_inertia_kg_m2", "Wheel inertia, all wheels (kg·m²)", 0, 10], ["rear_share", "Rear weight share", 0.1, 0.9],
      ["cg_height_m", "Center of gravity height (m)", ...limit.cg], ["grip_coefficient", "Grip coefficient", 0.1, 1.5],
      ["brake_limit_mps2", "Maximum braking (m/s²)", 0.001, 15],
    ]} /></div>
  </>;
}
