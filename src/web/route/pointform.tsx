import { X } from "lucide-react";
import type { FormEvent, RefObject } from "react";
import { IconButton, Numeric } from "../inputs";
import { isSpeedField, offField } from "../model";
import type { Field, Route, TargetOff } from "../model";
import { valueAt } from "./edit";
import { fieldBounds, measurementHelp, rounded, si, ui } from "./fields";
import type { Group, Values } from "./fields";
import { beside } from "./pointer";
import type { Anchor } from "./pointer";

/** The point open in the form. Adding one offers every chart; editing one, only its own. */
export type Selection = { distance: number; values: Values; anchor?: Anchor } & (
  { original: null; group?: never } | { original: number; group: Group }
);

const offOptions: [TargetOff | null, string, string][] = [
  ["before", "No target before this point", "M1 6h7"],
  [null, "Normal: the value holds until the next point", ""],
  ["after", "No target after this point", "M16 6h7"],
];

/** Three-way switch: no target before the point, the normal step, or no target after it. */
function TargetOffSwitch({ label, value, disabled, change }: {
  label: string; value: TargetOff | null; disabled: boolean; change: (value: TargetOff | null) => void;
}) {
  return <div className="target-off">
    <span>{label}</span>
    <div role="radiogroup" aria-label={label} className="target-off-options">{offOptions.map(([option, text, gap]) =>
      <button key={String(option)} type="button" role="radio" aria-checked={value === option} aria-label={text} title={text}
        disabled={disabled} onClick={() => change(option)}>
        <svg viewBox="0 0 24 12" aria-hidden="true">
          <path d={["M1 6h7", "M16 6h7"].filter(part => part !== gap).join("")} />
          {gap && <path d={gap} strokeDasharray="1.5 2" opacity={0.55} />}
          <circle cx="12" cy="6" r="2.6" />
        </svg>
      </button>)}</div>
  </div>;
}

export function PointForm({ route, selection, select, groups, error, form, close, save, remove }: {
  route: Route; selection: Selection; select: (selection: Selection) => void; groups: Group[]; error: string;
  form: RefObject<HTMLFormElement | null>; close: () => void; save: (event: FormEvent) => void; remove: () => void;
}) {
  const { original, distance, values, anchor } = selection;
  const adding = original === null;
  const measurements = groups.flatMap(group => group.fields.map((field, i) => ({ field, name: group.names?.[i] ?? group.title, unit: group.unit })));
  const targets = measurements.flatMap(({ field, name }) => isSpeedField(field) ? [{ field, name, off: offField(field) }] : []);
  const set = (next: Values) => select({ ...selection, values: { ...values, ...next } });

  function input({ field, name, unit }: { field: Field; name: string; unit: string }) {
    if (field === "curvature_per_m") {
      const curvature = values[field] ?? valueAt(route, field, distance);
      return <Numeric key={field} label="Corner radius (m)" help={measurementHelp[field]} value={curvature ? rounded(1 / curvature) : 0} min={0}
        change={radius => { if (radius !== null) set({ [field]: radius === 0 ? 0 : 1 / Math.max(1, radius) }); }} />;
    }
    // A speed target may be blank. Any other measurement always has a value on the road.
    const optional = isSpeedField(field);
    const value = values[field] ?? (optional ? null : valueAt(route, field, distance));
    return <Numeric key={field} dismiss={optional} label={`${name} (${unit})`} help={measurementHelp[field]}
      value={value === null ? null : rounded(ui(field, value))} min={ui(field, fieldBounds[field][0])} max={ui(field, fieldBounds[field][1])}
      change={next => { if (next !== null || optional) set({ [field]: next === null ? null : si(field, next) }); }} />;
  }

  return <form ref={form} tabIndex={-1} aria-labelledby="point-editor-title" className={`point-editor panel${adding ? " add-point" : ""}`}
    onSubmit={save} style={anchor && beside(anchor, "--point-top", adding ? 408 : 300, adding ? 470 : 360)}>
    <div className="heading"><h3 id="point-editor-title">{adding ? "Add point" : "Edit point"}</h3>
      <IconButton icon={X} label="Close point editor" onClick={close} /></div>
    <Numeric label="Distance (m)" help="Distance along the road where the measurement applies. The solver keeps this distance exactly."
      value={distance} min={0} max={route.length_m} disabled={original === 0 || original === route.length_m}
      change={next => { if (next !== null) select({ ...selection, distance: next }); }} />
    {adding && <small>Change the measurements you want to set at this distance.</small>}
    <div className={adding ? "form-grid" : "point-measurements"}>{measurements.map(input)}</div>
    {targets.length > 0 && <details className="point-advanced" open={targets.some(({ off }) => !!values[off])}>
      <summary>Advanced</summary>
      <small>Switch a target off before or after this point, for example to cap the speed only on one stretch.</small>
      {targets.map(({ field, name, off }) => <TargetOffSwitch key={field} label={`${name} target`}
        value={values[off] ?? null} disabled={values[field] == null} change={next => set({ [off]: next })} />)}
    </details>}
    {error && <p role="alert" className="error">{error}</p>}
    <div className="actions">
      {!adding && <button type="button" className="danger" onClick={remove}>Delete</button>}
      <button className="primary" type="submit">Apply point</button>
    </div>
  </form>;
}
