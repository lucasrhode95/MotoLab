import { Plus, X } from "lucide-react";
import { IconButton, Info, NumberInput, Numeric } from "../inputs";
import type { Starters, Vehicle } from "../model";
import { parameterHelp } from "./help";

/** What every part of the vehicle form gets. */
export type PartProps<Area extends keyof Vehicle> = {
  vehicle: Vehicle; readOnly: boolean; starters: Starters; patch: (values: Partial<Vehicle[Area]>) => void;
};

/** Eight digits hide the noise of a conversion, such as 28.999999999999996. */
export const rounded = (value: number) => Number(value.toPrecision(8));

type Options = { scale?: number; optional?: boolean };
type Row<Key> = readonly [key: Key, label: string, min: number, max: number, options?: Options];

/** Number fields for some figures of a part. `scale` shows a share as a percentage. */
export function Numbers<Key extends keyof typeof parameterHelp>({ rows, values, readOnly, change }: {
  rows: readonly Row<Key>[]; values: { [key in Key]: number | null }; readOnly: boolean;
  change: (values: { [key in Key]?: number }) => void;
}) {
  return <>{rows.map(([key, label, min, max, { scale = 1, optional } = {}]) => {
    const value = values[key];
    return <Numeric key={key} label={label} help={parameterHelp[key]} min={min} max={max} dismiss={optional} disabled={readOnly}
      value={value === null ? null : rounded(value * scale)}
      change={next => { if (next !== null || optional) change({ [key]: next === null ? null : next / scale } as { [key in Key]?: number }); }} />;
  })}</>;
}

/** An editable table of numbers, such as a shift map. */
export function NumberTable<Key extends string>({ title, help, columns, rows, readOnly, change }: {
  title: string; help: string; columns: readonly (readonly [key: Key, label: string])[];
  rows: Record<Key, number>[]; readOnly: boolean; change: (rows: Record<Key, number>[]) => void;
}) {
  return <div className="number-table">
    <div className="number-table-title"><strong>{title}</strong><Info label={title} help={help} /></div>
    <table>
      <thead><tr>{columns.map(([key, label]) => <th key={key}>{label}</th>)}{!readOnly && <th />}</tr></thead>
      <tbody>{rows.map((row, index) => <tr key={index}>
        {columns.map(([key, label]) => <td key={key}><NumberInput label={`${label}, row ${index + 1}`} value={row[key]} min={0} disabled={readOnly}
          change={value => { if (value !== null) change(rows.with(index, { ...row, [key]: value })); }} /></td>)}
        {!readOnly && <td><IconButton icon={X} label={`Remove row ${index + 1}`} disabled={rows.length <= 2}
          onClick={() => change(rows.toSpliced(index, 1))} /></td>}
      </tr>)}</tbody>
    </table>
    {!readOnly && <button type="button" onClick={() => change([...rows, { ...rows[rows.length - 1] }])}><Plus aria-hidden="true" />Add row</button>}
  </div>;
}
