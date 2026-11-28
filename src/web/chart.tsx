import type { PointerEvent, ReactNode } from "react";
import { Info } from "./inputs";
import { bounds, number } from "./model";

export type Series = {
  key: string;
  label: string;
  color: string;
  dash?: boolean;
  step?: boolean;
  values: [number, number][];
};
export const chartColors = ["#40d4b5", "#7ea6ff", "#fbb36a", "#bb9cff"];
export function chartRange(series: Series[], padding: number): [number, number] {
  let low = Infinity;
  let high = -Infinity;
  for (const line of series) for (const [, value] of line.values) {
    low = Math.min(low, value);
    high = Math.max(high, value);
  }
  if (!Number.isFinite(low)) return [0, 1];
  const margin = Math.max(padding, (high - low) * 0.12);
  return [low - margin, high + margin];
}

export function fraction(event: PointerEvent, element = event.currentTarget) {
  const box = element.getBoundingClientRect();
  return bounds((event.clientX - box.left) / box.width, 0, 1);
}

function valueAt(series: Series, position: number) {
  const values = series.values;
  if (!values.length || position < values[0][0] || position > values.at(-1)![0]) return undefined;
  let low = 0;
  let high = values.length;
  while (low < high) {
    const middle = Math.floor((low + high) / 2);
    if (values[middle][0] <= position) low = middle + 1;
    else high = middle;
  }
  const [start, value] = values[low - 1];
  if (series.step || low === values.length) return value;
  const [end, next] = values[low];
  return value + (next - value) * (position - start) / (end - start);
}

export function Chart({ title, unit, help, series, range, ticks, length, cursor, move, clear, pointerDown, actions, children }: {
  title: string; unit: string; series: Series[]; range: [number, number]; length: number; cursor: number | null;
  help?: string;
  move: (fraction: number) => void; clear: () => void;
  pointerDown?: (event: PointerEvent<HTMLDivElement>) => void; actions?: ReactNode; children?: ReactNode; ticks?: number[];
}) {
  const [low, high] = range;
  const svgY = (value: number) => 100 * (high - value) / (high - low);
  const labels = ticks ?? [high, (high + low) / 2, low];
  const readouts = cursor === null ? [] : series.flatMap(line => {
    const value = valueAt(line, cursor);
    return value === undefined ? [] : [{ ...line, value }];
  });
  return <section className="chart">
    <div className="chart-head">
      <div className="chart-title">
        <h3>{title} <span>{unit}</span></h3>
        {help && <Info label={title} help={help} />}
      </div>
      {series.length > 1 && <div className="legend">{series.map(s => <span key={s.key}><i style={{ color: s.color, borderTopStyle: s.dash ? "dashed" : "solid" }} />{s.label}</span>)}</div>}
      {actions}
    </div>
    <div className="chart-row">
      <div className="ticks" aria-hidden="true">{labels.map(value => <span key={value} style={{ top: `${svgY(value)}%` }}>{number(value, 1)}</span>)}</div>
      <div className={`plot ${pointerDown ? "editable" : ""}`} aria-label={`${title} chart`}
        onPointerDown={pointerDown} onPointerMove={event => move(fraction(event) * length)} onPointerLeave={clear}>
        <svg viewBox="0 0 1000 100" preserveAspectRatio="none" aria-hidden="true">
          {[0, 250, 500, 750, 1000].map(x => <line key={x} className="gridline" x1={x} x2={x} y1="0" y2="100" />)}
          {labels.map(value => <line key={value} className="gridline" x1="0" x2="1000" y1={svgY(value)} y2={svgY(value)} />)}
          {series.map(line => {
            let prior = 0;
            const path = line.values.map(([position, value], index) => {
              const x = 1000 * position / length;
              const y = svgY(value);
              const command = index === 0 ? `M ${x} ${y}` : line.step ? `L ${x} ${prior} L ${x} ${y}` : `L ${x} ${y}`;
              prior = y;
              return command;
            }).join(" ");
            return <path key={line.key} d={path} className="series" stroke={line.color} strokeDasharray={line.dash ? "5 4" : undefined} />;
          })}
        </svg>
        {cursor !== null && <>
          <div className="crosshair" style={{ left: `${100 * cursor / length}%` }} />
          {readouts.length > 0 && <div className={`chart-readout ${cursor / length > 0.5 ? "look-left" : ""}`}
            style={{ left: `${100 * cursor / length}%` }} aria-hidden="true">
            {readouts.map(line => <div key={line.key}>
              <span className="readout-dot" style={{ background: line.color }} />
              <span>{line.label}</span><strong>{number(line.value, 2)}{unit ? ` ${unit}` : ""}</strong>
            </div>)}
          </div>}
        </>}
        {children}
      </div>
    </div>
  </section>;
}

export function Axis({ length, cursor, duration = false }: { length: number; cursor: number | null; duration?: boolean }) {
  const format = (point: number) => duration ? `${number(point)} s` : `${number(point / 1000, 3)} km`;
  return <div className="axis"><span>0 {duration ? "s" : "km"}</span>
    <span>{cursor === null ? format(length / 2) : format(cursor)}</span><span>{format(length)}</span></div>;
}
