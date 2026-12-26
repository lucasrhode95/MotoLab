import { GripVertical, Trash2 } from "lucide-react";
import { useState } from "react";
import { AddressSearch } from "../addresssearch";
import type { Endpoint } from "../addresssearch";
import { IconButton, Numeric } from "../inputs";
import { PointBadge, pointKind } from "../routemap";
import type { PointRef, Spot } from "../routemap";
import type { Row } from "./points";

/** The start, the stops and the destination, with handles to reorder them. */
export function PointList({ rows, near, disabled, pick, wait, remove, reorder, focus }: {
  rows: Row[]; near: Spot | null; disabled: boolean;
  pick: (at: number, point: Endpoint) => void; wait: (at: number, seconds: number) => void; remove: (at: number) => void;
  /** Move the row at `from` to the place `to`. */
  reorder: (from: number, to: number) => void;
  /** The point whose fields have the focus. */
  focus: (point: PointRef | null) => void;
}) {
  // The row being dragged, and the gap it would drop into.
  const [dragFrom, setDragFrom] = useState<number | null>(null);
  const [dropAt, setDropAt] = useState<number | null>(null);
  const last = rows.length - 1;

  return <div className="point-list" onDragLeave={event => {
    if (!event.currentTarget.contains(event.relatedTarget as Node | null)) setDropAt(null);
  }}>{rows.map((row, at) => {
    const ref: PointRef = at === 0 ? "start" : at === last ? "end" : at - 1;
    const stop = typeof ref === "number";
    const label = stop ? `Stop ${at}` : ref === "start" ? "Start" : "Destination";
    const search = <AddressSearch label={label} icon={stop ? <PointBadge kind={pointKind(row.wait)} number={at} /> : <PointBadge kind={ref} />}
      selected={row.point} near={near} disabled={disabled} pick={point => pick(at, point)} />;
    return <div key={at} className={["point-row", dragFrom === at && "dragging", dropAt === at && "drop-before", dropAt === rows.length && at === last && "drop-after"].filter(Boolean).join(" ")}
      onFocus={() => focus(ref)}
      onBlur={event => { if (!event.currentTarget.contains(event.relatedTarget)) focus(null); }}
      onDragOver={event => {
        if (dragFrom === null) return;
        event.preventDefault();
        event.dataTransfer.dropEffect = "move";
        const box = event.currentTarget.getBoundingClientRect();
        setDropAt(event.clientY < box.top + box.height / 2 ? at : at + 1);
      }}
      onDrop={event => {
        event.preventDefault();
        if (dragFrom !== null && dropAt !== null) reorder(dragFrom, dropAt > dragFrom ? dropAt - 1 : dropAt);
        setDragFrom(null); setDropAt(null);
      }}>
      <button type="button" className="drag-handle" draggable={!disabled} disabled={disabled}
        aria-label={`Move ${label}: drag, or press the up and down arrow keys`} title="Drag to reorder"
        onDragStart={event => {
          event.dataTransfer.effectAllowed = "move";
          event.dataTransfer.setData("text/plain", label);
          event.dataTransfer.setDragImage(event.currentTarget.parentElement!, 16, 16);
          setDragFrom(at);
        }}
        onDragEnd={() => { setDragFrom(null); setDropAt(null); }}
        onKeyDown={event => {
          if (event.key !== "ArrowUp" && event.key !== "ArrowDown") return;
          event.preventDefault();
          const to = event.key === "ArrowUp" ? at - 1 : at + 1;
          if (to < 0 || to > last) return;
          reorder(at, to);
          // Keep the keyboard on the row that moved.
          const list = event.currentTarget.closest(".point-list");
          requestAnimationFrame(() => list?.querySelectorAll<HTMLButtonElement>(".drag-handle")[to]?.focus());
        }}><GripVertical aria-hidden="true" /></button>
      {stop ? <div className="stop-row">
        {search}
        <Numeric label="Wait (s)" min={0} max={3600} step={1} value={row.wait} disabled={disabled}
          help="How long the trip halts here before it drives on. 0 passes through without stopping: use it to steer the road a different way."
          change={value => { if (value !== null) wait(at, value); }} />
        <IconButton icon={Trash2} label={`Remove stop ${at}`} disabled={disabled} onClick={() => remove(at)} />
      </div> : search}
    </div>;
  })}</div>;
}
