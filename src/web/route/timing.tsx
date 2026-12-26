import { useRef, useState } from "react";
import type { KeyboardEvent as ReactKeyboardEvent, PointerEvent } from "react";
import { bounds } from "../model";

/** The three-colour timing bar: drag green and amber, red takes the rest. */
export function LightTiming({ cycle, share, amber, change }: {
  cycle: number; share: number; amber: number;
  change: (next: { share?: number; amber?: number }) => void;
}) {
  const bar = useRef<HTMLDivElement>(null);
  const [dragging, setDragging] = useState<"green" | "amber" | null>(null);
  const green = share * cycle;
  const red = Math.max(0, cycle - green - amber);
  const widestGreen = Math.max(5, Math.floor(cycle - amber - 5));
  const widestAmber = Math.max(3, Math.min(6, cycle - green - 5));
  const setGreen = (seconds: number) =>
    change({ share: bounds(Math.round(seconds), 5, widestGreen) / cycle });
  const setAmber = (seconds: number) =>
    change({ amber: bounds(Math.round(seconds * 2) / 2, 3, widestAmber) });
  const secondsAt = (clientX: number) => {
    const plot = bar.current!.getBoundingClientRect();
    return bounds((clientX - plot.left) / plot.width, 0, 1) * cycle;
  };
  const width = (seconds: number) => (100 * seconds) / cycle + "%";
  const label = (seconds: number) => (seconds / cycle >= 0.12 ? `${Math.round(seconds)} s` : "");
  const handle = (which: "green" | "amber") => ({
    role: "slider" as const,
    tabIndex: 0,
    className: "light-handle",
    "aria-label": which === "green" ? "Green end" : "Amber end",
    "aria-valuemin": which === "green" ? 5 : 3,
    "aria-valuemax": which === "green" ? widestGreen : widestAmber,
    "aria-valuenow": Math.round((which === "green" ? green : amber) * 10) / 10,
    "aria-valuetext": `${(which === "green" ? green : amber).toFixed(which === "green" ? 0 : 1)} s`,
    style: { left: width(which === "green" ? green : green + amber) },
    onPointerDown: (pointer: PointerEvent<HTMLDivElement>) => {
      if (pointer.button !== 0) return;
      pointer.preventDefault();
      pointer.currentTarget.setPointerCapture(pointer.pointerId);
      setDragging(which);
    },
    onPointerMove: (pointer: PointerEvent<HTMLDivElement>) => {
      if (dragging !== which || !pointer.currentTarget.hasPointerCapture(pointer.pointerId)) return;
      const seconds = secondsAt(pointer.clientX);
      if (which === "green") setGreen(seconds); else setAmber(seconds);
    },
    onPointerUp: () => setDragging(null),
    onPointerCancel: () => setDragging(null),
    onKeyDown: (key: ReactKeyboardEvent<HTMLDivElement>) => {
      if (key.key !== "ArrowLeft" && key.key !== "ArrowRight") return;
      key.preventDefault();
      const step = key.key === "ArrowRight" ? 1 : -1;
      if (which === "green") setGreen(green + step); else setAmber(amber + step / 2);
    },
  });
  return <>
    <div className="light-bar" ref={bar}>
      <div className="light-segment green" style={{ width: width(green) }}>{label(green)}</div>
      <div className="light-segment amber" style={{ width: width(amber) }}>{label(amber)}</div>
      <div className="light-segment red" style={{ width: width(red) }}>{label(red)}</div>
      <div {...handle("green")} />
      <div {...handle("amber")} />
    </div>
    <div className="light-readout">
      <small>Green {Math.round(green)} s · Amber {Math.round(amber * 10) / 10} s · Red {Math.round(red)} s</small>
    </div>
  </>;
}
