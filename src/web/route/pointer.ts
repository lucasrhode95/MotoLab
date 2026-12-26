import type { CSSProperties, PointerEvent } from "react";

/** Where on screen an editor was opened from. */
export type Anchor = { x: number; y: number };

/** Place an editor beside its anchor, kept on screen. The narrow layout ignores the variable and docks it. */
export const beside = (anchor: Anchor, top: "--point-top" | "--event-top", width: number, height: number) => ({
  left: Math.max(8, Math.min(anchor.x + 12, window.innerWidth - width)),
  [top]: `${Math.max(8, Math.min(anchor.y + 10, window.innerHeight - height))}px`,
}) as CSSProperties;

/** A press this short counts as a click, not a drag. */
export const DRAG_PX = 4;

type Handler = (event: globalThis.PointerEvent) => void;

/** Follow a press on a chart until it is released or lost. */
export function followPointer(event: PointerEvent<HTMLElement>, { move, up, cancel }: { move: Handler; up: Handler; cancel: () => void }) {
  const target = event.currentTarget;
  target.setPointerCapture(event.pointerId);
  const listeners = new AbortController();
  const end = (then: Handler): Handler => current => { listeners.abort(); then(current); };
  const options = { signal: listeners.signal };
  target.addEventListener("pointermove", move, options);
  target.addEventListener("pointerup", end(up), options);
  target.addEventListener("pointercancel", end(cancel), options);
  target.addEventListener("lostpointercapture", end(cancel), options);
}
