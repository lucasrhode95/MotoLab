import { useEffect, useId, useRef, useState } from "react";
import type { ReactNode } from "react";
import type { RoadCondition } from "./model";

export function Balloon({ label, trigger, className, children, dismissOnAction = false }: {
  label: string; trigger: ReactNode; className?: string; children: ReactNode; dismissOnAction?: boolean;
}) {
  const id = useId();
  const anchor = useRef<HTMLButtonElement>(null);
  const panel = useRef<HTMLDivElement>(null);
  const [expanded, setExpanded] = useState(false);
  function position() {
    if (!anchor.current || !panel.current) return;
    const box = anchor.current.getBoundingClientRect();
    const balloon = panel.current;
    const left = Math.max(8, Math.min(box.left, innerWidth - balloon.offsetWidth - 8));
    const below = box.bottom + 8;
    const top = below + balloon.offsetHeight <= innerHeight - 8 ? below : Math.max(8, box.top - 8 - balloon.offsetHeight);
    balloon.style.left = `${left}px`;
    balloon.style.top = `${top}px`;
  }
  useEffect(() => {
    if (!expanded) return;
    window.addEventListener("resize", position);
    window.addEventListener("scroll", position, true);
    return () => {
      window.removeEventListener("resize", position);
      window.removeEventListener("scroll", position, true);
    };
  }, [expanded]);
  return <>
    <button ref={anchor} type="button" className={className} aria-label={label}
      aria-controls={id} aria-expanded={expanded} popoverTarget={id}>{trigger}</button>
    <div ref={panel} id={id} className={`balloon${dismissOnAction ? " balloon-menu" : ""}`} popover="auto" onToggle={event => {
      const open = event.currentTarget.matches(":popover-open");
      setExpanded(open);
      if (open) position();
    }} onClick={event => {
      if (dismissOnAction && (event.target as HTMLElement).closest("button")) panel.current?.hidePopover();
    }}>{children}</div>
  </>;
}

export function Info({ label, help }: { label: string; help: ReactNode }) {
  return <Balloon label={`About ${label}`} trigger="i" className="field-info">{help}</Balloon>;
}

export function Field({ label, help, children, check = false }: {
  label: string; help?: string; children: ReactNode; check?: boolean;
}) {
  return <div className={help ? "field has-help" : "field"}>
    <label className={check ? "check" : undefined}>
      {check && children}<span className="field-title">{label}</span>{!check && children}
    </label>
    {help && <Info label={label} help={help} />}
  </div>;
}

export function Numeric({ value, change, label, help, min, max, step = "any", disabled = false, dismiss }: {
  value: number | null; change: (value: number | null) => void; label: string;
  help?: string; min?: number; max?: number; step?: string | number; disabled?: boolean; dismiss?: boolean;
}) {
  const [text, setText] = useState(value === null ? "" : String(value));
  useEffect(() => setText(value === null ? "" : String(value)), [value]);
  return <Field label={label} help={help}>
    <input type="number" min={min} max={max} step={step} disabled={disabled} placeholder={dismiss ? "Optional" : undefined}
      value={text} onChange={event => {
        const input = event.currentTarget;
        setText(input.value);
        if (!input.value && dismiss) change(null);
        else if (input.value && input.validity.valid && Number.isFinite(input.valueAsNumber)) change(input.valueAsNumber);
      }} onBlur={() => setText(value === null ? "" : String(value))} />
  </Field>;
}

export function Check({ label, help, checked, change, disabled }: {
  label: string; help?: string; checked: boolean; change: (value: boolean) => void; disabled?: boolean;
}) {
  return <Field label={label} help={help} check><input type="checkbox" checked={checked} disabled={disabled}
    onChange={event => change(event.target.checked)} /></Field>;
}

export function RoadConditionInput({ value, change, forecast, disabled }: {
  value: RoadCondition; change: (condition: RoadCondition) => void; forecast: boolean; disabled?: boolean;
}) {
  return <Field label="Road condition" help={forecast ? "The forecast estimates wet stretches from rain. Dry or Wet applies to the whole route." : "No rain forecast is available. Choose Dry or Wet for the whole route."}>
    <select value={value} disabled={disabled} onChange={e => change(e.target.value as RoadCondition)}>
      <option value="forecast" disabled={!forecast}>From forecast</option><option value="dry">Dry</option><option value="wet">Wet</option>
    </select>
  </Field>;
}
