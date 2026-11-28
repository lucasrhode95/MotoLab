import { useEffect, useId, useState } from "react";
import type { ReactNode } from "react";

export function Info({ label, help }: { label: string; help: string }) {
  const helpId = useId();
  const [expanded, expand] = useState(false);
  return <div className="parameter-info">
    <button type="button" className="field-info" aria-label={`About ${label}`}
      aria-controls={helpId} aria-expanded={expanded} onClick={() => expand(!expanded)}>i</button>
    <p className="field-help" id={helpId} hidden={!expanded}>{help}</p>
  </div>;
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
