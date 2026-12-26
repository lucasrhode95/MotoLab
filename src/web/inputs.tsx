import { Info as InfoIcon, X } from "lucide-react";
import type { LucideIcon } from "lucide-react";
import { useEffect, useId, useRef, useState } from "react";
import type { ReactNode } from "react";

/** A button that shows only an icon. Its label is the tooltip too. */
export function IconButton({ icon: Icon, label, className = "", disabled, onClick }: {
  icon: LucideIcon; label: string; className?: string; disabled?: boolean; onClick: () => void;
}) {
  return <button type="button" className={`icon-button ${className}`} aria-label={label} title={label} disabled={disabled}
    onClick={onClick}><Icon aria-hidden="true" /></button>;
}

/**
 * A dropdown with a search box on top, used by every searchable picker.
 * It closes on Escape, on a click outside it, and when an option calls `close`.
 */
export function SearchPicker({ className, summary, summaryLabel, searchLabel, placeholder, onOpen, children }: {
  className: string; summary: ReactNode; summaryLabel?: string; searchLabel: string; placeholder: string;
  onOpen?: () => void;
  /** The menu below the search box, given the current query and a function that closes the picker. */
  children: (query: string, close: () => void) => ReactNode;
}) {
  const details = useRef<HTMLDetailsElement>(null);
  const [open, setOpen] = useState(false);
  const [query, setQuery] = useState("");
  const close = () => { details.current?.removeAttribute("open"); setQuery(""); };
  useEffect(() => {
    if (!open) return;
    const outside = (event: PointerEvent) => {
      if (!details.current?.contains(event.target as Node)) close();
    };
    document.addEventListener("pointerdown", outside);
    return () => document.removeEventListener("pointerdown", outside);
  }, [open]);
  return <details className={`search-picker ${className}`} ref={details} onToggle={event => {
    const opened = event.currentTarget.open;
    setOpen(opened);
    if (!opened) { setQuery(""); return; }
    event.currentTarget.querySelector("input")?.focus();
    onOpen?.();
  }} onKeyDown={event => { if (event.key === "Escape") close(); }}>
    <summary aria-label={summaryLabel}>{summary}</summary>
    <div className="picker-menu panel">
      <label>{searchLabel}<input type="search" value={query} onChange={e => setQuery(e.target.value)} placeholder={placeholder} /></label>
      {children(query, close)}
    </div>
  </details>;
}

/**
 * A yellow warning the user can close. Closing hides it until the page shows
 * it again, for example after a new import.
 */
export function Notice({ title, children, action }: { title: string; children?: ReactNode; action?: ReactNode }) {
  const [closed, setClosed] = useState(false);
  if (closed) return null;
  return <div className="notice" role="status">
    <div className="notice-body">
      <strong>{title}</strong>
      {children}
      {action && <div className="notice-action">{action}</div>}
    </div>
    <IconButton icon={X} label={`Close: ${title}`} onClick={() => setClosed(true)} />
  </div>;
}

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
  return <Balloon label={`About ${label}`} trigger={<InfoIcon aria-hidden="true" />} className="field-info">{help}</Balloon>;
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

type NumberInputProps = {
  value: number | null; change: (value: number | null) => void;
  min?: number; max?: number; step?: string | number; disabled?: boolean; dismiss?: boolean;
};

/** A number box that keeps what is being typed until it is a valid number. */
export function NumberInput({ value, change, min, max, step = "any", disabled = false, dismiss, label }: NumberInputProps & { label?: string }) {
  const [text, setText] = useState(value === null ? "" : String(value));
  useEffect(() => setText(value === null ? "" : String(value)), [value]);
  return <input type="number" aria-label={label} min={min} max={max} step={step} disabled={disabled} placeholder={dismiss ? "Optional" : undefined}
    value={text} onChange={event => {
      const input = event.currentTarget;
      setText(input.value);
      if (!input.value && dismiss) change(null);
      else if (input.value && input.validity.valid && Number.isFinite(input.valueAsNumber)) change(input.valueAsNumber);
    }} onBlur={() => setText(value === null ? "" : String(value))} />;
}

export function Numeric({ label, help, ...input }: NumberInputProps & { label: string; help?: string }) {
  return <Field label={label} help={help}><NumberInput {...input} /></Field>;
}

export function Check({ label, help, checked, change, disabled }: {
  label: string; help?: string; checked: boolean; change: (value: boolean) => void; disabled?: boolean;
}) {
  return <Field label={label} help={help} check><input type="checkbox" checked={checked} disabled={disabled}
    onChange={event => change(event.target.checked)} /></Field>;
}

