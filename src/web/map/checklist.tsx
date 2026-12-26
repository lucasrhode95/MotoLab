import { Check, Circle, Minus, X } from "lucide-react";
import { bounds } from "../model";
import type { ImportJob, ImportStepKey, ImportStepState } from "../model";

export const importSteps: { key: ImportStepKey; label: string }[] = [
  { key: "route", label: "Road route" },
  { key: "map", label: "Traffic lights and stop signs" },
  { key: "elevation", label: "Elevation" },
  { key: "weather", label: "Weather forecast" },
  { key: "assemble", label: "Building the route" },
];

const stepIcons = { pending: Circle, done: Check, failed: X, skipped: Minus } as const;

function StepIcon({ state }: { state: ImportStepState }) {
  if (state === "running") return <span className="spinner step-icon" aria-hidden="true" />;
  const Icon = stepIcons[state];
  return <Icon className="step-icon" aria-hidden="true" />;
}

/** The five import steps, in the order the importer runs them. */
export function ImportChecklist({ job }: { job: ImportJob }) {
  return <ol className="import-steps" aria-label="Import progress">
    {job.steps.map(step => {
      const label = importSteps.find(item => item.key === step.key)?.label ?? step.key;
      const counted = step.total !== null && step.total > 1;
      const done = step.done ?? 0;
      const percent = counted ? Math.round(100 * bounds(done / step.total!, 0, 1)) : 0;
      return <li key={step.key} className={`import-step ${step.state}`}>
        <StepIcon state={step.state} />
        <div>
          <span className="import-step-label">{label}{counted ? ` ${done}/${step.total}` : ""}</span>
          {counted && <div className="progress-track" role="progressbar" aria-label={`${label} progress`}
            aria-valuemin={0} aria-valuemax={step.total!} aria-valuenow={done}>
            <div className="progress-fill" style={{ width: `${percent}%` }} />
          </div>}
          {step.note && <small>{step.note}</small>}
        </div>
      </li>;
    })}
  </ol>;
}
