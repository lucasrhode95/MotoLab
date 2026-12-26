import { bounds } from "../model";
import type { RunProgress } from "../model";

const stageLabels: Record<string, string> = {
  stretches: "Planning the route in stretches",
  graph: "Building route graph",
  glides: "Precomputing glides",
  path: "Finding the best path",
  finer: "Trying finer speeds",
  pricing: "Fitting time and fuel limits",
  policy: "Planning for traffic lights",
  draws: "Sampling trips",
};

/** What the solver is doing right now, and how far it has got. */
export function RunProgressBar({ progress }: { progress?: RunProgress | null }) {
  if (!progress) return null;
  const label = stageLabels[progress.stage] ?? progress.stage;
  const { done, total } = progress;
  if (total <= 1) return <div className="run-progress">
    <p><strong>{label}</strong></p>
    <div className="progress-track indeterminate" role="progressbar" aria-label={label} />
  </div>;
  const percent = Math.round(100 * bounds(done / total, 0, 1));
  return <div className="run-progress">
    <p><strong>{label} · {percent}%</strong></p>
    <div className="progress-track" role="progressbar" aria-label={label}
      aria-valuemin={0} aria-valuemax={total} aria-valuenow={done}>
      <div className="progress-fill" style={{ width: `${percent}%` }} />
    </div>
  </div>;
}
