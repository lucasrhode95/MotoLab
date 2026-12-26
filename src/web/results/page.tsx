import { useState } from "react";
import { isPending, objectiveLabel, runPath } from "../model";
import type { Project, Result, Run, Settings } from "../model";
import { RunProgressBar } from "./progress";
import { TripView } from "./trip";

export function Results({ project, run, result, error, defaults, edit }: {
  project: Project; run?: Run; result?: Result;
  /** Why the run can't be opened, or empty. */
  error: string; defaults: Settings; edit: () => void;
}) {
  // Until the user picks an axis, a trip with traffic lights shows time and any other shows distance.
  const [byTime, setByTime] = useState<boolean>();
  if (!run) return <div className="workspace empty-state"><div className="panel">
    <h2>No simulation results yet</h2><p>Set up a fixed route and run a simulation to see a driving plan here.</p>
    <button className="primary" onClick={edit}>Open route settings</button>
  </div></div>;
  if (error) return <div className="workspace empty-state"><div className="panel" role="alert"><h2>Run {run.number} did not open</h2><p>{error}</p></div></div>;
  const href = `/api${runPath(project.id, run.id)}`;
  if (isPending(run.status)) return <div className="workspace empty-state"><div className="panel" role="status">
    <h2><span className="spinner" />{run.status === "queued" ? "Simulation queued" : "Computing driving plan"}</h2>
    <p>Run {run.number} · {objectiveLabel[run.objective]}</p>
    {run.status === "queued" ? <p>Waiting in the queue</p> : <RunProgressBar progress={run.progress} />}
    <a href={`${href}/route`}>Export as JSON</a>
  </div></div>;
  if (run.status !== "completed") return <div className="workspace empty-state"><div className="panel">
    <h2>{run.status === "infeasible" ? "No feasible driving plan" : run.status === "interrupted" ? "Simulation interrupted" : "Simulation failed"}</h2>
    <p>{run.message}</p>
    <div className="actions"><a href={`${href}/route`}>Export as JSON</a>{result && <a href={`${href}/result`} download="motor-lab-result.json">Download result</a>}</div>
  </div></div>;
  if (!result?.feasible) return <div className="workspace empty-state"><div className="panel" role="status"><h2>Loading saved result</h2></div></div>;
  return <TripView key={run.id} path={runPath(project.id, run.id)} run={run} trip={result} defaults={defaults}
    byTime={byTime ?? Boolean(result.signal_spread)} setByTime={setByTime} />;
}
