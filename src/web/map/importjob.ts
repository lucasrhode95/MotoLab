import { useEffect, useRef, useState } from "react";
import { api } from "../model";
import type { ImportJob } from "../model";
import { importSteps } from "./checklist";

type Position = { latitude: number; longitude: number };
type ImportRequest = {
  start: Position; end: Position; stops: (Position & { wait_s: number })[];
  /** Null leaves the weather out. */
  departure: string | null; min_speed_fraction: number; usual_speed_fraction: number;
};

/** Builds a route on the server and follows its progress. */
export function useImportJob() {
  // The id is empty until the server answers.
  const [job, setJob] = useState<ImportJob & { id: string }>();
  const [error, setError] = useState("");
  const request = useRef<AbortController | null>(null);
  const running = job?.status === "running";

  useEffect(() => () => request.current?.abort(), []);

  useEffect(() => {
    if (!running || !job.id) return;
    const controller = new AbortController();
    let timer = 0;
    const poll = async () => {
      try {
        const reply = await api<ImportJob>(`/routes/imports/${job.id}`, "GET", undefined, controller.signal);
        if (controller.signal.aborted) return;
        setJob({ ...reply, id: job.id });
        if (reply.status === "running") timer = window.setTimeout(poll, 500);
        if (reply.status === "failed") setError(reply.error ?? "The route could not be imported.");
      } catch (problem) {
        if (!controller.signal.aborted) setError((problem as Error).message);
      }
    };
    timer = window.setTimeout(poll, 500);
    return () => { controller.abort(); window.clearTimeout(timer); };
  }, [job?.id, running]);

  async function start(body: ImportRequest) {
    const controller = new AbortController();
    request.current = controller;
    setError("");
    setJob({
      id: "", status: "running", result: null, error: null,
      steps: importSteps.map(({ key }) => ({
        key, state: key === "weather" && !body.departure ? "skipped" : "pending", done: null, total: null, note: null,
      })),
    });
    try {
      const { id } = await api<{ id: string }>("/routes/imports", "POST", body, controller.signal);
      if (!controller.signal.aborted) setJob(previous => previous && { ...previous, id });
    } catch (problem) {
      if (!controller.signal.aborted) { setError((problem as Error).message); setJob(undefined); }
    }
  }
  return { job, error, running, start, clear: () => setJob(undefined) };
}
