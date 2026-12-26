import { useEffect, useRef, useState } from "react";
import { api } from "../model";
import type { Draft } from "../model";

const autosaveDelay = 500;

/**
 * Saves the draft shortly after each edit. `pending` is the unsaved draft, if any.
 * Returns why the server refused it, and a promise that settles once earlier saves are done.
 */
export function useAutosave(project: string, pending: Draft | undefined, paused: boolean, saved: (draft: Draft) => void) {
  const [rejected, setRejected] = useState<{ draft: Draft; message: string }>();
  const saving = useRef(Promise.resolve());
  const issue = pending && rejected?.draft === pending ? rejected.message : "";
  const save = (draft: Draft) => api<Draft>(`${project}/draft`, "PUT", draft);

  useEffect(() => {
    if (!pending || paused || issue) return;
    const timer = window.setTimeout(() => {
      saving.current = saving.current.then(() => save(pending)).then(() => saved(pending),
        problem => setRejected({ draft: pending, message: (problem as Error).message }));
    }, autosaveDelay);
    return () => window.clearTimeout(timer);
  }, [project, pending, paused, issue]);

  // Leaving within the delay still saves the last edit.
  const lastEdit = useRef<Draft | undefined>(undefined);
  lastEdit.current = issue ? undefined : pending;
  useEffect(() => () => {
    const last = lastEdit.current;
    if (last) void saving.current.then(() => save(last)).catch(() => { /* The page is gone. */ });
  }, [project]);
  return { issue, saving };
}
