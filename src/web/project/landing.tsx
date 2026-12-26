import { Plus, Trash2 } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import type { FormEvent } from "react";
import { Field, IconButton } from "../inputs";
import { api, projectPath } from "../model";
import type { Project } from "../model";
import { Layout } from "./layout";
import type { Navigate } from "./navigation";

export function Landing({ navigate }: { navigate: Navigate }) {
  const [projects, setProjects] = useState<Project[]>();
  const [error, setError] = useState("");
  const [busy, setBusy] = useState(false);
  const [name, setName] = useState("");
  const dialog = useRef<HTMLDialogElement>(null);
  useEffect(() => {
    const controller = new AbortController();
    api<Project[]>("/projects", "GET", undefined, controller.signal).then(setProjects).catch(problem => {
      if (!controller.signal.aborted) setError(problem.message);
    });
    return () => controller.abort();
  }, []);
  async function create(event: FormEvent) {
    event.preventDefault();
    setBusy(true); setError("");
    try {
      const project = await api<Project>("/projects", "POST", { name });
      dialog.current?.close();
      navigate(projectPath(project.id));
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }
  async function remove(project: Project) {
    if (!window.confirm(`Delete “${project.name}” and its saved runs?`)) return;
    setBusy(true); setError("");
    try {
      await api(`/projects/${project.id}`, "DELETE");
      setProjects(items => items?.filter(item => item.id !== project.id));
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }

  return <Layout navigate={navigate}>
    <main className="landing">
      <div className="page-heading"><h1>Projects</h1>
        <button className="primary" onClick={() => { setName(""); setError(""); dialog.current?.showModal(); }}><Plus aria-hidden="true" />New project</button>
      </div>
      {error && !dialog.current?.open && <p className="error" role="alert">{error}</p>}
      {!projects && !error && <p role="status">Loading projects…</p>}
      {projects?.length === 0 && <section className="panel landing-empty"><h2>No projects yet</h2><p>Create a project to set up a route and save its simulations.</p></section>}
      {projects && projects.length > 0 && <ul className="projects-list">
        {projects.map(project => <li key={project.id} className="project-card">
          <a className="panel" href={projectPath(project.id)} onClick={event => {
            if (!event.ctrlKey && !event.metaKey && !event.shiftKey && event.button === 0) { event.preventDefault(); navigate(projectPath(project.id)); }
          }}>
            <div className="project-card-title"><h2>{project.name}</h2><time dateTime={project.created_at}>
              {new Date(project.created_at).toLocaleDateString()}
            </time></div>
            {project.vehicle_name ? <small>{project.vehicle_name}</small> : <small className="warning">Vehicle unavailable</small>}
          </a>
          <IconButton icon={Trash2} className="delete-project" label={`Delete ${project.name}`} disabled={busy} onClick={() => void remove(project)} />
        </li>)}
      </ul>}
      <dialog ref={dialog}>
        <form className="controls" onSubmit={create}><h2>New project</h2>
          <Field label="Project name" help="A name to find the project by. A project holds one route, vehicle and settings, plus its saved runs."><input autoFocus required value={name} maxLength={80} onChange={e => setName(e.target.value)} /></Field>
          {error && <p role="alert" className="error">{error}</p>}
          <div className="actions"><button type="button" onClick={() => dialog.current?.close()}>Cancel</button>
            <button className="primary" type="submit" disabled={busy || !name.trim()}>Create project</button></div>
        </form>
      </dialog>
    </main>
  </Layout>;
}
