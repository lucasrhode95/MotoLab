import { useEffect, useRef, useState } from "react";
import type { FormEvent, MouseEvent } from "react";
import { createRoot } from "react-dom/client";
import { Advanced } from "./advanced";
import { MapPage } from "./mapimport";
import { api, isPending, objectiveLabel, projectPath, runPath } from "./model";
import type { Draft, Profile, Project, ProjectDetail, Result, Run, RunInfo, Settings } from "./model";
import { Results } from "./results";
import { RouteEditor } from "./route";
import { Vehicles } from "./vehicles";
import "./style.css";

const tabs = ["Results", "Route", "Vehicle", "Simulation"] as const;
type Tab = typeof tabs[number];
type Location = { project?: string; run?: string; map: boolean; draft: boolean; url: string };
const readLocation = (): Location => readLocationOf(window.location.pathname + window.location.search);
function readLocationOf(url: string): Location {
  const { pathname, search } = new URL(url, window.location.origin);
  const parts = pathname.match(/^\/projects\/([a-f0-9]{32})(?:\/runs\/([a-f0-9]{32})|\/(map))?\/?$/);
  const map = parts?.[3] === "map";
  // The map page edits the draft, so it never jumps to the latest run.
  return { project: parts?.[1], run: parts?.[2], map, draft: map || new URLSearchParams(search).get("view") === "draft", url: pathname + search };
}
type Navigate = (url: string, replace?: boolean) => boolean;

function ChartIcon() {
  return <svg width="18" height="18" viewBox="0 0 20 20" fill="none" aria-hidden="true">
    <path d="M3.5 3.5v13h13M6.5 12l3-3 2.5 1.5 4-5" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" />
  </svg>;
}
function PlayIcon() {
  return <svg width="15" height="15" viewBox="0 0 16 16" aria-hidden="true"><path d="M4 2.5l9 5.5-9 5.5z" fill="currentColor" /></svg>;
}

function SaveIcon() {
  return <svg width="17" height="17" viewBox="0 0 20 20" fill="none" aria-hidden="true">
    <path d="M4 3.5h9.5l3 3V16a.5.5 0 0 1-.5.5H4a.5.5 0 0 1-.5-.5V4a.5.5 0 0 1 .5-.5z" stroke="currentColor" strokeWidth="1.5" strokeLinejoin="round" />
    <path d="M6.5 3.5v4h6v-4M6.5 16.5v-5h7v5" stroke="currentColor" strokeWidth="1.5" strokeLinejoin="round" />
  </svg>;
}

/** The project name as a menu that searches and opens other projects. */
function ProjectSwitcher({ project, navigate }: { project: Project; navigate: Navigate }) {
  const [projects, setProjects] = useState<Project[]>();
  const [query, setQuery] = useState("");
  const [error, setError] = useState("");
  const details = useRef<HTMLDetailsElement>(null);
  const close = () => { details.current?.removeAttribute("open"); setQuery(""); };
  const open = (path: string) => { close(); navigate(path); };
  const shown = (projects ?? []).filter(item => item.name.toLowerCase().includes(query.toLowerCase().trim()));
  return <details className="project-switcher" ref={details} onToggle={event => {
    if (!event.currentTarget.open) return;
    event.currentTarget.querySelector("input")?.focus();
    setError("");
    api<Project[]>("/projects").then(setProjects).catch(problem => setError((problem as Error).message));
  }} onKeyDown={event => { if (event.key === "Escape") close(); }}>
    <summary aria-label={`Project: ${project.name}. Switch project`}><h1>{project.name}</h1><span aria-hidden="true" className="caret">▾</span></summary>
    <div className="picker-menu panel">
      <label>Find a project<input type="search" value={query} onChange={e => setQuery(e.target.value)} placeholder="Project name" /></label>
      {error && <small className="error">{error}</small>}
      {!projects && !error && <small role="status">Loading projects…</small>}
      <ul>{shown.map(item => <li key={item.id}><button aria-current={item.id === project.id ? "true" : undefined}
        onClick={() => item.id === project.id ? close() : open(projectPath(item.id))}>
        <span>{item.name}<small>{item.vehicle_name ?? "Vehicle unavailable"}</small></span>
      </button></li>)}</ul>
      {projects && !shown.length && <small>No matching projects</small>}
      <button className="draft-choice" onClick={() => open("/")}>All projects</button>
    </div>
  </details>;
}

function Layout({ children, navigate, tab, setTab, action, project }: {
  children: React.ReactNode; navigate: Navigate; tab?: Tab; setTab?: (tab: Tab) => void; action?: React.ReactNode;
  /** Inside a project, its name replaces the MotoLab title and switches projects. */
  project?: Project;
}) {
  const home = (event: MouseEvent<HTMLAnchorElement>) => {
    if (!event.metaKey && !event.ctrlKey && !event.shiftKey && event.button === 0) { event.preventDefault(); navigate("/"); }
  };
  return <div className="shell">
    <header className="site-header">
      <a className="brand" href="/" onClick={home} aria-label={project ? "MotoLab projects" : undefined}><span aria-hidden="true" className="brand-mark">
        <svg width="19" height="19" viewBox="0 0 22 22" fill="none"><path d="M3 14.5a8 8 0 1 1 16 0M11 13.5l4-5" stroke="currentColor" strokeWidth="1.8" strokeLinecap="round" /><circle cx="11" cy="14" r="1.5" fill="currentColor" /></svg>
      </span>{!project && "MotoLab"}</a>
      {project && <ProjectSwitcher project={project} navigate={navigate} />}
      {tab && <nav aria-label="Project workspace" className="tabs">
        {tabs.map(next => <button key={next} className={next === "Results" ? "results-tab" : undefined} aria-current={tab === next ? "page" : undefined}
          onClick={() => setTab?.(next)}>{next === "Results" && <ChartIcon />}{next}</button>)}
      </nav>}
      {action && <div className="header-action">{action}</div>}
    </header>
    {children}
  </div>;
}

function Landing({ navigate }: { navigate: Navigate }) {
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
        <button className="primary" onClick={() => { setName(""); setError(""); dialog.current?.showModal(); }}>＋ New project</button>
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
            <small>{project.vehicle_name ?? "Vehicle unavailable"}</small>
          </a>
          <button type="button" className="icon-button delete-project" aria-label={`Delete ${project.name}`}
            disabled={busy} onClick={() => void remove(project)}>×</button>
        </li>)}
      </ul>}
      <dialog ref={dialog}>
        <form className="controls" onSubmit={create}><h2>New project</h2>
          <label>Project name<input autoFocus required value={name} maxLength={80} onChange={e => setName(e.target.value)} /></label>
          {error && <p role="alert" className="error">{error}</p>}
          <div className="actions"><button type="button" onClick={() => dialog.current?.close()}>Cancel</button>
            <button className="primary" type="submit" disabled={busy || !name.trim()}>Create project</button></div>
        </form>
      </dialog>
    </main>
  </Layout>;
}

function RunPicker({ runs, run, pick }: { runs: Run[]; run?: Run; pick: (run?: Run) => void }) {
  const [query, setQuery] = useState("");
  const details = useRef<HTMLDetailsElement>(null);
  const choose = (item?: Run) => {
    pick(item); details.current?.removeAttribute("open"); setQuery("");
  };
  const date = (item: Run) => new Date(item.created_at).toLocaleString();
  const results = runs.filter(item => {
    const text = `run ${item.number} ${objectiveLabel[item.objective]} ${item.status} ${date(item)} ${item.created_at}`.toLowerCase();
    return query.toLowerCase().trim().split(/\s+/).every(token => text.includes(token));
  });
  return <details className="run-picker" ref={details} onToggle={event => {
    if (event.currentTarget.open) event.currentTarget.querySelector("input")?.focus();
  }} onKeyDown={event => { if (event.key === "Escape") details.current?.removeAttribute("open"); }}>
    <summary>{run ? `Run ${run.number} · ${objectiveLabel[run.objective]}` : "Draft settings"}</summary>
    <div className="picker-menu panel">
      <label>Find a run<input type="search" value={query} onChange={e => setQuery(e.target.value)} placeholder="Number, objective, date, or status" /></label>
      <button className="draft-choice" onClick={() => choose()}>Draft settings</button>
      <ul>{results.map(item => <li key={item.id}><button onClick={() => choose(item)} aria-current={item.id === run?.id ? "true" : undefined}>
        <span>Run {item.number} · {objectiveLabel[item.objective]}<small>{date(item)}</small></span>
        <span className={`status ${item.status}`}>{item.status}</span>
      </button></li>)}</ul>
      {!results.length && <small>{runs.length ? "No matching runs" : "No saved runs"}</small>}
    </div>
  </details>;
}

function Workspace({ location, navigate, dirtyRef, vehicleDirtyRef, mapPendingRef }: {
  location: Location & { project: string }; navigate: Navigate;
  dirtyRef: React.MutableRefObject<boolean>; vehicleDirtyRef: React.MutableRefObject<boolean>;
  mapPendingRef: React.MutableRefObject<boolean>;
}) {
  const { project: id, run: runId } = location;
  const [tab, setTab] = useState<Tab>("Results");
  const [detail, setDetail] = useState<ProjectDetail>();
  const [draft, setDraft] = useState<Draft>();
  const [profiles, setProfiles] = useState<Profile[]>([]);
  const [defaults, setDefaults] = useState<Settings>();
  const [runInfo, setRunInfo] = useState<RunInfo>();
  const [savedResult, setSavedResult] = useState<{ run: string; result: Result }>();
  const [error, setError] = useState("");
  const [runError, setRunError] = useState("");
  const [busy, setBusy] = useState(false);
  const [vehicleDirty, setVehicleDirty] = useState(false);
  const editableDirty = !!draft && !!detail && JSON.stringify(draft) !== JSON.stringify(detail.draft);
  dirtyRef.current = editableDirty || vehicleDirty;
  vehicleDirtyRef.current = vehicleDirty;
  const current = runInfo?.status.id === runId ? runInfo : undefined;
  const run = current?.status ?? detail?.runs.find(item => item.id === runId);
  const result = savedResult?.run === runId ? savedResult?.result : undefined;
  const displayed = runId ? current?.request.draft : draft;
  const activeProfile = profiles.find(profile => profile.id === displayed?.vehicle_id);
  const activeRun = detail?.runs.some(item => isPending(item.status)) ?? false;

  useEffect(() => {
    const controller = new AbortController();
    Promise.all([
      api<ProjectDetail>(projectPath(id), "GET", undefined, controller.signal),
      api<Profile[]>("/vehicles", "GET", undefined, controller.signal),
      api<Settings>("/settings/defaults", "GET", undefined, controller.signal),
    ]).then(([loaded, vehicles, settings]) => { setDetail(loaded); setDraft(loaded.draft); setProfiles(vehicles); setDefaults(settings); })
      .catch(problem => { if (!controller.signal.aborted) setError(problem.message); });
    return () => controller.abort();
  }, [id]);

  useEffect(() => {
    if (detail?.runs.length && !runId && !location.draft) navigate(runPath(id, detail.runs[0].id), true);
  }, [detail, id, runId, location.draft, navigate]);

  useEffect(() => {
    if (!runId) return;
    const controller = new AbortController();
    let timeout: number | undefined;
    setRunError("");
    const path = runPath(id, runId);
    async function poll() {
      try {
        const response = await api<RunInfo>(path, "GET", undefined, controller.signal);
        if (controller.signal.aborted) return;
        setRunInfo(previous => previous?.status.id === response.status.id
          ? { ...previous, status: response.status } : response);
        setDetail(previous => previous ? { ...previous, runs: previous.runs.map(item => item.id === runId ? response.status : item) } : previous);
        if (isPending(response.status.status)) timeout = window.setTimeout(poll, 600);
        else if (response.status.status === "completed" || response.status.status === "infeasible") {
          const data = await api<Result>(`${path}/result`, "GET", undefined, controller.signal);
          if (!controller.signal.aborted) setSavedResult({ run: response.status.id, result: data });
        }
      } catch (problem) {
        if (!controller.signal.aborted) setRunError((problem as Error).message);
      }
    }
    void poll();
    return () => { controller.abort(); window.clearTimeout(timeout); };
  }, [id, runId]);

  useEffect(() => setVehicleDirty(false), [runId]);

  useEffect(() => { if (location.map) setTab("Route"); }, [location.map]);

  useEffect(() => {
    if (!activeRun || isPending(run?.status ?? "completed")) return;
    const controller = new AbortController();
    const timer = window.setInterval(() => {
      api<ProjectDetail>(projectPath(id), "GET", undefined, controller.signal)
        .then(next => { if (!controller.signal.aborted) setDetail(previous => previous && { ...previous, runs: next.runs }); })
        .catch(() => { /* The selected run shows network errors when opened. */ });
    }, 1200);
    return () => { controller.abort(); window.clearInterval(timer); };
  }, [id, activeRun, run?.status]);

  function permitVehicleLeave() {
    if (vehicleDirty && !window.confirm("Discard unsaved vehicle profile changes?")) return false;
    setVehicleDirty(false);
    return true;
  }

  function selectTab(next: Tab) {
    if (next === tab || busy) return;
    if (tab === "Vehicle" && !permitVehicleLeave()) return;
    setError(""); setTab(next);
  }

  function pick(item?: Run) {
    if (busy || !permitVehicleLeave()) return;
    setError("");
    navigate(item ? runPath(id, item.id) : `${projectPath(id)}?view=draft`);
  }

  function saveRecord(profile: Profile) {
    setProfiles(previous => [...previous.filter(item => item.id !== profile.id), profile]);
    setDraft(previous => previous ? { ...previous, vehicle_id: profile.id } : previous);
  }

  async function saveDraft() {
    if (!draft || !detail) return;
    setBusy(true); setError("");
    try {
      const saved = await api<Draft>(`${projectPath(id)}/draft`, "PUT", draft);
      setDetail(previous => previous && { ...previous, draft: saved });
      setDraft(previous => previous === draft ? saved : previous);
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }

  async function submit() {
    if (!draft || busy || runId || vehicleDirty || activeRun) return;
    setBusy(true); setError("");
    try {
      const status = await api<Run>(`${projectPath(id)}/runs`, "POST", draft);
      setDetail(previous => previous && { ...previous, draft, runs: [status, ...previous.runs] });
      setTab("Results");
      navigate(runPath(id, status.id));
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }

  async function copy() {
    if (!runId || busy || !detail) return;
    if (!window.confirm("Replace this project's draft with the settings from this run?")) return;
    setBusy(true); setError("");
    try {
      const next = await api<Draft>(`${runPath(id, runId)}/use-as-draft`, "POST");
      const list = await api<Profile[]>("/vehicles");
      setProfiles(list); setDraft(next); setDetail(previous => previous && { ...previous, draft: next });
      setTab("Route");
      navigate(`${projectPath(id)}?view=draft`);
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }

  const draftUrl = `${projectPath(id)}?view=draft`;
  if (detail && draft && location.map) return <Layout navigate={navigate} project={detail.project}>
    <MapPage track={draft.route.track} events={draft.route.events}
      building={pending => { mapPendingRef.current = pending; }}
      leave={() => navigate(draftUrl)}
      imported={route => {
        if (!window.confirm("Replace the current draft route with the route from the map?")) return;
        setDraft(previous => previous && { ...previous, route });
        mapPendingRef.current = false;
        navigate(draftUrl);
      }} />
  </Layout>;
  if (!detail) return <Layout navigate={navigate}><main className="landing"><p role={error ? "alert" : "status"} className={error ? "error" : undefined}>{error || "Loading project…"}</p></main></Layout>;
  const state = runId ? { key: "readonly", label: "Read-only run", help: "A saved run's settings. Use them as the draft to edit them." }
    : editableDirty ? { key: "unsaved", label: "Unsaved", help: "The draft has changes that are not saved yet." }
    : vehicleDirty ? { key: "unsaved", label: "Unsaved vehicle", help: "Save or discard the vehicle profile changes in the Vehicle tab." }
    : { key: "saved", label: "Saved", help: "The draft matches what is saved." };
  return <Layout navigate={navigate} tab={tab} setTab={selectTab} project={detail.project} action={<>
    <span className={`draft-state ${state.key}`} title={state.help}>{state.label}</span>
    <RunPicker runs={detail.runs} run={run} pick={pick} />
    {runId ? <button disabled={!current || busy} title="Replace the draft with this run's settings" onClick={() => void copy()}>Use as draft</button>
      : <button className="icon-button save-button" disabled={!editableDirty || busy} aria-label="Save draft" title="Save draft"
        onClick={() => void saveDraft()}><SaveIcon /></button>}
    <button className="primary run-button" aria-label="Run simulation" onClick={() => void submit()} disabled={!!runId || busy || activeRun || vehicleDirty}>
      <PlayIcon />Run<span className="wide-only">&nbsp;simulation</span>
    </button>
  </>}>
    {error && <p className="error top-error" role="alert">{error}</p>}
    {runId && runError && <p className="error top-error" role="alert">{runError}</p>}
    <main className="project-main" aria-busy={busy}>
      {tab === "Results" && defaults && <Results project={detail.project} run={run} result={result} defaults={defaults} edit={() => selectTab("Route")} />}
      {tab === "Route" && displayed && <RouteEditor key={runId ?? "draft"} draft={displayed} readonly={!!runId} change={setDraft}
        openMap={() => navigate(`${projectPath(id)}/map`)} />}
      {tab === "Vehicle" && displayed && <Vehicles key={runId ?? "draft"} profiles={profiles} selected={displayed.vehicle_id}
        snapshot={current?.request.vehicle} choose={vehicle_id => setDraft(previous => previous && { ...previous, vehicle_id })}
        saved={saveRecord} edit={setVehicleDirty} dirty={vehicleDirty} />}
      {tab === "Simulation" && displayed && defaults && <Advanced settings={displayed.settings} defaults={defaults} readonly={!!runId}
        tankCapacity={current?.request.vehicle.chassis.tank_l ?? (activeProfile && "vehicle" in activeProfile ? activeProfile.vehicle.chassis.tank_l : undefined)}
        update={settings => setDraft(previous => previous && { ...previous, settings })} />}
    </main>
  </Layout>;
}

function App() {
  const [location, setLocation] = useState(readLocation);
  const current = useRef(location);
  const dirty = useRef(false);
  const vehicleDirty = useRef(false);
  const mapPending = useRef(false);
  const leavingMap = (next: Location) => mapPending.current && current.current.map && !next.map;
  const update = (next: Location) => { current.current = next; setLocation(next); };
  const navigate: Navigate = (url, replace) => {
    const nextProject = url.match(/^\/projects\/([a-f0-9]{32})/)?.[1];
    if (nextProject !== current.current.project && dirty.current && !window.confirm("Leave this project and discard unsaved changes?")) return false;
    if (current.current.url === url) return true;
    if (leavingMap(readLocationOf(url)) && !window.confirm("Discard the route you built on the map?")) return false;
    mapPending.current = false;
    if (replace) history.replaceState(null, "", url);
    else history.pushState(null, "", url);
    if (nextProject !== current.current.project) { dirty.current = false; vehicleDirty.current = false; }
    update(readLocation());
    return true;
  };
  useEffect(() => {
    const pop = () => {
      const next = readLocation();
      if (leavingMap(next)) {
        if (!window.confirm("Discard the route you built on the map?")) {
          history.pushState(null, "", current.current.url);
          return;
        }
        mapPending.current = false;
      }
      if (dirty.current && next.project !== current.current.project ||
          vehicleDirty.current && next.run !== current.current.run) {
        if (!window.confirm(next.project === current.current.project
          ? "Discard unsaved vehicle profile changes?"
          : "Leave this project and discard unsaved changes?")) {
          history.pushState(null, "", current.current.url);
          return;
        }
        if (next.project !== current.current.project) { dirty.current = false; vehicleDirty.current = false; }
      }
      update(next);
    };
    const before = (event: BeforeUnloadEvent) => {
      if (dirty.current || mapPending.current) { event.preventDefault(); event.returnValue = ""; }
    };
    window.addEventListener("popstate", pop);
    window.addEventListener("beforeunload", before);
    return () => { window.removeEventListener("popstate", pop); window.removeEventListener("beforeunload", before); };
  }, []);
  return location.project ? <Workspace key={location.project} location={{ ...location, project: location.project }}
    navigate={navigate} dirtyRef={dirty} vehicleDirtyRef={vehicleDirty} mapPendingRef={mapPending} /> : <Landing navigate={navigate} />;
}

createRoot(document.getElementById("root")!).render(<App />);
