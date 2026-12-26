import { CarFront, ChartLine, ChevronDown, Gauge, Play, Plus, Route as RouteIcon, SlidersHorizontal, Trash2 } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import type { FormEvent, MouseEvent, MutableRefObject } from "react";
import { createRoot } from "react-dom/client";
import { Advanced } from "./advanced";
import { Field, IconButton, SearchPicker } from "./inputs";
import { MapPage } from "./mapimport";
import { api, isPending, objectiveLabel, projectPath, runPath } from "./model";
import type { Draft, Profile, Project, ProjectDetail, Result, Run, RunInfo, Settings } from "./model";
import { Results } from "./results";
import { RouteEditor } from "./route";
import { Vehicles } from "./vehicle/page";
import "./style.css";

const tabs = ["Results", "Route", "Vehicle", "Simulation"] as const;
type Tab = typeof tabs[number];
const tabIcons = { Results: ChartLine, Route: RouteIcon, Vehicle: CarFront, Simulation: SlidersHorizontal } as const;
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
/** What would be lost by leaving. The page asks before it lets go of any of it. */
type Unsaved = { draft: boolean; draftRejected: boolean; vehicle: boolean; map: boolean };
const autosaveDelay = 500;

/** The project name as a menu that searches and opens other projects. */
function ProjectSwitcher({ project, navigate }: { project: Project; navigate: Navigate }) {
  const [projects, setProjects] = useState<Project[]>();
  const [error, setError] = useState("");
  return <SearchPicker className="project-switcher" searchLabel="Find a project" placeholder="Project name"
    summaryLabel={`Project: ${project.name}. Switch project`}
    summary={<><h1>{project.name}</h1><ChevronDown aria-hidden="true" className="caret" /></>}
    onOpen={() => {
      setError("");
      api<Project[]>("/projects").then(setProjects).catch(problem => setError((problem as Error).message));
    }}>
    {(query, close) => {
      const open = (path: string) => { close(); navigate(path); };
      const shown = (projects ?? []).filter(item => item.name.toLowerCase().includes(query.toLowerCase().trim()));
      return <>
        {error && <small className="error">{error}</small>}
        {!projects && !error && <small role="status">Loading projects…</small>}
        <ul>{shown.map(item => <li key={item.id}><button aria-current={item.id === project.id ? "true" : undefined}
          onClick={() => item.id === project.id ? close() : open(projectPath(item.id))}>
          <span>{item.name}{item.vehicle_name ? <small>{item.vehicle_name}</small> : <small className="warning">Vehicle unavailable</small>}</span>
        </button></li>)}</ul>
        {projects && !shown.length && <small>No matching projects</small>}
        <button className="draft-choice" onClick={() => open("/")}>All projects</button>
      </>;
    }}
  </SearchPicker>;
}

function Layout({ children, navigate, tab, setTab, action, project }: {
  children: React.ReactNode; navigate: Navigate; tab?: Tab; setTab?: (tab: Tab) => void; action?: React.ReactNode;
  /** Inside a project, its name replaces the Motor Lab title and switches projects. */
  project?: Project;
}) {
  const home = (event: MouseEvent<HTMLAnchorElement>) => {
    if (!event.metaKey && !event.ctrlKey && !event.shiftKey && event.button === 0) { event.preventDefault(); navigate("/"); }
  };
  return <div className="shell">
    <header className="site-header">
      <a className="brand" href="/" onClick={home} aria-label={project ? "Motor Lab projects" : undefined}><span aria-hidden="true" className="brand-mark">
        <Gauge />
      </span>{!project && "Motor Lab"}</a>
      {project && <ProjectSwitcher project={project} navigate={navigate} />}
      {tab && <nav aria-label="Project workspace" className="tabs">
        {tabs.map(next => {
          const Icon = tabIcons[next];
          return <button key={next} className={next === "Results" ? "results-tab" : undefined} aria-current={tab === next ? "page" : undefined}
            onClick={() => setTab?.(next)}><Icon aria-hidden="true" />{next}</button>;
        })}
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

function RunPicker({ runs, run, pick }: { runs: Run[]; run?: Run; pick: (run?: Run) => void }) {
  const date = (item: Run) => new Date(item.created_at).toLocaleString();
  return <SearchPicker className="run-picker" searchLabel="Find a run" placeholder="Number, objective, date, or status"
    summary={<>{run ? `Run ${run.number} · ${objectiveLabel[run.objective]}` : "Draft"}<ChevronDown aria-hidden="true" className="caret" /></>}>
    {(query, close) => {
      const choose = (item?: Run) => { pick(item); close(); };
      const results = runs.filter(item => {
        const text = `run ${item.number} ${objectiveLabel[item.objective]} ${item.status} ${date(item)} ${item.created_at}`.toLowerCase();
        return query.toLowerCase().trim().split(/\s+/).every(token => text.includes(token));
      });
      return <>
        <button className="draft-choice" onClick={() => choose()}>Draft</button>
        <ul>{results.map(item => <li key={item.id}><button onClick={() => choose(item)} aria-current={item.id === run?.id ? "true" : undefined}>
          <span>Run {item.number} · {objectiveLabel[item.objective]}<small>{date(item)}</small></span>
          <span className={`status ${item.status}`}>{item.status}</span>
        </button></li>)}</ul>
        {!results.length && <small>{runs.length ? "No matching runs" : "No saved runs"}</small>}
      </>;
    }}
  </SearchPicker>;
}

function Workspace({ location, navigate, unsavedRef }: {
  location: Location & { project: string }; navigate: Navigate; unsavedRef: MutableRefObject<Unsaved>;
}) {
  const { project: id, run: runId } = location;
  const draftUrl = `${projectPath(id)}?view=draft`;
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
  const [rejected, setRejected] = useState<{ draft: Draft; message: string }>();
  const saving = useRef(Promise.resolve());
  // Counts the views opened by the user. Editing a run turns it into the draft in
  // place, so the editor keeps its state and the count stays the same.
  const [view, setView] = useState(0);
  const forking = useRef(false);
  const pendingDraft = draft !== detail?.draft;
  const draftIssue = rejected && rejected.draft === draft ? rejected.message : "";
  unsavedRef.current.draft = pendingDraft;
  unsavedRef.current.draftRejected = !!draftIssue;
  unsavedRef.current.vehicle = vehicleDirty;
  const current = runInfo?.status.id === runId ? runInfo : undefined;
  const run = current?.status ?? detail?.runs.find(item => item.id === runId);
  const result = savedResult?.run === runId ? savedResult?.result : undefined;
  // A run that can't be opened leaves the draft in the editors.
  const displayed = runId ? current?.request.draft ?? (runError ? draft : undefined) : draft;
  const activeProfile = profiles.find(profile => profile.id === displayed?.vehicle_id);
  const activeRun = detail?.runs.some(item => isPending(item.status)) ?? false;
  const runVehicle = current?.request.vehicle;
  // Show the vehicle as it was only when its profile has changed since.
  const snapshot = runVehicle && JSON.stringify(runVehicle) !== JSON.stringify(activeProfile?.vehicle) ? runVehicle : undefined;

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

  useEffect(() => {
    setVehicleDirty(false);
    if (forking.current) forking.current = false;
    else setView(previous => previous + 1);
  }, [runId]);

  useEffect(() => {
    if (!draft || !pendingDraft || busy || draftIssue) return;
    const timer = window.setTimeout(() => {
      saving.current = saving.current.then(async () => {
        try {
          await api<Draft>(`${projectPath(id)}/draft`, "PUT", draft);
          setDetail(previous => previous && { ...previous, draft });
        } catch (problem) { setRejected({ draft, message: (problem as Error).message }); }
      });
    }, autosaveDelay);
    return () => window.clearTimeout(timer);
  }, [id, draft, pendingDraft, busy, draftIssue]);

  // Leaving within the delay still saves the last edit.
  const lastEdit = useRef<Draft | undefined>(undefined);
  lastEdit.current = pendingDraft && !draftIssue ? draft : undefined;
  useEffect(() => () => {
    const last = lastEdit.current;
    if (last) void saving.current.then(() => api(`${projectPath(id)}/draft`, "PUT", last)).catch(() => { /* The page is gone. */ });
  }, [id]);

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
    navigate(item ? runPath(id, item.id) : draftUrl);
  }

  const mayReplaceDraft = () => !current || detail!.draft_was_run ||
    window.confirm(`The draft has changes you haven't run. Replace it with the settings of run ${current.status.number}?`);

  /** The profile id that holds a run's exact vehicle, even if its profile changed since. */
  async function runVehicleId(run: string) {
    const record = await api<Profile>(`${runPath(id, run)}/vehicle`, "POST");
    setProfiles(previous => [...previous.filter(item => item.id !== record.id), record]);
    return record.id;
  }

  /**
   * Every edit goes to the draft. Editing a run makes a new draft from it first.
   * Returns whether the edit was kept.
   */
  function edit(next: Draft, { newVehicle = false, url = draftUrl } = {}) {
    if (runId) {
      if (busy || !mayReplaceDraft()) return false;
      forking.current = true;
      navigate(url);
      if (current && !newVehicle) {
        setBusy(true);
        runVehicleId(runId)
          .then(vehicle_id => setDraft(previous => previous && { ...previous, vehicle_id }))
          .catch(problem => setError((problem as Error).message))
          .finally(() => setBusy(false));
      }
    }
    setError(""); setDraft(next);
    setDetail(previous => previous && { ...previous, draft_was_run: next === displayed && (!!current || previous.draft_was_run) });
    return true;
  }

  const chooseVehicle = (vehicle_id: string) => { if (displayed) edit({ ...displayed, vehicle_id }, { newVehicle: true }); };

  /** Run what is on screen: the draft, or the open run's settings again. */
  async function submit() {
    if (!displayed || busy || activeRun) return;
    if (vehicleDirty) {
      setTab("Vehicle"); setError("Save or discard the vehicle changes, then run.");
      return;
    }
    if (!mayReplaceDraft()) return;
    setBusy(true); setError("");
    try {
      const next = current ? { ...displayed, vehicle_id: await runVehicleId(current.status.id) } : displayed;
      await saving.current;
      const status = await api<Run>(`${projectPath(id)}/runs`, "POST", next);
      setDraft(next);
      setDetail(previous => previous && { ...previous, draft: next, draft_was_run: true, runs: [status, ...previous.runs] });
      setTab("Results");
      navigate(runPath(id, status.id));
    } catch (problem) { setError((problem as Error).message); }
    finally { setBusy(false); }
  }

  if (detail && draft && location.map) return <Layout navigate={navigate} project={detail.project}>
    <MapPage track={draft.route.track} waypoints={draft.route.waypoints}
      minSpeedFraction={draft.route.min_speed_fraction} usualSpeedFraction={draft.route.usual_speed_fraction}
      building={pending => { unsavedRef.current.map = pending; }}
      leave={() => navigate(draftUrl)}
      imported={route => {
        if (!window.confirm("Replace the current draft route with the route from the map?")) return;
        edit({ ...draft, route });
        unsavedRef.current.map = false;
        navigate(draftUrl);
      }} />
  </Layout>;
  if (!detail) return <Layout navigate={navigate}><main className="landing"><p role={error ? "alert" : "status"} className={error ? "error" : undefined}>{error || "Loading project…"}</p></main></Layout>;
  const state = runId ? { key: "readonly", label: "Saved run", help: "Edit anything to start a new draft from this run." }
    : draftIssue ? { key: "unsaved", label: "Not saved", help: draftIssue }
    : { key: "saved", label: pendingDraft ? "Saving…" : "Saved", help: "The draft saves itself." };
  return <Layout navigate={navigate} tab={tab} setTab={selectTab} project={detail.project} action={<>
    <span className={`draft-state ${state.key}`} title={state.help}>{state.label}</span>
    <RunPicker runs={detail.runs} run={run} pick={pick} />
    <button className="primary run-button" aria-label="Run simulation" title={activeRun ? "A simulation is already running" : undefined}
      onClick={() => void submit()} disabled={!displayed || busy || activeRun}>
      <Play aria-hidden="true" fill="currentColor" /><span>Run<span className="wide-only"> simulation</span></span>
    </button>
  </>}>
    {error && <p className="error top-error" role="alert">{error}</p>}
    {!runId && draftIssue && <p className="error top-error" role="alert">The draft is not saved. {draftIssue}</p>}
    <main className="project-main" aria-busy={busy}>
      {tab === "Results" && defaults && <Results project={detail.project} run={run} result={result} error={runError} defaults={defaults} edit={() => selectTab("Route")} />}
      {tab === "Route" && displayed && <RouteEditor key={view} draft={displayed} change={edit}
        openMap={() => {
          const map = `${projectPath(id)}/map`;
          if (runId) edit(displayed, { url: map }); else navigate(map);
        }} />}
      {tab === "Vehicle" && displayed && <Vehicles key={view} profiles={profiles} selected={displayed.vehicle_id}
        snapshot={snapshot} choose={chooseVehicle} edit={setVehicleDirty} dirty={vehicleDirty}
        saved={record => {
          setProfiles(previous => [...previous.filter(item => item.id !== record.id), record]);
          chooseVehicle(record.id);
        }} />}
      {tab === "Simulation" && displayed && defaults && <Advanced settings={displayed.settings} defaults={defaults}
        tankCapacity={(snapshot ?? activeProfile?.vehicle)?.chassis.tank_l}
        automatic={(snapshot ?? activeProfile?.vehicle)?.drivetrain.kind === "automatic"}
        update={settings => { edit({ ...displayed, settings }); }} />}
    </main>
  </Layout>;
}

function App() {
  const [location, setLocation] = useState(readLocation);
  const current = useRef(location);
  const unsaved = useRef<Unsaved>({ draft: false, draftRejected: false, vehicle: false, map: false });
  const leavingMap = (next: Location) => unsaved.current.map && current.current.map && !next.map;
  /** Edits that would be lost with the project. Others save themselves. */
  const losesEdits = () => unsaved.current.draftRejected || unsaved.current.vehicle;
  const update = (next: Location) => { current.current = next; setLocation(next); };
  const navigate: Navigate = (url, replace) => {
    const nextProject = url.match(/^\/projects\/([a-f0-9]{32})/)?.[1];
    if (nextProject !== current.current.project && losesEdits() && !window.confirm("Leave this project and discard unsaved changes?")) return false;
    if (current.current.url === url) return true;
    if (leavingMap(readLocationOf(url)) && !window.confirm("Discard the route you built on the map?")) return false;
    unsaved.current.map = false;
    if (replace) history.replaceState(null, "", url);
    else history.pushState(null, "", url);
    if (nextProject !== current.current.project) unsaved.current = { draft: false, draftRejected: false, vehicle: false, map: false };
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
        unsaved.current.map = false;
      }
      if (losesEdits() && next.project !== current.current.project ||
          unsaved.current.vehicle && next.run !== current.current.run) {
        if (!window.confirm(next.project === current.current.project
          ? "Discard unsaved vehicle profile changes?"
          : "Leave this project and discard unsaved changes?")) {
          history.pushState(null, "", current.current.url);
          return;
        }
        if (next.project !== current.current.project) unsaved.current = { draft: false, draftRejected: false, vehicle: false, map: false };
      }
      update(next);
    };
    const before = (event: BeforeUnloadEvent) => {
      if (unsaved.current.draft || unsaved.current.vehicle || unsaved.current.map) { event.preventDefault(); event.returnValue = ""; }
    };
    window.addEventListener("popstate", pop);
    window.addEventListener("beforeunload", before);
    return () => { window.removeEventListener("popstate", pop); window.removeEventListener("beforeunload", before); };
  }, []);
  return location.project ? <Workspace key={location.project} location={{ ...location, project: location.project }}
    navigate={navigate} unsavedRef={unsaved} /> : <Landing navigate={navigate} />;
}

createRoot(document.getElementById("root")!).render(<App />);
