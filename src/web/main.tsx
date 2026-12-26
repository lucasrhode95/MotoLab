import { useEffect, useRef, useState } from "react";
import { createRoot } from "react-dom/client";
import { Landing } from "./project/landing";
import { nothingUnsaved, readLocation, readLocationOf } from "./project/navigation";
import type { Location, Navigate } from "./project/navigation";
import { Workspace } from "./project/workspace";
import "./style.css";

function App() {
  const [location, setLocation] = useState(readLocation);
  const current = useRef(location);
  const unsaved = useRef(nothingUnsaved());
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
    if (nextProject !== current.current.project) unsaved.current = nothingUnsaved();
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
        if (next.project !== current.current.project) unsaved.current = nothingUnsaved();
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
