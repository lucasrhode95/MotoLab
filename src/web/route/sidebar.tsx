import { ArrowLeftRight, Ellipsis, FileDown, FileUp, Route as RouteIcon } from "lucide-react";
import { useRef } from "react";
import type { Cursor } from "../chart";
import { Balloon, Notice, Numeric } from "../inputs";
import { downloadRoute } from "../model";
import type { Route } from "../model";
import { CursorMap } from "../routemap";
import { rounded } from "./fields";

const missingData = {
  unavailable: ["Traffic controls and speed limits unavailable", "OpenStreetMap could not be reached at import."],
  cached: ["Traffic controls and speed limits from a previous lookup", "OpenStreetMap could not be reached at import, so a saved lookup for this route was used."],
};

/** The map, and the length and arrival target of the whole route. */
export function RouteSidebar({ route, cursor, openMap, change, setLength, reverse, importFile }: {
  route: Route; cursor: Cursor; openMap: () => void; change: (route: Route) => void;
  setLength: (length: number) => void; reverse: () => void; importFile: (file: File) => void;
}) {
  const fileInput = useRef<HTMLInputElement>(null);
  const mapped = !!route.track?.length;
  const missing = missingData[route.osm_data_status as keyof typeof missingData];
  return <aside className="workspace-sidebar">
    <section className="panel map-panel">
      <div className="heading"><h2>Map</h2>
        {mapped && <button type="button" onClick={openMap}>Change from map</button>}
      </div>
      {mapped ? <CursorMap track={route.track} cursor={cursor} events={route.events} />
        : <button type="button" className="map-cta" onClick={openMap}>
          <RouteIcon aria-hidden="true" />
          <strong>Route from map</strong>
          <span>Pick a start, a destination and any stops. Motor Lab adds the roads, elevation, weather and traffic controls.</span>
          <small>Or skip this and enter the route by hand with the charts.</small>
        </button>}
    </section>
    <section className="panel controls">
      <div className="heading"><h2>Route</h2>
        <Balloon label="Route actions" trigger={<Ellipsis aria-hidden="true" />} className="icon-button" dismissOnAction>
          <div className="balloon-actions">
            <button type="button" onClick={reverse}><ArrowLeftRight aria-hidden="true" />Reverse route direction</button>
            <button type="button" onClick={() => fileInput.current?.click()}><FileUp aria-hidden="true" />Import from JSON</button>
            <button type="button" onClick={() => downloadRoute(route)}><FileDown aria-hidden="true" />Export as JSON</button>
          </div>
        </Balloon>
      </div>
      <Numeric label="Route length (km)" help={mapped ? "The distance follows the mapped road path." : "Total distance along the route. Editing this value moves the endpoint."}
        value={rounded(route.length_m / 1000)} min={1} max={1000} disabled={mapped}
        change={value => { if (value !== null) setLength(rounded(value * 1000)); }} />
      <Numeric label="Arrival target (min)"
        help="Optional. Arriving later than this adds a penalty in every objective. Leave blank to let the objective decide."
        value={route.time_goal_s == null ? null : route.time_goal_s / 60} min={0.001} max={1440}
        dismiss change={value => change({ ...route, time_goal_s: value === null ? null : value * 60 })} />
      {missing && <Notice title={missing[0]} action={<button type="button" onClick={openMap}>Rebuild from map</button>}>
        <small>{missing[1]}</small>
      </Notice>}
      <input ref={fileInput} type="file" accept=".json,application/json" hidden onChange={event => {
        const file = event.target.files?.[0]; event.target.value = ""; if (file) importFile(file);
      }} />
    </section>
  </aside>;
}
