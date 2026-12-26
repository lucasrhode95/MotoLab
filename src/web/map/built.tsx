import { Notice } from "../inputs";
import { speedTargetCoverage } from "../model";
import type { Route, RouteEvent } from "../model";

/** What the map knew about a route that was just built. */
export function BuiltSummary({ route, warning }: { route: Route; warning?: string | null }) {
  const count = (kind: RouteEvent["kind"]) => route.events.filter(event => event.kind === kind).length;
  const missing = route.osm_data_status === "unavailable";
  return <>
    {!missing && <div className="route-event-summary" role="status">
      <strong>{count("traffic_light")} traffic lights, {count("stop_sign")} stop signs</strong>
      {count("give_way") > 0 && <small>{count("give_way")} give-way signs recorded for reference.</small>}
      <small>{Math.round(100 * speedTargetCoverage(route, "max_speed_mps") / route.length_m)}% of the route has a mapped speed limit.</small>
    </div>}
    {(missing || route.osm_data_status === "cached") &&
      <Notice title={missing ? "Traffic controls and speed limits unavailable" : "Traffic controls and speed limits from a previous lookup"}>
        {warning && <small>{warning}</small>}
        <small>Rebuild the route to try {missing ? "again" : "for fresh data"}.</small>
      </Notice>}
  </>;
}
