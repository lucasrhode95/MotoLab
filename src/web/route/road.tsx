import { X } from "lucide-react";
import { useState } from "react";
import type { CSSProperties, PointerEvent } from "react";
import { Chart, chartColors, percentIn, visibleIn } from "../chart";
import type { Cursor, Series, Zoom } from "../chart";
import { Field as InputField, IconButton, Info, Numeric } from "../inputs";
import { bounds, number } from "../model";
import type { Point, RoadCondition, Route } from "../model";
import { rounded, snap } from "./fields";
import { beside, DRAG_PX, followPointer } from "./pointer";
import type { Anchor } from "./pointer";

const roadRange: [number, number] = [-0.3, 1.3];
const roadLabel = (value: number) => value >= 0.5 ? "Wet" : "Dry";
const roadValue = (condition: RoadCondition) => condition === "wet" ? 1 : 0;
const roadHelp = "Dry or wet road, as forecast at import. Each point holds until the next one; the first also covers the start. With no points the road is dry. A wet point's rain age is the hours since the rain stopped: blank means it is still raining. Grip recovers linearly over the drying time in Simulation → Road & weather. The override applies one condition to the whole route.";

/** The road condition as a 0 (dry) / 1 (wet) step line across the route. */
function roadConditionValues(route: Route): [number, number][] {
  const points = route.points.filter(point => point.road_condition);
  const values = new Map<number, number>([[0, points.length ? roadValue(points[0].road_condition!) : 0]]);
  for (const point of points) values.set(point.distance_m, roadValue(point.road_condition!));
  values.set(route.length_m, [...values.values()].at(-1)!);
  return [...values];
}

type RoadPoint = { distance: number; condition: RoadCondition; age: number | null };

/** Move, change or delete (`next` null) the road condition point at `original`, or add one when it is null. */
function editedRoadPoint(route: Route, original: number | null, next: RoadPoint | null): Route {
  const table = new Map<number, Point>(route.points.map(point => [point.distance_m, { ...point }]));
  if (original !== null) {
    const old = table.get(original);
    if (old) {
      delete old.road_condition; delete old.rain_age_hours;
      if (!Object.entries(old).some(([key, value]) => key !== "distance_m" && value != null)) table.delete(original);
    }
  }
  if (next) {
    const point = table.get(next.distance) ?? { distance_m: next.distance };
    point.road_condition = next.condition;
    if (next.condition === "wet" && next.age != null) point.rain_age_hours = next.age;
    else delete point.rain_age_hours;
    table.set(next.distance, point);
  }
  return { ...route, points: [...table.values()].sort((a, b) => a.distance_m - b.distance_m) };
}

export function RoadConditionChart({ route, cursor, zoom, change }: {
  route: Route; cursor: Cursor;
  zoom: Zoom; change: (route: Route) => void;
}) {
  const [form, setForm] = useState<RoadPoint & { original: number | null; anchor: Anchor } | null>(null);
  const [drag, setDrag] = useState<{ original: number; to: RoadPoint } | null>(null);
  const [issue, setIssue] = useState("");
  const override = route.road_condition_override ?? null;
  const editable = !override;
  const points = route.points.filter(point => point.road_condition);

  const apply = (original: number | null, next: RoadPoint | null) => {
    if (next && next.distance !== original && points.some(point => point.distance_m === next.distance)) {
      setIssue("The road condition already has a point at that distance. Select its marker to edit it.");
      return false;
    }
    change(editedRoadPoint(route, original, next));
    setIssue("");
    return true;
  };
  const setOverride = (value: string) => {
    const next: Route = { ...route, road_condition_override: value === "dry" || value === "wet" ? value : null };
    if (next.road_condition_override !== "wet") next.rain_age_override_hours = null;
    setForm(null);
    change(next);
  };

  function down(event: PointerEvent<HTMLDivElement>) {
    if (event.button !== 0 || !event.isPrimary) return;
    const box = event.currentTarget.getBoundingClientRect();
    const marker = (event.target as HTMLElement).closest<HTMLButtonElement>("[data-distance]");
    marker?.focus({ preventScroll: true });
    const original = marker ? Number(marker.dataset.distance) : null;
    const point = points.find(item => item.distance_m === original);
    const [start, end] = zoom.view;
    const x0 = event.clientX, y0 = event.clientY;
    const target = (current: globalThis.PointerEvent): RoadPoint => {
      const distance = Math.abs(current.clientX - x0) >= DRAG_PX || !point
        ? bounds(rounded(start + (end - start) * bounds((current.clientX - box.left) / box.width, 0, 1)), 0, route.length_m)
        : point.distance_m;
      const y = bounds((current.clientY - box.top) / box.height, 0, 1);
      const shown = snap("road_condition", roadRange[1] - y * (roadRange[1] - roadRange[0]));
      const condition: RoadCondition = !point || Math.abs(current.clientY - y0) >= DRAG_PX ? (bounds(shown, 0, 1) === 1 ? "wet" : "dry") : point.road_condition!;
      return { distance, condition, age: condition === "wet" ? point?.rain_age_hours ?? null : null };
    };
    const moved = (current: globalThis.PointerEvent) => Math.hypot(current.clientX - x0, current.clientY - y0) >= DRAG_PX;
    const move = (current: globalThis.PointerEvent) => {
      if (original !== null && moved(current)) setDrag({ original, to: target(current) });
    };
    const up = (current: globalThis.PointerEvent) => {
      setDrag(null);
      const anchor = { x: current.clientX, y: current.clientY };
      if (original !== null && point && moved(current)) {
        const to = target(current);
        if (original === 0) to.distance = 0;
        apply(original, to);
      } else if (point) {
        setIssue("");
        setForm({ distance: point.distance_m, condition: point.road_condition!, age: point.rain_age_hours ?? null, original, anchor });
      } else {
        setIssue("");
        setForm({ ...target(current), original: null, anchor });
      }
    };
    followPointer(event, { move, up, cancel: () => setDrag(null) });
  }

  const shownRoute = drag ? editedRoadPoint(route, drag.original, drag.to) : route;
  const series: Series[] = [{ key: "road", label: "Road", color: chartColors[1], step: true, values: roadConditionValues(shownRoute) }];
  const overrideControls = <div className="road-override">
    <label>Override:<select value={override ?? "off"} onChange={event => setOverride(event.target.value)}>
      <option value="off">Off</option><option value="dry">Dry</option><option value="wet">Wet</option>
    </select></label>
    <Info label="Override" help="One road condition for the whole route, in place of the points on the chart. Off uses the points. Wet can add a rain age." />
    <RainAgeInput label="Rain age (h)" value={route.rain_age_override_hours ?? null} disabled={override !== "wet"}
      change={value => change({ ...route, rain_age_override_hours: value })} />
  </div>;
  return <div className="road-condition-editor">
    <Chart title="Road condition" unit="" series={series} range={roadRange} ticks={[0, 1]} tickLabel={roadLabel} length={route.length_m}
      help={roadHelp} disabled={!!override} actions={overrideControls}
      cursor={cursor} zoom={zoom}
      pointerDown={editable ? down : undefined}>
      {editable && points.map(point => {
        const dragged = drag?.original === point.distance_m ? drag.to : null;
        const distance = dragged ? dragged.distance : point.distance_m;
        const value = roadValue(dragged ? dragged.condition : point.road_condition!);
        if (!visibleIn(distance, zoom.view)) return null;
        return <button type="button" key={point.distance_m}
          className={`marker ${form?.original === point.distance_m ? "selected" : ""}`} data-distance={point.distance_m}
          style={{ left: `${percentIn(distance, zoom.view)}%`, top: `${100 * (roadRange[1] - value) / (roadRange[1] - roadRange[0])}%`, "--marker": chartColors[1] } as CSSProperties}
          aria-label={`Edit road condition at ${number(point.distance_m, 3)} m`}
          onClick={event => {
            if (event.detail !== 0) return;
            const box = event.currentTarget.getBoundingClientRect();
            setForm({ distance: point.distance_m, condition: point.road_condition!, age: point.rain_age_hours ?? null,
              original: point.distance_m, anchor: { x: box.left, y: box.bottom } });
          }} />;
      })}
    </Chart>
    {issue && !form && <p role="alert" className="error">{issue}</p>}
    {form && editable && <form className="point-editor panel" style={beside(form.anchor, "--point-top", 300, 360)} onSubmit={event => {
      event.preventDefault();
      if (apply(form.original, form)) setForm(null);
    }}>
      <div className="heading"><h3>{form.original === null ? "Add road condition" : "Edit road condition"}</h3>
        <IconButton icon={X} label="Close road condition editor" onClick={() => { setForm(null); setIssue(""); }} /></div>
      <Numeric label="Distance (m)" value={form.distance} min={0} max={route.length_m} disabled={form.original === 0}
        help="Where this road condition starts, in metres from the start of the route. It holds until the next point. The first point is always at 0."
        change={distance => { if (distance !== null) setForm({ ...form, distance }); }} />
      <InputField label="Road condition" help="Dry or wet from this point on. A wet road lowers grip, which limits braking and cornering. Set the wet grip in Simulation → Road & weather."><select value={form.condition} onChange={event => {
        const condition = event.target.value as RoadCondition;
        setForm({ ...form, condition, age: condition === "wet" ? form.age : null });
      }}><option value="dry">Dry</option><option value="wet">Wet</option></select></InputField>
      <RainAgeInput label="Rain age (h)" value={form.age} disabled={form.condition !== "wet"} change={age => setForm({ ...form, age })} />
      {issue && <p role="alert" className="error">{issue}</p>}
      <div className="actions">
        {form.original !== null && <button type="button" className="danger" onClick={() => { if (apply(form.original, null)) setForm(null); }}>Delete</button>}
        <button className="primary" type="submit">Apply point</button>
      </div>
    </form>}
  </div>;
}

function RainAgeInput({ label, value, disabled, change }: {
  label: string; value: number | null; disabled: boolean; change: (value: number | null) => void;
}) {
  return <Numeric label={label} value={value} min={0} max={168} dismiss disabled={disabled} change={change}
    help="Hours since the rain stopped. Blank or 0 means the road is fully wet. Grip comes back in a straight line over the drying time in Simulation → Road & weather." />;
}
