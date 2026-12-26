import { X } from "lucide-react";
import { Check, Field as InputField, IconButton, Numeric } from "../inputs";
import { number, speedTargetAt } from "../model";
import type { Route, RouteEvent, Settings } from "../model";
import { eventKinds } from "../routemap";
import { beside } from "./pointer";
import type { Anchor } from "./pointer";
import { LightTiming } from "./timing";
import { amberFromLimit, isUncertain, waveMembers } from "./waves";

/** An event open in the form. `index` is null for a new one. */
export type EditedEvent = { index: number | null; form: RouteEvent; anchor: Anchor; waveSpeed: number; issue: string };

export const newLight = (distance: number): RouteEvent => ({
  distance_m: distance, kind: "traffic_light", mode: "probabilistic", cycle_s: null, green_share: null, source: "",
});

export function EventForm({ editing, edit, route, settings, save, leaveWave, remove }: {
  editing: EditedEvent; edit: (editing: EditedEvent | null) => void; route: Route; settings: Settings;
  save: () => void; leaveWave: () => void; remove: () => void;
}) {
  const { index, form, issue } = editing;
  const patch = (values: Partial<RouteEvent>) => edit({ ...editing, form: { ...form, ...values } });
  const stored = index === null ? null : route.events[index];
  const members = stored?.wave ? waveMembers(route.events, stored.wave) : [];
  const isHead = members[0]?.index === index;
  // A wave runs the timing of its head, so the other members have none to edit.
  const ownTiming = isUncertain(form) && (!stored?.wave || isHead);
  const cycle = form.cycle_s ?? settings.traffic_light_cycle_s;
  const share = form.green_share ?? settings.traffic_light_green_share;

  function changeKind(kind: RouteEvent["kind"]) {
    const { distance_m, source } = form;
    // Back to a light: the edited one returns with its timing and its wave.
    const next: RouteEvent = kind !== "traffic_light" ? { distance_m, kind, wait_s: kind === "stop_sign" ? settings.stop_sign_wait_s : 0, source }
      : stored?.kind === "traffic_light" ? { ...stored, distance_m } : newLight(distance_m);
    edit({ ...editing, form: next });
  }

  return <form className="panel controls event-editor" style={beside(editing.anchor, "--event-top", 320, 480)}
    onSubmit={event => { event.preventDefault(); save(); }}>
    <div className="heading"><h3>{index === null ? "Add route event" : eventKinds[form.kind].label}</h3>
      <IconButton icon={X} label="Close event editor" onClick={() => edit(null)} /></div>
    <Numeric label="Distance (m)" value={form.distance_m} min={0} max={route.length_m} help="Where the event sits, in metres from the start of the route."
      change={value => { if (value !== null) patch({ distance_m: value }); }} />
    <InputField label="Event type" help="Traffic light: the driver may have to stop, depending on its colour. Stop sign: the driver always stops for its wait. Give way and level crossing: kept for reference; the plan does not slow down for them yet.">
      <select value={form.kind} onChange={event => changeKind(event.target.value as RouteEvent["kind"])}>
        {Object.entries(eventKinds).map(([kind, { label }]) => <option key={kind} value={kind}>{label}</option>)}</select></InputField>
    {form.kind === "traffic_light" && <InputField label="Signal state" help="Probabilistic: the light cycles green, amber, red, and the driver only learns its colour on seeing it. The plan prepares for every colour, weighted by how long each lasts. Always open: the driver never stops here. Always closed: the driver always stops and waits.">
      <select value={form.mode} onChange={event => patch({ mode: event.target.value as RouteEvent["mode"] })}>
        <option value="probabilistic">Probabilistic</option><option value="open">Always open</option><option value="closed">Always closed</option>
      </select></InputField>}
    {form.kind === "traffic_light" && stored?.wave && <>
      <p className="muted">{isHead
        ? `Head of wave ${stored.wave} with ${members.length} lights. Its timing applies to all of them.`
        : `In wave ${stored.wave}. It runs the timing of the head light at ${number(members[0].item.distance_m)} m.`}</p>
      <Numeric label="Wave speed (km/h)" value={editing.waveSpeed} min={5} max={180} step={1}
        help="The speed a driver holds to meet green at every light of the wave after the head light."
        change={value => value !== null && edit({ ...editing, waveSpeed: value })} />
    </>}
    {ownTiming && <>
      <div className="form-grid">
        <Numeric label="Cycle (s)" help="The whole cycle: green, then amber, then red." value={cycle} min={30} max={300}
          change={value => value !== null && patch({ cycle_s: value, probability_closed: null })} />
        <Check label="Countdown display" checked={form.countdown ?? false}
          help="The light shows the seconds left in its colour. The driver then knows exactly when it will change and can time the arrival. Without it the driver sees only the colour."
          change={countdown => patch({ countdown })} />
      </div>
      <InputField label="Timing" help="Drag the two handles to set how long the light is green and amber. Red is the rest of the cycle. Amber blank follows the speed limit. Arriving at a random moment, the chance of red is the share that is not green.">
        <LightTiming cycle={cycle} share={share}
          amber={form.amber_s ?? amberFromLimit(speedTargetAt(route, "max_speed_mps", form.distance_m))}
          change={next => patch({ ...(next.share !== undefined ? { green_share: next.share } : { amber_s: next.amber }), probability_closed: null })} />
      </InputField>
      {form.amber_s != null && <div className="light-action">
        <button type="button" onClick={() => patch({ amber_s: null })}>Auto amber</button>
      </div>}
    </>}
    {form.kind === "traffic_light" && form.mode === "closed" && <Numeric label="Wait if closed (s)"
      help="Seconds the driver waits at this light before driving on. The default is half of the time that is not green."
      value={form.wait_s ?? (form.cycle_s != null ? form.cycle_s * (1 - share) / 2 : settings.traffic_light_wait_s)} min={0} max={600}
      change={value => value !== null && patch({ wait_s: value })} />}
    {form.kind === "stop_sign" && <Numeric label="Wait (s)" help="Seconds stopped at this sign before driving on." value={form.wait_s ?? settings.stop_sign_wait_s} min={0} max={600}
      change={value => value !== null && patch({ wait_s: value })} />}
    {form.source && <small>Source {form.source}</small>}
    {issue && <p className="error" role="alert">{issue}</p>}
    <div className="actions">
      {index !== null && <button type="button" className="danger" onClick={remove}>Delete</button>}
      {stored?.wave && <button type="button" onClick={leaveWave}>Leave wave</button>}
      <button type="submit" className="primary">Apply event</button></div>
  </form>;
}
