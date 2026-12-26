import type { RouteEvent, Wave } from "../model";

/** Amber time from the posted limit, as the solver takes it: 3 s up to 40 km/h, 4 s to 60, 5 s above. */
export const amberFromLimit = (limit: number | null) =>
  limit == null || limit <= 40 / 3.6 ? 3 : limit <= 60 / 3.6 ? 4 : 5;

/** A light whose colour is only known on seeing it. */
export const isUncertain = (event: RouteEvent) => event.kind === "traffic_light" && event.mode === "probabilistic";

export const waveColors = ["#a78bfa", "#60a5fa", "#e879f9", "#38bdf8", "#c084fc"];

/** The lights of one wave in route order. */
export const waveMembers = (events: RouteEvent[], name: string) =>
  events
    .map((item, index) => ({ item, index }))
    .filter(entry => entry.item.wave === name)
    .sort((left, right) => left.item.distance_m - right.item.distance_m);

/** Two lights of one wave must sit more than 30 m apart. */
const waveSpacingOk = (events: RouteEvent[], name: string) =>
  waveMembers(events, name).every(
    (entry, index, members) => index === 0 || entry.item.distance_m - members[index - 1].item.distance_m > 30,
  );

/** The timing fields of a light. In a wave only the head carries them. */
const timingOf = ({ cycle_s, green_share, amber_s, countdown, probability_closed }: Partial<RouteEvent>) => ({
  cycle_s: cycle_s ?? null, green_share: green_share ?? null, amber_s: amber_s ?? null,
  countdown: countdown ?? false, probability_closed: probability_closed ?? null,
});
const noTiming = timingOf({});
const carriesTiming = (item: RouteEvent) => Object.values(timingOf(item)).some(value => value !== null && value !== false);

/** After a move, hand each wave's timing to the light that now leads it. */
export function retimeWaves(events: RouteEvent[]) {
  let next = events;
  for (const name of new Set(events.flatMap(item => (item.wave ? [item.wave] : [])))) {
    const members = waveMembers(next, name).map(entry => entry.item);
    if (members.length < 2) continue;
    const timing = timingOf(members.find(carriesTiming) ?? {});
    next = next.map(item => item.wave !== name ? item : { ...item, ...(item === members[0] ? timing : noTiming) });
  }
  return next;
}

/** Tie lights together: the first keeps its timing and the others follow it. */
export function joinWave(events: RouteEvent[], waves: Wave[], indices: number[], wave: Wave) {
  for (const index of indices) ({ events, waves } = leaveWave(events, waves, index));
  const head = Math.min(...indices.map(index => events[index].distance_m));
  return {
    events: events.map((item, index) => !indices.includes(index) ? item
      : { ...item, wave: wave.name, ...(item.distance_m === head ? {} : noTiming) }),
    waves: [...waves, wave],
  };
}

/**
 * Take one light out of its wave. The timing follows the head: a non-head
 * keeps a copy, and when the head leaves the next member takes it over. A
 * wave with fewer than two lights disappears.
 */
export function leaveWave(events: RouteEvent[], waves: Wave[], index: number) {
  const name = events[index].wave;
  if (!name) return { events, waves };
  const [head, second] = waveMembers(events, name);
  const timing = timingOf(head.item);
  const next = events.map((item, i) => {
    if (i === index) return { ...item, wave: null, ...timing };
    return head.index === index && i === second.index ? { ...item, ...timing } : item;
  });
  if (waveMembers(next, name).length >= 2) return { events: next, waves };
  return {
    events: next.map(item => item.wave === name ? { ...item, wave: null } : item),
    waves: waves.filter(wave => wave.name !== name),
  };
}

function stopAtEndpoint(event: RouteEvent, length: number) {
  return (event.distance_m <= 0 || event.distance_m >= length) &&
    (event.kind === "stop_sign" || event.kind === "traffic_light" && event.mode !== "open");
}

/** Why events, sorted by distance, cannot stand where they are. Empty when they can. */
export function placementIssue(events: RouteEvent[], length: number) {
  if (events.some((item, index) => item.distance_m < 0 || item.distance_m > length ||
      index > 0 && item.distance_m - events[index - 1].distance_m < 5)) {
    return "Route events must be at least 5 m apart and within the route.";
  }
  if (events.some(item => stopAtEndpoint(item, length))) {
    return "Place this event between the start and finish so there is room to stop and continue.";
  }
  return events.some(item => item.wave && !waveSpacingOk(events, item.wave)) ? "Lights in a wave must be more than 30 m apart." : "";
}
