import { Search } from "lucide-react";
import { useEffect, useRef, useState } from "react";
import type { ReactNode } from "react";
import { api } from "./model";
import type { Spot } from "./routemap";

export type Endpoint = Spot & { label: string };

export function AddressSearch({ label, icon, selected, near, pick, disabled, focus }: {
  label: string; icon?: ReactNode; selected: Endpoint | null; near?: Spot | null;
  /** Reports when focus enters (true) or leaves (false) the field and its matches. */
  focus?: (inside: boolean) => void;
  pick: (endpoint: Endpoint) => void; disabled: boolean;
}) {
  const [query, setQuery] = useState("");
  const [matches, setMatches] = useState<Endpoint[]>([]);
  const [message, setMessage] = useState("");
  const [searching, setSearching] = useState(false);
  const request = useRef<AbortController | null>(null);

  function reset() {
    request.current?.abort();
    setMatches([]);
    setMessage("");
    setSearching(false);
  }

  useEffect(() => {
    reset();
    setQuery(selected?.label ?? "");
    return () => request.current?.abort();
  }, [selected]);

  async function search() {
    const text = query.trim();
    if (text.length < 3 || disabled || searching) return;
    reset();
    const lookup = new AbortController();
    request.current = lookup;
    setSearching(true);
    try {
      const reply = await api<{ matches: Endpoint[] }>("/routes/search", "POST", { query: text, near: near ? {
        latitude: Math.round(near.lat * 10) / 10, longitude: Math.round(near.lng * 10) / 10,
      } : null }, lookup.signal);
      if (lookup.signal.aborted) return;
      setMatches(reply.matches);
      if (!reply.matches.length) setMessage("No matches. Try adding a city or postcode, or paste coordinates like -25.59629, -49.40125.");
    } catch (problem) {
      if (!lookup.signal.aborted) setMessage((problem as Error).message);
    } finally {
      if (!lookup.signal.aborted) setSearching(false);
    }
  }

  return <form className="address-search" onSubmit={event => { event.preventDefault(); void search(); }}
    onFocus={() => focus?.(true)}
    onBlur={event => { if (!event.currentTarget.contains(event.relatedTarget)) focus?.(false); }}>
    <label><span className="point-label">{icon}{label}</span>
      <input type="search" placeholder="Address, place or coordinates" value={query} maxLength={200} disabled={disabled}
        onChange={event => { reset(); setQuery(event.target.value); }} />
    </label>
    <button type="submit" className="icon-button" aria-label={`Search ${label.toLowerCase()}`} title="Search"
      disabled={disabled || searching || query.trim().length < 3}>
      {searching ? <span className="spinner" aria-hidden="true" /> : <Search aria-hidden="true" />}</button>
    {message && <small role="status">{message}</small>}
    {matches.length > 0 && <ul aria-label={`${label} matches`}>{matches.map(match =>
      <li key={`${match.lat},${match.lng},${match.label}`}>
        <button type="button" disabled={disabled} onClick={() => pick(match)}>{match.label}</button>
      </li>)}</ul>}
  </form>;
}
