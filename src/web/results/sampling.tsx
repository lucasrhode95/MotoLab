import { Dices } from "lucide-react";
import { useState } from "react";
import { Balloon, Numeric } from "../inputs";
import { api } from "../model";
import type { SignalSpread, Trip } from "../model";

export type SampledTrip = Trip & { signal_spread: SignalSpread };

/** Opens another of the run's saved trips, each with its own light timings. */
export function Sampling({ path, bankSize, firstSeed, shown, open }: {
  path: string; bankSize: number; firstSeed: number;
  /** The trip drawn last, if any. */
  shown?: SampledTrip; open: (trip: SampledTrip) => void;
}) {
  const [draws, setDraws] = useState(bankSize);
  const [typedSeed, setTypedSeed] = useState<number>();
  const [drawing, setDrawing] = useState(false);
  const [error, setError] = useState("");
  const seed = typedSeed ?? shown?.signal_seed ?? firstSeed;
  // Seeds are 32-bit and wrap around.
  const indexOf = (value: number) => (value - firstSeed + 2 ** 32) % (2 ** 32);
  const saved = indexOf(seed) < bankSize;

  async function load(index: number) {
    setDrawing(true); setError("");
    try {
      open(await api<SampledTrip>(`${path}/signal-draw/${index}?draws=${draws}`));
      setTypedSeed(undefined);
    } catch (problem) { setError((problem as Error).message); }
    finally { setDrawing(false); }
  }
  function drawAgain() {
    const current = indexOf(shown?.signal_seed ?? firstSeed);
    void load((current + 1 + Math.floor(Math.random() * (bankSize - 1))) % bankSize);
  }
  return <>
    <Balloon label="Sampling settings" trigger="Sampling settings">
      <form className="controls" onSubmit={event => { event.preventDefault(); void load(indexOf(seed)); }}>
        <Numeric label="Seed" help="Picks which saved trip to show. The same seed always gives the same light timings." value={seed} min={0} max={4294967295} step={1} disabled={drawing}
          change={value => { if (value !== null) setTypedSeed(value); }} />
        <Numeric label="Sampled trips" help="How many saved trips the spread and Draw again use, starting at the seed. Fewer trips give a rougher spread." value={draws} min={1} max={bankSize} step={1} disabled={drawing}
          change={value => { if (value !== null) setDraws(value); }} />
        <small>This run saved {bankSize} consecutive seeds starting at {firstSeed}.</small>
        {!saved && <small className="warning">That seed is outside this run's saved bank.</small>}
        <button type="submit" disabled={drawing || !saved}>Apply sampling</button>
      </form>
    </Balloon>
    <button type="button" disabled={drawing || bankSize < 2} onClick={drawAgain}>
      <Dices aria-hidden="true" />{drawing ? "Opening trip…" : "Draw again"}
    </button>
    {error && <small className="error" role="alert">{error}</small>}
  </>;
}
