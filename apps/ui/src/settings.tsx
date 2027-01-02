import { useEffect, useRef, useState } from "react";
import { Icon, Row } from "./parts";
import { type Session, useSession } from "./session";
import type { Fact } from "./stage";
import { formatFact } from "./text";

/**
 * A value, or what the person wants it to be until Rust has made it so. What
 * they want is forgotten by `want(undefined)`.
 */
function useWanted<T>(value: T): [T, (wanted: T | undefined) => void] {
  const [wanted, want] = useState<T>();
  // biome-ignore lint/correctness/useExhaustiveDependencies: whoever set it, what was wanted is over once it is another one
  useEffect(() => want(undefined), [value]);
  return [wanted ?? value, want];
}

interface SliderProps {
  fact: Fact;
  range: NonNullable<Fact["range"]>;
  /** Sets it, and says whether that was done. */
  set: (to: number) => Promise<boolean>;
}

/**
 * A setting that can be changed. It is as the slider says only once that is let
 * go, for the run then starts again behind what is seen.
 */
export function Slider({ fact, range, set }: SliderProps) {
  const [value, want] = useWanted(fact.value[0] ?? range.from);
  const slider = useRef<HTMLInputElement>(null);
  useEffect(() => {
    // React's own `onChange` comes with every move of it.
    const letGo = async () => {
      if (!(await set(Number(slider.current?.value)))) {
        want(undefined);
      }
    };
    const { current } = slider;
    current?.addEventListener("change", letGo);
    return () => current?.removeEventListener("change", letGo);
  });
  const { from, to, step } = range;
  const says = formatFact({ ...fact, value: [value] });
  const part = `${(100 * (value - from)) / (to - from || 1)}%`;
  return (
    <>
      <Row name={fact.name}>{says}</Row>
      <input
        ref={slider}
        type="range"
        className="slider"
        style={{ "--part": part } as React.CSSProperties}
        aria-label={fact.name}
        aria-valuetext={says}
        min={from}
        max={to}
        step={step}
        value={value}
        onChange={({ target }) => want(Number(target.value))}
      />
    </>
  );
}

interface FactsProps {
  facts: Fact[];
  /** Whether they change all the while. */
  isLive?: boolean;
  /** Sets the one of this name, and says whether that was done. */
  set?: ((name: string, to: number) => Promise<boolean>) | undefined;
}

/** What there is to know, with a slider for what can be set. */
export function Facts({ facts, isLive, set }: FactsProps) {
  return facts.map((fact) => {
    const { name, range } = fact;
    return set && range ? (
      <Slider key={name} {...{ fact, range }} set={(to) => set(name, to)} />
    ) : (
      <Row key={name} name={name}>
        {formatFact(fact, isLive)}
      </Row>
    );
  });
}

/** The seed of the run, to type or to take another one. */
export function Seed({ session }: { session: Session }) {
  const seed = useSession(session, ({ stage }) => stage?.seed ?? "");
  const [typed, want] = useWanted(seed);
  const take = async () => {
    const wanted = typed.trim().replace(/^0+(?=\d)/, "");
    if (wanted === seed || !(await session.change({ seed: wanted }))) {
      want(undefined);
    }
  };
  return (
    <div className="row seed">
      <span>Seed</span>
      <input
        type="text"
        inputMode="numeric"
        aria-label="Seed"
        value={typed}
        onChange={({ target }) => want(target.value)}
        onBlur={take}
        onKeyDown={({ key, currentTarget }) => {
          if (key === "Enter") {
            currentTarget.blur();
          } else if (key === "Escape") {
            want(undefined);
          }
        }}
      />
      <Icon label="Next seed" small press={() => session.change("nextSeed")}>
        <path d="M1.5 1.5h13v13h-13z" />
        <path d="M5 4.5v1M11 4.5v1M8 7.5v1M5 10.5v1M11 10.5v1" />
      </Icon>
    </div>
  );
}
