import type { ReactNode } from "react";

interface IconProps {
  label: string;
  /** The one that is used most, in the colour of controls. */
  main?: boolean;
  /** Small, for the heading of a panel. */
  small?: boolean;
  /** Whether what it does is being done. */
  on?: boolean;
  off?: boolean;
  press: () => void;
  /** Lines in a square of 16. */
  children: ReactNode;
}

/** A button with a picture on it. */
export function Icon({ label, main, small, on, off, press, children }: IconProps) {
  const looks = [main && "main", small && "small", on && "on"].filter(Boolean);
  return (
    <button
      type="button"
      className={`icon ${looks.join(" ")}`}
      aria-label={label}
      title={label}
      disabled={off}
      onClick={press}
    >
      <svg viewBox="0 0 16 16" aria-hidden="true">
        {children}
      </svg>
    </button>
  );
}

interface WideProps {
  /** What it does, in words. */
  label: string;
  /** The one that is used most, in the colour of controls. */
  main?: boolean;
  off?: boolean;
  press: () => void;
}

/** A button with words on it, as wide as what it is in. */
export function Wide({ label, main, off, press }: WideProps) {
  return (
    <button
      type="button"
      className={main ? "wide main" : "wide"}
      aria-label={label}
      disabled={off}
      onClick={press}
    >
      {label}
    </button>
  );
}

/** A part of a side panel, with its heading. */
export function Section({
  title,
  aside,
  children,
}: {
  title: string;
  /** What is at the other end of the heading. */
  aside?: ReactNode;
  children?: ReactNode;
}) {
  return (
    <section className="section" aria-label={title}>
      <h2>
        {title}
        {aside}
      </h2>
      {children}
    </section>
  );
}

/** What something is called, and how much or what it is. */
export function Row({ name, children }: { name: string; children: ReactNode }) {
  return (
    <div className="row">
      <span>{name}</span>
      <output>{children}</output>
    </div>
  );
}

/** A list that one thing is picked from. */
export function Pick<T extends string | number>({
  label,
  className = "",
  options,
  chosen,
  off,
  choose,
}: {
  label: string;
  className?: string;
  options: readonly (readonly [T, string])[];
  chosen: T;
  off?: boolean;
  choose: (option: T) => void;
}) {
  return (
    <span className={`pick ${className}`}>
      <select
        aria-label={label}
        title={label}
        disabled={off}
        value={options.findIndex(([option]) => option === chosen)}
        onChange={({ target }) => {
          const option = options[Number(target.value)];
          if (option) {
            choose(option[0]);
          }
        }}
      >
        {options.map(([, name], index) => (
          <option key={name} value={index}>
            {name}
          </option>
        ))}
      </select>
    </span>
  );
}

interface ChoiceProps<T> {
  label: string;
  /** Each with what it says, and what it does. */
  options: readonly (readonly [T, string, string])[];
  chosen: T;
  choose: (option: T) => void;
}

/** A few buttons, one of which is on. */
export function Choice<T>({ label, options, chosen, choose }: ChoiceProps<T>) {
  return (
    <fieldset className="choice" aria-label={label}>
      {options.map(([option, name, what]) => (
        <button
          type="button"
          className="option"
          key={name}
          aria-label={name}
          aria-pressed={option === chosen}
          title={what}
          onClick={() => choose(option)}
        >
          {name}
        </button>
      ))}
    </fieldset>
  );
}
