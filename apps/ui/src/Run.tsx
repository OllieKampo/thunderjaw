import { useState } from "react";
import { Choice, Row, Section, Wide } from "./parts";
import { type Session, useSession } from "./session";
import { Facts, Seed } from "./settings";
import type { Driver, Stage } from "./stage";
import { formatComparison, formatFile } from "./text";

export interface RobotProps {
  session: Session;
  stage: Stage;
  /** By its place in the stage's list. */
  robot: number;
}

/** The run as a whole: what it is set to, who drives in it, and whether it repeats. */
export function Run({ session, stage, robot }: RobotProps) {
  const recording = useSession(session, ({ frame }) => frame?.recording);
  const openings = useSession(session, ({ openings }) => openings);
  return (
    <Section title="Run">
      <Seed session={session} />
      <Facts facts={[stage.length]} set={(_, to) => session.change({ length: to })} />
      {recording && <Row name="Recording">{recording}</Row>}
      <WhoDrives {...{ session, stage, robot }} />
      <Compare session={session} />
      <Save key={openings} session={session} />
      <Wide
        label="Settings as in the file"
        off={stage.asInTheFile}
        press={() => session.change("asInTheFile")}
      />
    </Section>
  );
}

const DRIVERS: [Driver, string, string][] = [
  ["script", "Script", "The orders of the scenario's script"],
  ["person", "You, by the arrow keys", "The script's orders are left out"],
];

/** Hands the selected robot to the person, or back to the script. */
function WhoDrives({ session, stage, robot }: RobotProps) {
  const about = stage.robots[robot];
  return (
    about && (
      <>
        <h3>Who drives the {about.name}</h3>
        <Choice
          label="Who drives"
          options={DRIVERS}
          chosen={about.driver}
          choose={(to) => session.handOver(robot, to)}
        />
        {about.driver === "person" && (
          <p className="note">
            It goes while you hold an arrow, and at full speed with Shift.
          </p>
        )}
      </>
    )
  );
}

/** Runs it once more without the window, and says what came of it. */
function Compare({ session }: { session: Session }) {
  const isBusy = useSession(session, ({ frame }) => frame?.compared?.is === "busy");
  const says = useSession(session, ({ frame }) => {
    const compared = frame?.compared;
    return compared && formatComparison(compared);
  });
  return (
    <>
      <Wide
        label="Run headless and compare"
        off={isBusy}
        press={() => session.compare()}
      />
      {/* It is there from the start, or no screen reader would hear of it. */}
      <output className="note">{says}</output>
    </>
  );
}

/** Saves what is on screen as a file that gives the same run by itself. */
function Save({ session }: { session: Session }) {
  const [file, note] = useState<string>();
  return (
    <>
      <Wide
        label="Save as a scenario…"
        press={async () => note((await session.save()) ?? file)}
      />
      <output className="note" title={file}>
        {file && `Saved as ${formatFile(file)}.`}
      </output>
    </>
  );
}
