import { partOf } from "./marks";
import { Row, Section, Wide } from "./parts";
import { Comparison, isComparing } from "./Run";
import { ENDINGS } from "./Scenarios";
import { type Session, useSession } from "./session";
import type { Recording as Recorded, Stage } from "./stage";
import { formatFact, formatFile, formatSetting } from "./text";

interface Props {
  session: Session;
  stage: Stage;
}

/** What is known of the recording as a whole, and whether another is the same. */
export function Recording({ session, stage }: Props) {
  const { recording, seed } = stage;
  return (
    recording && (
      <Section title="This recording">
        <Row name="File">
          {recording.file ? formatFile(recording.file) : "the run in World"}
        </Row>
        <Row name="Seed">{seed}</Row>
        <Row name="Written by">Thunderjaw {recording.thunderjaw}</Row>
        <Row name="On">{recording.builtFor}</Row>
        <Row name="Length">{lengthOf(recording, stage)}</Row>
        <Row name="Verdict">{verdictOf(recording)}</Row>
        <Compare session={session} />
      </Section>
    )
  );
}

/** Two ways to compare it, and the way to where the two part. */
function Compare({ session }: { session: Session }) {
  const { replay } = session;
  const isBusy = useSession(replay, isComparing);
  const step = useSession(replay, ({ frame }) => partOf(frame?.compared)?.step);
  return (
    <>
      <Wide label="Run again and compare" off={isBusy} press={() => replay.compare()} />
      <Wide
        label="Compare with another log…"
        off={isBusy}
        press={() => session.compareWith()}
      />
      <Comparison session={replay} />
      {step !== undefined && (
        <Wide label="Go to where they part" press={() => replay.jump({ to: step })} />
      )}
    </>
  );
}

function lengthOf({ is, length }: Recorded, stage: Stage): string {
  const isWhole = is === "passed" || is === "failed" || is === "over";
  const all = `of ${formatFact(stage.length)}`;
  return `${formatSetting(length)} s${isWhole ? ", whole" : ` ${all}`}`;
}

function verdictOf({ is, results }: Recorded): string {
  const [says, , why] = ENDINGS[is];
  const passed = results.filter(({ passed }) => passed).length;
  return results.length > 0
    ? `${says.toLowerCase()}, ${passed} of ${results.length}`
    : (why ?? says);
}
