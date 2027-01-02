import { Row, Section } from "./parts";
import { ENDINGS } from "./Scenarios";
import type { Recording as Recorded, Stage } from "./stage";
import { formatFact, formatFile, formatSetting } from "./text";

/** What is known of the recording as a whole. */
export function Recording({ stage }: { stage: Stage }) {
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
      </Section>
    )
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
