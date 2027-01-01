//! Where in a text a mistake is, and how that is shown.

use crate::Error;
use std::ops::Range;
use toml::Spanned;
use toml::de::{DeTable, DeValue};

/// A value of a parsed text, with the place it has there.
type Value<'i> = Spanned<DeValue<'i>>;

/// What a reader of TOML found wrong with a text, at its place in it.
pub(super) fn mistake(text: &str, error: &toml::de::Error) -> Error {
    let Some(span) = error.span() else {
        return Error::NotAScenario {
            line: None,
            reason: error.message().to_owned(),
        };
    };
    let span = the_number_itself(text, error.message(), &span).unwrap_or(span);
    mistake_at(text, span, error.message())
}

/// A mistake at this place, shown with its line:
///
/// ```text
/// line 19, column 23: unknown field `beems`, expected one of `beams`, ...
/// 19 | sensor = { lidar2 = { beems = 181 } }
///    |                       ^^^^^
/// ```
pub(super) fn mistake_at(text: &str, span: Range<usize>, what: &str) -> Error {
    let begin = text[..span.start].rfind('\n').map_or(0, |end| end + 1);
    let line = 1 + text[..begin].matches('\n').count();
    let shown = text[begin..].lines().next().unwrap_or_default();
    let before = text[begin..span.start].chars().count();
    // What goes on over several lines is marked to the end of its first.
    let marked = text[span].lines().next().unwrap_or_default();
    let marks = "^".repeat(marked.chars().count().max(1));
    let column = before + 1;
    let margin = " ".repeat(line.to_string().len());
    Error::NotAScenario {
        line: Some(line),
        reason: format!(
            "line {line}, column {column}: {what}\n{line} | {shown}\n{margin} | {:before$}{marks}",
            ""
        ),
    }
}

/// The place of the number that a message is about.
///
/// `core` looks at a shape or an order as a whole, so the reader gives the
/// place of that, and only the message names the number. In a saved file they
/// are on lines of their own.
fn the_number_itself(text: &str, message: &str, whole: &Range<usize>) -> Option<Range<usize>> {
    let (place, rest) = message.strip_prefix("number ")?.split_once(" of `")?;
    let (name, _) = rest.split_once('`')?;
    let table = DeTable::parse(text).ok()?;
    let mut values = table.get_ref().values();
    let found = named(values.find_map(|value| at(value, whole))?, name)?;
    // One of several, such as the third of a size, can have its own line too.
    let several = children(found).nth(place.parse::<usize>().ok()?.checked_sub(1)?);
    Some(several.unwrap_or(found).span())
}

/// The value that has this place. That of a table which a header begins is
/// the header.
fn at<'a, 'i>(value: &'a Value<'i>, place: &Range<usize>) -> Option<&'a Value<'i>> {
    if value.span() == *place {
        return Some(value);
    }
    children(value).find_map(|child| at(child, place))
}

/// The value with this name, in a table or in one that it holds.
fn named<'a, 'i>(value: &'a Value<'i>, name: &str) -> Option<&'a Value<'i>> {
    let here = value.get_ref().get(name);
    here.or_else(|| children(value).find_map(|child| named(child, name)))
}

fn children<'a, 'i>(value: &'a Value<'i>) -> Box<dyn Iterator<Item = &'a Value<'i>> + 'a> {
    match value.get_ref() {
        DeValue::Table(table) => Box::new(table.values()),
        DeValue::Array(array) => Box::new(array.iter()),
        _ => Box::new(std::iter::empty()),
    }
}
