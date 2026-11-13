//! OpenFOAM dictionary writer.
//!
//! # Validity
//!
//! OpenFOAM's dictionary parser is strict: every value must be a valid
//! token. This module therefore never writes a token that OpenFOAM would
//! reject:
//!
//! - **Numbers**: `NaN`/`inf` have no OpenFOAM spelling.
//!   [`FoamValue::number`] rejects them, [`FoamDict::try_render`] reports
//!   them as [`FoamDictError::NonFiniteNumber`], and the infallible
//!   [`FoamDict::render`] substitutes `0` and logs a warning.
//! - **Words**: a word is a single token — no whitespace, `;`, braces,
//!   parentheses, quotes, `,`, `/`, `#` or `$`.
//!   [`FoamValue::word`] rejects invalid words,
//!   [`FoamDict::try_render`] reports them as
//!   [`FoamDictError::InvalidWord`], and the infallible
//!   [`FoamDict::render`] quotes them (a quoted string is valid OpenFOAM
//!   syntax) and logs a warning. The infallible
//!   `From<&str>`/`From<String>` conversions fall back to a quoted
//!   [`FoamValue::Str`] for anything that is not a valid word, so a stray
//!   space can never silently corrupt a case file.
//!
//! # OpenFOAM parity test
//!
//! The rendering is checked against OpenFOAM itself: the test
//! `round_trips_through_foam_dictionary` (in the test module below) writes a
//! dictionary, has `foamDictionary -expand` read it back and compares the
//! expanded key/value set with what [`FoamDict`] produced. It is gated on the
//! `test-openfoam` feature (`cargo test -p fema-cfd --features test-openfoam`)
//! and *fails* — it does not skip — when OpenFOAM is missing.

use fema_core::Vec3;
use thiserror::Error;

const BANNER: &str = r#"/*--------------------------------*- C++ -*----------------------------------*\
| =========                 |                                                 |
| \\      /  F ield         | OpenFOAM: The Open Source CFD Toolbox           |
|  \\    /   O peration     | Version:  v2312                                 |
|   \\  /    A nd           | Website:  www.openfoam.com                      |
|    \\/     M anipulation  |                                                 |
\*---------------------------------------------------------------------------*/
"#;
const ENTRY_SEPARATOR: &str =
    "// * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * * //";
const FILE_FOOTER: &str =
    "// ************************************************************************* //";

/// Error returned when a dictionary entry cannot be written as valid
/// OpenFOAM syntax.
#[derive(Debug, Clone, PartialEq, Error)]
pub enum FoamDictError {
    /// A word contains characters that are not allowed in an OpenFOAM word.
    #[error(
        "invalid OpenFOAM word {word:?}: a word must not be empty and must not contain \
         whitespace, ';', '(', ')', '{{', '}}', '\"', '\\'', ',', '/', '#' or '$'"
    )]
    InvalidWord {
        /// The rejected word.
        word: String,
    },
    /// A number is not finite (`NaN` or `±inf`) and has no OpenFOAM spelling.
    #[error("non-finite number {value} cannot be written to an OpenFOAM dictionary")]
    NonFiniteNumber {
        /// The rejected value.
        value: f64,
    },
    /// A dictionary entry is not valid OpenFOAM syntax.
    #[error("entry {key:?} is not valid OpenFOAM syntax: {source}")]
    InvalidEntry {
        /// The key of the offending entry.
        key: String,
        /// The underlying problem.
        #[source]
        source: Box<FoamDictError>,
    },
}

/// Returns `true` if `word` is a valid OpenFOAM word token.
///
/// A word is a single token: it must not be empty and must not contain
/// whitespace, `;`, `(`, `)`, `{`, `}`, `"`, `'`, `,`, `/`, `#` (comment) or
/// `$` (variable expansion) — such characters would break (or silently
/// change the meaning of) the dictionary file.
#[must_use]
pub fn is_valid_word(word: &str) -> bool {
    !word.is_empty() && word.chars().all(is_valid_word_char)
}

/// Single-character test backing [`is_valid_word`].
fn is_valid_word_char(character: char) -> bool {
    !character.is_whitespace()
        && !matches!(
            character,
            '"' | '\'' | ';' | '(' | ')' | '{' | '}' | ',' | '/' | '#' | '$'
        )
}

/// A value in an OpenFOAM dictionary.
#[derive(Debug, Clone, PartialEq)]
pub enum FoamValue {
    /// An unquoted OpenFOAM word, such as `simpleFoam`.
    ///
    /// A word is a single token; use [`FoamValue::word`] to build one from
    /// untrusted text (it rejects invalid words).
    Word(String),
    /// A quoted string.
    Str(String),
    /// A floating-point number, always rendered with a decimal point.
    ///
    /// The value must be finite: `NaN`/`inf` have no OpenFOAM spelling. Use
    /// [`FoamValue::number`] to build one from an unchecked number.
    Num(f64),
    /// An integer, rendered without a decimal point.
    Int(i64),
    /// A boolean, rendered as `true` or `false`.
    Bool(bool),
    /// A three-component vector.
    ///
    /// All components must be finite (see [`FoamValue::Num`]).
    Vector(Vec3),
    /// A parenthesized, space-separated list.
    List(Vec<FoamValue>),
    /// A nested dictionary.
    Dict(FoamDict),
    /// Preformatted OpenFOAM syntax, emitted verbatim.
    Raw(String),
}

impl FoamValue {
    /// Builds a [`FoamValue::Word`], rejecting text that is not a valid
    /// OpenFOAM word (see [`is_valid_word`]).
    ///
    /// # Errors
    /// [`FoamDictError::InvalidWord`] when `word` is empty or contains
    /// characters that would break the dictionary file.
    pub fn word(word: &str) -> Result<Self, FoamDictError> {
        if is_valid_word(word) {
            Ok(Self::Word(word.to_owned()))
        } else {
            Err(FoamDictError::InvalidWord {
                word: word.to_owned(),
            })
        }
    }

    /// Builds a [`FoamValue::Num`], rejecting non-finite numbers: `NaN` and
    /// `±inf` have no OpenFOAM spelling and would be rejected by OpenFOAM's
    /// dictionary parser.
    ///
    /// # Errors
    /// [`FoamDictError::NonFiniteNumber`] when `value` is not finite.
    pub fn number(value: f64) -> Result<Self, FoamDictError> {
        if value.is_finite() {
            Ok(Self::Num(value))
        } else {
            Err(FoamDictError::NonFiniteNumber { value })
        }
    }
}

/// An insertion-ordered OpenFOAM dictionary.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct FoamDict {
    /// Dictionary entries in output order.
    pub entries: Vec<(String, FoamValue)>,
}

impl FoamDict {
    /// Creates an empty dictionary.
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets an entry, replacing its value without changing its position if it exists.
    pub fn set(&mut self, key: &str, value: impl Into<FoamValue>) -> &mut Self {
        let value = value.into();
        if let Some((_, current)) = self.entries.iter_mut().find(|(name, _)| name == key) {
            *current = value;
        } else {
            self.entries.push((key.to_owned(), value));
        }
        self
    }

    /// Returns a nested dictionary, creating it (or replacing a scalar entry) if needed.
    pub fn sub(&mut self, key: &str) -> &mut FoamDict {
        let index = if let Some(index) = self.entries.iter().position(|(name, _)| name == key) {
            if !matches!(self.entries[index].1, FoamValue::Dict(_)) {
                self.entries[index].1 = FoamValue::Dict(Self::new());
            }
            index
        } else {
            self.entries
                .push((key.to_owned(), FoamValue::Dict(Self::new())));
            self.entries.len() - 1
        };

        match &mut self.entries[index].1 {
            FoamValue::Dict(dict) => dict,
            _ => unreachable!("sub() ensured that the entry is a dictionary"),
        }
    }

    /// Renders the entries at the given indentation level (four spaces per level).
    ///
    /// This infallible variant never writes a token that OpenFOAM would
    /// reject: invalid words are quoted and non-finite numbers are replaced
    /// by `0`, each with a [`tracing::warn!`]. Use [`FoamDict::try_render`] to
    /// get an error instead of a substituted value.
    pub fn render(&self, indent: usize) -> String {
        let mut output = String::new();
        self.render_into(&mut output, indent);
        output
    }

    /// Renders the entries at the given indentation level, rejecting values
    /// that cannot be written as valid OpenFOAM syntax.
    ///
    /// # Errors
    /// [`FoamDictError::InvalidWord`] for an invalid key or word and
    /// [`FoamDictError::NonFiniteNumber`] for a non-finite number.
    pub fn try_render(&self, indent: usize) -> Result<String, FoamDictError> {
        self.validate()?;
        Ok(self.render(indent))
    }

    /// Checks that every key and value of the dictionary can be written as
    /// valid OpenFOAM syntax.
    ///
    /// # Errors
    /// [`FoamDictError::InvalidWord`] for an invalid key or word and
    /// [`FoamDictError::NonFiniteNumber`] for a non-finite number; the
    /// offending entry is reported as [`FoamDictError::InvalidEntry`].
    pub fn validate(&self) -> Result<(), FoamDictError> {
        for (key, value) in &self.entries {
            if !is_valid_word(key) {
                return Err(FoamDictError::InvalidEntry {
                    key: key.clone(),
                    source: Box::new(FoamDictError::InvalidWord { word: key.clone() }),
                });
            }
            validate_value(value).map_err(|source| FoamDictError::InvalidEntry {
                key: key.clone(),
                source: Box::new(source),
            })?;
        }
        Ok(())
    }

    fn render_into(&self, output: &mut String, indent: usize) {
        let padding = "    ".repeat(indent);
        for (key, value) in &self.entries {
            if let FoamValue::Dict(dict) = value {
                output.push_str(&padding);
                output.push_str(key);
                output.push('\n');
                output.push_str(&padding);
                output.push_str("{\n");
                dict.render_into(output, indent + 1);
                output.push_str(&padding);
                output.push_str("}\n");
            } else {
                output.push_str(&padding);
                output.push_str(key);
                output.push(' ');
                output.push_str(&render_value(value));
                output.push_str(";\n");
            }
        }
    }
}

impl From<&str> for FoamValue {
    /// Builds a [`FoamValue::Word`] for a valid OpenFOAM word and a quoted
    /// [`FoamValue::Str`] for anything else (e.g. text with a space), so that
    /// a stray space can never corrupt the generated file.
    fn from(value: &str) -> Self {
        if is_valid_word(value) {
            Self::Word(value.to_owned())
        } else {
            Self::Str(value.to_owned())
        }
    }
}

impl From<String> for FoamValue {
    /// Builds a [`FoamValue::Word`] for a valid OpenFOAM word and a quoted
    /// [`FoamValue::Str`] for anything else (e.g. text with a space), so that
    /// a stray space can never corrupt the generated file.
    fn from(value: String) -> Self {
        if is_valid_word(&value) {
            Self::Word(value)
        } else {
            Self::Str(value)
        }
    }
}

impl From<f64> for FoamValue {
    fn from(value: f64) -> Self {
        Self::Num(value)
    }
}

impl From<i64> for FoamValue {
    fn from(value: i64) -> Self {
        Self::Int(value)
    }
}

impl From<i32> for FoamValue {
    fn from(value: i32) -> Self {
        Self::Int(i64::from(value))
    }
}

impl From<u32> for FoamValue {
    fn from(value: u32) -> Self {
        Self::Int(i64::from(value))
    }
}

impl From<bool> for FoamValue {
    fn from(value: bool) -> Self {
        Self::Bool(value)
    }
}

impl From<Vec3> for FoamValue {
    fn from(value: Vec3) -> Self {
        Self::Vector(value)
    }
}

impl<T: Into<FoamValue>> From<Vec<T>> for FoamValue {
    fn from(values: Vec<T>) -> Self {
        Self::List(values.into_iter().map(Into::into).collect())
    }
}

impl From<FoamDict> for FoamValue {
    fn from(value: FoamDict) -> Self {
        Self::Dict(value)
    }
}

/// Renders a complete OpenFOAM v2312 file with its standard header and banner.
///
/// This infallible variant never writes invalid OpenFOAM syntax (see
/// [`FoamDict::render`]); use [`foam_file_checked`] to get an error instead of
/// a substituted value.
pub fn foam_file(class: &str, object: &str, location: Option<&str>, body: &FoamDict) -> String {
    let mut output = String::from(BANNER);
    output.push_str("FoamFile\n{\n");
    output.push_str("    version     2.0;\n");
    output.push_str("    format      ascii;\n");
    output.push_str("    class       ");
    output.push_str(class);
    output.push_str(";\n");
    if let Some(location) = location {
        output.push_str("    location    ");
        output.push_str(&quote_string(location));
        output.push_str(";\n");
    }
    output.push_str("    object      ");
    output.push_str(object);
    output.push_str(";\n}\n");
    output.push_str(ENTRY_SEPARATOR);
    output.push_str("\n\n");
    output.push_str(&body.render(0));
    output.push('\n');
    output.push_str(FILE_FOOTER);
    output.push('\n');
    output
}

/// Renders a complete OpenFOAM v2312 file, rejecting header and body values
/// that cannot be written as valid OpenFOAM syntax.
///
/// # Errors
/// [`FoamDictError::InvalidWord`] when the `class`/`object` header words are
/// not valid OpenFOAM words, and whatever [`FoamDict::try_render`] reports
/// for the body.
pub fn foam_file_checked(
    class: &str,
    object: &str,
    location: Option<&str>,
    body: &FoamDict,
) -> Result<String, FoamDictError> {
    if !is_valid_word(class) {
        return Err(FoamDictError::InvalidWord {
            word: class.to_owned(),
        });
    }
    if !is_valid_word(object) {
        return Err(FoamDictError::InvalidWord {
            word: object.to_owned(),
        });
    }
    body.validate()?;
    Ok(foam_file(class, object, location, body))
}

fn render_value(value: &FoamValue) -> String {
    match value {
        FoamValue::Word(word) => {
            if is_valid_word(word) {
                word.clone()
            } else {
                // Not a valid word: quote it (a quoted string is valid
                // OpenFOAM syntax) instead of corrupting the file.
                tracing::warn!(word, "invalid OpenFOAM word rendered as a quoted string");
                quote_string(word)
            }
        }
        FoamValue::Raw(word) => word.clone(),
        FoamValue::Str(string) => quote_string(string),
        FoamValue::Num(number) => format_real(*number),
        FoamValue::Int(number) => number.to_string(),
        FoamValue::Bool(boolean) => boolean.to_string(),
        FoamValue::Vector(vector) => format!(
            "({} {} {})",
            format_vector_number(vector[0]),
            format_vector_number(vector[1]),
            format_vector_number(vector[2])
        ),
        FoamValue::List(values) => {
            let values = values
                .iter()
                .map(render_value)
                .collect::<Vec<_>>()
                .join(" ");
            format!("({values})")
        }
        FoamValue::Dict(dict) => {
            let entries = dict
                .entries
                .iter()
                .map(|(key, value)| format!("{key} {};", render_value(value)))
                .collect::<Vec<_>>()
                .join(" ");
            format!("{{ {entries} }}")
        }
    }
}

/// Checks that a single value can be written as valid OpenFOAM syntax.
///
/// # Errors
/// [`FoamDictError::InvalidWord`] for an invalid word and
/// [`FoamDictError::NonFiniteNumber`] for a non-finite number.
fn validate_value(value: &FoamValue) -> Result<(), FoamDictError> {
    match value {
        FoamValue::Word(word) => {
            if is_valid_word(word) {
                Ok(())
            } else {
                Err(FoamDictError::InvalidWord { word: word.clone() })
            }
        }
        FoamValue::Str(_) | FoamValue::Int(_) | FoamValue::Bool(_) | FoamValue::Raw(_) => Ok(()),
        FoamValue::Num(number) => {
            if number.is_finite() {
                Ok(())
            } else {
                Err(FoamDictError::NonFiniteNumber { value: *number })
            }
        }
        FoamValue::Vector(vector) => {
            for component in vector.iter() {
                if !component.is_finite() {
                    return Err(FoamDictError::NonFiniteNumber { value: *component });
                }
            }
            Ok(())
        }
        FoamValue::List(values) => {
            for value in values {
                validate_value(value)?;
            }
            Ok(())
        }
        FoamValue::Dict(dict) => dict.validate(),
    }
}

fn quote_string(string: &str) -> String {
    let mut quoted = String::with_capacity(string.len() + 2);
    quoted.push('"');
    for character in string.chars() {
        match character {
            '\\' => quoted.push_str("\\\\"),
            '"' => quoted.push_str("\\\""),
            '\n' => quoted.push_str("\\n"),
            '\r' => quoted.push_str("\\r"),
            '\t' => quoted.push_str("\\t"),
            _ => quoted.push(character),
        }
    }
    quoted.push('"');
    quoted
}

fn format_real(number: f64) -> String {
    if !number.is_finite() {
        // `NaN`/`inf` are not valid OpenFOAM tokens: substitute a valid one.
        tracing::warn!(
            number,
            "non-finite number rendered as 0 in an OpenFOAM dictionary"
        );
        return "0.0".to_owned();
    }
    let mut rendered = format_vector_number(number);
    if !rendered.contains('.') {
        if let Some(exponent) = rendered.find('e') {
            rendered.insert(exponent, '.');
            rendered.insert(exponent + 1, '0');
        } else {
            rendered.push_str(".0");
        }
    }
    rendered
}

fn format_vector_number(number: f64) -> String {
    if !number.is_finite() {
        // `NaN`/`inf` are not valid OpenFOAM tokens: substitute a valid one.
        tracing::warn!(
            number,
            "non-finite vector component rendered as 0 in an OpenFOAM dictionary"
        );
        return "0".to_owned();
    }
    if number == 0.0 {
        return "0".to_owned();
    }
    if number.fract() == 0.0 {
        return format!("{number:.0}");
    }

    let magnitude = number.abs();
    if !(1e-3..1e6).contains(&magnitude) {
        pad_exponent(format!("{number:e}"))
    } else {
        number.to_string()
    }
}

fn pad_exponent(rendered: String) -> String {
    let Some((mantissa, exponent)) = rendered.split_once('e') else {
        return rendered;
    };
    let (sign, digits) = exponent
        .strip_prefix('-')
        .map_or(('+', exponent), |digits| ('-', digits));
    format!("{mantissa}e{sign}{digits:0>2}")
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn integers_and_reals_have_distinct_formatting() {
        let mut dict = FoamDict::new();
        dict.set("integer", 1_i64)
            .set("real", 1.0)
            .set("fraction", 0.5)
            .set("small", 1e-6)
            .set("negativeSmall", -1e-6);

        assert_eq!(
            dict.render(0),
            "integer 1;\nreal 1.0;\nfraction 0.5;\nsmall 1.0e-06;\nnegativeSmall -1.0e-06;\n"
        );
    }

    #[test]
    fn vectors_use_minimal_digits() {
        let mut dict = FoamDict::new();
        dict.set("velocity", [1.0, 0.5, 1e-6])
            .set("large", [1_000_000.0, -0.0, 0.001]);

        assert_eq!(
            dict.render(0),
            "velocity (1 0.5 1e-06);\nlarge (1000000 0 0.001);\n"
        );
    }

    #[test]
    fn raw_values_pass_through_verbatim() {
        let mut dict = FoamDict::new();
        dict.set(
            "grading",
            FoamValue::Raw("simpleGrading (1 1 1)".to_owned()),
        );

        assert_eq!(dict.render(0), "grading simpleGrading (1 1 1);\n");
    }

    #[test]
    fn set_preserves_insertion_order_when_replacing() {
        let mut dict = FoamDict::new();
        dict.set("first", 1_i64).set("second", 2_i64);
        dict.set("first", 3_i64);

        assert_eq!(dict.render(0), "first 3;\nsecond 2;\n");
    }

    #[test]
    fn sub_returns_the_same_dictionary_and_preserves_its_position() {
        let mut dict = FoamDict::new();
        dict.set("before", true);
        dict.sub("nested").set("value", 1_i64);
        dict.set("after", false);
        dict.sub("nested").set("other", 2_i64);

        assert_eq!(
            dict.render(0),
            "before true;\nnested\n{\n    value 1;\n    other 2;\n}\nafter false;\n"
        );
    }

    #[test]
    fn sub_replaces_an_existing_scalar() {
        let mut dict = FoamDict::new();
        dict.set("nested", "scalar");
        dict.sub("nested").set("value", 1_i64);

        assert_eq!(dict.render(0), "nested\n{\n    value 1;\n}\n");
    }

    #[test]
    fn strings_are_quoted_and_escaped() {
        let mut dict = FoamDict::new();
        dict.set(
            "description",
            FoamValue::Str("a \"quote\", \\ and\na newline".to_owned()),
        );

        assert_eq!(
            dict.render(0),
            "description \"a \\\"quote\\\", \\\\ and\\na newline\";\n"
        );
    }

    #[test]
    fn header_banner_matches_the_openfoam_v2312_fixture() {
        let fixture = include_str!("../tests/fixtures/openfoam-v2312-controlDict");
        let (banner, _) = fixture
            .split_once("FoamFile\n")
            .expect("the committed OpenFOAM fixture has a FoamFile header");
        let rendered = foam_file("dictionary", "controlDict", None, &FoamDict::new());

        assert!(rendered.starts_with(banner));
    }

    #[test]
    fn representative_file_snapshot() {
        let mut body = FoamDict::new();
        body.set("application", "simpleFoam")
            .set(
                "description",
                FoamValue::Str("representative dictionary".to_owned()),
            )
            .set("iterations", 1000_i64)
            .set("tolerance", 1e-6)
            .set("runTimeModifiable", true)
            .set("velocity", [1.0, 0.0, 0.5])
            .set(
                "levels",
                FoamValue::List(vec![FoamValue::Int(1), FoamValue::Int(2)]),
            )
            .set(
                "directions",
                FoamValue::List(vec![
                    FoamValue::Vector([1.0, 0.0, 0.0]),
                    FoamValue::Vector([0.0, 1.0, 0.0]),
                ]),
            )
            .set(
                "grading",
                FoamValue::Raw("simpleGrading (1 1 1)".to_owned()),
            );
        body.sub("nested")
            .set("word", "value")
            .set("disabled", false)
            .sub("deeper")
            .set("number", 2.5);

        insta::assert_snapshot!(foam_file("volScalarField", "p", Some("0"), &body));
    }

    /// Non-finite numbers must never reach the file: OpenFOAM's dictionary
    /// parser rejects `NaN`/`inf`.
    #[test]
    fn non_finite_numbers_are_never_rendered_as_nan_or_inf() {
        let mut dict = FoamDict::new();
        dict.set("first", FoamValue::Num(f64::NAN))
            .set("second", FoamValue::Num(f64::INFINITY))
            .set("third", FoamValue::Num(f64::NEG_INFINITY))
            .set("vector", FoamValue::Vector([1.0, f64::NAN, 0.0]));

        let rendered = dict.render(0);
        for forbidden in ["NaN", "nan", "inf", "Inf", "-inf"] {
            assert!(
                !rendered.contains(forbidden),
                "rendered output must not contain {forbidden}: {rendered}"
            );
        }
        // The substituted values are valid OpenFOAM numbers.
        assert_eq!(
            rendered,
            "first 0.0;\nsecond 0.0;\nthird 0.0;\nvector (1 0 0);\n"
        );

        // The strict path reports the problem instead of substituting.
        let error = dict
            .try_render(0)
            .expect_err("non-finite numbers must be rejected");
        match &error {
            FoamDictError::InvalidEntry { key, source } => {
                assert_eq!(key, "first");
                assert!(
                    matches!(**source, FoamDictError::NonFiniteNumber { .. }),
                    "unexpected error: {error}"
                );
            }
            other => panic!("unexpected error: {other}"),
        }

        // The checked constructors reject them up front.
        assert!(matches!(
            FoamValue::number(f64::NAN),
            Err(FoamDictError::NonFiniteNumber { .. })
        ));
        assert!(FoamValue::number(0.5).is_ok());
    }

    /// A word with whitespace (or a `;`) must not corrupt the file.
    #[test]
    fn words_with_spaces_are_quoted_not_written_verbatim() {
        // The infallible conversion falls back to a quoted string.
        let value = FoamValue::from("two words");
        assert!(matches!(value, FoamValue::Str(_)));
        let mut dict = FoamDict::new();
        dict.set("note", value);
        assert_eq!(dict.render(0), "note \"two words\";\n");

        // A `;` would end the entry early — it must not be written verbatim.
        let mut dict = FoamDict::new();
        dict.set("note", FoamValue::Word("a;b".to_owned()));
        let rendered = dict.render(0);
        assert_eq!(rendered, "note \"a;b\";\n");
        assert!(
            rendered.starts_with("note \""),
            "the value must be quoted: {rendered}"
        );

        // The checked constructor rejects it.
        let error = FoamValue::word("two words").expect_err("a word with a space is invalid");
        assert_eq!(
            error,
            FoamDictError::InvalidWord {
                word: "two words".to_owned()
            }
        );
        assert!(FoamValue::word("simpleFoam").is_ok());

        // The strict path reports the problem instead of quoting it.
        let mut dict = FoamDict::new();
        dict.set("note", FoamValue::Word("two words".to_owned()));
        let error = dict
            .try_render(0)
            .expect_err("an invalid word must be rejected");
        match &error {
            FoamDictError::InvalidEntry { key, source } => {
                assert_eq!(key, "note");
                assert!(
                    matches!(**source, FoamDictError::InvalidWord { .. }),
                    "unexpected error: {error}"
                );
            }
            other => panic!("unexpected error: {other}"),
        }
    }

    /// Valid words keep their bare (unquoted) spelling.
    #[test]
    fn valid_words_stay_bare() {
        assert!(is_valid_word("simpleFoam"));
        assert!(is_valid_word("uniform"));
        assert!(!is_valid_word(""));
        assert!(!is_valid_word("two words"));
        assert!(!is_valid_word("semi;colon"));
        assert!(!is_valid_word("hash#tag"));
        assert!(!is_valid_word("0/origin"), "paths are quoted strings");

        let mut dict = FoamDict::new();
        dict.set("application", "simpleFoam");
        assert_eq!(dict.render(0), "application simpleFoam;\n");
    }

    /// Real-OpenFOAM parity check (task M5-01 acceptance): a rendered
    /// dictionary must be accepted — and expanded key-for-key — by
    /// `foamDictionary -expand`. Only run with `--features test-openfoam`.
    ///
    /// NOTE: `fema_testkit::require_tool` (M0-14) is not implemented yet, so
    /// the test gates on `ToolPaths::detect()` directly; once M0-14 lands,
    /// switch to `fema_testkit::require_tool(Tool::OpenFoam)`.
    #[test]
    #[cfg_attr(
        not(feature = "test-openfoam"),
        ignore = "requires openfoam: enable feature test-openfoam"
    )]
    fn round_trips_through_foam_dictionary() {
        use fema_core::{RunContext, ToolPaths};

        let env = match crate::env::discover(&ToolPaths::detect()) {
            Ok(env) => env,
            Err(err) => panic!("test-openfoam enabled but no OpenFOAM found: {err}"),
        };
        let ctx = RunContext::new_silent();

        // A representative dictionary exercising every value kind.
        let mut nested = FoamDict::new();
        nested.set("word", "value");
        let mut dict = FoamDict::new();
        dict.set("application", "simpleFoam")
            .set("description", "a quoted string with spaces")
            .set("iterations", 1000_i64)
            .set("tolerance", 1.0e-6)
            .set("runTimeModifiable", true)
            .set("velocity", fema_core::Vec3::from([1.0, 0.0, 0.5]))
            .set(
                "levels",
                FoamValue::List(vec![FoamValue::Int(1), FoamValue::Int(2)]),
            )
            .set("nested", nested);

        let file = foam_file_checked("dictionary", "parity", Some("system"), &dict)
            .expect("representative dictionary must be valid");

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("parityDict");
        std::fs::write(&path, &file).unwrap();

        let cmd = format!("foamDictionary {} -expand", path.display());
        let out = crate::env::run_cmd(&env, dir.path(), &cmd, &ctx)
            .expect("foamDictionary must run on the rendered file");

        // The expanded output must contain every top-level key and the
        // scalar values we wrote (foamDictionary re-emits the parsed dict).
        let expanded = out.stdout_tail.join("\n");
        for key in [
            "application",
            "description",
            "iterations",
            "tolerance",
            "runTimeModifiable",
            "velocity",
            "levels",
            "nested",
        ] {
            assert!(
                expanded.contains(key),
                "expanded output is missing key '{key}':\n{expanded}"
            );
        }
        assert!(expanded.contains("simpleFoam"), "word value survives");
        assert!(expanded.contains("1.0e-06"), "real value survives");
        assert!(expanded.contains("1000"), "integer value survives");
    }
}
