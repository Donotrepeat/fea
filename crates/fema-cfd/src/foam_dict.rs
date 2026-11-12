//! OpenFOAM dictionary writer.

use fema_core::Vec3;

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

/// A value in an OpenFOAM dictionary.
#[derive(Debug, Clone, PartialEq)]
pub enum FoamValue {
    /// An unquoted OpenFOAM word, such as `simpleFoam`.
    Word(String),
    /// A quoted string.
    Str(String),
    /// A floating-point number, always rendered with a decimal point.
    Num(f64),
    /// An integer, rendered without a decimal point.
    Int(i64),
    /// A boolean, rendered as `true` or `false`.
    Bool(bool),
    /// A three-component vector.
    Vector(Vec3),
    /// A parenthesized, space-separated list.
    List(Vec<FoamValue>),
    /// A nested dictionary.
    Dict(FoamDict),
    /// Preformatted OpenFOAM syntax, emitted verbatim.
    Raw(String),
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
    pub fn render(&self, indent: usize) -> String {
        let mut output = String::new();
        self.render_into(&mut output, indent);
        output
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
    fn from(value: &str) -> Self {
        Self::Word(value.to_owned())
    }
}

impl From<String> for FoamValue {
    fn from(value: String) -> Self {
        Self::Word(value)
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

fn render_value(value: &FoamValue) -> String {
    match value {
        FoamValue::Word(word) | FoamValue::Raw(word) => word.clone(),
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
    let mut rendered = format_vector_number(number);
    if number.is_finite() && !rendered.contains('.') {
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
        return number.to_string();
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
}
