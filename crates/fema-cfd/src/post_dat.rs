//! postProcessing `.dat` parsers — task M5-12.
//!
//! Parses OpenFOAM function-object output files (`postProcessing/**.dat`)
//! into the summary types of contracts §12.3 and the full series needed by
//! the convergence/plot views (M4-23):
//!
//! | function | file | output |
//! |---|---|---|
//! | [`parse_forces`] | `forces.dat` (legacy per-group layout) or v2312 `force.dat` | `[(time, ForceResult)]` |
//! | [`parse_coeffs`] | `coefficients.dat` (`forceCoeffs`) | `[(time, Cd, Cl)]` |
//! | [`parse_yplus`] | `yPlus.dat` | final [`YPlusStats`] per wall patch |
//! | [`parse_field_min_max`] | `fieldMinMax.dat` | `[(time, field, min, max)]` |
//! | [`parse_residuals`] | `residuals.dat` | `[(time, [(field, residual)])]` |
//!
//! Common format rules (OpenFOAM `writeFile` conventions):
//!
//! * `#` comment lines form a header block; the **last** `#` line names the
//!   columns. Column meaning is resolved **by name**, never by fixed column
//!   count — column names, order and counts differ between OpenFOAM
//!   versions.
//! * Separators are tabs/spaces *or* commas (some versions separate with
//!   commas); a comma anywhere is treated as a separator.
//! * Values may be decimal or scientific notation.
//! * Malformed rows are hard errors naming the offending (1-based) line.
//!
//! `forces`-family layouts handled by [`parse_forces`]:
//!
//! * Legacy single-file layout (ESI ≤ v2206): one data column per
//!   parenthesized patch-group value `((fx fy fz) (fx fy fz) (mx my mz))`,
//!   with the header naming the groups, e.g.
//!   `# Time  forces(pressure viscous porous)  moments(pressure viscous porous)  total(pressure viscous porous)  total(pressure viscous porous)`.
//!   The force comes from the first `total` group and the moment from the
//!   second `total` (or the `moments`) group; per-patch groups ahead of the
//!   totals are ignored. `ForceResult::about` comes from the `# CofR`
//!   header line (zero when the header has none).
//! * v2312 split layout (`force.dat`, `moment.dat`): flat
//!   `total_x total_y total_z pressure_x … viscous_x …` headers, and rows
//!   carrying one **scalar per column** — the writer emits the vector
//!   components space-separated, which is why the columns carry the
//!   `_x`/`_y`/`_z` suffixes. The moment file has the same column names, so
//!   [`parse_forces`] fills `ForceResult::total`/`pressure`/`viscous` and
//!   leaves the moment at zero — combine both files yourself if you need the
//!   moment (M5-16).

use std::sync::LazyLock;

use fema_core::Vec3;
use fema_post::{ForceResult, YPlusStats};
use regex::Regex;

use crate::error::CfdError;

/// Canonical file name reported in [`CfdError::DatParse`] messages.
const FORCES_DAT: &str = "forces.dat";
/// Canonical file name reported in [`CfdError::DatParse`] messages.
const COEFFICIENTS_DAT: &str = "coefficients.dat";
/// Canonical file name reported in [`CfdError::DatParse`] messages.
const YPLUS_DAT: &str = "yPlus.dat";
/// Canonical file name reported in [`CfdError::DatParse`] messages.
const FIELD_MIN_MAX_DAT: &str = "fieldMinMax.dat";
/// Canonical file name reported in [`CfdError::DatParse`] messages.
const RESIDUALS_DAT: &str = "residuals.dat";

/// Matches the `# CofR : (x y z)` (moment reference point) header line of
/// the `forces`-family files.
static COFR_RE: LazyLock<Regex> =
    LazyLock::new(|| Regex::new(r"(?i)cofr\s*:?\s*\(([^)]+)\)").expect("static regex compiles"));

// ---------------------------------------------------------------------------
// Shared error helper
// ---------------------------------------------------------------------------

/// Builds a [`CfdError::DatParse`] for `file`/`line_no` with `message`.
fn dat(file: &'static str, line_no: usize, message: impl Into<String>) -> CfdError {
    CfdError::DatParse {
        file,
        line: line_no,
        message: message.into(),
    }
}

// ---------------------------------------------------------------------------
// Data-row tokenizer (paren-group aware)
// ---------------------------------------------------------------------------

/// One whitespace/comma-delimited value of a data row.
#[derive(Debug, Clone, PartialEq)]
enum Token {
    /// A numeric value (decimal or scientific notation).
    Num(f64),
    /// A bare word (field name, patch name).
    Word(String),
    /// A parenthesized 3-vector `(x y z)`.
    Vector(Vec3),
    /// A parenthesized group of vectors `((…) (…) …)` (one legacy
    /// `forces.dat` patch-group column).
    Group(Vec<Vec3>),
}

/// Splits a data row into tokens. Every `,` is a separator ("handle both"
/// whitespace and comma layouts). Errors name the offending line when a
/// parenthesized value is malformed.
fn tokenize(line: &str, file: &'static str, line_no: usize) -> Result<Vec<Token>, CfdError> {
    let chars: Vec<char> = line.chars().collect();
    let mut tokens = Vec::new();
    let mut index = 0;

    while index < chars.len() {
        let c = chars[index];
        if c.is_whitespace() || c == ',' {
            index += 1;
            continue;
        }
        if c == '(' {
            let (token, next) = parse_paren(&chars, index, file, line_no)?;
            tokens.push(token);
            index = next;
            continue;
        }
        if c == ')' {
            // A top-level ')' is always unbalanced: every legitimate
            // parenthesized value was already consumed by `parse_paren`,
            // so a remaining ')' is a stray one, not part of a word.
            return Err(dat(file, line_no, "stray ')'"));
        }
        let start = index;
        while index < chars.len() {
            let c = chars[index];
            if c.is_whitespace() || c == ',' || c == '(' || c == ')' {
                break;
            }
            index += 1;
        }
        let word: String = chars[start..index].iter().collect();
        match word.parse::<f64>() {
            Ok(value) => tokens.push(Token::Num(value)),
            Err(_) => tokens.push(Token::Word(word)),
        }
    }
    Ok(tokens)
}

/// Parses a parenthesized value starting at `chars[index] == '('`.
/// `(a b c)` (three numbers) is a [`Token::Vector`]; `((…) (…) …)` (only
/// vectors inside) is a [`Token::Group`]; anything else is an error naming
/// the line.
fn parse_paren(
    chars: &[char],
    start: usize,
    file: &'static str,
    line_no: usize,
) -> Result<(Token, usize), CfdError> {
    let mut index = start + 1; // skip '('
    let mut inner: Vec<Token> = Vec::new();
    loop {
        match chars.get(index) {
            None => return Err(dat(file, line_no, "unterminated '('")),
            Some(')') => {
                index += 1;
                break;
            }
            Some('(') => {
                let (token, next) = parse_paren(chars, index, file, line_no)?;
                inner.push(token);
                index = next;
            }
            Some(&c) if c.is_whitespace() || c == ',' => index += 1,
            Some(_) => {
                let word_start = index;
                while index < chars.len() {
                    let c = chars[index];
                    if c.is_whitespace() || c == ',' || c == '(' || c == ')' {
                        break;
                    }
                    index += 1;
                }
                let word: String = chars[word_start..index].iter().collect();
                match word.parse::<f64>() {
                    Ok(value) => inner.push(Token::Num(value)),
                    Err(_) => {
                        return Err(dat(
                            file,
                            line_no,
                            format!("unexpected text '{word}' inside parentheses"),
                        ));
                    }
                }
            }
        }
    }

    let all_nums = inner.iter().all(|token| matches!(token, Token::Num(_)));
    let all_vectors = inner.iter().all(|token| matches!(token, Token::Vector(_)));
    if all_nums {
        if inner.len() != 3 {
            return Err(dat(
                file,
                line_no,
                format!("expected 3 numbers in parentheses, found {}", inner.len()),
            ));
        }
        let mut values = [0.0; 3];
        for (slot, token) in values.iter_mut().zip(&inner) {
            let Token::Num(number) = token else {
                unreachable!("all_nums checked above");
            };
            *slot = *number;
        }
        Ok((Token::Vector(values), index))
    } else if all_vectors {
        let vectors: Vec<Vec3> = inner
            .into_iter()
            .map(|token| match token {
                Token::Vector(vector) => vector,
                _ => unreachable!("all_vectors checked above"),
            })
            .collect();
        Ok((Token::Group(vectors), index))
    } else {
        Err(dat(
            file,
            line_no,
            "parenthesized value must be '(x y z)' or '((x y z) …)'",
        ))
    }
}

// ---------------------------------------------------------------------------
// Header parsing
// ---------------------------------------------------------------------------

/// One named column of the last `#` header line.
#[derive(Debug, Clone, PartialEq)]
enum Col {
    /// A flat scalar/word column (`Time`, `field`, `minimum`, `Cd`, …).
    Flat(String),
    /// A column whose data values are parenthesized 3-vectors: either a
    /// `name_x name_y name_z` triplet (v2312 `force.dat`) or a single word
    /// (`location` of `fieldMinMax.dat`).
    Vector(String),
    /// A column whose data values are parenthesized vector groups
    /// (`forces(pressure viscous porous)` of legacy `forces.dat`).
    Group(String),
}

impl Col {
    /// Column name as written in the header (match with
    /// `eq_ignore_ascii_case`).
    fn name(&self) -> &str {
        match self {
            Col::Flat(name) | Col::Vector(name) | Col::Group(name) => name,
        }
    }
}

/// The parsed `.dat` file: the header column list plus its data rows with
/// 1-based line numbers.
struct ParsedFile<'a> {
    /// Columns of the last `#` header line.
    columns: Vec<Col>,
    /// 1-based line number of the header line (used in errors).
    header_line_no: usize,
    /// Non-comment, non-empty lines below the header with 1-based numbers.
    rows: Vec<(usize, &'a str)>,
}

/// Splits `text` into its `#` header block and data rows and parses the
/// **last** `#` line into columns. Errors with [`CfdError::DatNoHeader`]
/// when there is no `#` line at all and with [`CfdError::DatParse`] when
/// there are no data rows below the header.
fn parse_file<'a>(text: &'a str, file: &'static str) -> Result<ParsedFile<'a>, CfdError> {
    let mut header_line: Option<(usize, &str)> = None;
    let mut rows = Vec::new();
    for (offset, line) in text.lines().enumerate() {
        let line_no = offset + 1;
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed.starts_with('#') {
            header_line = Some((line_no, trimmed));
            continue;
        }
        rows.push((line_no, line));
    }
    let Some((header_line_no, header_line)) = header_line else {
        return Err(CfdError::DatNoHeader { file });
    };
    if rows.is_empty() {
        return Err(dat(
            file,
            header_line_no,
            "no data rows below the '#' header line",
        ));
    }
    let columns = parse_header_columns(header_line, file, header_line_no)?;
    Ok(ParsedFile {
        columns,
        header_line_no,
        rows,
    })
}

/// Parses one `#` header line into columns:
///
/// * `word(sub1 sub2 …)` → [`Col::Group`] "word" (`forces(pressure viscous
///   porous)`); the sub-names are kept only for readability, data values
///   decide the actual sub-vector count.
/// * a bare `(name …)` → one [`Col::Flat`] per whitespace/comma-separated
///   name (`(total)` → the single-name group spelling; `(pressure
///   viscous)` → two `Flat` columns; `()` names nothing and is skipped).
/// * `name_x name_y name_z` triplets (any case) → one [`Col::Vector`]
///   "name" each (v2312 `force.dat`/`moment.dat` headers).
/// * anything else → [`Col::Flat`].
fn parse_header_columns(
    line: &str,
    file: &'static str,
    line_no: usize,
) -> Result<Vec<Col>, CfdError> {
    let body = line.trim_start_matches('#').trim();
    let chars: Vec<char> = body.chars().collect();
    let mut columns: Vec<Col> = Vec::new();
    let mut index = 0;

    while index < chars.len() {
        let c = chars[index];
        if c.is_whitespace() || c == ',' {
            index += 1;
            continue;
        }
        if c == '(' {
            // Bare parenthesized group of names: `(total)` (the single-name
            // group spelling) or `(pressure viscous)` (a grouping of column
            // names — every whitespace/comma-separated name becomes its own
            // column). An empty group `()` names no column and is skipped.
            index += 1;
            let mut names: Vec<String> = Vec::new();
            let mut sub = String::new();
            while index < chars.len() && chars[index] != ')' {
                let c = chars[index];
                if c.is_whitespace() || c == ',' {
                    if !sub.is_empty() {
                        names.push(std::mem::take(&mut sub));
                    }
                    index += 1;
                    continue;
                }
                sub.push(c);
                index += 1;
            }
            if index >= chars.len() {
                return Err(dat(file, line_no, "unterminated '(' in the header line"));
            }
            index += 1; // ')'
            if !sub.is_empty() {
                names.push(sub);
            }
            if names.is_empty() {
                continue;
            }
            for name in names {
                columns.push(Col::Flat(name));
            }
            continue;
        }
        let mut subs: Vec<String> = Vec::new();
        let start = index;
        while index < chars.len() {
            let c = chars[index];
            if c.is_whitespace() || c == ',' || c == '(' || c == ')' {
                break;
            }
            index += 1;
        }
        let word: String = chars[start..index].iter().collect();
        if index < chars.len() && chars[index] == '(' {
            index += 1;
            let mut sub = String::new();
            while index < chars.len() && chars[index] != ')' {
                let c = chars[index];
                if c.is_whitespace() || c == ',' {
                    if !sub.is_empty() {
                        subs.push(std::mem::take(&mut sub));
                    }
                    index += 1;
                    continue;
                }
                sub.push(c);
                index += 1;
            }
            if index >= chars.len() {
                return Err(dat(file, line_no, "unterminated '(' in the header line"));
            }
            index += 1; // ')'
            if !sub.is_empty() {
                subs.push(sub);
            }
        }
        if word.is_empty() && subs.is_empty() {
            continue;
        }
        let name = if word.is_empty() {
            subs.remove(0)
        } else {
            word
        };
        if subs.is_empty() {
            columns.push(Col::Flat(name));
        } else {
            columns.push(Col::Group(name));
        }
    }

    // Collapse `name_x name_y name_z` triplets into one Vector column.
    let collapsed = collapse_vector_triplets(columns);
    if collapsed.is_empty() {
        return Err(dat(file, line_no, "the '#' header line names no columns"));
    }
    Ok(collapsed)
}

/// Merges consecutive `name_x name_y name_z` (any case) [`Col::Flat`]
/// columns into single [`Col::Vector`] columns.
fn collapse_vector_triplets(columns: Vec<Col>) -> Vec<Col> {
    let mut result = Vec::with_capacity(columns.len());
    let mut skip = 0;
    for (i, col) in columns.iter().enumerate() {
        if skip > 0 {
            skip -= 1;
            continue;
        }
        let Col::Flat(name) = col else {
            result.push(col.clone());
            continue;
        };
        let triplet = name
            .strip_suffix(['x', 'X'])
            .and_then(|stem| stem.strip_suffix('_'))
            .filter(|prefix| !prefix.is_empty())
            .filter(|prefix| is_axis_column(columns.get(i + 1), prefix, 'y'))
            .filter(|prefix| is_axis_column(columns.get(i + 2), prefix, 'z'));
        if let Some(prefix) = triplet {
            result.push(Col::Vector(prefix.to_owned()));
            skip = 2;
        } else {
            result.push(col.clone());
        }
    }
    result
}

/// Whether `col` is the flat column `prefix_<axis>` of a vector triplet.
fn is_axis_column(col: Option<&Col>, prefix: &str, axis: char) -> bool {
    let Some(Col::Flat(name)) = col else {
        return false;
    };
    name.len() == prefix.len() + 2
        && name.starts_with(prefix)
        && name[prefix.len() + 1..].eq_ignore_ascii_case(&axis.to_string())
}

/// Index of the first column whose case-insensitive name matches any of
/// `names`.
fn find_col(columns: &[Col], names: &[&str]) -> Option<usize> {
    columns.iter().position(|col| {
        names
            .iter()
            .any(|name| col.name().eq_ignore_ascii_case(name))
    })
}

/// Like [`find_col`], but prefers flat (scalar/word) columns: in
/// `coefficients.dat` the front/rear-axle `Cd(f)` columns parse to the same
/// name as the total `Cd` column, which must win.
fn find_flat_col(columns: &[Col], names: &[&str]) -> Option<usize> {
    columns
        .iter()
        .position(|col| {
            matches!(col, Col::Flat(_))
                && names
                    .iter()
                    .any(|name| col.name().eq_ignore_ascii_case(name))
        })
        .or_else(|| find_col(columns, names))
}

/// Parses the first token of a data row as the time value.
fn row_time(tokens: &[Token], file: &'static str, line_no: usize) -> Result<f64, CfdError> {
    match tokens.first() {
        Some(Token::Num(time)) => Ok(*time),
        _ => Err(dat(
            file,
            line_no,
            "the first column must be the time value",
        )),
    }
}

/// Extracts the token under the column `column` (the time column occupies
/// token index 0, so column indices map onto token indices directly).
fn row_value<'t>(
    tokens: &'t [Token],
    column: usize,
    file: &'static str,
    line_no: usize,
) -> Result<&'t Token, CfdError> {
    tokens
        .get(column)
        .ok_or_else(|| dat(file, line_no, "row has fewer columns than the header names"))
}

/// Extracts a numeric value from a token, erroring with context otherwise.
fn num_value(
    token: &Token,
    what: &str,
    file: &'static str,
    line_no: usize,
) -> Result<f64, CfdError> {
    match token {
        Token::Num(value) => Ok(*value),
        _ => Err(dat(
            file,
            line_no,
            format!("column '{what}' must hold a number"),
        )),
    }
}

/// Extracts a word value from a token, erroring with context otherwise.
fn word_value(
    token: &Token,
    what: &str,
    file: &'static str,
    line_no: usize,
) -> Result<String, CfdError> {
    match token {
        Token::Word(word) => Ok(word.clone()),
        _ => Err(dat(
            file,
            line_no,
            format!("column '{what}' must hold a name"),
        )),
    }
}

// ---------------------------------------------------------------------------
// forces.dat / force.dat
// ---------------------------------------------------------------------------

/// One parsed data row of a `forces`-family file: the time plus the value
/// of every data column.
struct ForceRow {
    /// 1-based line number, for error messages.
    line_no: usize,
    /// Time value (first column).
    time: f64,
    /// Data-column values, in header order.
    values: Vec<Token>,
}

/// A fully parsed `forces`-family file.
struct ForceSeries {
    /// Moment reference point from the `# CofR` header line.
    about: Vec3,
    /// Names of the data columns (the time column is not listed).
    names: Vec<String>,
    /// Data rows in file order.
    rows: Vec<ForceRow>,
}

/// Parses a `forces`-family file, validating that every row's token kinds
/// match the header's column kinds, and extracting the moment reference
/// point from the `# CofR` header line.
fn parse_force_series(text: &str, file: &'static str) -> Result<ForceSeries, CfdError> {
    let parsed = parse_file(text, file)?;
    let about = cofr_from_header(text);
    let data_columns: Vec<Col> = parsed.columns.iter().skip(1).cloned().collect();
    let names: Vec<String> = data_columns
        .iter()
        .map(Col::name)
        .map(str::to_owned)
        .collect();

    let mut rows = Vec::new();
    for (line_no, line) in parsed.rows {
        let tokens = tokenize(line, file, line_no)?;
        let time = row_time(&tokens, file, line_no)?;
        let mut values = tokens[1..].to_vec();
        // Real v2312 `force.dat`/`moment.dat` rows carry one flat scalar per
        // `_x`/`_y`/`_z` header column (the writer emits the components
        // space-separated — that is why the columns are named `total_x
        // total_y total_z`). Regroup consecutive scalar triplets into the
        // vector tokens the rest of the pipeline expects. Rows that already
        // use parenthesized vectors, and legacy group layouts, are untouched.
        let all_scalars = values.iter().all(|token| matches!(token, Token::Num(_)));
        let has_vector_col = data_columns.iter().any(|col| matches!(col, Col::Vector(_)));
        let no_groups = data_columns.iter().all(|col| !matches!(col, Col::Group(_)));
        if all_scalars && has_vector_col && no_groups {
            let flat_len: usize = data_columns
                .iter()
                .map(|col| match col {
                    Col::Vector(_) => 3,
                    _ => 1,
                })
                .sum();
            if values.len() == flat_len {
                values = regroup_flat_scalars(values, &data_columns, file, line_no)?;
            }
        }
        if values.len() != data_columns.len() {
            return Err(dat(
                file,
                line_no,
                format!(
                    "expected {} data columns, found {}",
                    data_columns.len(),
                    values.len()
                ),
            ));
        }
        for (col, token) in data_columns.iter().zip(&values) {
            let kind_ok = match (col, token) {
                (Col::Group(_), Token::Group(_)) | (Col::Vector(_), Token::Vector(_)) => true,
                (Col::Group(_) | Col::Vector(_), _) => false,
                // Flat columns accept scalars, words and single-vector
                // values (e.g. the `location (x y z)` cell of fieldMinMax).
                (Col::Flat(_), Token::Group(_)) => false,
                (Col::Flat(_), _) => true,
            };
            if !kind_ok {
                return Err(dat(
                    file,
                    line_no,
                    format!(
                        "column '{}' expects {}",
                        col.name(),
                        match col {
                            Col::Group(_) => "'((x y z) …)' vector groups",
                            Col::Vector(_) => "'(x y z)' vectors",
                            Col::Flat(_) => "scalars",
                        }
                    ),
                ));
            }
        }
        rows.push(ForceRow {
            line_no,
            time,
            values,
        });
    }
    Ok(ForceSeries { about, names, rows })
}

/// Extracts the moment reference point `(x y z)` from the `# CofR` header
/// line; `(0, 0, 0)` when the header has none (or it is unparseable —
/// warned about).
fn cofr_from_header(text: &str) -> Vec3 {
    let Some(caps) = COFR_RE.captures(text) else {
        return [0.0; 3];
    };
    let numbers: Vec<f64> = caps[1]
        .split_whitespace()
        .filter_map(|value| value.trim_end_matches(',').parse::<f64>().ok())
        .collect();
    if numbers.len() < 3 {
        tracing::warn!("forces .dat header: 'CofR' line without 3 numbers; using (0 0 0)");
        return [0.0; 3];
    }
    [numbers[0], numbers[1], numbers[2]]
}

/// Re-groups a row of flat scalar tokens into per-column tokens: every
/// [`Col::Vector`] column consumes three consecutive scalars, every other
/// column one. Called only after the caller verified that the row is all
/// scalars, holds no group columns, and its length matches the expanded
/// column widths.
fn regroup_flat_scalars(
    values: Vec<Token>,
    columns: &[Col],
    file: &'static str,
    line_no: usize,
) -> Result<Vec<Token>, CfdError> {
    let mut tokens = values.into_iter();
    let mut out = Vec::with_capacity(columns.len());
    for col in columns {
        match col {
            Col::Vector(name) => {
                let mut comps = [0.0; 3];
                for comp in &mut comps {
                    match tokens.next() {
                        Some(Token::Num(value)) => *comp = value,
                        _ => {
                            return Err(dat(
                                file,
                                line_no,
                                format!("column '{name}' expects 3 scalars (x y z)"),
                            ));
                        }
                    }
                }
                out.push(Token::Vector(comps));
            }
            other => {
                let Some(token) = tokens.next() else {
                    return Err(dat(
                        file,
                        line_no,
                        format!("column '{}' is missing its value", other.name()),
                    ));
                };
                out.push(token);
            }
        }
    }
    Ok(out)
}

/// The total of one patch-group column: pressure + viscous contribution
/// (the optional third porous/internal sub-vector is not part of the wall
/// force).
fn pressure_viscous_total(vectors: &[Vec3]) -> Vec3 {
    let pressure = vectors[0];
    let viscous = vectors[1];
    [
        pressure[0] + viscous[0],
        pressure[1] + viscous[1],
        pressure[2] + viscous[2],
    ]
}

/// Parses `forces`-family output into the full `(time, ForceResult)`
/// series (take the last entry for the final force).
///
/// * Legacy `forces.dat`: the force comes from the first `total` patch
///   group (per-patch groups ahead of it are ignored), the moment from the
///   second `total`/`moments` group. `ForceResult::about` is the `# CofR`
///   header value (zero when absent).
/// * v2312 split `force.dat`/`moment.dat`: `total`/`pressure`/`viscous`
///   vector columns; the moment stays zero (see the module docs).
///
/// # Errors
///
/// [`CfdError::DatNoHeader`] without a `#` header line;
/// [`CfdError::DatParse`] naming the offending line for malformed rows.
pub fn parse_forces(text: &str) -> Result<Vec<(f64, ForceResult)>, CfdError> {
    let series = parse_force_series(text, FORCES_DAT)?;
    series
        .rows
        .iter()
        .map(|row| Ok((row.time, force_result(&series, row)?)))
        .collect()
}

/// Builds the [`ForceResult`] of one force row: legacy group layout
/// (parenthesized groups named `forces`/`moments`/`total`/`total`) or
/// v2312 vector layout (`total`/`pressure`/`viscous` vector columns).
fn force_result(series: &ForceSeries, row: &ForceRow) -> Result<ForceResult, CfdError> {
    let all_groups = row
        .values
        .iter()
        .all(|token| matches!(token, Token::Group(_)));
    if all_groups {
        return legacy_force_result(series, row);
    }
    v2312_force_result(series, row)
}

/// Legacy layout: resolve the force group from the first `total` column
/// (falling back to `forces`, then the last group) and the moment group
/// from the second `total`/`moments` column.
fn legacy_force_result(series: &ForceSeries, row: &ForceRow) -> Result<ForceResult, CfdError> {
    let group_at = |name: &str| -> Option<usize> {
        series
            .names
            .iter()
            .position(|col| col.eq_ignore_ascii_case(name))
    };
    let totals: Vec<usize> = series
        .names
        .iter()
        .enumerate()
        .filter(|(_, name)| name.eq_ignore_ascii_case("total"))
        .map(|(index, _)| index)
        .collect();

    let force_column = totals.first().copied().or(group_at("forces"));
    let force_column = force_column.unwrap_or(row.values.len().saturating_sub(1));
    let moment_column = totals.get(1).copied().or_else(|| group_at("moments"));

    let Token::Group(force_vectors) = &row.values[force_column] else {
        return Err(dat(
            FORCES_DAT,
            row.line_no,
            "expected a parenthesized vector group",
        ));
    };
    if force_vectors.len() < 2 {
        return Err(dat(
            FORCES_DAT,
            row.line_no,
            format!(
                "'{}' group must list at least pressure and viscous vectors, found {}",
                series.names[force_column],
                force_vectors.len()
            ),
        ));
    }
    let moment = moment_column
        .and_then(|column| row.values.get(column))
        .and_then(|token| match token {
            Token::Group(vectors) if vectors.len() >= 2 => Some(pressure_viscous_total(vectors)),
            _ => None,
        })
        .unwrap_or([0.0; 3]);

    Ok(ForceResult {
        total: pressure_viscous_total(force_vectors),
        pressure: force_vectors[0],
        viscous: force_vectors[1],
        moment,
        about: series.about,
    })
}

/// v2312 layout: `total`/`pressure`/`viscous` vector columns; the moment
/// is not in this file (see the module docs).
fn v2312_force_result(series: &ForceSeries, row: &ForceRow) -> Result<ForceResult, CfdError> {
    let vector_named = |name: &str| -> Option<Vec3> {
        let column = series
            .names
            .iter()
            .position(|col| col.eq_ignore_ascii_case(name))?;
        match row.values.get(column) {
            Some(Token::Vector(vector)) => Some(*vector),
            _ => None,
        }
    };
    let Some(total) = vector_named("total") else {
        return Err(dat(
            FORCES_DAT,
            row.line_no,
            "no 'total' vector column in the header",
        ));
    };
    Ok(ForceResult {
        total,
        pressure: vector_named("pressure").unwrap_or([0.0; 3]),
        viscous: vector_named("viscous").unwrap_or([0.0; 3]),
        moment: [0.0; 3],
        about: series.about,
    })
}

// ---------------------------------------------------------------------------
// coefficients.dat
// ---------------------------------------------------------------------------

/// Parses `forceCoeffs` output (`coefficients.dat` / `coefficient.dat`)
/// into the full `(time, Cd, Cl)` series. The `Cd` and `Cl` columns are
/// located by name (case-insensitive, total columns preferred over the
/// `Cd(f)`-style axle splits), so any v2312/v2xxx column order works.
///
/// # Errors
///
/// [`CfdError::DatNoHeader`] without a `#` header line;
/// [`CfdError::DatParse`] naming the offending line when the header has no
/// `Cd`/`Cl` columns or a row is malformed.
pub fn parse_coeffs(text: &str) -> Result<Vec<(f64, f64, f64)>, CfdError> {
    let parsed = parse_file(text, COEFFICIENTS_DAT)?;
    let cd_column = find_flat_col(&parsed.columns, &["Cd"]).ok_or_else(|| {
        dat(
            COEFFICIENTS_DAT,
            parsed.header_line_no,
            "no 'Cd' column in the header",
        )
    })?;
    let cl_column = find_flat_col(&parsed.columns, &["Cl"]).ok_or_else(|| {
        dat(
            COEFFICIENTS_DAT,
            parsed.header_line_no,
            "no 'Cl' column in the header",
        )
    })?;
    let what = |column: usize| parsed.columns[column].name().to_owned();

    let mut series = Vec::new();
    for (line_no, line) in parsed.rows {
        let tokens = tokenize(line, COEFFICIENTS_DAT, line_no)?;
        let time = row_time(&tokens, COEFFICIENTS_DAT, line_no)?;
        let cd = num_value(
            row_value(&tokens, cd_column, COEFFICIENTS_DAT, line_no)?,
            &what(cd_column),
            COEFFICIENTS_DAT,
            line_no,
        )?;
        let cl = num_value(
            row_value(&tokens, cl_column, COEFFICIENTS_DAT, line_no)?,
            &what(cl_column),
            COEFFICIENTS_DAT,
            line_no,
        )?;
        series.push((time, cd, cl));
    }
    Ok(series)
}

// ---------------------------------------------------------------------------
// yPlus.dat
// ---------------------------------------------------------------------------

/// Parses `yPlus.dat` (the [`yPlus` FO output], one `Time patch min max
/// average` row per wall patch per write) into the final per-patch
/// [`YPlusStats`]: the rows of the **last** written time, in file (patch)
/// order.
///
/// # Errors
///
/// [`CfdError::DatNoHeader`] without a `#` header line;
/// [`CfdError::DatParse`] naming the offending line when the header has no
/// `patch`/`min`/`max`/`average` columns or a row is malformed (including
/// the same patch appearing twice at the final time).
///
/// [`yPlus` FO output]: https://doc.openfoam.com/2312/tools/post-processing/function-objects/field/yPlus/
pub fn parse_yplus(text: &str) -> Result<Vec<YPlusStats>, CfdError> {
    let parsed = parse_file(text, YPLUS_DAT)?;
    let patch_column = find_flat_col(&parsed.columns, &["patch"]).ok_or_else(|| {
        dat(
            YPLUS_DAT,
            parsed.header_line_no,
            "no 'patch' column in the header",
        )
    })?;
    let min_column = find_flat_col(&parsed.columns, &["min", "minimum"]).ok_or_else(|| {
        dat(
            YPLUS_DAT,
            parsed.header_line_no,
            "no 'min' column in the header",
        )
    })?;
    let max_column = find_flat_col(&parsed.columns, &["max", "maximum"]).ok_or_else(|| {
        dat(
            YPLUS_DAT,
            parsed.header_line_no,
            "no 'max' column in the header",
        )
    })?;
    let average_column =
        find_flat_col(&parsed.columns, &["average", "avg", "mean"]).ok_or_else(|| {
            dat(
                YPLUS_DAT,
                parsed.header_line_no,
                "no 'average' column in the header",
            )
        })?;

    struct Row {
        line_no: usize,
        time: f64,
        patch: String,
        min: f64,
        max: f64,
        average: f64,
    }
    let mut rows = Vec::new();
    for (line_no, line) in parsed.rows {
        let tokens = tokenize(line, YPLUS_DAT, line_no)?;
        let time = row_time(&tokens, YPLUS_DAT, line_no)?;
        let patch = word_value(
            row_value(&tokens, patch_column, YPLUS_DAT, line_no)?,
            parsed.columns[patch_column].name(),
            YPLUS_DAT,
            line_no,
        )?;
        let min = num_value(
            row_value(&tokens, min_column, YPLUS_DAT, line_no)?,
            parsed.columns[min_column].name(),
            YPLUS_DAT,
            line_no,
        )?;
        let max = num_value(
            row_value(&tokens, max_column, YPLUS_DAT, line_no)?,
            parsed.columns[max_column].name(),
            YPLUS_DAT,
            line_no,
        )?;
        let average = num_value(
            row_value(&tokens, average_column, YPLUS_DAT, line_no)?,
            parsed.columns[average_column].name(),
            YPLUS_DAT,
            line_no,
        )?;
        rows.push(Row {
            line_no,
            time,
            patch,
            min,
            max,
            average,
        });
    }

    let final_time = rows.last().map_or(0.0, |row| row.time);
    let mut stats = Vec::new();
    for row in rows.iter().filter(|row| row.time == final_time) {
        if stats
            .iter()
            .any(|existing: &YPlusStats| existing.patch == row.patch)
        {
            return Err(dat(
                YPLUS_DAT,
                row.line_no,
                format!("patch '{}' appears twice at time {final_time}", row.patch),
            ));
        }
        stats.push(YPlusStats {
            patch: row.patch.clone(),
            min: row.min,
            max: row.max,
            average: row.average,
        });
    }
    Ok(stats)
}

// ---------------------------------------------------------------------------
// fieldMinMax.dat
// ---------------------------------------------------------------------------

/// Parses `fieldMinMax.dat` into the full `(time, field, min, max)` series.
/// The `field`/`min`/`max` columns are located by name; the optional
/// `location (x y z)`/`processor` columns of v2312's default `location
/// true` layout are tolerated and skipped.
///
/// # Errors
///
/// [`CfdError::DatNoHeader`] without a `#` header line;
/// [`CfdError::DatParse`] naming the offending line when the header has no
/// `field`/`min`/`max` columns or a row is malformed.
pub fn parse_field_min_max(text: &str) -> Result<Vec<(f64, String, f64, f64)>, CfdError> {
    let parsed = parse_file(text, FIELD_MIN_MAX_DAT)?;
    let field_column = find_flat_col(&parsed.columns, &["field"]).ok_or_else(|| {
        dat(
            FIELD_MIN_MAX_DAT,
            parsed.header_line_no,
            "no 'field' column in the header",
        )
    })?;
    let min_column = find_flat_col(&parsed.columns, &["min", "minimum"]).ok_or_else(|| {
        dat(
            FIELD_MIN_MAX_DAT,
            parsed.header_line_no,
            "no 'min' column in the header",
        )
    })?;
    let max_column = find_flat_col(&parsed.columns, &["max", "maximum"]).ok_or_else(|| {
        dat(
            FIELD_MIN_MAX_DAT,
            parsed.header_line_no,
            "no 'max' column in the header",
        )
    })?;
    let what = |column: usize| parsed.columns[column].name().to_owned();

    let mut series = Vec::new();
    for (line_no, line) in parsed.rows {
        let tokens = tokenize(line, FIELD_MIN_MAX_DAT, line_no)?;
        let time = row_time(&tokens, FIELD_MIN_MAX_DAT, line_no)?;
        let field = word_value(
            row_value(&tokens, field_column, FIELD_MIN_MAX_DAT, line_no)?,
            &what(field_column),
            FIELD_MIN_MAX_DAT,
            line_no,
        )?;
        let min = num_value(
            row_value(&tokens, min_column, FIELD_MIN_MAX_DAT, line_no)?,
            &what(min_column),
            FIELD_MIN_MAX_DAT,
            line_no,
        )?;
        let max = num_value(
            row_value(&tokens, max_column, FIELD_MIN_MAX_DAT, line_no)?,
            &what(max_column),
            FIELD_MIN_MAX_DAT,
            line_no,
        )?;
        series.push((time, field, min, max));
    }
    Ok(series)
}

// ---------------------------------------------------------------------------
// residuals.dat
// ---------------------------------------------------------------------------

/// Parses `residuals.dat` (the `residuals` function object output) into the
/// full `(time, [(field, initial residual)])` series. The field names after
/// the time column are taken verbatim from the header, matching the M5-11
/// log-parser naming (`Ux`/`Uy`/`Uz`, `p`, `k`, `omega`, …).
///
/// # Errors
///
/// [`CfdError::DatNoHeader`] without a `#` header line;
/// [`CfdError::DatParse`] naming the offending line for malformed rows.
// The `(time, [(field, residual)])` shape is the M5-12 task interface (and
// the `ProgressEvent::Residuals` payload), so keep it verbatim.
#[allow(clippy::type_complexity)]
pub fn parse_residuals(text: &str) -> Result<Vec<(f64, Vec<(String, f64)>)>, CfdError> {
    let parsed = parse_file(text, RESIDUALS_DAT)?;
    let fields: Vec<String> = parsed
        .columns
        .iter()
        .skip(1)
        .map(Col::name)
        .map(str::to_owned)
        .collect();

    let mut series = Vec::new();
    for (line_no, line) in parsed.rows {
        let tokens = tokenize(line, RESIDUALS_DAT, line_no)?;
        let time = row_time(&tokens, RESIDUALS_DAT, line_no)?;
        let values = &tokens[1..];
        if values.len() != fields.len() {
            return Err(dat(
                RESIDUALS_DAT,
                line_no,
                format!(
                    "expected {} residual values, found {}",
                    fields.len(),
                    values.len()
                ),
            ));
        }
        let residuals: Result<Vec<(String, f64)>, CfdError> = fields
            .iter()
            .zip(values)
            .map(|(field, token)| {
                let value = num_value(token, field, RESIDUALS_DAT, line_no)?;
                Ok((field.clone(), value))
            })
            .collect();
        series.push((time, residuals?));
    }
    Ok(series)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// Reads a fixture file from `tests/fixtures`.
    fn fixture(name: &str) -> String {
        let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("tests/fixtures")
            .join(name);
        std::fs::read_to_string(path).unwrap_or_else(|error| panic!("{name}: {error}"))
    }

    // --- forces ------------------------------------------------------------

    /// Legacy `forces.dat` (per-patch-group columns): the total force and
    /// moment groups win, `about` comes from the `# CofR` header line.
    #[test]
    fn parses_legacy_forces_fixture() {
        let series = parse_forces(&fixture("forces-legacy.dat")).expect("parses");
        assert_eq!(series.len(), 2);
        assert_relative_eq!(series[0].0, 0.001, epsilon = 1e-12);
        let (time, force) = &series[1];
        assert_relative_eq!(*time, 0.002, epsilon = 1e-12);
        assert_relative_eq!(force.total[0], 1.04084, epsilon = 1e-12);
        assert_relative_eq!(force.total[1], -0.001998, epsilon = 1e-12);
        assert_relative_eq!(force.total[2], 0.0026 + 6e-07, epsilon = 1e-12);
        assert_relative_eq!(force.pressure[0], 1.04, epsilon = 1e-12);
        assert_relative_eq!(force.pressure[1], -0.002, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[0], 0.00084, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[1], 2e-06, epsilon = 1e-12);
        // Pressure + viscous moment groups of the total block.
        assert_relative_eq!(force.moment[0], 0.08242, epsilon = 1e-12);
        assert_relative_eq!(force.moment[1], -0.02406, epsilon = 1e-12);
        assert_relative_eq!(force.moment[2], 0.019648, epsilon = 1e-12);
        assert_relative_eq!(force.about[0], 0.5, epsilon = 1e-12);
        assert_relative_eq!(force.about[2], 0.5, epsilon = 1e-12);
    }

    /// v2312 `force.dat`: flat `total_x … pressure_x … viscous_x …` headers,
    /// one scalar per column (the real writer layout); the moment stays
    /// zero.
    #[test]
    fn parses_v2312_force_fixture() {
        let series = parse_forces(&fixture("force-v2312.dat")).expect("parses");
        assert_eq!(series.len(), 2);
        let (_, force) = &series[1];
        assert_relative_eq!(force.total[0], 1.04084, epsilon = 1e-12);
        assert_relative_eq!(force.pressure[0], 1.04, epsilon = 1e-12);
        assert_relative_eq!(force.pressure[2], 0.0026, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[0], 0.00084, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[2], 1.2e-06, epsilon = 1e-12);
        assert_relative_eq!(force.moment[0], 0.0, epsilon = 0.0);
        assert_relative_eq!(force.about[0], 0.5, epsilon = 1e-12);
    }

    /// The same v2312 column layout with parenthesized vector values (as
    /// written by some writers/hand-edited files) parses identically — the
    /// parser accepts both row forms.
    #[test]
    fn parses_v2312_force_fixture_with_parenthesized_vectors() {
        let text = "\
# CofR : (0.5 0.5 0.5)
# Time       total_x        total_y        total_z        pressure_x     pressure_y     pressure_z     viscous_x      viscous_y      viscous_z
0.001        (0.52042 -0.001 0.0026) (0.52 -0.001 0.0013) (0.00042 2e-06 6e-07)
";
        let series = parse_forces(text).expect("parses");
        let force = &series[0].1;
        assert_relative_eq!(force.total[0], 0.52042, epsilon = 1e-12);
        assert_relative_eq!(force.pressure[0], 0.52, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[2], 6e-07, epsilon = 1e-12);
    }

    /// Per-patch groups ahead of the totals are ignored; the `total`
    /// groups are selected by name regardless of the group order.
    #[test]
    fn selects_total_groups_by_name() {
        let text = "\
# CofR : (0 0 0)
# Time     walls(pressure viscous porous)    total(pressure viscous porous)    moments(pressure viscous porous)
0.01       ((1 2 3) (4 5 6) (7 8 9))         ((10 20 30) (40 50 60) (70 80 90)) ((1 1 1) (2 2 2) (3 3 3))
";
        let series = parse_forces(text).expect("parses");
        let force = &series[0].1;
        assert_relative_eq!(force.pressure[0], 10.0, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[1], 50.0, epsilon = 1e-12);
        assert_relative_eq!(force.total[2], 90.0, epsilon = 1e-12);
        // The single `total` group wins for the force; `moments` supplies
        // the moment.
        assert_relative_eq!(force.moment[0], 3.0, epsilon = 1e-12);
        assert_relative_eq!(force.moment[2], 3.0, epsilon = 1e-12);
    }

    /// Comma-separated output (some versions) parses like tab-separated.
    #[test]
    fn parses_comma_separated_forces() {
        let text = "\
# CofR : (0.1, 0.2, 0.3)
# Time,forces(pressure viscous porous),moments(pressure viscous porous),total(pressure viscous porous),total(pressure viscous porous)
0.5,((1,2,3),(4,5,6),(0,0,0)),((0.1,0.2,0.3),(0.4,0.5,0.6),(0,0,0)),((1,2,3),(4,5,6),(0,0,0)),((0.1,0.2,0.3),(0.4,0.5,0.6),(0,0,0))
";
        let series = parse_forces(text).expect("parses");
        let force = &series[0].1;
        assert_relative_eq!(series[0].0, 0.5, epsilon = 1e-12);
        assert_relative_eq!(force.total[0], 5.0, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[1], 5.0, epsilon = 1e-12);
        assert_relative_eq!(force.moment[0], 0.5, epsilon = 1e-12);
        assert_relative_eq!(force.about[1], 0.2, epsilon = 1e-12);
    }

    /// A header without any `total` group falls back to `forces`/the last
    /// group for the force, and zeros for the moment.
    #[test]
    fn falls_back_without_total_group() {
        let text = "\
# Time     forces(pressure viscous porous)
1.0        ((2 4 6) (1 2 3) (0 0 0))
";
        let series = parse_forces(text).expect("parses");
        let force = &series[0].1;
        assert_relative_eq!(force.pressure[0], 2.0, epsilon = 1e-12);
        assert_relative_eq!(force.viscous[2], 3.0, epsilon = 1e-12);
        assert_relative_eq!(force.total[0], 3.0, epsilon = 1e-12);
        assert_relative_eq!(force.moment[0], 0.0, epsilon = 0.0);
    }

    /// Malformed rows and header problems produce errors naming the line.
    #[test]
    fn forces_errors_name_the_line() {
        let missing_header = "0.001 ((1 2 3) (4 5 6))";
        assert!(matches!(
            parse_forces(missing_header),
            Err(CfdError::DatNoHeader { file: FORCES_DAT })
        ));

        let bad_vector = "\
# Time     forces(pressure viscous porous)
0.001      ((1 2 3) (4 5 6))
0.002      ((1 2 x) (4 5 6))
";
        match parse_forces(bad_vector) {
            Err(CfdError::DatParse { file, line, .. }) => {
                assert_eq!(file, FORCES_DAT);
                assert_eq!(line, 3, "the offending row is named");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }

        let wrong_count = "\
# Time     forces(pressure viscous porous)    total(pressure viscous porous)
0.001      ((1 2 3) (4 5 6))
";
        match parse_forces(wrong_count) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 2);
                assert!(message.contains("expected 2 data columns"), "{message}");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }

        let header_only = "# Time     forces(pressure viscous porous)";
        match parse_forces(header_only) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 1);
                assert!(message.contains("no data rows"), "{message}");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }
    }

    /// A total group with fewer than pressure+viscous sub-vectors errors.
    #[test]
    fn truncated_total_group_errors() {
        let text = "\
# Time     total(pressure viscous porous)
0.001      ((1 2 3))
";
        match parse_forces(text) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 2);
                assert!(
                    message.contains("at least pressure and viscous"),
                    "{message}"
                );
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }
    }

    // --- coefficients ------------------------------------------------------

    /// The legacy 13-column `coefficients.dat` layout: `Cd`/`Cl` are found
    /// by name, not by column count.
    #[test]
    fn parses_coefficients_fixture() {
        let series = parse_coeffs(&fixture("coefficients.dat")).expect("parses");
        assert_eq!(series.len(), 2);
        let (time, cd, cl) = series[1];
        assert_relative_eq!(time, 0.002, epsilon = 1e-12);
        assert_relative_eq!(cd, 0.02468, epsilon = 1e-12);
        assert_relative_eq!(cl, -0.00246, epsilon = 1e-12);
    }

    /// Comma-separated coefficient rows and lowercase header names work;
    /// the total `Cd` column wins over the `Cd(f)` axle split.
    #[test]
    fn parses_comma_separated_coeffs() {
        let text = "\
# Time,cd,cm,cd(f),cd(r),cl,cl(f),cl(r)
0.1,0.3,0.01,0.2,0.1,-0.4,-0.3,-0.1
0.2,0.31,0.02,0.21,0.1,-0.42,-0.3,-0.12
";
        let series = parse_coeffs(text).expect("parses");
        assert_eq!(series.len(), 2);
        assert_relative_eq!(series[1].0, 0.2, epsilon = 1e-12);
        assert_relative_eq!(series[1].1, 0.31, epsilon = 1e-12);
        assert_relative_eq!(series[1].2, -0.42, epsilon = 1e-12);
    }

    /// Missing `Cd`/`Cl` columns error naming the header line.
    #[test]
    fn coeffs_missing_columns_error() {
        let text = "\
# Time   Cm
0.1      0.01
";
        match parse_coeffs(text) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 1, "the header line is named");
                assert!(message.contains("no 'Cd' column"), "{message}");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }
    }

    // --- yPlus -------------------------------------------------------------

    /// The final per-patch statistics come from the last written time
    /// block, in file (patch) order.
    #[test]
    fn parses_yplus_fixture() {
        let stats = parse_yplus(&fixture("yplus.dat")).expect("parses");
        assert_eq!(stats.len(), 2, "one entry per wall patch at the final time");
        assert_eq!(stats[0].patch, "body");
        assert_relative_eq!(stats[0].min, 0.13, epsilon = 1e-12);
        assert_relative_eq!(stats[0].max, 35.1, epsilon = 1e-12);
        assert_relative_eq!(stats[0].average, 1.3, epsilon = 1e-12);
        assert_eq!(stats[1].patch, "part");
        assert_relative_eq!(stats[1].min, 0.06, epsilon = 1e-12);
        assert_relative_eq!(stats[1].max, 22.2, epsilon = 1e-12);
        assert_relative_eq!(stats[1].average, 0.93, epsilon = 1e-12);
    }

    /// Earlier write blocks of the same patch are ignored.
    #[test]
    fn yplus_uses_the_final_time_block_only() {
        let stats = parse_yplus(&fixture("yplus.dat")).expect("parses");
        assert_relative_eq!(stats[0].min, 0.13, epsilon = 1e-12);
    }

    /// A patch appearing twice at the final time is malformed.
    #[test]
    fn yplus_duplicate_patch_errors() {
        let text = "\
# Time    patch    min    max    average
0.1       walls    0.1    1.0    0.5
0.1       walls    0.2    2.0    0.6
";
        match parse_yplus(text) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 3);
                assert!(message.contains("twice"), "{message}");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }
    }

    /// Missing header or columns error naming the file/line.
    #[test]
    fn yplus_errors() {
        assert!(matches!(
            parse_yplus("walls 0 1 2"),
            Err(CfdError::DatNoHeader { file: YPLUS_DAT })
        ));
        let text = "\
# Time    patch    min
0.1       walls    0.5
";
        match parse_yplus(text) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 1);
                assert!(message.contains("no 'max' column"), "{message}");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }
    }

    // --- fieldMinMax -------------------------------------------------------

    /// Series with the default `location true` layout (extra
    /// location/processor columns are skipped).
    #[test]
    fn parses_field_min_max_fixture() {
        let series = parse_field_min_max(&fixture("fieldminmax.dat")).expect("parses");
        assert_eq!(series.len(), 4);
        assert_eq!(
            series
                .iter()
                .map(|(_, field, ..)| field.as_str())
                .collect::<Vec<_>>(),
            ["p", "U", "p", "U"]
        );
        let (time, ref field, min, max) = series[2];
        assert_relative_eq!(time, 0.002, epsilon = 1e-12);
        assert_eq!(field, "p");
        assert_relative_eq!(min, -1.3e-05, epsilon = 1e-12);
        assert_relative_eq!(max, 0.00044, epsilon = 1e-12);
    }

    /// The compact `Time field min max` layout (location off) also parses.
    #[test]
    fn parses_compact_field_min_max_layout() {
        let text = "\
# Field minMax
# Time    field    min    max
1.0       p        -2     3
1.0       U        0      10
";
        let series = parse_field_min_max(text).expect("parses");
        assert_eq!(series.len(), 2);
        assert_relative_eq!(series[0].2, -2.0, epsilon = 1e-12);
        assert_relative_eq!(series[1].3, 10.0, epsilon = 1e-12);
    }

    /// Comma-separated rows work too.
    #[test]
    fn parses_comma_separated_field_min_max() {
        let text = "\
# Time,field,min,max
0.5,T,290.1,301.4
";
        let series = parse_field_min_max(text).expect("parses");
        assert_relative_eq!(series[0].2, 290.1, epsilon = 1e-12);
        assert_relative_eq!(series[0].3, 301.4, epsilon = 1e-12);
    }

    // --- residuals ---------------------------------------------------------

    /// Field names come verbatim from the header and match the M5-11 log
    /// parser naming.
    #[test]
    fn parses_residuals_fixture() {
        let series = parse_residuals(&fixture("residuals.dat")).expect("parses");
        assert_eq!(series.len(), 3);
        let (time, residuals) = &series[2];
        assert_relative_eq!(*time, 0.003, epsilon = 1e-12);
        assert_eq!(
            residuals
                .iter()
                .map(|(field, _)| field.as_str())
                .collect::<Vec<_>>(),
            ["Ux", "Uy", "Uz", "p", "k", "omega"]
        );
        assert_relative_eq!(residuals[0].1, 0.0987, epsilon = 1e-12);
        assert_relative_eq!(residuals[3].1, 0.0987, epsilon = 1e-12);
    }

    /// A row with the wrong number of values errors naming the line.
    #[test]
    fn residuals_row_length_error() {
        let text = "\
# Time   Ux   Uy
0.1      0.5  0.4
0.2      0.1
";
        match parse_residuals(text) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 3);
                assert!(message.contains("expected 2 residual values"), "{message}");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }
    }

    // --- tokenizer edge cases ----------------------------------------------

    /// A stray top-level `)` is an unbalanced paren (every legitimate
    /// parenthesized value is consumed while it is opened): it must error
    /// naming the line, not surface as an empty word / short-row error.
    #[test]
    fn stray_paren_errors_naming_the_line() {
        let text = "\
# Time   Ux   Uy
0.1      0.5  0.4)
";
        match parse_residuals(text) {
            Err(CfdError::DatParse { line, message, .. }) => {
                assert_eq!(line, 2);
                assert!(message.contains("stray ')'"), "{message}");
            }
            other => panic!("expected DatParse error, got {other:?}"),
        }
    }

    /// A bare paren group in the header is a grouping of column names:
    /// each whitespace-separated name becomes its own column (the names
    /// must not glue into one word).
    #[test]
    fn multi_word_bare_paren_header_splits_into_columns() {
        let text = "\
# Time (pressure viscous)
0.1     0.5        0.2
";
        let series = parse_residuals(text).expect("parses");
        assert_eq!(series.len(), 1);
        assert_eq!(series[0].0, 0.1);
        assert_eq!(
            series[0].1,
            vec![("pressure".to_owned(), 0.5), ("viscous".to_owned(), 0.2)]
        );
    }

    /// The single-name bare-paren spelling keeps working: `(total)` is one
    /// flat `total` column, and an empty `()` names no column.
    #[test]
    fn single_and_empty_bare_paren_headers_keep_working() {
        let text = "\
# Time (total)
0.1     0.5
";
        let series = parse_residuals(text).expect("parses");
        assert_eq!(series[0].1, vec![("total".to_owned(), 0.5)]);

        let empty = "\
# y+ ()
# Time    patch    min    max    average
0.1       walls    0.1    1.0    0.5
";
        let stats = parse_yplus(empty).expect("the empty group is skipped");
        assert_eq!(stats.len(), 1);
        assert_eq!(stats[0].patch, "walls");
    }
}
