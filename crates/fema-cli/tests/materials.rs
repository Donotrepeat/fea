//! Integration tests for `fema materials` (task M2-11, assert_cmd).
//!
//! All runs use the global `--config` flag with a fixture directory, so the
//! tests never touch the developer's real `~/.config/fema/materials.toml`.

use std::fs;
use std::path::{Path, PathBuf};

use assert_cmd::Command;
use predicates::prelude::*;
use tempfile::TempDir;

/// The binary under test.
fn fema() -> Command {
    Command::cargo_bin("fema").expect("fema binary must be buildable")
}

/// Absolute path of a tests/fixtures/<name> directory.
fn fixture(name: &str) -> String {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join(name)
        .to_string_lossy()
        .into_owned()
}

/// The `fema/materials.toml` file inside a config fixture directory.
fn materials_file(name: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join(name)
        .join("fema")
        .join("materials.toml")
}

#[test]
fn list_contains_builtins_and_the_fixture_user_material() {
    fema()
        .args(["--config", &fixture("materials-user"), "materials", "list"])
        .assert()
        .success()
        .stdout(
            predicates::str::contains("Steel")
                .and(predicates::str::contains("MysteryGoo"))
                .and(predicates::str::contains("built-in"))
                .and(predicates::str::contains("user file")),
        );
}

#[test]
fn list_without_a_user_file_shows_builtins_only() {
    let dir = TempDir::new().expect("tempdir");
    fema()
        .args([
            "--config",
            dir.path().to_string_lossy().as_ref(),
            "materials",
            "list",
        ])
        .assert()
        .success()
        .stdout(
            predicates::str::contains("Steel").and(predicates::str::contains("MysteryGoo").not()),
        );
}

#[test]
fn show_overridden_steel_shows_the_user_values_and_file() {
    fema()
        .args([
            "--config",
            &fixture("materials-user"),
            "materials",
            "show",
            "Steel",
        ])
        .assert()
        .success()
        .stdout(
            predicates::str::contains("111 GPa")
                .and(predicates::str::contains("user file"))
                .and(predicates::str::contains(
                    materials_file("materials-user").display().to_string(),
                )),
        );
}

#[test]
fn show_is_case_insensitive() {
    fema()
        .args([
            "--config",
            &fixture("materials-user"),
            "materials",
            "show",
            "mysterygoo",
        ])
        .assert()
        .success()
        .stdout(predicates::str::contains("MysteryGoo"));
}

#[test]
fn show_unknown_name_exits_two_with_did_you_mean() {
    fema()
        .args([
            "--config",
            &fixture("materials-user"),
            "materials",
            "show",
            "Stel",
        ])
        .assert()
        .failure()
        .code(2)
        .stderr(predicates::str::contains("did you mean"));
}

#[test]
fn broken_user_file_exits_two_with_path_and_toml_span() {
    let path = materials_file("materials-broken");
    fema()
        .args([
            "--config",
            &fixture("materials-broken"),
            "materials",
            "list",
        ])
        .assert()
        .failure()
        .code(2)
        .stderr(
            predicates::str::contains(path.display().to_string())
                .and(predicates::str::contains("TOML parse error at line 8")),
        );
}

#[test]
fn materials_without_a_subcommand_is_a_usage_error() {
    fema().arg("materials").assert().failure().code(2);
}

/// A missing config directory named by `--config` must not fail: the user
/// file is simply absent and the built-ins are listed.
#[test]
fn config_dir_that_does_not_exist_yet_is_not_an_error() {
    let dir = TempDir::new().expect("tempdir");
    let missing = dir.path().join("never-created");
    fema()
        .args([
            "--config",
            missing.to_string_lossy().as_ref(),
            "materials",
            "list",
        ])
        .assert()
        .success()
        .stdout(predicates::str::contains("Steel"));
}

#[test]
fn fixtures_stay_in_sync_with_the_tests_assumptions() {
    // The tests above assert on specific fixture contents.
    let user = fs::read_to_string(materials_file("materials-user")).expect("fixture must exist");
    assert!(
        user.contains("name = \"Steel\"") && user.contains("youngs_modulus = 111e9"),
        "the override fixture must redefine Steel with E = 111 GPa"
    );
    assert!(user.contains("name = \"MysteryGoo\""));
    let broken =
        fs::read_to_string(materials_file("materials-broken")).expect("fixture must exist");
    assert!(
        broken.contains("youngs_modulus = \"not a number\""),
        "the broken fixture must keep its span on line 8"
    );
}
