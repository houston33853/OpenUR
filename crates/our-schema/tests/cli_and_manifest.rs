use std::path::PathBuf;
use std::process::Command;
use std::sync::atomic::{AtomicU64, Ordering};

use our_schema::{CatalogManifest, SchemaError};

static TEMP_SEQ: AtomicU64 = AtomicU64::new(1);

fn starter_manifest_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/starter_catalog.toml")
}

fn write_temp_manifest(label: &str, body: &str) -> PathBuf {
    let seq = TEMP_SEQ.fetch_add(1, Ordering::Relaxed);
    let path = std::env::temp_dir().join(format!(
        "our_schema_cli_test_{}_{}_{}.toml",
        std::process::id(),
        seq,
        label
    ));
    std::fs::write(&path, body).unwrap();
    path
}

fn run_cli(args: &[&str]) -> std::process::Output {
    Command::new(env!("CARGO_BIN_EXE_our-schema-check"))
        .args(args)
        .output()
        .expect("our-schema-check binary should launch")
}

#[test]
fn cli_validates_starter_catalog_and_reports_concurrent_v1_v2_hashes() {
    let path = starter_manifest_path();
    let registry = CatalogManifest::load_registry_from_toml_file(&path).unwrap();
    assert_eq!(registry.template_count(), 4);
    assert_eq!(registry.orgs().len(), 2);

    let out = run_cli(&["--print-hashes", path.to_str().unwrap()]);
    assert!(
        out.status.success(),
        "expected CLI success, stderr: {}",
        String::from_utf8_lossy(&out.stderr)
    );
    let stdout = String::from_utf8_lossy(&out.stdout);
    assert!(stdout.contains("OK "));
    assert!(stdout.contains("templates=4, org_nodes=2"));
    assert!(stdout.contains("our:air/recon_uav@v1 ->"));
    assert!(stdout.contains("our:air/recon_uav@v2 ->"));
}

#[test]
fn cli_and_manifest_fail_fast_on_all_roadmap_1_2a_error_classes() {
    // 1. Missing required field (`proxy_box_half_extents_m` omitted):
    let missing_field = r#"
schema_version = 1
[[templates]]
logical_id = "our:air/broken_missing_field"
version = 1
[templates.provenance]
kind = "FictionalParam"
source_citation = "Test"
license_spdx = "GPL-3.0-only"
[templates.presentation_spec.symbol]
pack_id = "app6"
domain = "Air"
default_echelon = "Individual"
function_code = "uav"
"#;
    assert!(matches!(
        CatalogManifest::load_registry_from_toml_str(missing_field),
        Err(SchemaError::ManifestParseError { .. })
    ));

    // 2. Illegal component combination (`kinematics` without `transform`):
    let illegal_combo = r#"
schema_version = 1
[[templates]]
logical_id = "our:air/broken_no_transform"
version = 1
[templates.provenance]
kind = "FictionalParam"
source_citation = "Test"
license_spdx = "GPL-3.0-only"
[templates.components.kinematics]
domain = "Air"
[templates.components.kinematics.envelope]
min_speed_mps = 10.0
max_speed_mps = 30.0
max_accel_mps2 = 5.0
max_decel_mps2 = 5.0
max_climb_rate_mps = 5.0
max_yaw_rate_rps = 1.0
max_pitch_rate_rps = 1.0
max_ang_accel_rps2 = 1.0
[templates.presentation_spec]
proxy_box_half_extents_m = [1.0, 1.0, 1.0]
[templates.presentation_spec.symbol]
pack_id = "app6"
domain = "Air"
default_echelon = "Individual"
function_code = "uav"
"#;
    assert!(matches!(
        CatalogManifest::load_registry_from_toml_str(illegal_combo),
        Err(SchemaError::ManifestParseError { .. })
    ));

    // 3. Circular organization reference (org 10 -> 20 -> 10):
    let cyclic_org = r#"
schema_version = 1
[[org_nodes]]
org_id = 10
faction_id = 1
name = "Wing A"
echelon = "Brigade"
parent_org = 20

[[org_nodes]]
org_id = 20
faction_id = 1
name = "Wing B"
echelon = "Brigade"
parent_org = 10
"#;
    assert!(matches!(
        CatalogManifest::load_registry_from_toml_str(cyclic_org),
        Err(SchemaError::OrgCycleDetected { .. })
    ));
    let cyclic_path = write_temp_manifest("cyclic_org", cyclic_org);
    let cli_cyclic = run_cli(&[cyclic_path.to_str().unwrap()]);
    assert!(!cli_cyclic.status.success());
    assert!(String::from_utf8_lossy(&cli_cyclic.stderr).contains("cycle detected"));
    let _ = std::fs::remove_file(&cyclic_path);

    // 4. Pinned SHA-256 mismatch (`expected_template_hash` tampered):
    let bad_sha = r#"
schema_version = 1
[[templates]]
logical_id = "our:ground/sha_tamper"
version = 1
expected_template_hash = "0000000000000000000000000000000000000000000000000000000000000000"
[templates.provenance]
kind = "FictionalParam"
source_citation = "Test"
license_spdx = "GPL-3.0-only"
[templates.components.transform]
default_space_zone = 0
bounding_radius_m = 5.0
[templates.presentation_spec]
proxy_box_half_extents_m = [2.0, 2.0, 2.0]
[templates.presentation_spec.symbol]
pack_id = "app6"
domain = "Ground"
default_echelon = "Individual"
function_code = "post"
"#;
    assert!(matches!(
        CatalogManifest::load_registry_from_toml_str(bad_sha),
        Err(SchemaError::TemplateHashMismatch { .. })
    ));
    let bad_sha_path = write_temp_manifest("bad_sha", bad_sha);
    let cli_bad_sha = run_cli(&[bad_sha_path.to_str().unwrap()]);
    assert!(!cli_bad_sha.status.success());
    assert!(String::from_utf8_lossy(&cli_bad_sha.stderr).contains("SHA-256 mismatch"));
    let _ = std::fs::remove_file(&bad_sha_path);

    // 5. Same `(logical_id, version)` overwritten with modified content -> Fail-Fast conflict!
    let version_conflict = r#"
schema_version = 1
[[templates]]
logical_id = "our:ground/beacon"
version = 1
[templates.provenance]
kind = "FictionalParam"
source_citation = "Test"
license_spdx = "GPL-3.0-only"
[templates.components.transform]
default_space_zone = 0
bounding_radius_m = 5.0
[templates.presentation_spec]
proxy_box_half_extents_m = [1.0, 1.0, 1.0]
[templates.presentation_spec.symbol]
pack_id = "app6"
domain = "Ground"
default_echelon = "Individual"
function_code = "beacon"

[[templates]]
logical_id = "our:ground/beacon"
version = 1
[templates.provenance]
kind = "FictionalParam"
source_citation = "Test"
license_spdx = "GPL-3.0-only"
[templates.components.transform]
default_space_zone = 0
bounding_radius_m = 12.0
[templates.presentation_spec]
proxy_box_half_extents_m = [1.0, 1.0, 1.0]
[templates.presentation_spec.symbol]
pack_id = "app6"
domain = "Ground"
default_echelon = "Individual"
function_code = "beacon"
"#;
    assert!(matches!(
        CatalogManifest::load_registry_from_toml_str(version_conflict),
        Err(SchemaError::TemplateVersionConflict { version: 1, .. })
    ));

    // 6. Unknown CLI flag or non-existent manifest path exits non-zero cleanly:
    assert!(!run_cli(&["--unknown-flag"]).status.success());
    assert!(!run_cli(&["/nonexistent/path/manifest.toml"]).status.success());

    // 7. Typo'd nested TOML field (`parent_og = 100` instead of `parent_org = 100`) is rejected
    //    Fail-Fast instead of silently falling back to `parent_org = None`:
    let nested_typo = r#"
schema_version = 1
[[org_nodes]]
org_id = 100
faction_id = 1
name = "Root"
echelon = "Brigade"

[[org_nodes]]
org_id = 110
faction_id = 1
name = "Detachment"
echelon = "Battalion"
parent_og = 100
"#;
    assert!(matches!(
        CatalogManifest::load_registry_from_toml_str(nested_typo),
        Err(SchemaError::ManifestParseError { .. })
    ));
}
