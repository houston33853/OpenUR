//! CLI validator (`our-schema-check`) for open-catalog `.toml` manifests (`ROADMAP.md §1.2a`).
//!
//! Exits with status code `0` on full validation pass, and non-zero immediately on any missing
//! field, unknown key, illegal component combination, dangling reference, SHA-256 mismatch,
//! version overwrite conflict, or cyclic organization reference.

use std::env;
use std::path::PathBuf;
use std::process::ExitCode;

use our_schema::CatalogManifest;

fn print_usage() {
    eprintln!("Usage: our-schema-check [--print-hashes] <manifest.toml> [<manifest2.toml> ...]");
}

fn main() -> ExitCode {
    let mut print_hashes = false;
    let mut paths: Vec<PathBuf> = Vec::new();

    for arg in env::args().skip(1) {
        match arg.as_str() {
            "-h" | "--help" => {
                print_usage();
                return ExitCode::SUCCESS;
            }
            "--print-hashes" => {
                print_hashes = true;
            }
            flag if flag.starts_with('-') => {
                eprintln!("error: unknown flag '{flag}'");
                print_usage();
                return ExitCode::FAILURE;
            }
            path => paths.push(PathBuf::from(path)),
        }
    }

    if paths.is_empty() {
        eprintln!("error: no manifest file specified");
        print_usage();
        return ExitCode::FAILURE;
    }

    for path in &paths {
        let scenario = match CatalogManifest::load_scenario_from_toml_file(path) {
            Ok(sc) => sc,
            Err(err) => {
                eprintln!("FAIL {}: {err}", path.display());
                return ExitCode::FAILURE;
            }
        };
        let registry = &scenario.registry;

        let catalog_hash = match registry.catalog_hash() {
            Ok(h) => h,
            Err(err) => {
                eprintln!("FAIL {}: {err}", path.display());
                return ExitCode::FAILURE;
            }
        };

        println!(
            "OK {}: templates={}, org_nodes={}, initial_entities={}, catalog_hash={}",
            path.display(),
            registry.template_count(),
            registry.orgs().len(),
            scenario.initial_entities.len(),
            catalog_hash,
        );

        if print_hashes {
            for tpl in registry.templates() {
                println!(
                    "  template {}@v{} -> {}",
                    tpl.logical_id().as_str(),
                    tpl.version(),
                    tpl.template_hash()
                );
            }
        }
    }

    ExitCode::SUCCESS
}
