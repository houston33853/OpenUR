//! Pure-Rust `egui` 2D debugging client entry point (`ROADMAP.md §1.3c`).
//!
//! Launches strictly via the dual-process C/S QUIC path (`--local-mode` auto-launching headless
//! `our-server`, or `--connect` against a dedicated room), loading camera anchors, template catalogs,
//! and `zh-TW`/`en-US` language packs purely from data/CLI without hardcoded test coordinates.

#![forbid(unsafe_code)]

use std::net::SocketAddr;
use std::path::PathBuf;

use our_schema::CatalogManifest;
use our_spatial::LlaCoord;

use our_debug_2d::{
    install_cjk_fonts, resolve_sibling_server_bin, CatalogTemplateEntry, ConnectMode, DebugError,
    DebugSessionBridge, I18nCatalog, Lang, SandboxDebugApp,
};

struct LaunchOptions {
    mode: ConnectMode,
    lang: Lang,
    font_path: Option<PathBuf>,
    initial_anchor: LlaCoord,
    initial_half_extent_m: f64,
    catalog_templates: Vec<CatalogTemplateEntry>,
}

fn print_usage() {
    eprintln!(
        "Usage:\n  \
         our-debug-2d --local-mode [--scenario <path.toml>] [--server-bin <path>] [--lang zh-TW|en-US] [--font <path>] [--lat <deg> --lon <deg> [--extent-km <km>]]\n  \
         our-debug-2d --connect <host:port> [--token <auth_token>] (--cert-sha256 <64-hex> | --ca-pem <path>) [--scenario <path.toml>] [--server-name <name>] [--lang zh-TW|en-US]"
    );
}

fn parse_args() -> Result<LaunchOptions, DebugError> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.iter().any(|a| a == "--help" || a == "-h") {
        print_usage();
        std::process::exit(0);
    }

    let mut local_mode = false;
    let mut scenario_path: Option<PathBuf> = None;
    let mut server_bin: Option<PathBuf> = None;
    let mut connect_addr: Option<SocketAddr> = None;
    let mut token: Option<String> = None;
    let mut cert_sha256: Option<String> = None;
    let mut ca_pem: Option<PathBuf> = None;
    let mut server_name = "localhost".to_owned();
    let mut lang = Lang::ZhTw;
    let mut font_path: Option<PathBuf> = None;
    let mut lat_override: Option<f64> = None;
    let mut lon_override: Option<f64> = None;
    let mut extent_km_override: Option<f64> = None;

    let mut i = 0;
    while i < args.len() {
        let next_val = |idx: usize, flag: &str| -> Result<String, DebugError> {
            args.get(idx + 1).cloned().ok_or_else(|| DebugError::InvalidArg {
                reason: format!("missing value for {flag}"),
            })
        };
        match args[i].as_str() {
            "--local-mode" => {
                local_mode = true;
                i += 1;
            }
            "--scenario" => {
                scenario_path = Some(PathBuf::from(next_val(i, "--scenario")?));
                i += 2;
            }
            "--server-bin" => {
                server_bin = Some(PathBuf::from(next_val(i, "--server-bin")?));
                i += 2;
            }
            "--connect" => {
                let raw = next_val(i, "--connect")?;
                connect_addr = Some(raw.parse().map_err(|_| DebugError::InvalidArg {
                    reason: format!("invalid socket address '{raw}' for --connect"),
                })?);
                i += 2;
            }
            "--token" => {
                token = Some(next_val(i, "--token")?);
                i += 2;
            }
            "--cert-sha256" => {
                cert_sha256 = Some(next_val(i, "--cert-sha256")?);
                i += 2;
            }
            "--ca-pem" => {
                ca_pem = Some(PathBuf::from(next_val(i, "--ca-pem")?));
                i += 2;
            }
            "--server-name" => {
                server_name = next_val(i, "--server-name")?;
                i += 2;
            }
            "--lang" => {
                lang = Lang::from_tag(&next_val(i, "--lang")?)?;
                i += 2;
            }
            "--font" => {
                font_path = Some(PathBuf::from(next_val(i, "--font")?));
                i += 2;
            }
            "--lat" => {
                let raw = next_val(i, "--lat")?;
                lat_override = Some(raw.parse().map_err(|_| DebugError::InvalidArg {
                    reason: format!("invalid --lat float '{raw}'"),
                })?);
                i += 2;
            }
            "--lon" => {
                let raw = next_val(i, "--lon")?;
                lon_override = Some(raw.parse().map_err(|_| DebugError::InvalidArg {
                    reason: format!("invalid --lon float '{raw}'"),
                })?);
                i += 2;
            }
            "--extent-km" => {
                let raw = next_val(i, "--extent-km")?;
                extent_km_override = Some(raw.parse().map_err(|_| DebugError::InvalidArg {
                    reason: format!("invalid --extent-km float '{raw}'"),
                })?);
                i += 2;
            }
            unknown => {
                return Err(DebugError::InvalidArg {
                    reason: format!("unknown CLI flag '{unknown}'"),
                });
            }
        }
    }

    if local_mode && connect_addr.is_some() {
        return Err(DebugError::InvalidArg {
            reason: "cannot combine --local-mode with --connect".to_owned(),
        });
    }
    if lat_override.is_some() != lon_override.is_some() {
        return Err(DebugError::InvalidArg {
            reason: "--lat and --lon must be specified together".to_owned(),
        });
    }

    // Load scenario metadata locally Fail-Fast when `--scenario` is supplied so UI templates &
    // initial camera anchor come directly from product data.
    let (scenario_cam, catalog_templates) = if let Some(ref sc_path) = scenario_path {
        let compiled = CatalogManifest::load_scenario_from_toml_file(sc_path).map_err(|err| {
            DebugError::InvalidArg {
                reason: format!("scenario validation failed for {}: {err}", sc_path.display()),
            }
        })?;
        (
            compiled.initial_camera,
            CatalogTemplateEntry::from_registry(&compiled.registry),
        )
    } else {
        (None, Vec::new())
    };

    let default_anchor = LlaCoord::from_degrees(0.0, 0.0, 0.0).expect("valid prime meridian origin");
    let (mut initial_anchor, mut initial_half_extent_m) =
        scenario_cam.unwrap_or((default_anchor, 3_800_000.0));

    if let (Some(lat), Some(lon)) = (lat_override, lon_override) {
        initial_anchor = LlaCoord::from_degrees(lat, lon, 0.0)?;
    }
    if let Some(ext_km) = extent_km_override {
        if !ext_km.is_finite() || !(0.5..=6_000.0).contains(&ext_km) {
            return Err(DebugError::InvalidArg {
                reason: "--extent-km must be in [0.5, 6000.0]".to_owned(),
            });
        }
        initial_half_extent_m = ext_km * 1_000.0;
    }

    let mode = if let Some(server_addr) = connect_addr {
        let auth_token = token.unwrap_or_default();
        match (cert_sha256, ca_pem) {
            (Some(hex), None) => ConnectMode::RemotePinned {
                server_addr,
                server_name,
                cert_sha256_hex: hex,
                auth_token,
                client_id: "our-debug-2d".to_owned(),
            },
            (None, Some(path)) => ConnectMode::RemoteCa {
                server_addr,
                server_name,
                ca_pem_path: path,
                auth_token,
                client_id: "our-debug-2d".to_owned(),
            },
            _ => {
                return Err(DebugError::InvalidArg {
                    reason: "--connect requires exactly one of --cert-sha256 or --ca-pem"
                        .to_owned(),
                });
            }
        }
    } else {
        let resolved_bin = resolve_sibling_server_bin(server_bin.as_deref())?;
        ConnectMode::LocalAutoLaunch {
            server_bin: resolved_bin,
            scenario_path,
            client_id: "our-debug-2d-local".to_owned(),
        }
    };

    Ok(LaunchOptions {
        mode,
        lang,
        font_path,
        initial_anchor,
        initial_half_extent_m,
        catalog_templates,
    })
}

fn main() {
    let opts = match parse_args() {
        Ok(o) => o,
        Err(err) => {
            eprintln!("our-debug-2d startup error: {err}");
            print_usage();
            std::process::exit(1);
        }
    };

    let i18n = match I18nCatalog::builtin() {
        Ok(cat) => cat,
        Err(err) => {
            eprintln!("our-debug-2d i18n error: {err}");
            std::process::exit(1);
        }
    };

    let window_title = i18n.t(opts.lang, "window_title").to_owned();
    let bridge = match DebugSessionBridge::connect_blocking(
        opts.mode,
        opts.initial_anchor,
        opts.initial_half_extent_m,
    ) {
        Ok(b) => b,
        Err(err) => {
            eprintln!("our-debug-2d connection failed: {err}");
            std::process::exit(1);
        }
    };

    let lang = opts.lang;
    let font_path = opts.font_path;
    let catalog_templates = opts.catalog_templates;

    let native_options = eframe::NativeOptions::default();
    if let Err(err) = eframe::run_native(
        &window_title,
        native_options,
        Box::new(move |cc| {
            install_cjk_fonts(&cc.egui_ctx, font_path.as_deref())?;
            Ok(Box::new(SandboxDebugApp::with_options(
                bridge,
                i18n,
                lang,
                catalog_templates,
            )))
        }),
    ) {
        eprintln!("eframe launch error: {err}");
        std::process::exit(1);
    }
}
