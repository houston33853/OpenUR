//! Authoritative headless `our-server` binary (`OPERATIONS_AND_CONFIG.md §1.1–§1.2`).
//!
//! Modes:
//! 1. Local single-machine auto-launch:
//!    `our-server --local-mode [--bind 127.0.0.1:0] [--metrics-bind 127.0.0.1:0] [--scenario <manifest.toml>]`
//!    Prints a single JSON readiness line (`ServerReadyInfo`) to stdout and flushes immediately.
//! 2. Dedicated room server:
//!    `our-server --config <server.toml> [--scenario <manifest.toml>]`

use std::env;
use std::io::{self, Write};
use std::net::SocketAddr;
use std::path::PathBuf;
use std::process::ExitCode;

use our_schema::{CatalogManifest, CatalogRegistry, CompiledScenario};
use our_session_net::{OurServer, ServerConfig};

enum RunArgs {
    Help,
    Run {
        local_mode: bool,
        bind_override: Option<SocketAddr>,
        metrics_bind_override: Option<SocketAddr>,
        config_path: Option<PathBuf>,
        scenario_path: Option<PathBuf>,
    },
}

fn print_usage() {
    eprintln!(
        "Usage:\n  \
         our-server --local-mode [--bind 127.0.0.1:0] [--metrics-bind 127.0.0.1:0] [--scenario <manifest.toml>]\n  \
         our-server --config <server.toml> [--scenario <manifest.toml>]"
    );
}

fn parse_args() -> Result<RunArgs, String> {
    let mut local_mode = false;
    let mut bind_override: Option<SocketAddr> = None;
    let mut metrics_bind_override: Option<SocketAddr> = None;
    let mut config_path: Option<PathBuf> = None;
    let mut scenario_path: Option<PathBuf> = None;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "-h" | "--help" => return Ok(RunArgs::Help),
            "--local-mode" => local_mode = true,
            "--bind" => {
                let val = args.next().ok_or("--bind requires a SocketAddr argument")?;
                let addr: SocketAddr = val
                    .parse()
                    .map_err(|e| format!("invalid --bind '{val}': {e}"))?;
                bind_override = Some(addr);
            }
            "--metrics-bind" => {
                let val = args
                    .next()
                    .ok_or("--metrics-bind requires a SocketAddr argument")?;
                let addr: SocketAddr = val
                    .parse()
                    .map_err(|e| format!("invalid --metrics-bind '{val}': {e}"))?;
                metrics_bind_override = Some(addr);
            }
            "--config" => {
                let val = args.next().ok_or("--config requires a file path")?;
                config_path = Some(PathBuf::from(val));
            }
            "--scenario" => {
                let val = args.next().ok_or("--scenario requires a file path")?;
                scenario_path = Some(PathBuf::from(val));
            }
            other => return Err(format!("unknown argument '{other}'")),
        }
    }

    if !local_mode && config_path.is_none() {
        return Err("must specify either --local-mode or --config <server.toml>".to_owned());
    }
    if local_mode && config_path.is_some() {
        return Err("--local-mode and --config are mutually exclusive".to_owned());
    }

    Ok(RunArgs::Run {
        local_mode,
        bind_override,
        metrics_bind_override,
        config_path,
        scenario_path,
    })
}

#[tokio::main]
async fn main() -> ExitCode {
    let parsed = match parse_args() {
        Ok(RunArgs::Help) => {
            print_usage();
            return ExitCode::SUCCESS;
        }
        Ok(RunArgs::Run {
            local_mode,
            bind_override,
            metrics_bind_override,
            config_path,
            scenario_path,
        }) => (
            local_mode,
            bind_override,
            metrics_bind_override,
            config_path,
            scenario_path,
        ),
        Err(msg) => {
            eprintln!("error: {msg}");
            print_usage();
            return ExitCode::FAILURE;
        }
    };

    let (local_mode, bind_override, metrics_bind_override, config_path, scenario_path) = parsed;

    let config = if local_mode {
        let bind_addr = bind_override.unwrap_or_else(|| "127.0.0.1:0".parse().unwrap());
        let metrics_addr = metrics_bind_override.unwrap_or_else(|| "127.0.0.1:0".parse().unwrap());
        ServerConfig::local_default(bind_addr, metrics_addr)
    } else {
        let path = config_path.expect("validated config_path is Some");
        match ServerConfig::from_toml_file(&path) {
            Ok(mut cfg) => {
                if let Some(b) = bind_override {
                    cfg.network.bind_addr = b;
                }
                if let Some(m) = metrics_bind_override {
                    cfg.observability.metrics_listen_addr = m;
                }
                if let Err(err) = cfg.validate() {
                    eprintln!("FAIL config validation: {err}");
                    return ExitCode::FAILURE;
                }
                cfg
            }
            Err(err) => {
                eprintln!("FAIL loading {}: {err}", path.display());
                return ExitCode::FAILURE;
            }
        }
    };

    let scenario = match scenario_path {
        Some(ref path) => match CatalogManifest::load_scenario_from_toml_file(path) {
            Ok(sc) => sc,
            Err(err) => {
                eprintln!("FAIL loading scenario {}: {err}", path.display());
                return ExitCode::FAILURE;
            }
        },
        None => CompiledScenario::from_registry(CatalogRegistry::new()),
    };

    let server = match OurServer::start_scenario(config, scenario).await {
        Ok(s) => s,
        Err(err) => {
            eprintln!("FAIL starting our-server: {err}");
            return ExitCode::FAILURE;
        }
    };

    let ready_json = match serde_json::to_string(server.ready_info()) {
        Ok(j) => j,
        Err(err) => {
            eprintln!("FAIL serializing ready banner: {err}");
            return ExitCode::FAILURE;
        }
    };
    println!("{ready_json}");
    let _ = io::stdout().flush();

    if let Err(err) = tokio::signal::ctrl_c().await {
        eprintln!("signal error: {err}");
    }
    server.shutdown().await;
    ExitCode::SUCCESS
}
