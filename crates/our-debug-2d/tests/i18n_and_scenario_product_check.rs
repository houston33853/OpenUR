#![forbid(unsafe_code)]

use std::collections::BTreeSet;
use std::path::PathBuf;
use std::time::Duration;

use our_debug_2d::symbology::control_mode_badge_localized;
use our_debug_2d::{
    CatalogTemplateEntry, ConnectMode, DebugSessionBridge, EntityKey, I18nCatalog, Lang, LocalePack,
};
use our_schema::{CatalogManifest, SchemaError};
use our_session_net::wire::pb;
use our_session_net::{OurServer, ServerConfig};

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .parent()
        .unwrap()
        .to_path_buf()
}

#[test]
fn builtin_zh_tw_and_en_us_packs_enforce_strict_key_and_placeholder_parity() {
    let i18n = I18nCatalog::builtin().expect("builtin locales must validate cleanly");
    assert_eq!(i18n.t(Lang::ZhTw, "window_title"), "OUR 2D 戰場態勢沙盤");
    assert_eq!(
        i18n.t(Lang::EnUs, "window_title"),
        "OUR 2D Situational Sandbox"
    );

    let zh_badge = i18n.tf(
        Lang::ZhTw,
        "hud_session_badge",
        &[
            ("session_id", "1"),
            ("faction_id", "1"),
            ("addr", "127.0.0.1:7443"),
            ("tick", "42"),
        ],
    );
    assert!(zh_badge.contains("會話 #1") && zh_badge.contains("拍號 42"));

    assert_eq!(
        control_mode_badge_localized(
            pb::ActiveControlMode::ControlModeHumanRemote as i32,
            &i18n,
            Lang::ZhTw
        )
        .0,
        "人工"
    );
    assert_eq!(
        control_mode_badge_localized(
            pb::ActiveControlMode::ControlModeOnboardAi as i32,
            &i18n,
            Lang::ZhTw
        )
        .0,
        "機載AI"
    );
    assert_eq!(
        i18n.event_label(Lang::ZhTw, "control_lease_fallback"),
        "斷鏈自動降級接管"
    );
    assert_eq!(
        i18n.event_label(Lang::ZhTw, "custom_mod_event"),
        "custom_mod_event"
    );

    // Verify Fail-Fast rejection on missing keys, orphan keys, and placeholder mismatch.
    let base = LocalePack::from_toml_str(
        r#"
locale_id = "en-US"
display_name = "English"
[strings]
greet = "Unit #{id} at {tick}"
pause = "Pause"
"#,
    )
    .unwrap();

    let missing_key = LocalePack::from_toml_str(
        r#"
locale_id = "zh-TW"
display_name = "繁體中文"
[strings]
greet = "單位 #{id} 拍號 {tick}"
"#,
    )
    .unwrap();
    assert!(base.verify_parity_with(&missing_key).is_err());

    let bad_placeholder = LocalePack::from_toml_str(
        r#"
locale_id = "zh-TW"
display_name = "繁體中文"
[strings]
greet = "單位 #{unit_id} 拍號 {tick}"
pause = "暫停"
"#,
    )
    .unwrap();
    assert!(base.verify_parity_with(&bad_placeholder).is_err());

    assert!(LocalePack::from_toml_str(
        r#"
locale_id = "zh-TW"
display_name = "繁體中文"
[strings]
broken = "unclosed {token"
"#
    )
    .is_err());
}

#[test]
fn scenario_fail_fast_rejects_dangling_template_and_invalid_c2_anchor() {
    let starter = std::fs::read_to_string(
        repo_root().join("crates/our-schema/examples/starter_catalog.toml"),
    )
    .unwrap();

    // 1. Dangling template reference in `[[initial_entities]]` -> DanglingReference
    let dangling = format!(
        "{starter}\n[[initial_entities]]\nlogical_id = \"our:air/non_existent\"\nfaction_id = 1\nlat_deg = 24.0\nlon_deg = 121.0\n"
    );
    assert!(matches!(
        CatalogManifest::load_scenario_from_toml_str(&dangling),
        Err(SchemaError::DanglingReference { .. })
    ));

    // 2. `is_c2_anchor = true` on a template without CommsSpec (`district_hospital`) -> IllegalComponentCombination
    let bad_anchor = format!(
        "{starter}\n[[initial_entities]]\nlogical_id = \"our:civilian/district_hospital\"\nfaction_id = 3\nlat_deg = 24.0\nlon_deg = 121.0\nis_c2_anchor = true\n"
    );
    assert!(matches!(
        CatalogManifest::load_scenario_from_toml_str(&bad_anchor),
        Err(SchemaError::IllegalComponentCombination { .. })
    ));

    // 3. Out-of-bounds `initial_camera.half_extent_m` -> InvalidNumericField
    let bad_cam = starter.replacen(
        "schema_version = 1",
        "schema_version = 1\n\n[initial_camera]\nlat_deg = 24.0\nlon_deg = 121.0\nhalf_extent_m = 50.0",
        1,
    );
    assert!(matches!(
        CatalogManifest::load_scenario_from_toml_str(&bad_cam),
        Err(SchemaError::InvalidNumericField { .. })
    ));
}

#[tokio::test]
async fn joint_sandbox_demo_scenario_boots_prepopulated_battlefield_and_extracts_templates() {
    let scenario_path = repo_root().join("scenarios/joint_sandbox_demo.toml");
    let compiled = CatalogManifest::load_scenario_from_toml_file(&scenario_path)
        .expect("joint_sandbox_demo.toml must compile cleanly");
    assert_eq!(compiled.initial_entities.len(), 7);
    let (cam_lla, cam_extent) = compiled
        .initial_camera
        .expect("joint_sandbox_demo.toml must specify initial_camera");

    let entries = CatalogTemplateEntry::from_registry(&compiled.registry);
    assert_eq!(entries.len(), 5);
    let slots: BTreeSet<String> = entries
        .iter()
        .flat_map(|e| e.effector_slots.iter().cloned())
        .collect();
    assert_eq!(
        slots,
        BTreeSet::from([
            "ew_jammer_pod".to_owned(),
            "light_strike".to_owned(),
            "sam_interceptor".to_owned(),
        ])
    );

    let server = OurServer::start_scenario(
        ServerConfig::local_default(
            "127.0.0.1:0".parse().unwrap(),
            "127.0.0.1:0".parse().unwrap(),
        ),
        compiled,
    )
    .await
    .unwrap();
    let ready = server.ready_info().clone();

    let mut bridge = DebugSessionBridge::connect(
        ConnectMode::RemotePinned {
            server_addr: ready.quic_addr,
            server_name: "localhost".to_owned(),
            cert_sha256_hex: ready.cert_sha256,
            auth_token: String::new(),
            client_id: "product-scenario-check".to_owned(),
        },
        cam_lla,
        cam_extent,
    )
    .await
    .unwrap();

    // Without ANY runtime Director spawn_entity calls, Faction 1 must immediately see its 4
    // deployed units (#1..=#4), merged multi-channel coverage (including SAM annular hole ring),
    // and detected hostile TrackTable contacts!
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    loop {
        let ok = {
            let st = bridge.state().read().unwrap();
            let own_ready = (1..=4).all(|id| {
                st.live
                    .units
                    .contains_key(&EntityKey { is_track: false, id })
            });
            let has_hostile_track = st.live.units.values().any(|u| u.key.is_track);
            let channels: BTreeSet<&str> =
                st.live.graphics.iter().map(|g| g.channel_id.as_str()).collect();
            let has_sam_annular_hole = st.live.graphics.iter().any(|g| !g.hole_rings.is_empty());
            own_ready
                && has_hostile_track
                && has_sam_annular_hole
                && channels.contains("SENSOR")
                && channels.contains("COMMS")
                && channels.contains("KINETIC_STRUCTURAL")
                && channels.contains("THERMAL_BLAST")
                && channels.contains("EM_JAMMING")
        };
        if ok {
            break;
        }
        assert!(
            tokio::time::Instant::now() < deadline,
            "timed out waiting for pre-populated joint_sandbox_demo battlefield projection"
        );
        tokio::time::sleep(Duration::from_millis(25)).await;
    }

    bridge.shutdown();
    server.shutdown().await;
}
