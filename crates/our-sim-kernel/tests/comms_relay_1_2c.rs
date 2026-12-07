use std::collections::BTreeSet;
use std::path::PathBuf;
use std::sync::Arc;

use glam::Quat;
use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, CommsBearerKind, CommsBearerSpec, CommsSpec,
    ComponentBundle, ComponentBundleParts, EchelonLevel, EmconLevel, EntityTemplate, FactionId,
    Identifier, IdentitySpec, KinematicsSpec, PresentationSpec, ProtectedStatus, ProvenanceKind,
    ProvenanceMeta, RoEPolicy, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    lla_to_ecef, AnalyticalRidgeEnv, EnvProvider, KinematicEnvelope, LlaCoord, MobilityDomain,
    SpaceZoneId, TransformEcef,
};

use our_sim_kernel::{
    CommandRejectReason, CommsRuntimeComponent, FactPayload, KernelCommand, KernelError,
    KernelInputEnvelope, LinkState, SessionClock, SimWorld, SpawnParams, WorldSnapshot,
};

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn starter_catalog() -> CatalogRegistry {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("our-schema/examples/starter_catalog.toml");
    our_schema::CatalogManifest::load_registry_from_toml_file(&path).unwrap()
}

fn make_comms_template(
    logical_id: &str,
    domain: Option<MobilityDomain>,
    bearers: Vec<CommsBearerSpec>,
    is_relay_capable: bool,
    max_relay_hops: u8,
) -> EntityTemplate {
    let kinematics = domain.map(|d| {
        KinematicsSpec::new(
            d,
            KinematicEnvelope::try_new(0.0, 40.0, 5.0, 5.0, 5.0, 0.5, 0.5, 1.0).unwrap(),
        )
    });
    let comms = CommsSpec::try_new(
        bearers,
        BTreeSet::from([id("tdl_c2")]),
        EmconLevel::Delta,
        is_relay_capable,
        max_relay_hops,
        0.2,
        false,
    )
    .unwrap();

    EntityTemplate::try_new(
        id(logical_id),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Node 1.2c.1 Comms Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            kinematics,
            comms: Some(comms),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Air,
                default_echelon: EchelonLevel::Individual,
                function_code: id("comms_node"),
            },
            [2.0, 2.0, 2.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap()
}

#[test]
fn mountain_ridge_blocks_direct_rf_and_high_altitude_relay_restores_c2_link() {
    let mut catalog = starter_catalog();
    let gcs_tpl = make_comms_template(
        "our:ground/c2_gcs",
        None,
        vec![CommsBearerSpec::try_new(
            id("uhf_los"),
            CommsBearerKind::RadioRf,
            100_000.0,
            5_000_000,
            true,
        )
        .unwrap()],
        false,
        0,
    );
    let gcs_hash = catalog.register_template(gcs_tpl).unwrap();
    let uav_hash = catalog
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();

    // 1,800 m mountain ridge along 25.00 N blocking low-altitude N-S line of sight!
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 1800.0, 18_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    // GCS south of ridge (24.80 N, 121.00 E, 30 m):
    let gcs_id = world
        .spawn_entity(SpawnParams {
            template_hash: gcs_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(24.80, 121.0, 30.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    // Valley UAV north of ridge (25.20 N, 121.00 E, 350 m — ~44 km away, occluded by 1,800 m peak!):
    let valley_uav_id = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.20, 121.0, 350.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1: Valley UAV loses RF LOS behind the mountain; GCS remains Connected (0 hops).
    let r1 = world.step_one_tick().unwrap();
    {
        let gcs_c = world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(gcs_id).unwrap())
            .unwrap();
        assert_eq!(gcs_c.link_state, LinkState::Connected);
        assert_eq!(gcs_c.active_relay_hops, 0);

        let uav_c = world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(valley_uav_id).unwrap())
            .unwrap();
        assert_eq!(uav_c.link_state, LinkState::Lost);
        assert_eq!(uav_c.effective_bandwidth_bps, 0);
    }
    assert!(r1.events.iter().any(|ev| matches!(
        ev.payload,
        FactPayload::CommsLinkChanged {
            entity_id,
            previous: LinkState::Connected,
            current: LinkState::Lost,
            active_relay_hops: 0,
        } if entity_id == valley_uav_id
    )));

    // Spawn an opposing-faction UAV high above the ridge first — MUST NEVER relay for Faction 1!
    let relay_tf = TransformEcef::try_new(
        SpaceZoneId::GLOBAL,
        lla_to_ecef(LlaCoord::from_degrees(25.00, 121.0, 4500.0).unwrap()),
        Quat::IDENTITY,
    )
    .unwrap();
    world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(relay_tf),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(
        world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(valley_uav_id).unwrap())
            .unwrap()
            .link_state,
        LinkState::Lost
    );

    // Now spawn a friendly high-altitude Relay UAV (4,500 m clears 1,800 m ridge to both sides!):
    let relay_id = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(relay_tf),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    let r3 = world.step_one_tick().unwrap();
    let relay_c = world
        .ecs()
        .get::<&CommsRuntimeComponent>(world.ecs_handle(relay_id).unwrap())
        .unwrap();
    assert_eq!(relay_c.link_state, LinkState::Connected);
    assert_eq!(relay_c.active_relay_hops, 0);

    let valley_c = world
        .ecs()
        .get::<&CommsRuntimeComponent>(world.ecs_handle(valley_uav_id).unwrap())
        .unwrap();
    assert_eq!(valley_c.link_state, LinkState::Connected);
    assert_eq!(valley_c.active_relay_hops, 1);
    assert_eq!(valley_c.effective_bandwidth_bps, 5_000_000);
    assert!(valley_c.rtt_ms >= 2);
    assert!(r3.events.iter().any(|ev| matches!(
        ev.payload,
        FactPayload::CommsLinkChanged {
            entity_id,
            previous: LinkState::Lost,
            current: LinkState::Connected,
            active_relay_hops: 1,
        } if entity_id == valley_uav_id
    )));
}

#[test]
fn relay_hop_budget_emcon_levels_jamming_and_fail_fast_guards() {
    let mut catalog = starter_catalog();
    let hospital_hash = catalog
        .latest_template(&id("our:civilian/district_hospital"))
        .unwrap()
        .template_hash();
    let radar_hash = catalog
        .latest_template(&id("our:ground/static_ew_radar"))
        .unwrap()
        .template_hash();

    let rf_bearer = vec![CommsBearerSpec::try_new(
        id("rf_35km"),
        CommsBearerKind::RadioRf,
        35_000.0,
        2_000_000,
        true,
    )
    .unwrap()];
    let gcs_hash = catalog
        .register_template(make_comms_template(
            "our:ground/gcs_chain",
            None,
            rf_bearer.clone(),
            false,
            0,
        ))
        .unwrap();
    let relay_hop1_hash = catalog
        .register_template(make_comms_template(
            "our:air/relay_cap1",
            None,
            rf_bearer.clone(),
            true,
            1, // max_relay_hops = 1!
        ))
        .unwrap();
    let relay_hop2_hash = catalog
        .register_template(make_comms_template(
            "our:air/relay_cap2",
            None,
            rf_bearer,
            true,
            2,
        ))
        .unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 100.0, 10_000.0, -200.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    // Fail-Fast: hospital omits CommsSpec so `is_c2_anchor = true` must be rejected!
    let base_tf = TransformEcef::try_new(
        SpaceZoneId::GLOBAL,
        lla_to_ecef(LlaCoord::from_degrees(24.60, 121.0, 500.0).unwrap()),
        Quat::IDENTITY,
    )
    .unwrap();
    assert!(matches!(
        world.spawn_entity(SpawnParams {
            template_hash: hospital_hash,
            faction_id: FactionId::NEUTRAL,
            initial_transform: Some(base_tf),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        }),
        Err(KernelError::InvalidSpawnParams { .. })
    ));

    // Linear chain spaced ~22 km apart (`< 35 km` per link, `> 35 km` skipping nodes):
    // GCS (24.60 N) -> Relay1(cap=1, 24.80 N) -> Relay2(cap=2, 25.00 N) -> FarNode(25.20 N)
    let mut chain_ids = Vec::new();
    for (lat, tpl, anchor) in [
        (24.60, gcs_hash, true),
        (24.80, relay_hop1_hash, false),
        (25.00, relay_hop2_hash, false),
        (25.20, relay_hop2_hash, false),
    ] {
        let eid = world
            .spawn_entity(SpawnParams {
                template_hash: tpl,
                faction_id: FactionId::new(1),
                initial_transform: Some(
                    TransformEcef::try_new(
                        SpaceZoneId::GLOBAL,
                        lla_to_ecef(LlaCoord::from_degrees(lat, 121.0, 2000.0).unwrap()),
                        Quat::IDENTITY,
                    )
                    .unwrap(),
                ),
                initial_vel_ecef: None,
                is_c2_anchor: anchor,
            })
            .unwrap();
        chain_ids.push(eid);
    }
    let radar_id = world
        .spawn_entity(SpawnParams {
            template_hash: radar_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(base_tf),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    world.step_one_tick().unwrap();
    let state_of = |w: &SimWorld, eid: u64| {
        let c = w
            .ecs()
            .get::<&CommsRuntimeComponent>(w.ecs_handle(eid).unwrap())
            .unwrap();
        (c.link_state, c.active_relay_hops, c.effective_bandwidth_bps)
    };
    assert_eq!(state_of(&world, chain_ids[0]), (LinkState::Connected, 0, 2_000_000));
    assert_eq!(state_of(&world, chain_ids[1]), (LinkState::Connected, 0, 2_000_000));
    assert_eq!(state_of(&world, chain_ids[2]), (LinkState::Connected, 1, 2_000_000));
    // FarNode would require 2 relays through Relay1 (whose max_relay_hops == 1) -> blocked!
    assert_eq!(state_of(&world, chain_ids[3]), (LinkState::Lost, 0, 0));

    // SetEmconLevel(Charlie) on Relay1 + invalid SetEmconLevel on static radar (NoCommsComponent):
    let next_tick = world.clock().current_tick() + 1;
    world
        .submit_input(KernelInputEnvelope {
            target_tick: next_tick,
            client_seq: 1,
            source_entity_id: chain_ids[0],
            command: KernelCommand::SetEmconLevel {
                target_entity_id: chain_ids[1],
                emcon_level: EmconLevel::Charlie,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: next_tick,
            client_seq: 2,
            source_entity_id: chain_ids[0],
            command: KernelCommand::SetEmconLevel {
                target_entity_id: radar_id,
                emcon_level: EmconLevel::Alpha,
            },
        })
        .unwrap();
    let r_charlie = world.step_one_tick().unwrap();
    assert_eq!(r_charlie.rejected_commands.len(), 1);
    assert_eq!(
        r_charlie.rejected_commands[0].reason,
        CommandRejectReason::NoCommsComponent
    );
    assert_eq!(state_of(&world, chain_ids[1]), (LinkState::Degraded, 0, 300_000));
    assert_eq!(state_of(&world, chain_ids[2]), (LinkState::Degraded, 1, 300_000));

    // SetEmconLevel(Bravo) receive-only silence on Relay1 -> severs Relay1 & downstream Relay2!
    let next_tick = world.clock().current_tick() + 1;
    world
        .submit_input(KernelInputEnvelope {
            target_tick: next_tick,
            client_seq: 3,
            source_entity_id: chain_ids[0],
            command: KernelCommand::SetEmconLevel {
                target_entity_id: chain_ids[1],
                emcon_level: EmconLevel::Bravo,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(state_of(&world, chain_ids[1]).0, LinkState::Lost);
    assert_eq!(state_of(&world, chain_ids[2]).0, LinkState::Lost);

    // Restore Delta, then inject EM_JAMMING on Relay1 (0.5 -> Degraded, 0.97 -> Lost):
    let next_tick = world.clock().current_tick() + 1;
    world
        .submit_input(KernelInputEnvelope {
            target_tick: next_tick,
            client_seq: 4,
            source_entity_id: chain_ids[0],
            command: KernelCommand::SetEmconLevel {
                target_entity_id: chain_ids[1],
                emcon_level: EmconLevel::Delta,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(state_of(&world, chain_ids[2]).0, LinkState::Connected);

    assert!(matches!(
        world.set_entity_jamming_ratio(chain_ids[1], 1.5),
        Err(KernelError::InvalidRuntimeParam { .. })
    ));
    world.set_entity_jamming_ratio(chain_ids[1], 0.5).unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(state_of(&world, chain_ids[1]), (LinkState::Degraded, 0, 1_000_000));
    assert_eq!(state_of(&world, chain_ids[2]), (LinkState::Degraded, 1, 1_000_000));

    world.set_entity_jamming_ratio(chain_ids[1], 0.97).unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(state_of(&world, chain_ids[1]), (LinkState::Lost, 0, 0));
    assert_eq!(state_of(&world, chain_ids[2]), (LinkState::Lost, 0, 0));
}

#[test]
fn satcom_surface_mothership_relays_underwater_acoustic_to_submerged_uuv_and_snapshots() {
    let mut catalog = starter_catalog();
    let bearers = vec![
        CommsBearerSpec::try_new(
            id("satcom_ka"),
            CommsBearerKind::Satcom,
            38_000_000.0,
            8_000_000,
            false,
        )
        .unwrap(),
        CommsBearerSpec::try_new(
            id("acoustic_modem"),
            CommsBearerKind::UnderwaterAcoustic,
            15_000.0,
            4_800,
            true,
        )
        .unwrap(),
    ];
    let maritime_hash = catalog
        .register_template(make_comms_template(
            "our:maritime/sat_acoustic_node",
            None,
            bearers,
            true,
            2,
        ))
        .unwrap();

    // East of 121.8 E is ocean basin (`water = 0 m`, `seabed = -300 m`):
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 500.0, 15_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    // Floating USV at sea surface (0.0 m) — NOT a C2 anchor, connects directly via Satcom!
    let usv_id = world
        .spawn_entity(SpawnParams {
            template_hash: maritime_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.0, 122.10, 0.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Submerged UUV at -90 m depth (~3 km away): Satcom blocked by seawater, bridged via Acoustic!
    let uuv_id = world
        .spawn_entity(SpawnParams {
            template_hash: maritime_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.02, 122.10, -90.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    world.step_one_tick().unwrap();

    let usv_c = world
        .ecs()
        .get::<&CommsRuntimeComponent>(world.ecs_handle(usv_id).unwrap())
        .unwrap();
    assert_eq!(usv_c.link_state, LinkState::Connected);
    assert_eq!(usv_c.active_relay_hops, 0);
    assert_eq!(usv_c.effective_bandwidth_bps, 8_000_000);
    assert_eq!(usv_c.rtt_ms, 250);

    let uuv_c = world
        .ecs()
        .get::<&CommsRuntimeComponent>(world.ecs_handle(uuv_id).unwrap())
        .unwrap();
    // 4,800 bps < 10 kbps threshold -> Degraded, active_relay_hops == 1, RTT = 250 + ~2960 ms acoustic!
    assert_eq!(uuv_c.link_state, LinkState::Degraded);
    assert_eq!(uuv_c.active_relay_hops, 1);
    assert_eq!(uuv_c.effective_bandwidth_bps, 4_800);
    assert!(uuv_c.rtt_ms > 2_500);

    // Snapshot roundtrip preserves exact CommsRuntimeComponent fields & state_hash:
    let snap_bytes = world.export_snapshot().unwrap().to_bytes().unwrap();
    let parsed = WorldSnapshot::from_bytes(&snap_bytes).unwrap();
    let restored = SimWorld::restore_snapshot(&parsed, catalog, env, 1.0, false).unwrap();
    assert_eq!(
        world.compute_state_hash().unwrap(),
        restored.compute_state_hash().unwrap()
    );
}

#[test]
fn pareto_rcsp_preserves_wider_ttl_relay_path_when_high_bw_tight_ttl_competes() {
    // Regression test for 1.2c.1 audit finding:
    // GCS connects to BOTH:
    // - RelayTight (10 Mbps, max_relay_hops = 1)
    // - RelayWide  ( 2 Mbps, max_relay_hops = 3)
    // Both reach MidRelay (10 Mbps, max_relay_hops = 3) at 1 hop. MidRelay's own best link uses
    // RelayTight (10 Mbps), while DeepNode (2 hops) MUST still be reached via RelayWide -> MidRelay!
    let mut catalog = starter_catalog();
    let bw10 = vec![CommsBearerSpec::try_new(
        id("rf_35km"),
        CommsBearerKind::RadioRf,
        35_000.0,
        10_000_000,
        true,
    )
    .unwrap()];
    let bw2 = vec![CommsBearerSpec::try_new(
        id("rf_35km"),
        CommsBearerKind::RadioRf,
        35_000.0,
        2_000_000,
        true,
    )
    .unwrap()];

    let gcs_h = catalog
        .register_template(make_comms_template("our:ground/p_gcs", None, bw10.clone(), false, 0))
        .unwrap();
    let tight_h = catalog
        .register_template(make_comms_template("our:air/p_tight", None, bw10.clone(), true, 1))
        .unwrap();
    let wide_h = catalog
        .register_template(make_comms_template("our:air/p_wide", None, bw2, true, 3))
        .unwrap();
    let mid_h = catalog
        .register_template(make_comms_template("our:air/p_mid", None, bw10, true, 3))
        .unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 10_000.0, -200.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let spawn = |w: &mut SimWorld, tpl, lat, lon, anchor| {
        w.spawn_entity(SpawnParams {
            template_hash: tpl,
            faction_id: FactionId::new(1),
            initial_transform: Some(
                TransformEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(lat, lon, 2000.0).unwrap()),
                    Quat::IDENTITY,
                )
                .unwrap(),
            ),
            initial_vel_ecef: None,
            is_c2_anchor: anchor,
        })
        .unwrap()
    };

    let _gcs = spawn(&mut world, gcs_h, 24.60, 121.00, true);
    let _tight = spawn(&mut world, tight_h, 24.80, 120.98, false);
    let _wide = spawn(&mut world, wide_h, 24.80, 121.02, false);
    let mid = spawn(&mut world, mid_h, 25.00, 121.00, false);
    let deep = spawn(&mut world, mid_h, 25.20, 121.00, false);

    world.step_one_tick().unwrap();

    let mid_c = world
        .ecs()
        .get::<&CommsRuntimeComponent>(world.ecs_handle(mid).unwrap())
        .unwrap();
    assert_eq!(mid_c.link_state, LinkState::Connected);
    assert_eq!(mid_c.active_relay_hops, 1);
    assert_eq!(mid_c.effective_bandwidth_bps, 10_000_000);

    let deep_c = world
        .ecs()
        .get::<&CommsRuntimeComponent>(world.ecs_handle(deep).unwrap())
        .unwrap();
    assert_eq!(deep_c.link_state, LinkState::Connected);
    assert_eq!(deep_c.active_relay_hops, 2);
    assert_eq!(deep_c.effective_bandwidth_bps, 2_000_000);
}
