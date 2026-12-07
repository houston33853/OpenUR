use std::collections::BTreeSet;
use std::f32::consts::TAU;
use std::path::PathBuf;
use std::sync::Arc;

use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, CommsBearerKind, CommsBearerSpec, CommsSpec,
    ComponentBundle, ComponentBundleParts, DecoyEmitterSpec, EchelonLevel, EmconLevel,
    EntityTemplate, FactionId, Identifier, IdentitySpec, IntegritySpec, KinematicsSpec,
    PostureSpec, PostureState, PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta,
    RoEPolicy, SensorDomain, SensorSpec, SignaturesSpec, SubsystemMask, SymbolTemplateSpec,
    TransformSpec,
};
use our_spatial::{
    lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv, EnvProvider,
    KinematicEnvelope, LlaCoord, LocalEnuFrame, MobilityDomain, MotionIntent, SpaceZoneId,
    TransformEcef,
};

use our_sim_kernel::{
    CommandRejectReason, CommsRuntimeComponent, FactPayload, InfoKind, IntegrityComponent,
    KernelCommand, KernelInputEnvelope, LinkState, PostureComponent, SessionClock, SimWorld,
    SpawnParams, WorldSnapshot, TRACK_HISTORICAL_AFTER_TICKS, TRACK_PRUNE_AFTER_TICKS,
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

fn level_tf(lat_deg: f64, lon_deg: f64, alt_m: f64, heading_rad: f64) -> TransformEcef {
    let pos = lla_to_ecef(LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap());
    let enu = LocalEnuFrame::from_ecef(pos).unwrap();
    let ori = orientation_from_enu_heading_pitch(&enu, heading_rad, 0.0).unwrap();
    TransformEcef::try_new(SpaceZoneId::GLOBAL, pos, ori).unwrap()
}

struct SensorFixtureParams {
    logical_id: &'static str,
    domain: Option<(MobilityDomain, KinematicEnvelope)>,
    posture: Option<PostureSpec>,
    signatures: Option<SignaturesSpec>,
    comms: Option<CommsSpec>,
    sensors: Vec<SensorSpec>,
}

fn build_fixture_template(p: SensorFixtureParams) -> EntityTemplate {
    let dim = match p.domain.as_ref().map(|(d, _)| *d) {
        Some(MobilityDomain::Air) => BattleDimension::Air,
        Some(MobilityDomain::Subsurface) => BattleDimension::Subsurface,
        _ => BattleDimension::Ground,
    };
    EntityTemplate::try_new(
        id(p.logical_id),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.1 Sensing Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            kinematics: p.domain.map(|(d, env)| KinematicsSpec::new(d, env)),
            integrity: Some(IntegritySpec::try_new(100.0, Default::default()).unwrap()),
            posture: p.posture,
            signatures: p.signatures,
            comms: p.comms,
            sensors: p.sensors,
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: dim,
                default_echelon: EchelonLevel::Individual,
                function_code: id("sensor_unit"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap()
}

fn rf_comms(emcon: EmconLevel) -> CommsSpec {
    CommsSpec::try_new(
        vec![CommsBearerSpec::try_new(
            id("uhf_los"),
            CommsBearerKind::RadioRf,
            250_000.0,
            5_000_000,
            true,
        )
        .unwrap()],
        BTreeSet::from([id("tdl_main")]),
        emcon,
        false,
        0,
        0.0,
        false,
    )
    .unwrap()
}

#[test]
fn emcon_alpha_vs_delta_esm_exposure_triangulation_and_anti_leakage_track_table() {
    let mut catalog = starter_catalog();

    // High-altitude ESM platform (no active emitters) + secondary ground ESM receiver:
    let esm_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:air/esm_platform",
        domain: None,
        posture: None,
        signatures: None,
        comms: Some(rf_comms(EmconLevel::Alpha)),
        sensors: vec![SensorSpec::try_new(
            id("esm_wide"),
            SensorDomain::PassiveEsm,
            200_000.0,
            TAU,
            0.20,
            false,
        )
        .unwrap()],
    });
    // Enemy emitting radar post (0 passive background EM when powered down, active radar + comms in Delta):
    let enemy_emitter_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:ground/emitter_radar",
        domain: None,
        posture: None,
        signatures: Some(SignaturesSpec::try_new(2.0, 1.0, 0.1, 0.0, None).unwrap()),
        comms: Some(rf_comms(EmconLevel::Alpha)),
        sensors: vec![SensorSpec::try_new(
            id("radar_tx"),
            SensorDomain::ActiveRadar,
            30_000.0, // Short 30 km radar reflection horizon vs 200 km ESM detection!
            TAU,
            0.25,
            true,
        )
        .unwrap()],
    });

    let esm_hash = catalog.register_template(esm_tpl).unwrap();
    let dummy_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:ground/dummy_relay_marker",
        domain: None,
        posture: None,
        signatures: None,
        comms: None,
        sensors: vec![],
    });
    let dummy_hash = catalog.register_template(dummy_tpl).unwrap();
    let enemy_hash = catalog.register_template(enemy_emitter_tpl).unwrap();

    // Flat coastal region west of 121.8 E (ridge height 0 for clean long-range ESM curvature test):
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    // Spawn 2 Faction-1 ESM nodes + sensorless dummy so enemy truth_entity_id >= 4 while Faction-1 track_id == 1:
    let esm_air_1 = world
        .spawn_entity(SpawnParams {
            template_hash: esm_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(24.30, 121.00, 4500.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let _dummy_1 = world
        .spawn_entity(SpawnParams {
            template_hash: dummy_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(24.20, 120.80, 4500.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let esm_air_2 = world
        .spawn_entity(SpawnParams {
            template_hash: esm_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(24.35, 121.30, 4500.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    // Temporarily keep second ESM offline by EMCON/power? Instead turn off SENSOR on esm_air_2 initially
    // so tick 2 observes single-sensor ESM vs tick 3 cross-bearing triangulation!
    {
        let h2 = world.ecs_handle(esm_air_2).unwrap();
        world
            .ecs()
            .get::<&mut IntegrityComponent>(h2)
            .unwrap()
            .subsystem_flags = SubsystemMask::SENSOR;
    }

    // Spawn enemy emitter ~110 km North of esm_air_1 (`25.30 N` vs `24.30 N`):
    let enemy_id = world
        .spawn_entity(SpawnParams {
            template_hash: enemy_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.30, 121.00, 120.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    assert!(enemy_id >= 4);
    assert!(esm_air_1 < enemy_id);

    // Tick 1: Enemy in EMCON_ALPHA -> passive ESM detection count is strictly ZERO!
    world.step_one_tick().unwrap();
    assert!(world.projected_tracks_for_faction(FactionId::new(1)).is_empty());

    // Tick 2: Enemy switches to EMCON_DELTA (radar + comms radiating) -> single-sensor ESM detects it beyond 30 km!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 1,
            source_entity_id: enemy_id,
            command: KernelCommand::SetEmconLevel {
                target_entity_id: enemy_id,
                emcon_level: EmconLevel::Delta,
            },
        })
        .unwrap();
    let r2 = world.step_one_tick().unwrap();
    assert!(r2.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::TrackDetected {
            observer_faction,
            track_id: 1,
            classification: InfoKind::Observed,
            ..
        } if observer_faction == FactionId::new(1)
    )));

    let proj_single = world.projected_tracks_for_faction(FactionId::new(1));
    assert_eq!(proj_single.len(), 1);
    // Anti-leakage (`AC-027`): projected ID is per-faction local `track_id` (1), NEVER `truth_entity_id` (`enemy_id`)!
    assert_eq!(proj_single[0].track_or_entity_id, 1);
    assert_ne!(proj_single[0].track_or_entity_id, enemy_id);
    assert_eq!(proj_single[0].info_kind, InfoKind::Observed);
    assert!(proj_single[0].detected_modalities.contains(&SensorDomain::PassiveEsm));
    let single_major_m = proj_single[0].pos_uncertainty.semi_major_m;

    // Tick 3: Bring second ESM platform online -> cross-bearing triangulation shrinks error ellipse!
    {
        let h2 = world.ecs_handle(esm_air_2).unwrap();
        world
            .ecs()
            .get::<&mut IntegrityComponent>(h2)
            .unwrap()
            .subsystem_flags = SubsystemMask::NONE;
    }
    world.step_one_tick().unwrap();
    let proj_cross = world.projected_tracks_for_faction(FactionId::new(1));
    assert_eq!(proj_cross.len(), 1);
    assert!(proj_cross[0].pos_uncertainty.semi_major_m < single_major_m * 0.70);
    assert!(proj_cross[0].confidence > proj_single[0].confidence);
}

#[test]
fn stealth_posture_cuts_radar_range_and_speed_with_dem_occlusion_and_historical_drop() {
    let mut catalog = starter_catalog();

    // Ground search radar: max_range = 100 km, min_detectable_sig = 0.25 (full 100 km vs RCS >= 1.0).
    let radar_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:ground/test_search_radar",
        domain: None,
        posture: None,
        signatures: None,
        comms: None, // wired fixed site (tests un-commsed sensor fixture compatibility)
        sensors: vec![SensorSpec::try_new(
            id("search"),
            SensorDomain::ActiveRadar,
            100_000.0,
            TAU,
            0.25,
            true,
        )
        .unwrap()],
    });
    let air_env = KinematicEnvelope::try_new(10.0, 100.0, 10.0, 10.0, 8.0, 0.5, 0.4, 1.5).unwrap();
    let stealth_uav_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:air/stealth_test_uav",
        domain: Some((MobilityDomain::Air, air_env)),
        posture: Some(PostureSpec::try_new(PostureState::Combat, 4, 0.25, 0.50).unwrap()),
        signatures: Some(SignaturesSpec::try_new(1.0, 0.5, 0.4, 0.1, None).unwrap()),
        comms: None,
        sensors: vec![],
    });

    let radar_hash = catalog.register_template(radar_tpl).unwrap();
    let uav_hash = catalog.register_template(stealth_uav_tpl).unwrap();

    // 2,200 m coastal ridge centered at 25.0 N:
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 2200.0, 15_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    let _radar = world
        .spawn_entity(SpawnParams {
            template_hash: radar_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.25, 121.00, 100.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    // Target UAV north of ridge at ~66 km distance (`25.85 N` vs `25.25 N` = 66.4 km):
    // Clear of ridge, inside Combat 100 km range, OUTSIDE Stealth 50 km (`sqrt(0.25) = 0.5`) range!
    let target_uav = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.85, 121.00, 2000.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    // Second target south of 2,200 m ridge (`24.75 N`, low alt `100 m`, ~55 km away) -> LOS occluded by mountain!
    let occluded_uav = world
        .spawn_entity(SpawnParams {
            template_hash: uav_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(24.75, 121.00, 100.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Command full forward throttle on target_uav, plus invalid SetPosture rejection check:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: target_uav,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: target_uav,
                intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: 1,
            command: KernelCommand::SetPosture {
                target_entity_id: _radar, // radar omits PostureComponent!
                posture: PostureState::Stealth,
            },
        })
        .unwrap();
    let r1 = world.step_one_tick().unwrap();
    assert_eq!(
        r1.rejected_commands[0].reason,
        CommandRejectReason::NoPostureComponent
    );
    // Only unoccluded `target_uav` is detected (occluded south target is blocked by 2,200 m mountain ridge!):
    let proj_combat = world.projected_tracks_for_faction(FactionId::new(1));
    assert_eq!(proj_combat.len(), 1);
    assert_eq!(
        world
            .track_table(FactionId::new(1))
            .unwrap()
            .tracks[&1]
            .truth_entity_id,
        target_uav
    );
    assert_ne!(
        world
            .track_table(FactionId::new(1))
            .unwrap()
            .tracks[&1]
            .truth_entity_id,
        occluded_uav
    );

    // Accelerate in Combat mode past 70 m/s for 200 ticks:
    for _ in 2..=200 {
        world.step_one_tick().unwrap();
    }
    let combat_speed = world
        .ecs()
        .get::<&our_sim_kernel::KinematicsStateComponent>(world.ecs_handle(target_uav).unwrap())
        .unwrap()
        .kinematics
        .speed_mps();
    assert!(combat_speed > 95.0);

    // Tick 201: Toggle `target_uav` into PostureState::Stealth (at ~86 km distance < 100 km Combat, > 50 km Stealth):
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 201,
            client_seq: 10,
            source_entity_id: target_uav,
            command: KernelCommand::SetPosture {
                target_entity_id: target_uav,
                posture: PostureState::Stealth,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(
        world
            .ecs()
            .get::<&PostureComponent>(world.ecs_handle(target_uav).unwrap())
            .unwrap()
            .posture,
        PostureState::Stealth
    );

    // Advance TRACK_HISTORICAL_AFTER_TICKS -> degrades to Historical cleanly:
    let mut saw_historical = false;
    for _ in 0..=TRACK_HISTORICAL_AFTER_TICKS + 20 {
        let rep = world.step_one_tick().unwrap();
        if rep.events.iter().any(|e| {
            matches!(
                e.payload,
                FactPayload::TrackHistorical { track_id: 1, .. }
            )
        }) {
            saw_historical = true;
            break;
        }
    }
    assert!(saw_historical);
    assert_eq!(
        world.projected_tracks_for_faction(FactionId::new(1))[0].info_kind,
        InfoKind::Historical
    );

    // Advance past TRACK_PRUNE_AFTER_TICKS (which also gives >= 5.0 s for max_decel=10 m/s^2 to reach 50 m/s stealth cruise):
    let mut saw_dropped = false;
    for _ in 0..=TRACK_PRUNE_AFTER_TICKS + 60 {
        let rep = world.step_one_tick().unwrap();
        if rep.events.iter().any(|e| matches!(e.payload, FactPayload::TrackDropped { track_id: 1, .. })) {
            saw_dropped = true;
        }
    }
    assert!(saw_dropped);
    assert!(world.projected_tracks_for_faction(FactionId::new(1)).is_empty());

    let stealth_speed = world
        .ecs()
        .get::<&our_sim_kernel::KinematicsStateComponent>(world.ecs_handle(target_uav).unwrap())
        .unwrap()
        .kinematics
        .speed_mps();
    assert!(
        stealth_speed <= 56.0 && stealth_speed < combat_speed * 0.60,
        "stealth_speed_mult=0.50 should decelerate target from {combat_speed} to ~55 m/s (got {stealth_speed})"
    );
}

#[test]
fn acoustic_detection_decoy_unmasking_comms_upload_gating_and_snapshot() {
    let mut catalog = starter_catalog();

    // UUV passive sonar (underwater acoustic only!) + air recon with EO + Radar + ground acoustic array:
    let sonar_uuv_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:subsurface/sonar_hunter",
        domain: None,
        posture: None,
        signatures: None,
        comms: None,
        sensors: vec![
            SensorSpec::try_new(
                id("passive_sonar"),
                SensorDomain::Acoustic,
                20_000.0,
                TAU,
                0.20,
                false,
            )
            .unwrap(),
            // Mounted radar (disabled automatically while strictly underwater!)
            SensorSpec::try_new(
                id("periscope_radar"),
                SensorDomain::ActiveRadar,
                20_000.0,
                TAU,
                0.10,
                true,
            )
            .unwrap(),
        ],
    });
    let enemy_sub_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:subsurface/noisy_sub",
        domain: None,
        posture: None,
        signatures: Some(SignaturesSpec::try_new(5.0, 0.5, 0.90, 0.0, None).unwrap()),
        comms: None,
        sensors: vec![],
    });
    let scout_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:air/eo_radar_scout",
        domain: Some((
            MobilityDomain::Air,
            KinematicEnvelope::try_new(20.0, 220.0, 40.0, 40.0, 10.0, 0.5, 0.4, 1.5).unwrap(),
        )),
        posture: None,
        signatures: None,
        comms: Some(rf_comms(EmconLevel::Delta)),
        sensors: vec![
            SensorSpec::try_new(
                id("scout_radar"),
                SensorDomain::ActiveRadar,
                100_000.0,
                TAU,
                0.50,
                true,
            )
            .unwrap(),
            SensorSpec::try_new(
                id("scout_eo"),
                SensorDomain::ElectroOpticalIr,
                25_000.0,
                1.2,
                0.10,
                false,
            )
            .unwrap(),
        ],
    });
    let decoy_tpl = build_fixture_template(SensorFixtureParams {
        logical_id: "our:surface/radar_decoy_boat",
        domain: None,
        posture: None,
        signatures: Some(
            SignaturesSpec::try_new(
                0.4,
                0.6,
                0.2,
                0.1,
                Some(
                    DecoyEmitterSpec::try_new(24.0, 6.0, id("cruiser_surface")).unwrap(),
                ),
            )
            .unwrap(),
        ),
        comms: None,
        sensors: vec![],
    });

    let sonar_h = catalog.register_template(sonar_uuv_tpl).unwrap();
    let sub_h = catalog.register_template(enemy_sub_tpl).unwrap();
    let scout_h = catalog.register_template(scout_tpl).unwrap();
    let decoy_h = catalog.register_template(decoy_tpl).unwrap();

    // East of 121.8 E is ocean basin (-300 m seabed, 0 m water):
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 200.0, 10_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    let _hunter_uuv = world
        .spawn_entity(SpawnParams {
            template_hash: sonar_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.00, 122.00, -50.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let enemy_sub = world
        .spawn_entity(SpawnParams {
            template_hash: sub_h,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.05, 122.00, -60.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    // Faction 3 scout (heading due North toward decoy at 25.18 N -> initially 19.9 km away, > 0.60 * 25 km EO):
    let scout_id = world
        .spawn_entity(SpawnParams {
            template_hash: scout_h,
            faction_id: FactionId::new(3),
            initial_transform: Some(level_tf(25.00, 121.10, 1500.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false, // non-anchor, relies on RF comms to upload tracks!
        })
        .unwrap();
    // Disconnect Faction 3 scout on tick 1 (`EMCON_ALPHA` -> LinkState::Lost) so it CANNOT upload tracks yet:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: scout_id,
            command: KernelCommand::SetEmconLevel {
                target_entity_id: scout_id,
                emcon_level: EmconLevel::Alpha,
            },
        })
        .unwrap();
    let _decoy = world
        .spawn_entity(SpawnParams {
            template_hash: decoy_h,
            faction_id: FactionId::new(4),
            initial_transform: Some(level_tf(25.18, 121.10, 100.0, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    world.step_one_tick().unwrap();

    // 1. Submerged UUV detected strictly via `Acoustic` sonar (NOT `ActiveRadar` underwater!):
    let f1_tracks = world.projected_tracks_for_faction(FactionId::new(1));
    assert_eq!(f1_tracks.len(), 1);
    assert_eq!(
        world
            .track_table(FactionId::new(1))
            .unwrap()
            .tracks[&1]
            .truth_entity_id,
        enemy_sub
    );
    assert_eq!(
        f1_tracks[0].detected_modalities,
        BTreeSet::from([SensorDomain::Acoustic])
    );

    // 2. Disconnected non-anchor Faction 3 scout cannot upload into Faction 3 TrackTable:
    assert_eq!(
        world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(scout_id).unwrap())
            .unwrap()
            .link_state,
        LinkState::Lost
    );
    assert!(world.projected_tracks_for_faction(FactionId::new(3)).is_empty());

    // 3. Reconnect Faction 3 scout (`is_c2_anchor = true` via world comms OR direct GCS anchor):
    {
        let h = world.ecs_handle(scout_id).unwrap();
        let mut c = world.ecs().get::<&mut CommsRuntimeComponent>(h).unwrap();
        c.is_c2_anchor = true;
        c.emcon_level = EmconLevel::Delta;
    }
    world.step_one_tick().unwrap();
    let f3_far = world.projected_tracks_for_faction(FactionId::new(3));
    assert_eq!(f3_far.len(), 1);
    assert_eq!(
        f3_far[0].spoofed_function_code,
        Some(id("cruiser_surface"))
    );
    assert!(!f3_far[0].decoy_unmasked);
    assert!(f3_far[0].confidence <= 0.65);

    // 4. Snapshot roundtrip with populated TrackTables + verify continuation match + unmask on close EO approach:
    let snap = WorldSnapshot::from_bytes(&world.export_snapshot().unwrap().to_bytes().unwrap()).unwrap();
    let mut restored = SimWorld::restore_snapshot(&snap, catalog, env, 1.0, false).unwrap();
    assert_eq!(
        world.compute_state_hash().unwrap(),
        restored.compute_state_hash().unwrap()
    );

    // Teleport scout north within 10 km EO range (0.40 * 25 km <= 0.60)? Fly it fast or move both worlds equivalently via SetMotionIntent:
    let cmd = KernelInputEnvelope {
        target_tick: 3,
        client_seq: 10,
        source_entity_id: scout_id,
        command: KernelCommand::SetMotionIntent {
            target_entity_id: scout_id,
            intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
        },
    };
    world.submit_input(cmd.clone()).unwrap();
    restored.submit_input(cmd).unwrap();

    // Fly north at 220 m/s (~250 ticks = 12.5 s -> > 2.5 km past 0.6 * 25 km EO unmask threshold!):
    let mut unmasked_event = false;
    for _ in 3..=600 {
        let rw = world.step_one_tick().unwrap();
        let rr = restored.step_one_tick().unwrap();
        assert_eq!(rw.state_hash, rr.state_hash);
        if rr
            .events
            .iter()
            .any(|e| matches!(e.payload, FactPayload::TrackDecoyUnmasked { .. }))
        {
            unmasked_event = true;
            break;
        }
    }
    assert!(unmasked_event);
    let f3_close = restored.projected_tracks_for_faction(FactionId::new(3));
    assert!(f3_close[0].decoy_unmasked);
    assert_eq!(f3_close[0].spoofed_function_code, None);
    assert!(f3_close[0].confidence > 0.70);
    assert_eq!(
        world.compute_state_hash().unwrap(),
        restored.compute_state_hash().unwrap()
    );
}
