use std::collections::{BTreeMap, BTreeSet};
use std::path::PathBuf;
use std::sync::Arc;

use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, CommsBearerKind, CommsBearerSpec, CommsSpec,
    ComponentBundle, ComponentBundleParts, ContentHash, ControlSlotSpec, EchelonLevel, EmconLevel,
    EntityTemplate, FactionId, Identifier, IdentitySpec, IntegritySpec, KinematicsSpec,
    PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta, RoEPolicy,
    SymbolTemplateSpec, TransformSpec,
};
use our_spatial::{
    ecef_to_lla, lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv,
    BoundingSphereEcef, EnvProvider, KinematicEnvelope, LlaCoord, LocalEnuFrame, MobilityDomain,
    MotionIntent, SpaceZoneId, TransformEcef,
};
use proptest::prelude::*;

use our_sim_kernel::{
    ActiveControlMode, CommandRejectReason, CommsRuntimeComponent, ControlFallbackReason,
    ControlSlotSet, FactEvent, FactPayload, KernelCommand, KernelInputEnvelope, LinkState,
    RejectedCommand, RemoteControlKind, SessionClock, SimWorld, SpawnParams, TickReport,
    TransformComponent, WorldSnapshot,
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

struct Exit12cCatalog {
    registry: CatalogRegistry,
    gcs_hash: ContentHash,
    relay_hash: ContentHash,
    ins_uav_hash: ContentHash,
    tercom_uav_hash: ContentHash,
}

fn build_rf_template(
    logical_id: &str,
    domain: Option<(MobilityDomain, KinematicEnvelope)>,
    comms: CommsSpec,
    control_slots: Vec<ControlSlotSpec>,
) -> EntityTemplate {
    let battle_dim = match domain.as_ref().map(|(d, _)| *d) {
        Some(MobilityDomain::Air) => BattleDimension::Air,
        Some(MobilityDomain::Surface) => BattleDimension::Surface,
        Some(MobilityDomain::Subsurface) => BattleDimension::Subsurface,
        Some(MobilityDomain::Space) => BattleDimension::Space,
        _ => BattleDimension::Ground,
    };

    EntityTemplate::try_new(
        id(logical_id),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Node 1.2c Exit Criteria Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            kinematics: domain.map(|(d, env)| KinematicsSpec::new(d, env)),
            integrity: Some(IntegritySpec::try_new(100.0, Default::default()).unwrap()),
            comms: Some(comms),
            control_slots,
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: battle_dim,
                default_echelon: EchelonLevel::Individual,
                function_code: id("c2_pnt"),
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

fn make_12c_catalog() -> Exit12cCatalog {
    let mut registry = starter_catalog();
    let rf_100km = || {
        vec![CommsBearerSpec::try_new(
            id("uhf_los"),
            CommsBearerKind::RadioRf,
            100_000.0,
            5_000_000,
            true,
        )
        .unwrap()]
    };
    let air_env = KinematicEnvelope::try_new(15.0, 70.0, 8.0, 8.0, 10.0, 0.8, 0.5, 2.0).unwrap();

    let gcs_tpl = build_rf_template(
        "our:ground/exit12c_gcs",
        None,
        CommsSpec::try_new(
            rf_100km(),
            BTreeSet::from([id("tdl_c2")]),
            EmconLevel::Delta,
            true,
            2,
            0.0,
            false,
        )
        .unwrap(),
        vec![],
    );
    let relay_tpl = build_rf_template(
        "our:air/exit12c_relay",
        Some((MobilityDomain::Air, air_env)),
        CommsSpec::try_new(
            rf_100km(),
            BTreeSet::from([id("tdl_c2")]),
            EmconLevel::Delta,
            true,
            2,
            0.2,
            true,
        )
        .unwrap(),
        vec![ControlSlotSpec {
            slot_id: id("flight"),
            fallback_bot_id: id("bot_orbit"),
            default_onboard_ai_id: Some(id("ai_relay_orbit")),
            allow_remote_takeover: true,
        }],
    );
    let ins_uav_tpl = build_rf_template(
        "our:air/exit12c_ins_uav",
        Some((MobilityDomain::Air, air_env)),
        CommsSpec::try_new(
            rf_100km(),
            BTreeSet::from([id("tdl_c2")]),
            EmconLevel::Delta,
            false,
            0,
            2.5,
            false,
        )
        .unwrap(),
        vec![
            ControlSlotSpec {
                slot_id: id("flight"),
                fallback_bot_id: id("bot_rtb"),
                default_onboard_ai_id: Some(id("ai_onboard_uav")),
                allow_remote_takeover: true,
            },
            ControlSlotSpec {
                slot_id: id("sensor_gimbal"),
                fallback_bot_id: id("bot_gimbal_stow"),
                default_onboard_ai_id: None,
                allow_remote_takeover: true,
            },
        ],
    );
    let tercom_uav_tpl = build_rf_template(
        "our:air/exit12c_tercom_uav",
        Some((MobilityDomain::Air, air_env)),
        CommsSpec::try_new(
            rf_100km(),
            BTreeSet::from([id("tdl_c2")]),
            EmconLevel::Delta,
            false,
            0,
            2.5,
            true,
        )
        .unwrap(),
        vec![ControlSlotSpec {
            slot_id: id("flight"),
            fallback_bot_id: id("bot_rtb"),
            default_onboard_ai_id: Some(id("ai_onboard_uav")),
            allow_remote_takeover: true,
        }],
    );

    let gcs_hash = registry.register_template(gcs_tpl).unwrap();
    let relay_hash = registry.register_template(relay_tpl).unwrap();
    let ins_uav_hash = registry.register_template(ins_uav_tpl).unwrap();
    let tercom_uav_hash = registry.register_template(tercom_uav_tpl).unwrap();

    Exit12cCatalog {
        registry,
        gcs_hash,
        relay_hash,
        ins_uav_hash,
        tercom_uav_hash,
    }
}

fn level_north_tf(lat_deg: f64, lon_deg: f64, alt_m: f64) -> TransformEcef {
    let pos = lla_to_ecef(LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap());
    let enu = LocalEnuFrame::from_ecef(pos).unwrap();
    let ori = orientation_from_enu_heading_pitch(&enu, 0.0, 0.0).unwrap();
    TransformEcef::try_new(SpaceZoneId::GLOBAL, pos, ori).unwrap()
}

fn make_mountain_env() -> Arc<dyn EnvProvider> {
    Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 2200.0, 18_000.0, -300.0).unwrap(),
    )
}

#[test]
fn exit_criterion_1_2c_mountain_relay_takeover_jamming_fallback_and_pnt_drift() {
    let cat = make_12c_catalog();
    let env = make_mountain_env();
    let mut world = SimWorld::with_env(
        cat.registry,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let _gcs = world
        .spawn_entity(SpawnParams {
            template_hash: cat.gcs_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(24.75, 121.00, 50.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let relay = world
        .spawn_entity(SpawnParams {
            template_hash: cat.relay_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(25.00, 121.00, 3400.0)),
            initial_vel_ecef: Some([0.0, 0.0, 0.0]),
            is_c2_anchor: false,
        })
        .unwrap();
    let valley_uav = world
        .spawn_entity(SpawnParams {
            template_hash: cat.ins_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(25.25, 121.00, 1000.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let tercom_uav = world
        .spawn_entity(SpawnParams {
            template_hash: cat.tercom_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(25.25, 121.04, 1000.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1: Force relay EMCON_ALPHA -> 2,200 m mountain ridge blocks direct GCS <-> UAV RF,
    // so HumanRemote lease acquisition is Fail-Fast rejected with CommsLinkLost!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 1,
            command: KernelCommand::SetEmconLevel {
                target_entity_id: relay,
                emcon_level: EmconLevel::Alpha,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: 901,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: valley_uav,
                slot_id: id("flight"),
                holder_session_id: 901,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    let r1 = world.step_one_tick().unwrap();
    assert_eq!(
        r1.rejected_commands[0].reason,
        CommandRejectReason::CommsLinkLost
    );

    // Tick 2: Switch relay to EmconLevel::Delta -> high-altitude 1-hop relay restores C2 link,
    // SimulatedOperatorAI acquires "flight" (token=1), then HumanRemote preempts it (token=2),
    // while payload specialist independently acquires "sensor_gimbal" (token=3).
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 10,
            source_entity_id: 1,
            command: KernelCommand::SetEmconLevel {
                target_entity_id: relay,
                emcon_level: EmconLevel::Delta,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 11,
            source_entity_id: 501,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: valley_uav,
                slot_id: id("flight"),
                holder_session_id: 501,
                kind: RemoteControlKind::SimulatedOperatorAI,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 12,
            source_entity_id: 901,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: valley_uav,
                slot_id: id("flight"),
                holder_session_id: 901,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 13,
            source_entity_id: 902,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: valley_uav,
                slot_id: id("sensor_gimbal"),
                holder_session_id: 902,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 14,
            source_entity_id: 901,
            command: KernelCommand::ControlSlotInput {
                target_entity_id: valley_uav,
                slot_id: id("flight"),
                lease_token: 2,
                intent: MotionIntent::try_new(0.8, 0.4, 0.1).unwrap(),
            },
        })
        .unwrap();
    let r2 = world.step_one_tick().unwrap();
    assert!(r2.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::CommsLinkChanged {
            entity_id,
            current: LinkState::Connected,
            active_relay_hops: 1,
            ..
        } if entity_id == valley_uav
    )));
    for t in 3..=6 {
        world
            .submit_input(KernelInputEnvelope {
                target_tick: t,
                client_seq: 20 + t,
                source_entity_id: 901,
                command: KernelCommand::LeaseHeartbeat {
                    target_entity_id: valley_uav,
                    slot_id: id("flight"),
                    lease_token: 2,
                },
            })
            .unwrap();
        world.step_one_tick().unwrap();
    }

    let valley_h = world.ecs_handle(valley_uav).unwrap();
    let tercom_h = world.ecs_handle(tercom_uav).unwrap();
    let relay_h = world.ecs_handle(relay).unwrap();
    let pos_before_jam = world
        .ecs()
        .get::<&TransformComponent>(valley_h)
        .unwrap()
        .transform
        .pos_ecef();

    // Tick 7: EM_JAMMING (0.97) hits the airborne relay + activates a 30 km GNSS denial zone over
    // the northern valley. Within tick 7 itself: relay severs, both leases fall back zero-jump to
    // OnboardAI / ScriptedBot, and GNSS lock drops!
    {
        let mut rc = world.ecs().get::<&mut CommsRuntimeComponent>(relay_h).unwrap();
        rc.jamming_ratio = 0.97;
    }
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 7,
            client_seq: 50,
            source_entity_id: 1,
            command: KernelCommand::SetGnssDenialZone {
                zone_id: 101,
                area: BoundingSphereEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.25, 121.02, 1000.0).unwrap()),
                    30_000.0,
                )
                .unwrap(),
                reason: "denial_101".to_owned(),
            },
        })
        .unwrap();
    let r7 = world.step_one_tick().unwrap();
    assert!(r7.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ControlLeaseFallback {
            entity_id,
            revoked_token: 2,
            reason: ControlFallbackReason::CommsLost,
            fallback_mode: ActiveControlMode::OnboardAI,
            ..
        } if entity_id == valley_uav
    )));
    assert!(r7.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ControlLeaseFallback {
            entity_id,
            revoked_token: 3,
            reason: ControlFallbackReason::CommsLost,
            fallback_mode: ActiveControlMode::ScriptedBot,
            ..
        } if entity_id == valley_uav
    )));
    let pos_after_jam = world
        .ecs()
        .get::<&TransformComponent>(valley_h)
        .unwrap()
        .transform
        .pos_ecef();
    // Zero-jump continuity: single 50 ms step moves <= 4 m, zero position teleport on fallback!
    assert!(pos_before_jam.distance_m(pos_after_jam) < 4.5);

    // Clear relay jamming at tick 8 so RF relay recovers cleanly, then verify delayed historical
    // packets carrying old token=2 are STILL permanently rejected and OnboardAI stays active!
    {
        let mut rc = world.ecs().get::<&mut CommsRuntimeComponent>(relay_h).unwrap();
        rc.jamming_ratio = 0.0;
    }
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 8,
            client_seq: 60,
            source_entity_id: 901,
            command: KernelCommand::ControlSlotInput {
                target_entity_id: valley_uav,
                slot_id: id("flight"),
                lease_token: 2, // historical pre-jamming packet!
                intent: MotionIntent::try_new(-1.0, -1.0, -1.0).unwrap(),
            },
        })
        .unwrap();
    let r8 = world.step_one_tick().unwrap();
    assert_eq!(
        r8.rejected_commands[0].reason,
        CommandRejectReason::InvalidOrExpiredLease
    );
    assert_eq!(
        world.ecs().get::<&ControlSlotSet>(valley_h).unwrap().slots[&id("flight")].active_mode,
        ActiveControlMode::OnboardAI
    );

    // Advance 80 ticks (4.0 s total inside GNSS denial zone since tick 7 = 82 ticks = 4.1 s):
    for _ in 9..=88 {
        world.step_one_tick().unwrap();
    }
    let drift_valley = world
        .ecs()
        .get::<&CommsRuntimeComponent>(valley_h)
        .unwrap()
        .gnss_drift_error_m();
    let drift_tercom = world
        .ecs()
        .get::<&CommsRuntimeComponent>(tercom_h)
        .unwrap()
        .gnss_drift_error_m();
    // Non-TERCOM UAV accumulates ~ 4.1 s * 2.5 m/s = 10.25 m INS drift; TERCOM UAV arrests at 0.0 m!
    assert!((drift_valley - 10.25).abs() < 0.3);
    assert_eq!(drift_tercom, 0.0);
    let valley_pos = world
        .ecs()
        .get::<&TransformComponent>(valley_h)
        .unwrap()
        .transform
        .pos_ecef();
    let perceived_pos = world.perceived_pos_ecef(valley_uav).unwrap().unwrap();
    assert!(valley_pos.distance_m(perceived_pos) > 9.5);
    assert!(ecef_to_lla(valley_pos).unwrap().lat_deg() > 25.25);

    // Clear GNSS denial zone -> satellite lock returns without teleporting pos_ecef and INS error converges to 0.0!
    let pos_before_relock = world
        .ecs()
        .get::<&TransformComponent>(valley_h)
        .unwrap()
        .transform
        .pos_ecef();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 89,
            client_seq: 70,
            source_entity_id: 1,
            command: KernelCommand::ClearGnssDenialZone {
                zone_id: 101,
                reason: "clear_101".to_owned(),
            },
        })
        .unwrap();
    let r89 = world.step_one_tick().unwrap();
    assert!(r89.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::GnssLockChanged {
            entity_id,
            gnss_locked: true,
        } if entity_id == valley_uav
    )));
    let pos_after_relock = world
        .ecs()
        .get::<&TransformComponent>(valley_h)
        .unwrap()
        .transform
        .pos_ecef();
    assert!(pos_before_relock.distance_m(pos_after_relock) < 4.5);

    for _ in 90..=95 {
        world.step_one_tick().unwrap();
    }
    assert_eq!(
        world
            .ecs()
            .get::<&CommsRuntimeComponent>(valley_h)
            .unwrap()
            .gnss_drift_error_m(),
        0.0
    );
}

#[derive(Debug, Clone)]
enum Fuzz12cOp {
    AcquireOp(u64, u64),
    AcquireHuman(u64, u64),
    Heartbeat(u64, u64),
    SlotInput(u64, f32, f32),
    Release(u64),
    ToggleRelayEmcon(bool),
    ToggleTercomVisual(bool),
    SetDenialZone,
    ClearDenialZone,
}

fn ops_strategy(max_tick: u64) -> impl Strategy<Value = Vec<(u64, Fuzz12cOp)>> {
    proptest::collection::vec(
        (
            1u64..=max_tick,
            prop_oneof![
                (1u64..=4u64, 10u64..=12u64).prop_map(|(tok, sess)| Fuzz12cOp::AcquireOp(tok, sess)),
                (1u64..=4u64, 90u64..=92u64)
                    .prop_map(|(tok, sess)| Fuzz12cOp::AcquireHuman(tok, sess)),
                (1u64..=6u64, 0u64..=2u64).prop_map(|(tok, u)| Fuzz12cOp::Heartbeat(tok, u)),
                (1u64..=6u64, -80i32..=80i32, -60i32..=60i32)
                    .prop_map(|(tok, th, yw)| Fuzz12cOp::SlotInput(tok, th as f32 / 100.0, yw as f32 / 100.0)),
                (1u64..=6u64).prop_map(Fuzz12cOp::Release),
                any::<bool>().prop_map(Fuzz12cOp::ToggleRelayEmcon),
                any::<bool>().prop_map(Fuzz12cOp::ToggleTercomVisual),
                Just(Fuzz12cOp::SetDenialZone),
                Just(Fuzz12cOp::ClearDenialZone),
            ],
        ),
        4..26,
    )
}

fn build_12c_envelopes(
    relay: u64,
    uav: u64,
    tercom: u64,
    denial_center: our_spatial::EcefPos,
    ops: &[(u64, Fuzz12cOp)],
) -> Vec<KernelInputEnvelope> {
    ops.iter()
        .enumerate()
        .map(|(i, (tick, op))| {
            let seq = (i + 1) as u64;
            let cmd = match op {
                Fuzz12cOp::AcquireOp(_guess, sess) => KernelCommand::AcquireControlLease {
                    target_entity_id: uav,
                    slot_id: id("flight"),
                    holder_session_id: *sess,
                    kind: RemoteControlKind::SimulatedOperatorAI,
                },
                Fuzz12cOp::AcquireHuman(_guess, sess) => KernelCommand::AcquireControlLease {
                    target_entity_id: uav,
                    slot_id: id("flight"),
                    holder_session_id: *sess,
                    kind: RemoteControlKind::HumanRemote,
                },
                Fuzz12cOp::Heartbeat(tok, _u) => KernelCommand::LeaseHeartbeat {
                    target_entity_id: uav,
                    slot_id: id("flight"),
                    lease_token: *tok,
                },
                Fuzz12cOp::SlotInput(tok, th, yw) => KernelCommand::ControlSlotInput {
                    target_entity_id: uav,
                    slot_id: id("flight"),
                    lease_token: *tok,
                    intent: MotionIntent::try_new(*th, *yw, 0.0).unwrap(),
                },
                Fuzz12cOp::Release(tok) => KernelCommand::ReleaseControlLease {
                    target_entity_id: uav,
                    slot_id: id("flight"),
                    lease_token: *tok,
                },
                Fuzz12cOp::ToggleRelayEmcon(delta) => KernelCommand::SetEmconLevel {
                    target_entity_id: relay,
                    emcon_level: if *delta {
                        EmconLevel::Delta
                    } else {
                        EmconLevel::Alpha
                    },
                },
                Fuzz12cOp::ToggleTercomVisual(enabled) => KernelCommand::SetVisualMatching {
                    target_entity_id: tercom,
                    enabled: *enabled,
                },
                Fuzz12cOp::SetDenialZone => KernelCommand::SetGnssDenialZone {
                    zone_id: 1,
                    area: BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, denial_center, 40_000.0)
                        .unwrap(),
                    reason: "fuzz_denial".to_owned(),
                },
                Fuzz12cOp::ClearDenialZone => KernelCommand::ClearGnssDenialZone {
                    zone_id: 1,
                    reason: "fuzz_clear".to_owned(),
                },
            };
            KernelInputEnvelope {
                target_tick: *tick,
                client_seq: seq,
                source_entity_id: seq,
                command: cmd,
            }
        })
        .collect()
}

fn spawn_12c_theater(cat: &Exit12cCatalog, world: &mut SimWorld) -> (u64, u64, u64) {
    let _gcs = world
        .spawn_entity(SpawnParams {
            template_hash: cat.gcs_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(24.75, 121.0, 40.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let relay = world
        .spawn_entity(SpawnParams {
            template_hash: cat.relay_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(25.00, 121.0, 3200.0)),
            initial_vel_ecef: Some([0.0, 0.0, 0.0]),
            is_c2_anchor: false,
        })
        .unwrap();
    let ins_uav = world
        .spawn_entity(SpawnParams {
            template_hash: cat.ins_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(25.20, 121.0, 1000.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let tercom_uav = world
        .spawn_entity(SpawnParams {
            template_hash: cat.tercom_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(25.22, 121.02, 1000.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    (relay, ins_uav, tercom_uav)
}

fn step_all(
    world: &mut SimWorld,
    fixed_dt_ms: u64,
    target_tick: u64,
    max_ticks_per_frame: u32,
    pause_at: Option<u64>,
) -> BTreeMap<u64, (ContentHash, Vec<FactEvent>, Vec<RejectedCommand>)> {
    let mut out = BTreeMap::new();
    let mut did_pause = false;
    let wall_ns = fixed_dt_ms * 1_000_000;
    while world.clock().current_tick() < target_tick {
        if let Some(pt) = pause_at {
            if !did_pause && world.clock().current_tick() >= pt {
                did_pause = true;
                let spd = world.clock().requested_speed();
                world.clock_mut().set_time_scale(true, spd).unwrap();
                assert!(world
                    .step_wall_frame(wall_ns, max_ticks_per_frame)
                    .unwrap()
                    .is_empty());
                world.clock_mut().set_time_scale(false, spd).unwrap();
            }
        }
        let rem = (target_tick - world.clock().current_tick()) as u32;
        let reps: Vec<TickReport> = world
            .step_wall_frame(wall_ns, max_ticks_per_frame.min(rem))
            .unwrap();
        for r in reps {
            out.insert(r.tick, (r.state_hash, r.events, r.rejected_commands));
        }
    }
    out
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(12))]

    #[test]
    fn exit_criterion_1_2c_proptest_speed_invariance_comms_leases_pnt_snapshot_fork(
        fixed_dt_ms in prop_oneof![Just(20u64), Just(50u64), Just(100u64)],
        ops in ops_strategy(36),
        checkpoint_k in 4u64..=20u64,
        cont_m in 5u64..=16u64,
    ) {
        let total = checkpoint_k + cont_m;
        let cat = make_12c_catalog();
        let env = make_mountain_env();
        let denial_center = lla_to_ecef(LlaCoord::from_degrees(25.21, 121.01, 1000.0).unwrap());

        let mut w1 = SimWorld::with_env(
            cat.registry.clone(),
            SessionClock::try_new(fixed_dt_ms, 1.0, false).unwrap(),
            env.clone(),
        );
        let mut w10 = SimWorld::with_env(
            cat.registry.clone(),
            SessionClock::try_new(fixed_dt_ms, 10.0, false).unwrap(),
            env.clone(),
        );
        let mut w60 = SimWorld::with_env(
            cat.registry.clone(),
            SessionClock::try_new(fixed_dt_ms, 60.0, false).unwrap(),
            env.clone(),
        );

        let e1 = spawn_12c_theater(&cat, &mut w1);
        let e10 = spawn_12c_theater(&cat, &mut w10);
        let e60 = spawn_12c_theater(&cat, &mut w60);
        prop_assert_eq!(e1, e10);
        prop_assert_eq!(e1, e60);

        let envs = build_12c_envelopes(e1.0, e1.1, e1.2, denial_center, &ops);
        for env_cmd in &envs {
            w1.submit_input(env_cmd.clone()).unwrap();
        }
        let split = envs.len() / 2;
        for env_cmd in envs[split..].iter().chain(envs[..split].iter()) {
            w10.submit_input(env_cmd.clone()).unwrap();
        }
        for env_cmd in envs.iter().rev() {
            w60.submit_input(env_cmd.clone()).unwrap();
        }

        // Advance all 3 speed tracks through checkpoint K:
        let h1_pre = step_all(&mut w1, fixed_dt_ms, checkpoint_k, 100, None);
        let h10_pre = step_all(&mut w10, fixed_dt_ms, checkpoint_k, 100, Some(checkpoint_k / 2));
        let h60_pre = step_all(&mut w60, fixed_dt_ms, checkpoint_k, 5, None);
        prop_assert_eq!(&h1_pre, &h10_pre);
        prop_assert_eq!(&h1_pre, &h60_pre);

        // Snapshot at K -> binary roundtrip -> restore into `restored` & `forked`:
        let snap = w1.export_snapshot().unwrap();
        let bytes = snap.to_bytes().unwrap();
        let decoded = WorldSnapshot::from_bytes(&bytes).unwrap();
        prop_assert_eq!(&snap, &decoded);

        let mut restored = SimWorld::restore_snapshot(
            &decoded,
            cat.registry.clone(),
            env.clone(),
            60.0,
            false,
        )
        .unwrap();
        let mut forked = SimWorld::restore_snapshot(
            &decoded,
            cat.registry,
            env,
            16.0,
            false,
        )
        .unwrap();

        prop_assert_eq!(
            w1.compute_state_hash().unwrap(),
            restored.compute_state_hash().unwrap()
        );
        prop_assert_eq!(w1.gnss_denial_zones(), restored.gnss_denial_zones());
        for eid in [e1.0, e1.1, e1.2] {
            prop_assert_eq!(
                w1.ecs()
                    .get::<&CommsRuntimeComponent>(w1.ecs_handle(eid).unwrap())
                    .ok()
                    .map(|c| (*c).clone()),
                restored
                    .ecs()
                    .get::<&CommsRuntimeComponent>(restored.ecs_handle(eid).unwrap())
                    .ok()
                    .map(|c| (*c).clone()),
            );
            prop_assert_eq!(
                w1.ecs()
                    .get::<&ControlSlotSet>(w1.ecs_handle(eid).unwrap())
                    .ok()
                    .map(|s| (*s).clone()),
                restored
                    .ecs()
                    .get::<&ControlSlotSet>(restored.ecs_handle(eid).unwrap())
                    .ok()
                    .map(|s| (*s).clone()),
            );
        }

        // Feed remaining >K inputs onto `restored`:
        for env_cmd in envs.iter().filter(|e| e.target_tick > checkpoint_k && e.target_tick <= total) {
            restored.submit_input(env_cmd.clone()).unwrap();
        }
        // Fork diverges cleanly at K+1:
        forked
            .submit_input(KernelInputEnvelope {
                target_tick: checkpoint_k + 1,
                client_seq: 888_888,
                source_entity_id: 888_888,
                command: KernelCommand::SetGnssDenialZone {
                    zone_id: 777,
                    area: BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, denial_center, 80_000.0)
                        .unwrap(),
                    reason: "fork_denial".to_owned(),
                },
            })
            .unwrap();

        let h1_post = step_all(&mut w1, fixed_dt_ms, total, 100, None);
        let h10_post = step_all(&mut w10, fixed_dt_ms, total, 100, None);
        let h60_post = step_all(&mut w60, fixed_dt_ms, total, 5, None);
        let h_rest = step_all(&mut restored, fixed_dt_ms, total, 7, None);
        let h_fork = step_all(&mut forked, fixed_dt_ms, total, 16, None);

        prop_assert_eq!(&h1_post, &h10_post);
        prop_assert_eq!(&h1_post, &h60_post);
        prop_assert_eq!(&h1_post, &h_rest);
        prop_assert_ne!(h_fork[&total].0, h_rest[&total].0);
    }
}

#[test]
fn exit_criterion_1_2c_multi_node_relay_swarm_and_gnss_denial_scale_check() {
    let cat = make_12c_catalog();
    let env = make_mountain_env();
    let mut world = SimWorld::with_env(
        cat.registry.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    let _gcs = world
        .spawn_entity(SpawnParams {
            template_hash: cat.gcs_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_north_tf(24.75, 121.0, 40.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();

    // 8 high-altitude relays over ridge + 40 INS-only UAVs north of ridge (20 inside denial, 20 east outside):
    for i in 0..8 {
        let lon = 120.90 + (i as f64) * 0.04;
        world
            .spawn_entity(SpawnParams {
                template_hash: cat.relay_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(level_north_tf(25.00, lon, 3300.0)),
                initial_vel_ecef: Some([0.0, 0.0, 0.0]),
                is_c2_anchor: false,
            })
            .unwrap();
    }

    let mut denied_uavs = Vec::with_capacity(20);
    let mut clean_uavs = Vec::with_capacity(20);
    for i in 0..20 {
        let u_denied = world
            .spawn_entity(SpawnParams {
                template_hash: cat.ins_uav_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(level_north_tf(
                    25.24 + (i as f64) * 0.002,
                    121.00 + (i as f64) * 0.002,
                    1000.0,
                )),
                initial_vel_ecef: None,
                is_c2_anchor: false,
            })
            .unwrap();
        denied_uavs.push(u_denied);

        let u_clean = world
            .spawn_entity(SpawnParams {
                template_hash: cat.ins_uav_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(level_north_tf(
                    25.24 + (i as f64) * 0.002,
                    121.60 + (i as f64) * 0.002,
                    1000.0,
                )),
                initial_vel_ecef: None,
                is_c2_anchor: false,
            })
            .unwrap();
        clean_uavs.push(u_clean);
    }

    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 1,
            command: KernelCommand::SetGnssDenialZone {
                zone_id: 500,
                area: BoundingSphereEcef::try_new(
                    SpaceZoneId::GLOBAL,
                    lla_to_ecef(LlaCoord::from_degrees(25.26, 121.02, 1000.0).unwrap()),
                    25_000.0,
                )
                .unwrap(),
                reason: "scale_denial".to_owned(),
            },
        })
        .unwrap();

    for _ in 1..=25 {
        world.step_one_tick().unwrap();
    }

    let snap = world.export_snapshot().unwrap();
    let restored = SimWorld::restore_snapshot(&snap, cat.registry, env, 1.0, false).unwrap();
    assert_eq!(
        world.compute_state_hash().unwrap(),
        restored.compute_state_hash().unwrap()
    );

    for u in denied_uavs {
        let c = restored
            .ecs()
            .get::<&CommsRuntimeComponent>(restored.ecs_handle(u).unwrap())
            .unwrap();
        assert_eq!(c.link_state, LinkState::Connected);
        assert!(c.active_relay_hops >= 1);
        assert!(!c.gnss_locked);
        assert!(c.gnss_drift_error_m() > 2.5);
    }
    for u in clean_uavs {
        let c = restored
            .ecs()
            .get::<&CommsRuntimeComponent>(restored.ecs_handle(u).unwrap())
            .unwrap();
        assert!(c.gnss_locked);
        assert_eq!(c.gnss_drift_error_m(), 0.0);
    }
}
