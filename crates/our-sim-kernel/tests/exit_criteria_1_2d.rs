//! Node `1.2d` Exit Criteria Verification (`ROADMAP.md §1.2d`, `DESIGN_RATIONALE_AND_VERIFICATION.md §4`):
//! 1. Full tactical 1.2d integration: `PostureState::Stealth` / `Deploying` blocking,
//!    `CarrierBay` launch/recover with continuous `EntityId` + remote lease revocation (`EntityEmbarked`),
//!    Sensor-to-Shooter `DesignateTarget` over `TDL` vs comms disruption,
//!    8-channel `SubsystemMask` damage + `IhlAuditAlert` + Layer 1a `BehaviorSpec` declarative rules.
//! 2. Single Source of Truth (SSOT) reconciliation: `OrgHierarchy` subtree rollups
//!    (`aggregate_org_summary`) match independent bottom-up ECS entity traversal 100%.
//! 3. `1x / 10x / 60x` cross-speed determinism, out-of-order envelopes, pause, `WorldSnapshot`
//!    round-trip continuation, and isolated `Fork` parity across all `1.2d` systems.

use std::collections::{BTreeMap, BTreeSet};
use std::f32::consts::TAU;
use std::path::PathBuf;
use std::sync::Arc;

use glam::DVec3;
use proptest::prelude::*;

use our_schema::{
    BattleDimension, BehaviorSpec, CarrierBaySpec, CatalogRegistry, ChannelContribution,
    ChannelResistance, CommsBearerKind, CommsBearerSpec, CommsSpec, ComponentBundle,
    ComponentBundleParts, ContentHash, ControlSlotSpec, CoverageSpec, DeclarativeRuleSpec,
    EchelonLevel, EffectChannelId, EffectDeliverySpec, EffectorSpec, EmconLevel, EntityTemplate,
    FactionId, FalloffCurve, Identifier, IdentitySpec, IntegritySpec, KinematicsSpec, OrgHierarchy,
    OrgId, OrgNode, PostureSpec, PostureState, PresentationSpec, ProtectedStatus, ProvenanceKind,
    ProvenanceMeta, ResourceCost, ResourcePoolSpec, RoEPolicy, RuleAction, RuleTrigger,
    SensorDomain, SensorSpec, SignaturesSpec, SpatialVolumeSpec, SubsystemMask, SymbolTemplateSpec,
    TrajectoryProfileKind, TransformSpec,
};
use our_spatial::{
    lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv, BoundingSphereEcef,
    EcefPos, EntityId, EnvProvider, KinematicEnvelope, LlaCoord, LocalEnuFrame, MobilityDomain,
    SpaceZoneId, TransformEcef,
};

use our_sim_kernel::{
    CarrierBayComponent, CommandRejectReason, ControlFallbackReason, EffectAimTarget,
    EmbarkedInComponent, FactEvent, FactPayload, IntegrityComponent, KernelCommand,
    KernelInputEnvelope, KinematicsStateComponent, OrgAggregateSummary, PostureComponent,
    RejectedCommand, RemoteControlKind, ResourcePoolSet, SessionClock, SimWorld, SpawnParams,
    TaskOrderComponent, TaskVerb, TickReport, TransformComponent, WorldSnapshot,
};

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn chan(s: &str) -> EffectChannelId {
    EffectChannelId::try_new(s).unwrap()
}

fn starter_catalog() -> CatalogRegistry {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("our-schema/examples/starter_catalog.toml");
    our_schema::CatalogManifest::load_registry_from_toml_file(&path).unwrap()
}

fn level_tf(lat_deg: f64, lon_deg: f64, alt_m: f64) -> TransformEcef {
    let pos = lla_to_ecef(LlaCoord::from_degrees(lat_deg, lon_deg, alt_m).unwrap());
    let enu = LocalEnuFrame::from_ecef(pos).unwrap();
    let ori = orientation_from_enu_heading_pitch(&enu, 0.0, 0.0).unwrap();
    TransformEcef::try_new(SpaceZoneId::GLOBAL, pos, ori).unwrap()
}

struct Tactical12dHashes {
    carrier_hash: ContentHash,
    recon_uav_hash: ContentHash,
    striker_hash: ContentHash,
    bunker_hash: ContentHash,
    hospital_hash: ContentHash,
    reserve_uav_hash: ContentHash,
}

fn build_tactical_12d_catalog() -> (CatalogRegistry, Tactical12dHashes) {
    let mut catalog = starter_catalog();
    let air_env = KinematicEnvelope::try_new(10.0, 80.0, 12.0, 12.0, 8.0, 1.0, 0.5, 2.5).unwrap();
    let ship_env = KinematicEnvelope::try_new(0.0, 18.0, 2.0, 2.0, 0.0, 0.15, 0.0, 1.0).unwrap();

    let tdl_rf = |emcon: EmconLevel| {
        CommsSpec::try_new(
            vec![CommsBearerSpec::try_new(
                id("uhf_tdl"),
                CommsBearerKind::RadioRf,
                120_000.0,
                5_000_000,
                true,
            )
            .unwrap()],
            BTreeSet::from([id("tdl_strike")]),
            emcon,
            false,
            0,
            0.0,
            false,
        )
        .unwrap()
    };

    let carrier_tpl = EntityTemplate::try_new(
        id("our:sea/drone_mothership_12d"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.2d Exit Test", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 35.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Surface, ship_env)),
            integrity: Some(IntegritySpec::try_new(300.0, BTreeMap::new()).unwrap()),
            resources: vec![ResourcePoolSpec::try_new(id("fuel"), 500.0, 500.0, 0.0).unwrap()],
            comms: Some(tdl_rf(EmconLevel::Delta)),
            sensors: vec![SensorSpec::try_new(
                id("surface_radar"),
                SensorDomain::ActiveRadar,
                65_000.0,
                TAU,
                0.20,
                true,
            )
            .unwrap()],
            carrier_bay: Some(
                CarrierBaySpec::try_new(4, vec![MobilityDomain::Air]).unwrap(),
            ),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Surface,
                default_echelon: EchelonLevel::Company,
                function_code: id("carrier"),
            },
            [40.0, 12.0, 10.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let recon_uav_tpl = EntityTemplate::try_new(
        id("our:air/stealth_recon_12d"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.2d Exit Test", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Air, air_env)),
            integrity: Some(IntegritySpec::try_new(50.0, BTreeMap::new()).unwrap()),
            resources: vec![
                ResourcePoolSpec::try_new(id("battery"), 100.0, 100.0, 0.0).unwrap(),
            ],
            signatures: Some(SignaturesSpec::try_new(1.5, 0.8, 0.1, 0.05, None).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.25, 0.50).unwrap()),
            comms: Some(tdl_rf(EmconLevel::Delta)),
            sensors: vec![SensorSpec::try_new(
                id("scout_radar"),
                SensorDomain::ActiveRadar,
                80_000.0,
                TAU,
                0.20,
                true,
            )
            .unwrap()],
            control_slots: vec![ControlSlotSpec {
                slot_id: id("flight"),
                fallback_bot_id: id("bot_rtb"),
                default_onboard_ai_id: Some(id("ai_recon")),
                allow_remote_takeover: true,
            }],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Air,
                default_echelon: EchelonLevel::Individual,
                function_code: id("recon"),
            },
            [3.0, 3.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    // Striker spawns in Deploying (3 ticks) before firing BallisticArc + PersistentVolume effectors
    let striker_tpl = EntityTemplate::try_new(
        id("our:ground/deployable_striker_12d"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.2d Exit Test", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Ground, ship_env)),
            integrity: Some(IntegritySpec::try_new(120.0, BTreeMap::new()).unwrap()),
            resources: vec![ResourcePoolSpec::try_new(id("ammo"), 6.0, 6.0, 0.0).unwrap()],
            posture: Some(PostureSpec::try_new(PostureState::Deploying, 3, 0.5, 0.6).unwrap()),
            comms: Some(tdl_rf(EmconLevel::Delta)),
            sensors: vec![SensorSpec::try_new(
                id("fire_control_radar"),
                SensorDomain::ActiveRadar,
                75_000.0,
                TAU,
                0.20,
                true,
            )
            .unwrap()],
            effectors: vec![
                EffectorSpec::try_new(
                    id("heavy_rocket"),
                    EffectDeliverySpec::Trajectory {
                        profile: TrajectoryProfileKind::BallisticArc,
                        cruise_speed_mps: 600.0,
                        cep_m: 150.0,
                    },
                    vec![
                        ChannelContribution::try_new(
                            chan(EffectChannelId::KINETIC_STRUCTURAL),
                            55.0,
                            FalloffCurve::Linear,
                        )
                        .unwrap(),
                        ChannelContribution::try_new(
                            chan(EffectChannelId::THERMAL_BLAST),
                            25.0,
                            FalloffCurve::InverseSquare { ref_dist_m: 80.0 },
                        )
                        .unwrap(),
                    ],
                    CoverageSpec::try_new(50.0, 45_000.0, TAU).unwrap(),
                    Some(ResourceCost::try_new(id("ammo"), 1.0).unwrap()),
                    3,
                )
                .unwrap(),
                EffectorSpec::try_new(
                    id("ew_cloud"),
                    EffectDeliverySpec::PersistentVolume {
                        geometry: SpatialVolumeSpec::Sphere { radius_m: 600.0 },
                        duration_ticks: 6,
                        pulse_interval_ticks: 2,
                    },
                    vec![ChannelContribution::try_new(
                        chan(EffectChannelId::EM_JAMMING),
                        0.75,
                        FalloffCurve::Constant,
                    )
                    .unwrap()],
                    CoverageSpec::try_new(0.0, 40_000.0, TAU).unwrap(),
                    None,
                    4,
                )
                .unwrap(),
            ],
            control_slots: vec![ControlSlotSpec {
                slot_id: id("flight"),
                fallback_bot_id: id("bot_hold"),
                default_onboard_ai_id: Some(id("ai_striker")),
                allow_remote_takeover: true,
            }],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsFree, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("striker"),
            },
            [4.0, 4.0, 2.5],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let mut res_profile = BTreeMap::new();
    res_profile.insert(
        chan(EffectChannelId::KINETIC_STRUCTURAL),
        ChannelResistance::try_new(
            1.0,
            SubsystemMask::SENSOR.union(SubsystemMask::EFFECTOR),
            0.50,
        )
        .unwrap(),
    );
    let bunker_tpl = EntityTemplate::try_new(
        id("our:ground/bunker_12d"),
        1,
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "1.2d Exit Test", "GPL-3.0-only")
            .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 8.0).unwrap()),
            integrity: Some(IntegritySpec::try_new(100.0, res_profile).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.25, 0.5).unwrap()),
            signatures: Some(SignaturesSpec::try_new(4.0, 1.5, 0.1, 0.1, None).unwrap()),
            sensors: vec![SensorSpec::try_new(
                id("bunker_radar"),
                SensorDomain::ActiveRadar,
                60_000.0,
                TAU,
                0.20,
                true,
            )
            .unwrap()],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(
            RoEPolicy::WeaponsHold,
            vec![DeclarativeRuleSpec {
                rule_id: id("bunker_stealth_below_60"),
                trigger: RuleTrigger::StructuralRatioBelow {
                    threshold_ratio: 0.60,
                },
                action: RuleAction::SwitchPosture {
                    posture: PostureState::Stealth,
                },
            }],
            None,
        )
        .unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("bunker"),
            },
            [6.0, 6.0, 3.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    // EntityIds:
    // Faction 1: 1 = Carrier, 2 = Embarked Recon UAV, 3 = Deploying Striker, 6 = Reserve UAV
    // OrgHierarchy: Org 10 (Brigade, members=[]) -> Org 11 (Strike Group, members=[1,2,3]), Org 12 (Reserve, members=[6])
    let hq = OrgNode::try_new(
        OrgId::try_new(10).unwrap(),
        FactionId::new(1),
        "1st Joint Task Brigade",
        EchelonLevel::Brigade,
        None,
        [],
        RoEPolicy::WeaponsFree,
    )
    .unwrap();
    let strike_grp = OrgNode::try_new(
        OrgId::try_new(11).unwrap(),
        FactionId::new(1),
        "Strike Detachment",
        EchelonLevel::Platoon,
        Some(OrgId::try_new(10).unwrap()),
        [1, 2, 3],
        RoEPolicy::WeaponsFree,
    )
    .unwrap();
    let reserve_grp = OrgNode::try_new(
        OrgId::try_new(12).unwrap(),
        FactionId::new(1),
        "Reserve Flight",
        EchelonLevel::Squad,
        Some(OrgId::try_new(10).unwrap()),
        [6],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    catalog.set_orgs(OrgHierarchy::try_from_nodes([hq, strike_grp, reserve_grp]).unwrap());

    let carrier_hash = catalog.register_template(carrier_tpl).unwrap();
    let recon_uav_hash = catalog.register_template(recon_uav_tpl).unwrap();
    let striker_hash = catalog.register_template(striker_tpl).unwrap();
    let bunker_hash = catalog.register_template(bunker_tpl).unwrap();
    let hospital_hash = catalog
        .latest_template(&id("our:civilian/district_hospital"))
        .unwrap()
        .template_hash();

    (
        catalog,
        Tactical12dHashes {
            carrier_hash,
            recon_uav_hash,
            striker_hash,
            bunker_hash,
            hospital_hash,
            reserve_uav_hash: recon_uav_hash,
        },
    )
}

/// Independent bottom-up ECS rollup used solely in SSOT verification tests.
fn assert_ssot_matches_bottom_up_ecs(
    world: &SimWorld,
    org_id: OrgId,
    expected_members: &[EntityId],
) {
    let summary: OrgAggregateSummary = world.aggregate_org_summary(org_id).unwrap();
    assert_eq!(summary.total_declared_members, expected_members.len());

    let mut spawned = 0usize;
    let mut alive = 0usize;
    let mut destroyed = 0usize;
    let mut embarked = 0usize;
    let mut damaged = 0usize;
    let mut ratio_sum = 0.0f64;
    let mut pools: BTreeMap<Identifier, f64> = BTreeMap::new();
    let mut deployed_sum = DVec3::ZERO;
    let mut deployed_n = 0usize;

    for &eid in expected_members {
        let Some(handle) = world.ecs_handle(eid) else {
            continue;
        };
        spawned += 1;
        let int = world.ecs().get::<&IntegrityComponent>(handle).unwrap();
        ratio_sum += int.overall_ratio as f64;
        let is_alive = int.overall_ratio > 0.0;
        if is_alive {
            alive += 1;
            if int.overall_ratio < 1.0 || int.subsystem_flags.bits() != 0 {
                damaged += 1;
            }
        } else {
            destroyed += 1;
        }
        let is_emb = world.ecs().get::<&EmbarkedInComponent>(handle).is_ok();
        if is_emb {
            embarked += 1;
        } else if is_alive {
            let tf = world.ecs().get::<&TransformComponent>(handle).unwrap();
            deployed_sum += tf.transform.pos_ecef().as_dvec3();
            deployed_n += 1;
        }
        if let Ok(rp) = world.ecs().get::<&ResourcePoolSet>(handle) {
            for (k, st) in &rp.pools {
                *pools.entry(k.clone()).or_insert(0.0) += st.current as f64;
            }
        }
    }

    assert_eq!(summary.spawned_members, spawned);
    assert_eq!(summary.alive_count, alive);
    assert_eq!(summary.destroyed_count, destroyed);
    assert_eq!(summary.embarked_count, embarked);
    assert_eq!(summary.damaged_count, damaged);
    let expected_mean = if spawned > 0 {
        ratio_sum / (spawned as f64)
    } else {
        0.0
    };
    assert!((summary.mean_overall_ratio - expected_mean).abs() < 1e-12);
    assert_eq!(summary.total_resource_amounts.len(), pools.len());
    for (k, v) in &pools {
        let got = summary.total_resource_amounts.get(k).unwrap();
        assert!((got - v).abs() < 1e-12, "pool mismatch for {k:?}: {got} vs {v}");
    }
    if deployed_n == 0 {
        assert!(summary.live_centroid_ecef.is_none());
    } else {
        let expected_c = EcefPos::from_dvec3(deployed_sum / (deployed_n as f64)).unwrap();
        let got_c = summary.live_centroid_ecef.unwrap();
        assert_eq!(got_c, expected_c);
    }
}

#[test]
fn integrated_stealth_deploying_carrier_tdl_effects_ihl_and_ssot_reconciliation() {
    let (catalog, h) = build_tactical_12d_catalog();
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    // 1 = Carrier (coastal flat plain), 2 = Recon UAV (embarked), 3 = Deploying Striker (50m ridge crest)
    let carrier = world
        .spawn_entity(SpawnParams {
            template_hash: h.carrier_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.08, 121.00, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let recon_uav = world
        .spawn_entity(SpawnParams {
            template_hash: h.recon_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.08, 121.00, 20.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let striker = world
        .spawn_entity(SpawnParams {
            template_hash: h.striker_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.025, 121.01, 25.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    // 4 = Enemy Bunker, 5 = Hospital near Bunker (triggers IhlAuditAlert on collateral proximity)
    let bunker = world
        .spawn_entity(SpawnParams {
            template_hash: h.bunker_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.15, 121.02, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let _hospital = world
        .spawn_entity(SpawnParams {
            template_hash: h.hospital_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.1504, 121.02, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    // 6 = Reserve UAV in Org 12
    let _reserve_uav = world
        .spawn_entity(SpawnParams {
            template_hash: h.reserve_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.05, 121.00, 1200.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    assert_eq!((carrier, recon_uav, striker, bunker), (1, 2, 3, 4));

    // Tick 1: Embark Recon UAV into Carrier + try firing Deploying Striker (must reject!)
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: carrier,
            command: KernelCommand::EmbarkControl {
                carrier_entity_id: carrier,
                child_entity_id: recon_uav,
                launch: false,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: striker,
            command: KernelCommand::TriggerEffector {
                target_entity_id: striker,
                slot_id: id("heavy_rocket"),
                aim: EffectAimTarget::EntityId(bunker),
            },
        })
        .unwrap();
    let r1 = world.step_one_tick().unwrap();
    assert!(r1.rejected_commands.iter().any(|rej| {
        rej.target_entity_id == striker && rej.reason == CommandRejectReason::DeployingInProgress
    }));
    assert!(world
        .ecs()
        .get::<&EmbarkedInComponent>(world.ecs_handle(recon_uav).unwrap())
        .is_ok());
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(10).unwrap(), &[1, 2, 3, 6]);
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(11).unwrap(), &[1, 2, 3]);
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(12).unwrap(), &[6]);

    // Tick 2: Commanding embarked Recon UAV must reject with EntityEmbarked; switch Striker -> Combat
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 3,
            source_entity_id: recon_uav,
            command: KernelCommand::MissionTask {
                entity_ids: vec![recon_uav],
                org_ids: vec![],
                verb: TaskVerb::ReconZone,
                target_posture: PostureState::Stealth,
                waypoints_ecef: vec![level_tf(25.14, 121.02, 1200.0).pos_ecef()],
                zone_radius_m: 100.0,
                target_speed_mps: 75.0,
                roe_policy: None,
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();
    let r2 = world.step_one_tick().unwrap();
    assert!(r2.rejected_commands.iter().any(|rej| {
        rej.target_entity_id == recon_uav && rej.reason == CommandRejectReason::EntityEmbarked
    }));

    // Wait out remaining 2 ticks of Deploying (ticks 3..=4) -> Combat at tick 4
    let _ = world.step_one_tick().unwrap();
    let _ = world.step_one_tick().unwrap();
    assert_eq!(
        world
            .ecs()
            .get::<&PostureComponent>(world.ecs_handle(striker).unwrap())
            .unwrap()
            .posture,
        PostureState::Combat
    );

    // Tick 5: Launch Recon UAV (same EntityId=2!), switch it to Stealth patrol, and keep TDL net
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 5,
            client_seq: 4,
            source_entity_id: carrier,
            command: KernelCommand::EmbarkControl {
                carrier_entity_id: carrier,
                child_entity_id: recon_uav,
                launch: true,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 5,
            client_seq: 5,
            source_entity_id: recon_uav,
            command: KernelCommand::MissionTask {
                entity_ids: vec![recon_uav],
                org_ids: vec![],
                verb: TaskVerb::ReconZone,
                target_posture: PostureState::Stealth,
                waypoints_ecef: vec![level_tf(25.14, 121.02, 1200.0).pos_ecef()],
                zone_radius_m: 120.0,
                target_speed_mps: 80.0,
                roe_policy: None,
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();
    let r5 = world.step_one_tick().unwrap();
    assert!(r5.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ChildLaunched { carrier_entity_id: c, child_entity_id: u } if c == carrier && u == recon_uav
    )));
    assert!(world
        .ecs()
        .get::<&EmbarkedInComponent>(world.ecs_handle(recon_uav).unwrap())
        .is_err());

    // Step ticks 6..=15 so Stealth Recon speeds cap <= 0.5 * 80 = 40 m/s and TrackId is active
    for _ in 6..=15 {
        world.step_one_tick().unwrap();
    }
    let recon_speed = world
        .ecs()
        .get::<&KinematicsStateComponent>(world.ecs_handle(recon_uav).unwrap())
        .unwrap()
        .kinematics
        .speed_mps();
    assert!(
        recon_speed <= 40.0 + 1e-2,
        "Stealth posture must cap speed <= 40 m/s, got {recon_speed}",
    );

    // Find bunker track in Faction 1 TrackTable
    let bunker_track_id = world
        .track_table(FactionId::new(1))
        .unwrap()
        .tracks
        .values()
        .find(|tr| tr.truth_entity_id == bunker)
        .map(|tr| tr.track_id)
        .expect("bunker track must exist in Faction 1 TrackTable");

    // Tick 16: Designate target over TDL + Fire Striker BallisticArc + PersistentVolume EW
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 16,
            client_seq: 6,
            source_entity_id: recon_uav,
            command: KernelCommand::DesignateTarget {
                sensor_entity_id: recon_uav,
                target_track_id: bunker_track_id,
                shooter_entity_ids: vec![striker],
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 16,
            client_seq: 7,
            source_entity_id: striker,
            command: KernelCommand::TriggerEffector {
                target_entity_id: striker,
                slot_id: id("heavy_rocket"),
                aim: EffectAimTarget::EntityId(bunker),
            },
        })
        .unwrap();
    let r16 = world.step_one_tick().unwrap();
    assert!(
        r16.events.iter().any(|e| matches!(
            e.payload,
            FactPayload::TargetDesignated { sensor_entity_id, shooter_entity_id, track_id }
                if sensor_entity_id == recon_uav && shooter_entity_id == striker && track_id == bunker_track_id
        )),
        "expected TargetDesignated at tick 16; rejected={:?}",
        r16.rejected_commands,
    );
    assert_eq!(
        world
            .ecs()
            .get::<&TaskOrderComponent>(world.ecs_handle(striker).unwrap())
            .unwrap()
            .designated_track_id,
        Some(bunker_track_id)
    );
    assert_eq!(world.active_trajectories().len(), 1);

    // Step until trajectory impacts (~25-35s -> up to 700 ticks max), verifying damage + rule + IHL alert
    let mut saw_ihl_alert = false;
    let mut saw_rule_stealth = false;
    for _ in 0..800 {
        let rep = world.step_one_tick().unwrap();
        for ev in &rep.events {
            if matches!(ev.payload, FactPayload::IhlAuditAlert { .. }) {
                saw_ihl_alert = true;
            }
            if matches!(
                ev.payload,
                FactPayload::DeclarativeRuleTriggered { entity_id, .. } if entity_id == bunker
            ) {
                saw_rule_stealth = true;
            }
        }
        if world.active_trajectories().is_empty() {
            break;
        }
    }
    assert!(saw_ihl_alert, "IhlAuditAlert must fire near hospital");
    assert!(saw_rule_stealth, "Layer 1a rule must switch damaged bunker to Stealth");
    let (bunker_ratio, bunker_flags) = {
        let bunker_int = world
            .ecs()
            .get::<&IntegrityComponent>(world.ecs_handle(bunker).unwrap())
            .unwrap();
        (bunker_int.overall_ratio, bunker_int.subsystem_flags)
    };
    assert!(bunker_ratio < 0.60);
    assert!((bunker_flags.bits() & (SubsystemMask::SENSOR.bits() | SubsystemMask::EFFECTOR.bits())) != 0);

    // Check SSOT reconciliation mid-mission after launch + ammo expenditure + combat state
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(10).unwrap(), &[1, 2, 3, 6]);
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(11).unwrap(), &[1, 2, 3]);
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(12).unwrap(), &[6]);

    // Acquire lease on Recon UAV, RTB it within recovery radius, and recover -> EntityEmbarked revokes lease!
    let t_lease = world.clock().current_tick() + 1;
    world
        .submit_input(KernelInputEnvelope {
            target_tick: t_lease,
            client_seq: 100,
            source_entity_id: 9001,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: recon_uav,
                slot_id: id("flight"),
                holder_session_id: 9001,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    let _ = world.step_one_tick().unwrap();

    // Bring Recon UAV back into Carrier recovery range via MissionTask and recover
    let carrier_pos = world
        .ecs()
        .get::<&TransformComponent>(world.ecs_handle(carrier).unwrap())
        .unwrap()
        .transform
        .pos_ecef();
    // Release lease so MissionTask onboard AI flies Recon back, then acquire standby lease and recover
    let t_rel = world.clock().current_tick() + 1;
    let lease_tok = world
        .ecs()
        .get::<&our_sim_kernel::ControlSlotSet>(world.ecs_handle(recon_uav).unwrap())
        .unwrap()
        .slots
        .get(&id("flight"))
        .unwrap()
        .active_lease
        .as_ref()
        .unwrap()
        .lease_token;
    world
        .submit_input(KernelInputEnvelope {
            target_tick: t_rel,
            client_seq: 101,
            source_entity_id: 9001,
            command: KernelCommand::ReleaseControlLease {
                target_entity_id: recon_uav,
                slot_id: id("flight"),
                lease_token: lease_tok,
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: t_rel,
            client_seq: 102,
            source_entity_id: recon_uav,
            command: KernelCommand::MissionTask {
                entity_ids: vec![recon_uav],
                org_ids: vec![],
                verb: TaskVerb::Escort,
                target_posture: PostureState::Transit,
                waypoints_ecef: vec![carrier_pos],
                zone_radius_m: 100.0,
                target_speed_mps: 45.0,
                roe_policy: None,
                designated_track_or_entity_id: Some(carrier),
            },
        })
        .unwrap();
    let mut final_dist = f64::INFINITY;
    for _ in 0..1_200 {
        world.step_one_tick().unwrap();
        let u_pos = world
            .ecs()
            .get::<&TransformComponent>(world.ecs_handle(recon_uav).unwrap())
            .unwrap()
            .transform
            .pos_ecef();
        let c_pos = world
            .ecs()
            .get::<&TransformComponent>(world.ecs_handle(carrier).unwrap())
            .unwrap()
            .transform
            .pos_ecef();
        final_dist = u_pos.distance_m(c_pos);
        if final_dist <= 200.0 {
            break;
        }
    }
    assert!(final_dist <= 240.0, "UAV did not return within 240m, dist={final_dist}");

    let t_rec = world.clock().current_tick() + 1;
    world
        .submit_input(KernelInputEnvelope {
            target_tick: t_rec,
            client_seq: 103,
            source_entity_id: 9001,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: recon_uav,
                slot_id: id("flight"),
                holder_session_id: 9001,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    let _ = world.step_one_tick().unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: t_rec + 1,
            client_seq: 104,
            source_entity_id: carrier,
            command: KernelCommand::EmbarkControl {
                carrier_entity_id: carrier,
                child_entity_id: recon_uav,
                launch: false,
            },
        })
        .unwrap();
    let r_rec = world.step_one_tick().unwrap();
    assert!(
        r_rec.events.iter().any(|e| matches!(
            e.payload,
            FactPayload::ControlLeaseFallback {
                entity_id,
                reason: ControlFallbackReason::EntityEmbarked,
                ..
            } if entity_id == recon_uav
        )),
        "expected ControlLeaseFallback(EntityEmbarked); dist={final_dist}, rejected={:?}, events={:?}",
        r_rec.rejected_commands,
        r_rec.events,
    );
    assert!(world
        .ecs()
        .get::<&CarrierBayComponent>(world.ecs_handle(carrier).unwrap())
        .unwrap()
        .embarked_children
        .contains(&recon_uav));

    // Final SSOT check after recovery!
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(10).unwrap(), &[1, 2, 3, 6]);
    assert_ssot_matches_bottom_up_ecs(&world, OrgId::try_new(11).unwrap(), &[1, 2, 3]);
}

#[derive(Debug, Clone)]
enum Fuzz12dOp {
    ReconStealth,
    SetCombPosture,
    LaunchChild,
    RecoverChild,
    ToggleTdl(bool),
    FireRocket,
    FireEwCloud,
    SetDenial,
    ClearDenial,
    AcquireLease,
}

fn op_strategy() -> impl Strategy<Value = (u64, Fuzz12dOp)> {
    (
        1u64..=14u64,
        prop_oneof![
            Just(Fuzz12dOp::ReconStealth),
            Just(Fuzz12dOp::SetCombPosture),
            Just(Fuzz12dOp::LaunchChild),
            Just(Fuzz12dOp::RecoverChild),
            any::<bool>().prop_map(Fuzz12dOp::ToggleTdl),
            Just(Fuzz12dOp::FireRocket),
            Just(Fuzz12dOp::FireEwCloud),
            Just(Fuzz12dOp::SetDenial),
            Just(Fuzz12dOp::ClearDenial),
            Just(Fuzz12dOp::AcquireLease),
        ],
    )
}

fn build_envelopes(ops: &[(u64, Fuzz12dOp)], ids: (EntityId, EntityId, EntityId, EntityId)) -> Vec<KernelInputEnvelope> {
    let (carrier, recon, striker, bunker) = ids;
    let wp = level_tf(25.20, 121.01, 900.0).pos_ecef();
    let denial_center = level_tf(25.15, 121.01, 500.0).pos_ecef();
    ops.iter()
        .enumerate()
        .map(|(i, (tick, op))| {
            let seq = (i + 1) as u64;
            let cmd = match op {
                Fuzz12dOp::ReconStealth => KernelCommand::MissionTask {
                    entity_ids: vec![recon],
                    org_ids: vec![],
                    verb: TaskVerb::ReconZone,
                    target_posture: PostureState::Stealth,
                    waypoints_ecef: vec![wp],
                    zone_radius_m: 120.0,
                    target_speed_mps: 55.0,
                    roe_policy: None,
                    designated_track_or_entity_id: None,
                },
                Fuzz12dOp::SetCombPosture => KernelCommand::SetPosture {
                    target_entity_id: striker,
                    posture: PostureState::Combat,
                },
                Fuzz12dOp::LaunchChild => KernelCommand::EmbarkControl {
                    carrier_entity_id: carrier,
                    child_entity_id: recon,
                    launch: true,
                },
                Fuzz12dOp::RecoverChild => KernelCommand::EmbarkControl {
                    carrier_entity_id: carrier,
                    child_entity_id: recon,
                    launch: false,
                },
                Fuzz12dOp::ToggleTdl(on) => KernelCommand::SetTdlMemberships {
                    target_entity_id: striker,
                    tdl_nets: if *on {
                        BTreeSet::from([id("tdl_strike")])
                    } else {
                        BTreeSet::from([id("tdl_other")])
                    },
                },
                Fuzz12dOp::FireRocket => KernelCommand::TriggerEffector {
                    target_entity_id: striker,
                    slot_id: id("heavy_rocket"),
                    aim: EffectAimTarget::EntityId(bunker),
                },
                Fuzz12dOp::FireEwCloud => KernelCommand::TriggerEffector {
                    target_entity_id: striker,
                    slot_id: id("ew_cloud"),
                    aim: EffectAimTarget::PointEcef(denial_center),
                },
                Fuzz12dOp::SetDenial => KernelCommand::SetGnssDenialZone {
                    zone_id: 1,
                    area: BoundingSphereEcef::try_new(SpaceZoneId::GLOBAL, denial_center, 30_000.0)
                        .unwrap(),
                    reason: "fuzz12d_denial".to_owned(),
                },
                Fuzz12dOp::ClearDenial => KernelCommand::ClearGnssDenialZone {
                    zone_id: 1,
                    reason: "fuzz12d_clear".to_owned(),
                },
                Fuzz12dOp::AcquireLease => KernelCommand::AcquireControlLease {
                    target_entity_id: recon,
                    slot_id: id("flight"),
                    holder_session_id: 777 + seq,
                    kind: RemoteControlKind::HumanRemote,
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

fn spawn_fuzz_theater(h: &Tactical12dHashes, world: &mut SimWorld) -> (EntityId, EntityId, EntityId, EntityId) {
    let carrier = world
        .spawn_entity(SpawnParams {
            template_hash: h.carrier_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.10, 121.00, 0.0)),
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let recon = world
        .spawn_entity(SpawnParams {
            template_hash: h.recon_uav_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.10, 121.00, 600.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let striker = world
        .spawn_entity(SpawnParams {
            template_hash: h.striker_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.12, 121.01, 20.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let bunker = world
        .spawn_entity(SpawnParams {
            template_hash: h.bunker_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.18, 121.02, 40.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    (carrier, recon, striker, bunker)
}

fn step_world_to(
    world: &mut SimWorld,
    target_tick: u64,
    max_ticks_per_frame: u32,
    pause_at: Option<u64>,
) -> BTreeMap<u64, (ContentHash, Vec<FactEvent>, Vec<RejectedCommand>)> {
    let mut out = BTreeMap::new();
    let mut paused = false;
    while world.clock().current_tick() < target_tick {
        if let Some(pt) = pause_at {
            if !paused && world.clock().current_tick() >= pt {
                paused = true;
                let sp = world.clock().requested_speed();
                world.clock_mut().set_time_scale(true, sp).unwrap();
                assert!(world
                    .step_wall_frame(50_000_000, max_ticks_per_frame)
                    .unwrap()
                    .is_empty());
                world.clock_mut().set_time_scale(false, sp).unwrap();
            }
        }
        let rem = (target_tick - world.clock().current_tick()) as u32;
        for rep in world
            .step_wall_frame(50_000_000, max_ticks_per_frame.min(rem))
            .unwrap()
        {
            out.insert(rep.tick, (rep.state_hash, rep.events, rep.rejected_commands));
        }
    }
    out
}

proptest! {
    #![proptest_config(ProptestConfig::with_cases(10))]

    #[test]
    fn proptest_1_2d_cross_speed_snapshot_and_fork_invariance(
        ops in prop::collection::vec(op_strategy(), 12..32),
        split_tick in 5u64..=11u64,
        pause_tick in 3u64..=12u64,
        shuffle_seed in any::<u64>(),
    ) {
        let (catalog, hashes) = build_tactical_12d_catalog();
        let env: Arc<dyn EnvProvider> = Arc::new(
            AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
        );

        let mut world_1x = SimWorld::with_env(
            catalog.clone(),
            SessionClock::try_new(50, 1.0, false).unwrap(),
            Arc::clone(&env),
        );
        let ids = spawn_fuzz_theater(&hashes, &mut world_1x);
        let envs = build_envelopes(&ops, ids);

        let mut world_10x = SimWorld::with_env(
            catalog.clone(),
            SessionClock::try_new(50, 10.0, false).unwrap(),
            Arc::clone(&env),
        );
        let _ = spawn_fuzz_theater(&hashes, &mut world_10x);

        let mut world_60x = SimWorld::with_env(
            catalog.clone(),
            SessionClock::try_new(50, 60.0, false).unwrap(),
            Arc::clone(&env),
        );
        let _ = spawn_fuzz_theater(&hashes, &mut world_60x);

        let mut world_shuf = SimWorld::with_env(
            catalog.clone(),
            SessionClock::try_new(50, 1.0, false).unwrap(),
            Arc::clone(&env),
        );
        let _ = spawn_fuzz_theater(&hashes, &mut world_shuf);

        let mut shuffled = envs.clone();
        let mut s = shuffle_seed ^ 0xA5A5_12D4_5A5A;
        for i in (1..shuffled.len()).rev() {
            s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let j = (s as usize) % (i + 1);
            shuffled.swap(i, j);
        }

        for e in &envs {
            world_1x.submit_input(e.clone()).unwrap();
            world_10x.submit_input(e.clone()).unwrap();
            world_60x.submit_input(e.clone()).unwrap();
        }
        for e in &shuffled {
            world_shuf.submit_input(e.clone()).unwrap();
        }

        const END_TICK: u64 = 16;
        let rep_1x = step_world_to(&mut world_1x, END_TICK, 1, None);
        let rep_10x = step_world_to(&mut world_10x, END_TICK, 16, None);
        let rep_60x = step_world_to(&mut world_60x, END_TICK, 128, None);
        let rep_shuf = step_world_to(&mut world_shuf, END_TICK, 1, Some(pause_tick));

        for t in 1..=END_TICK {
            prop_assert_eq!(rep_1x[&t].0, rep_10x[&t].0);
            prop_assert_eq!(rep_1x[&t].0, rep_60x[&t].0);
            prop_assert_eq!(rep_1x[&t].0, rep_shuf[&t].0);
            prop_assert_eq!(&rep_1x[&t].1, &rep_10x[&t].1);
            prop_assert_eq!(&rep_1x[&t].1, &rep_60x[&t].1);
            prop_assert_eq!(&rep_1x[&t].1, &rep_shuf[&t].1);
            prop_assert_eq!(&rep_1x[&t].2, &rep_shuf[&t].2);
        }

        // Snapshot split + binary round-trip + continuation + isolated Fork
        let mut world_split = SimWorld::with_env(
            catalog.clone(),
            SessionClock::try_new(50, 1.0, false).unwrap(),
            Arc::clone(&env),
        );
        let _ = spawn_fuzz_theater(&hashes, &mut world_split);
        for e in envs.iter().filter(|e| e.target_tick <= split_tick) {
            world_split.submit_input(e.clone()).unwrap();
        }
        let _ = step_world_to(&mut world_split, split_tick, 1, None);
        let snap = world_split.export_snapshot().unwrap();
        let bytes = snap.to_bytes().unwrap();
        let decoded = WorldSnapshot::from_bytes(&bytes).unwrap();
        let mut resumed = SimWorld::restore_snapshot(
            &decoded,
            catalog.clone(),
            Arc::clone(&env),
            10.0,
            false,
        )
        .unwrap();
        // External InputLog replays commands targeting ticks strictly after the snapshot checkpoint.
        for e in envs.iter().filter(|e| e.target_tick > split_tick) {
            resumed.submit_input(e.clone()).unwrap();
        }
        let _rep_res = step_world_to(&mut resumed, END_TICK, 16, None);
        prop_assert_eq!(resumed.compute_state_hash().unwrap(), rep_1x[&END_TICK].0);

        // Isolated Fork does not mutate resumed baseline
        let baseline_hash = resumed.compute_state_hash().unwrap();
        let fork_snap = resumed.export_snapshot().unwrap();
        let mut fork = SimWorld::restore_snapshot(
            &fork_snap,
            catalog,
            env,
            1.0,
            false,
        )
        .unwrap();
        fork.submit_input(KernelInputEnvelope {
            target_tick: END_TICK + 1,
            client_seq: 99_999,
            source_entity_id: ids.2,
            command: KernelCommand::MissionTask {
                entity_ids: vec![ids.2],
                org_ids: vec![],
                verb: TaskVerb::PatrolCap,
                target_posture: PostureState::Combat,
                waypoints_ecef: vec![level_tf(25.30, 121.05, 50.0).pos_ecef()],
                zone_radius_m: 80.0,
                target_speed_mps: 12.0,
                roe_policy: None,
                designated_track_or_entity_id: None,
            },
        })
        .unwrap();
        let _rep_fork: TickReport = fork.step_one_tick().unwrap();
        prop_assert_ne!(fork.compute_state_hash().unwrap(), baseline_hash);
        prop_assert_eq!(resumed.compute_state_hash().unwrap(), baseline_hash);
    }
}
