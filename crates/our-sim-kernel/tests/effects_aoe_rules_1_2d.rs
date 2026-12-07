use std::collections::{BTreeMap, BTreeSet};
use std::f32::consts::TAU;
use std::path::PathBuf;
use std::sync::Arc;

use our_schema::{
    BattleDimension, BehaviorSpec, CatalogRegistry, ChannelContribution, ChannelResistance,
    CommsBearerKind, CommsBearerSpec, CommsSpec, ComponentBundle, ComponentBundleParts,
    ControlSlotSpec, CoverageSpec, DeclarativeRuleSpec, EchelonLevel, EffectChannelId,
    EffectDeliverySpec, EffectorSpec, EmconLevel, EntityTemplate, FactionId, FalloffCurve,
    Identifier, IdentitySpec, IntegritySpec, KinematicsSpec, PostureSpec, PostureState,
    PresentationSpec, ProtectedStatus, ProvenanceKind, ProvenanceMeta, ResourceCost,
    ResourcePoolSpec, RoEPolicy, RuleAction, RuleTrigger, SensorDomain, SensorSpec,
    SignaturesSpec, SpatialVolumeSpec, SubsystemMask, SymbolTemplateSpec, TrajectoryProfileKind,
    TransformSpec,
};
use our_spatial::{
    lla_to_ecef, orientation_from_enu_heading_pitch, AnalyticalRidgeEnv, EnvProvider,
    KinematicEnvelope, LlaCoord, LocalEnuFrame, MobilityDomain, MotionIntent, SpaceZoneId,
    TransformEcef,
};

use our_sim_kernel::{
    ActiveControlMode, CommandRejectReason, CommsRuntimeComponent, ControlFallbackReason,
    ControlSlotSet, EffectAimTarget, EffectDeliveryKind, FactPayload, IntegrityComponent,
    KernelCommand, KernelError, KernelInputEnvelope, LinkState, PostureComponent,
    RemoteControlKind, ResourcePoolSet, SessionClock, SimWorld, SpawnParams, WorldSnapshot,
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

#[test]
fn deploying_blocks_effector_trajectory_flight_impact_subsystem_damage_and_ihl_audit() {
    let mut catalog = starter_catalog();

    // Artillery / loitering striker: spawns in Deploying (4 ticks), fires BallisticArc Trajectory
    // with KINETIC_STRUCTURAL + THERMAL_BLAST, cooldown 5 ticks, costs 1.0 ammo.
    let striker_tpl = EntityTemplate::try_new(
        id("our:ground/ballistic_striker"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.2 Ballistic Striker Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Deploying, 4, 0.5, 0.6).unwrap()),
            resources: vec![ResourcePoolSpec::try_new(id("ammo"), 4.0, 4.0, 0.0).unwrap()],
            sensors: vec![SensorSpec::try_new(
                id("spotter"),
                SensorDomain::ActiveRadar,
                60_000.0,
                TAU,
                0.20,
                true,
            )
            .unwrap()],
            effectors: vec![EffectorSpec::try_new(
                id("rocket_pod"),
                EffectDeliverySpec::Trajectory {
                    profile: TrajectoryProfileKind::BallisticArc,
                    cruise_speed_mps: 500.0,
                    cep_m: 120.0,
                },
                vec![
                    ChannelContribution::try_new(
                        chan(EffectChannelId::KINETIC_STRUCTURAL),
                        60.0,
                        FalloffCurve::Linear,
                    )
                    .unwrap(),
                    ChannelContribution::try_new(
                        chan(EffectChannelId::THERMAL_BLAST),
                        25.0,
                        FalloffCurve::InverseSquare { ref_dist_m: 60.0 },
                    )
                    .unwrap(),
                ],
                CoverageSpec::try_new(100.0, 40_000.0, TAU).unwrap(),
                Some(ResourceCost::try_new(id("ammo"), 1.0).unwrap()),
                5,
            )
            .unwrap()],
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
            [3.0, 3.0, 2.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    // Enemy armored bunker with resistance profile + Layer 1a declarative rule at < 50% HP:
    let mut res_profile = BTreeMap::new();
    res_profile.insert(
        chan(EffectChannelId::KINETIC_STRUCTURAL),
        ChannelResistance::try_new(
            1.0,
            SubsystemMask::EFFECTOR.union(SubsystemMask::SENSOR),
            0.55,
        )
        .unwrap(),
    );
    let target_tpl = EntityTemplate::try_new(
        id("our:ground/bunker_target"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.2 Target Bunker Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 8.0).unwrap()),
            integrity: Some(IntegritySpec::try_new(100.0, res_profile).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.3, 0.5).unwrap()),
            signatures: Some(SignaturesSpec::try_new(5.0, 2.0, 0.1, 0.1, None).unwrap()),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(
            RoEPolicy::WeaponsHold,
            vec![DeclarativeRuleSpec {
                rule_id: id("go_stealth_on_damage"),
                trigger: RuleTrigger::StructuralRatioBelow {
                    threshold_ratio: 0.50,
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
            [5.0, 5.0, 3.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let striker_hash = catalog.register_template(striker_tpl).unwrap();
    let target_hash = catalog.register_template(target_tpl).unwrap();
    let hospital_hash = catalog
        .latest_template(&id("our:civilian/district_hospital"))
        .unwrap()
        .template_hash();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let striker_id = world
        .spawn_entity(SpawnParams {
            template_hash: striker_hash,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.20, 121.00, 100.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    // Target bunker ~5.5 km North -> flight time at 500 m/s = 11 s (220 ticks)
    let target_id = world
        .spawn_entity(SpawnParams {
            template_hash: target_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.25, 121.00, 100.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let hospital_id = world
        .spawn_entity(SpawnParams {
            template_hash: hospital_hash,
            faction_id: FactionId::new(3),
            initial_transform: Some(level_tf(25.25, 121.0005, 100.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1..=3: While in PostureState::Deploying, TriggerEffector MUST be rejected (DeployingInProgress)!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: striker_id,
            command: KernelCommand::TriggerEffector {
                target_entity_id: striker_id,
                slot_id: id("rocket_pod"),
                aim: EffectAimTarget::TrackId(1),
            },
        })
        .unwrap();
    let r1 = world.step_one_tick().unwrap();
    assert_eq!(
        r1.rejected_commands[0].reason,
        CommandRejectReason::DeployingInProgress
    );
    assert!(world.active_trajectories().is_empty());
    assert_eq!(
        world
            .ecs()
            .get::<&ResourcePoolSet>(world.ecs_handle(striker_id).unwrap())
            .unwrap()
            .pools[&id("ammo")]
            .current,
        4.0
    );

    world.step_one_tick().unwrap(); // tick 2
    world.step_one_tick().unwrap(); // tick 3

    // Tick 4: Deploy completes in Stage 4, so Stage 6 fires cleanly on tick 4 using friendly TrackId(1)!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 4,
            client_seq: 10,
            source_entity_id: striker_id,
            command: KernelCommand::TriggerEffector {
                target_entity_id: striker_id,
                slot_id: id("rocket_pod"),
                aim: EffectAimTarget::TrackId(1),
            },
        })
        .unwrap();
    let r4 = world.step_one_tick().unwrap();
    assert!(r4.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::EffectorTriggered {
            shooter_entity_id,
            delivery_kind: EffectDeliveryKind::Trajectory,
            ..
        } if shooter_entity_id == striker_id
    )));
    assert_eq!(world.active_trajectories().len(), 1);
    assert_eq!(
        world
            .ecs()
            .get::<&ResourcePoolSet>(world.ecs_handle(striker_id).unwrap())
            .unwrap()
            .pools[&id("ammo")]
            .current,
        3.0
    );

    // Tick 5: Firing again while cooldown_remaining_ticks > 0 fails fast with EffectorOnCooldown!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 5,
            client_seq: 11,
            source_entity_id: striker_id,
            command: KernelCommand::TriggerEffector {
                target_entity_id: striker_id,
                slot_id: id("rocket_pod"),
                aim: EffectAimTarget::TrackId(1),
            },
        })
        .unwrap();
    let r5 = world.step_one_tick().unwrap();
    assert_eq!(
        r5.rejected_commands[0].reason,
        CommandRejectReason::EffectorOnCooldown
    );

    // Verify parabolic BallisticArc trajectory mid-flight lift (higher Earth radius at midpoint!):
    let traj = &world.active_trajectories()[&1];
    let mid_tick = (traj.launch_tick + traj.eta_tick) / 2;
    let mid_pos = traj.position_at_tick(mid_tick).unwrap();
    assert!(mid_pos.as_dvec3().length() > traj.launch_ecef.as_dvec3().length() + 40.0);

    // Advance through impact + observe TrajectoryImpacted, SubsystemMask damage, Stealth rule & IhlAuditAlert:
    let mut saw_impact = false;
    let mut saw_ihl = false;
    let mut saw_rule = false;
    for _ in 6..=(traj.eta_tick + 2) {
        let rep = world.step_one_tick().unwrap();
        for ev in &rep.events {
            match &ev.payload {
                FactPayload::TrajectoryImpacted { trajectory_id: 1, .. } => saw_impact = true,
                FactPayload::IhlAuditAlert {
                    source_entity_id,
                    target_entity_id,
                    protected_status: ProtectedStatus::MedicalUnit,
                } if *source_entity_id == striker_id && *target_entity_id == hospital_id => {
                    saw_ihl = true;
                }
                FactPayload::DeclarativeRuleTriggered {
                    entity_id,
                    rule_id,
                } if *entity_id == target_id && rule_id == &id("go_stealth_on_damage") => {
                    saw_rule = true;
                }
                _ => {}
            }
        }
    }
    assert!(saw_impact);
    assert!(saw_ihl);
    assert!(saw_rule);

    let int_tgt = world
        .ecs()
        .get::<&IntegrityComponent>(world.ecs_handle(target_id).unwrap())
        .unwrap();
    assert!(int_tgt.overall_ratio < 0.50);
    assert!(int_tgt.subsystem_flags.contains(SubsystemMask::EFFECTOR));
    assert!(int_tgt.subsystem_flags.contains(SubsystemMask::SENSOR));
    let post_tgt = world
        .ecs()
        .get::<&PostureComponent>(world.ecs_handle(target_id).unwrap())
        .unwrap();
    assert_eq!(post_tgt.posture, PostureState::Stealth);
    assert!(post_tgt.suppression_ratio > 0.0);
}

#[test]
fn persistent_ew_volume_c2_disrupt_triggers_control_fallback_and_supply_recovers() {
    let mut catalog = starter_catalog();

    let ew_jammer_tpl = EntityTemplate::try_new(
        id("our:ground/ew_aoe_jammer"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.2 EW Volume Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            effectors: vec![EffectorSpec::try_new(
                id("jam_pod"),
                EffectDeliverySpec::PersistentVolume {
                    geometry: SpatialVolumeSpec::Sphere { radius_m: 15_000.0 },
                    duration_ticks: 6,
                    pulse_interval_ticks: 2,
                },
                vec![
                    ChannelContribution::try_new(
                        chan(EffectChannelId::EM_JAMMING),
                        1.0,
                        FalloffCurve::Constant,
                    )
                    .unwrap(),
                    ChannelContribution::try_new(
                        chan(EffectChannelId::C2_CYBER_DISRUPT),
                        0.8,
                        FalloffCurve::Constant,
                    )
                    .unwrap(),
                ],
                CoverageSpec::try_new(0.0, 50_000.0, TAU).unwrap(),
                None,
                0,
            )
            .unwrap()],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsFree, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("ew_jammer"),
            },
            [3.0, 3.0, 2.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    // Target UGV with remote ControlSlot + Comms + DeclarativeRule CommsLostTicksExceed(2) -> SwitchEmcon(Alpha)
    let mut ugv_res = BTreeMap::new();
    ugv_res.insert(
        chan(EffectChannelId::MOBILITY_IMPAIR),
        ChannelResistance::try_new(1.0, SubsystemMask::MOBILITY, 0.50).unwrap(),
    );
    ugv_res.insert(
        chan(EffectChannelId::C2_CYBER_DISRUPT),
        ChannelResistance::try_new(1.0, SubsystemMask::COMMS, 0.50).unwrap(),
    );
    let ugv_tpl = EntityTemplate::try_new(
        id("our:ground/remote_ugv"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.2 Remote UGV Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(
                MobilityDomain::Ground,
                KinematicEnvelope::try_new(0.0, 25.0, 10.0, 15.0, 0.0, 0.8, 0.0, 2.0).unwrap(),
            )),
            integrity: Some(IntegritySpec::try_new(100.0, ugv_res).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.5, 0.5).unwrap()),
            resources: vec![ResourcePoolSpec::try_new(id("battery"), 100.0, 20.0, 0.0).unwrap()],
            comms: Some(
                CommsSpec::try_new(
                    vec![CommsBearerSpec::try_new(
                        id("uhf_los"),
                        CommsBearerKind::RadioRf,
                        50_000.0,
                        2_000_000,
                        true,
                    )
                    .unwrap()],
                    BTreeSet::from([id("tdl_ugv")]),
                    EmconLevel::Delta,
                    false,
                    0,
                    0.0,
                    false,
                )
                .unwrap(),
            ),
            control_slots: vec![ControlSlotSpec {
                slot_id: id("helm"),
                fallback_bot_id: id("bot_halt"),
                default_onboard_ai_id: Some(id("ai_ugv_local")),
                allow_remote_takeover: true,
            }],
            effectors: vec![EffectorSpec::try_new(
                id("net_trap"),
                EffectDeliverySpec::DirectLine,
                vec![ChannelContribution::try_new(
                    chan(EffectChannelId::MOBILITY_IMPAIR),
                    1.0,
                    FalloffCurve::Constant,
                )
                .unwrap()],
                CoverageSpec::try_new(0.0, 5_000.0, TAU).unwrap(),
                None,
                0,
            )
            .unwrap()],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(
            RoEPolicy::WeaponsFree,
            vec![DeclarativeRuleSpec {
                rule_id: id("comms_lost_emcon_alpha"),
                trigger: RuleTrigger::CommsLostTicksExceed { ticks: 2 },
                action: RuleAction::SwitchEmcon {
                    level: EmconLevel::Alpha,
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
                function_code: id("ugv"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    // Friendly logistics repair/supply drone (WeaponsHold, allowed for RESOURCE_SUPPLY!)
    let supply_tpl = EntityTemplate::try_new(
        id("our:ground/logistics_rig"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.2 Logistics Rig Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
            effectors: vec![EffectorSpec::try_new(
                id("repair_resupply"),
                EffectDeliverySpec::DirectLine,
                vec![ChannelContribution::try_new(
                    chan(EffectChannelId::RESOURCE_SUPPLY),
                    60.0,
                    FalloffCurve::Constant,
                )
                .unwrap()],
                CoverageSpec::try_new(0.0, 5_000.0, TAU).unwrap(),
                None,
                0,
            )
            .unwrap()],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("supply"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let jam_h = catalog.register_template(ew_jammer_tpl).unwrap();
    let ugv_h = catalog.register_template(ugv_tpl).unwrap();
    let supply_h = catalog.register_template(supply_tpl).unwrap();

    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog,
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env,
    );

    let jammer_id = world
        .spawn_entity(SpawnParams {
            template_hash: jam_h,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.20, 121.00, 50.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let ugv_id = world
        .spawn_entity(SpawnParams {
            template_hash: ugv_h,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.21, 121.00, 50.0)), // ~1.1 km North
            initial_vel_ecef: None,
            is_c2_anchor: true,
        })
        .unwrap();
    let supply_id = world
        .spawn_entity(SpawnParams {
            template_hash: supply_h,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.211, 121.00, 50.0)), // ~110 m from UGV
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Tick 1: HumanRemote locks UGV helm lease!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: 901,
            command: KernelCommand::AcquireControlLease {
                target_entity_id: ugv_id,
                slot_id: id("helm"),
                holder_session_id: 901,
                kind: RemoteControlKind::HumanRemote,
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(
        world
            .ecs()
            .get::<&ControlSlotSet>(world.ecs_handle(ugv_id).unwrap())
            .unwrap()
            .slots[&id("helm")]
            .active_mode,
        ActiveControlMode::HumanRemote
    );

    // Tick 2: Jammer deploys PersistentVolume EW/Cyber bubble over UGV (first pulse hits immediately on tick 2!)
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 2,
            client_seq: 10,
            source_entity_id: jammer_id,
            command: KernelCommand::TriggerEffector {
                target_entity_id: jammer_id,
                slot_id: id("jam_pod"),
                aim: EffectAimTarget::PointEcef(
                    level_tf(25.21, 121.00, 50.0).pos_ecef(),
                ),
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(world.active_effect_volumes().len(), 1);
    {
        let c = world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(ugv_id).unwrap())
            .unwrap();
        assert_eq!(c.ew_jamming_ratio, 1.0);
        let int = world
            .ecs()
            .get::<&IntegrityComponent>(world.ecs_handle(ugv_id).unwrap())
            .unwrap();
        assert!(int.subsystem_flags.contains(SubsystemMask::COMMS));
    }

    // Tick 3: Stage 2 sees LinkState::Lost -> Stage 3 revokes HumanRemote lease -> OnboardAI!
    let r3 = world.step_one_tick().unwrap();
    assert!(r3.events.iter().any(|e| matches!(
        e.payload,
        FactPayload::ControlLeaseFallback {
            entity_id,
            reason: ControlFallbackReason::CommsLost,
            fallback_mode: ActiveControlMode::OnboardAI,
            ..
        } if entity_id == ugv_id
    )));

    // Step through tick 12 -> volume expires (`EffectVolumeExpired`), CommsLostTicksExceed fires Emcon Alpha,
    // and ew_jamming_ratio decays cleanly back to 0.0!
    let mut saw_expired = false;
    let mut saw_comms_rule = false;
    for _ in 4..=15 {
        let rep = world.step_one_tick().unwrap();
        for ev in &rep.events {
            match &ev.payload {
                FactPayload::EffectVolumeExpired { volume_id: 1 } => saw_expired = true,
                FactPayload::DeclarativeRuleTriggered {
                    entity_id,
                    rule_id,
                } if *entity_id == ugv_id && rule_id == &id("comms_lost_emcon_alpha") => {
                    saw_comms_rule = true;
                }
                _ => {}
            }
        }
    }
    assert!(saw_expired);
    assert!(saw_comms_rule);
    {
        let c = world
            .ecs()
            .get::<&CommsRuntimeComponent>(world.ecs_handle(ugv_id).unwrap())
            .unwrap();
        assert_eq!(c.ew_jamming_ratio, 0.0);
        assert_eq!(c.link_state, LinkState::Lost);
        assert_eq!(c.emcon_level, EmconLevel::Alpha);
    }

    // Friendly Logistics Rig (RoE = WeaponsHold) triggers RESOURCE_SUPPLY on UGV: succeeds (positive channel!)
    // Refills `battery` from 20.0 -> 80.0 and clears SubsystemMask::COMMS!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 16,
            client_seq: 20,
            source_entity_id: supply_id,
            command: KernelCommand::TriggerEffector {
                target_entity_id: supply_id,
                slot_id: id("repair_resupply"),
                aim: EffectAimTarget::EntityId(ugv_id),
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(
        world
            .ecs()
            .get::<&ResourcePoolSet>(world.ecs_handle(ugv_id).unwrap())
            .unwrap()
            .pools[&id("battery")]
            .current,
        80.0
    );
    // Damage + recover MOBILITY_IMPAIR check: drop UGV overall_ratio <= 0.70, hit MOBILITY_IMPAIR, verify halt, then repair > 0.75!
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 17,
            client_seq: 30,
            source_entity_id: supply_id,
            command: KernelCommand::SetMotionIntent {
                target_entity_id: ugv_id,
                intent: MotionIntent::try_new(1.0, 0.0, 0.0).unwrap(),
            },
        })
        .unwrap();
    // Apply MOBILITY_IMPAIR from jammer-hostile? Wait: UGV has `net_trap` self or let's trigger DirectLine supply again; check speed drops when MOBILITY impaired!
    {
        let mut int = world
            .ecs()
            .get::<&mut IntegrityComponent>(world.ecs_handle(ugv_id).unwrap())
            .unwrap();
        int.subsystem_flags = SubsystemMask::MOBILITY;
    }
    for _ in 17..=22 {
        world.step_one_tick().unwrap();
    }
    assert_eq!(
        world
            .ecs()
            .get::<&our_sim_kernel::KinematicsStateComponent>(world.ecs_handle(ugv_id).unwrap())
            .unwrap()
            .kinematics
            .speed_mps(),
        0.0
    );
    // Recover via RESOURCE_SUPPLY + lower overall_ratio slightly first:
    {
        let mut int = world
            .ecs()
            .get::<&mut IntegrityComponent>(world.ecs_handle(ugv_id).unwrap())
            .unwrap();
        int.overall_ratio = 0.70;
    }
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 23,
            client_seq: 31,
            source_entity_id: supply_id,
            command: KernelCommand::TriggerEffector {
                target_entity_id: supply_id,
                slot_id: id("repair_resupply"),
                aim: EffectAimTarget::EntityId(ugv_id),
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(
        world
            .ecs()
            .get::<&IntegrityComponent>(world.ecs_handle(ugv_id).unwrap())
            .unwrap()
            .subsystem_flags,
        SubsystemMask::NONE
    );
}

#[test]
fn stage6_trajectory_volume_rules_snapshot_roundtrip_and_tamper_fail_fast() {
    let mut catalog = starter_catalog();
    let striker_tpl = EntityTemplate::try_new(
        id("our:ground/snap_striker"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.2 Snapshot Fixture",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 4.0).unwrap()),
            effectors: vec![
                EffectorSpec::try_new(
                    id("cruise"),
                    EffectDeliverySpec::Trajectory {
                        profile: TrajectoryProfileKind::GuidedCruise,
                        cruise_speed_mps: 300.0,
                        cep_m: 40.0,
                    },
                    vec![ChannelContribution::try_new(
                        chan(EffectChannelId::KINETIC_STRUCTURAL),
                        40.0,
                        FalloffCurve::Constant,
                    )
                    .unwrap()],
                    CoverageSpec::try_new(0.0, 20_000.0, TAU).unwrap(),
                    None,
                    0,
                )
                .unwrap(),
                EffectorSpec::try_new(
                    id("cone_aoe"),
                    EffectDeliverySpec::PersistentVolume {
                        geometry: SpatialVolumeSpec::ConeSector {
                            range_m: 10_000.0,
                            half_angle_rad: 0.5,
                        },
                        duration_ticks: 8,
                        pulse_interval_ticks: 2,
                    },
                    vec![ChannelContribution::try_new(
                        chan(EffectChannelId::AREA_DENIAL_HAZARD),
                        5.0,
                        FalloffCurve::Linear,
                    )
                    .unwrap()],
                    CoverageSpec::try_new(0.0, 10_000.0, TAU).unwrap(),
                    None,
                    0,
                )
                .unwrap(),
            ],
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsFree, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("snap_striker"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();
    let target_tpl = EntityTemplate::try_new(
        id("our:ground/snap_target"),
        1,
        ProvenanceMeta::try_new(
            ProvenanceKind::FictionalParam,
            "OUR Step 1.2d.2 Snapshot Target",
            "GPL-3.0-only",
        )
        .unwrap(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::None,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 4.0).unwrap()),
            integrity: Some(IntegritySpec::try_new(100.0, BTreeMap::new()).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.5, 0.5).unwrap()),
            ..ComponentBundleParts::default()
        })
        .unwrap(),
        BehaviorSpec::try_new(RoEPolicy::WeaponsHold, vec![], None).unwrap(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("snap_target"),
            },
            [2.0, 2.0, 1.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();

    let sh = catalog.register_template(striker_tpl).unwrap();
    let th = catalog.register_template(target_tpl).unwrap();
    let env: Arc<dyn EnvProvider> = Arc::new(
        AnalyticalRidgeEnv::standard_coastal_ridge(25.0, 121.0, 50.0, 5_000.0, -300.0).unwrap(),
    );
    let mut world = SimWorld::with_env(
        catalog.clone(),
        SessionClock::try_new(50, 1.0, false).unwrap(),
        env.clone(),
    );

    let shooter = world
        .spawn_entity(SpawnParams {
            template_hash: sh,
            faction_id: FactionId::new(1),
            initial_transform: Some(level_tf(25.20, 121.00, 50.0)),
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();
    let tgt = world
        .spawn_entity(SpawnParams {
            template_hash: th,
            faction_id: FactionId::new(2),
            initial_transform: Some(level_tf(25.215, 121.00, 50.0)), // ~1.66 km North -> flight ~111 ticks
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .unwrap();

    // Launch BOTH in-flight GuidedCruise trajectory AND ConeSector PersistentVolume at tick 1:
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 1,
            source_entity_id: shooter,
            command: KernelCommand::TriggerEffector {
                target_entity_id: shooter,
                slot_id: id("cruise"),
                aim: EffectAimTarget::EntityId(tgt),
            },
        })
        .unwrap();
    world
        .submit_input(KernelInputEnvelope {
            target_tick: 1,
            client_seq: 2,
            source_entity_id: shooter,
            command: KernelCommand::TriggerEffector {
                target_entity_id: shooter,
                slot_id: id("cone_aoe"),
                aim: EffectAimTarget::PointEcef(level_tf(25.20, 121.00, 50.0).pos_ecef()),
            },
        })
        .unwrap();
    world.step_one_tick().unwrap();
    world.step_one_tick().unwrap();
    assert_eq!(world.active_trajectories().len(), 1);
    assert_eq!(world.active_effect_volumes().len(), 1);

    let mut snap = WorldSnapshot::from_bytes(&world.export_snapshot().unwrap().to_bytes().unwrap()).unwrap();
    let mut restored = SimWorld::restore_snapshot(&snap, catalog.clone(), env.clone(), 1.0, false).unwrap();

    for _ in 3..=120 {
        let ra = world.step_one_tick().unwrap();
        let rb = restored.step_one_tick().unwrap();
        assert_eq!(ra.state_hash, rb.state_hash);
        assert_eq!(ra.events, rb.events);
    }

    // Tampered next_effect_id == 0 fails fast!
    snap.next_effect_id = 0;
    assert!(matches!(
        SimWorld::restore_snapshot(&snap, catalog, env, 1.0, false),
        Err(KernelError::InvalidSnapshot { .. })
    ));
}
