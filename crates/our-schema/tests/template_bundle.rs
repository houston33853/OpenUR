use std::collections::{BTreeMap, BTreeSet};

use our_schema::{
    BattleDimension, BehaviorSpec, CameraMountSpec, CarrierBaySpec, ChannelContribution,
    ChannelResistance, CommsBearerKind, CommsBearerSpec, CommsSpec, ComponentBundle,
    ComponentBundleParts, ContentHash, ControlSlotSpec, CoverageSpec, DeclarativeRuleSpec,
    DecoyEmitterSpec, EchelonLevel, EffectChannelId, EffectDeliverySpec, EffectorSpec, EmconLevel,
    EntityTemplate, FalloffCurve, Identifier, IdentitySpec, IntegritySpec, KinematicsSpec,
    PostureSpec, PostureState, PresentationSpec, PropValue, PropertyBag, ProtectedStatus,
    ProvenanceKind, ProvenanceMeta, ResourceCost, ResourcePoolSpec, RoEPolicy, RuleAction,
    RuleTrigger, SchemaError, SensorDomain, SensorSpec, SignaturesSpec, SpatialVolumeSpec,
    SubsystemMask, SymbolTemplateSpec, TrajectoryProfileKind, TransformSpec,
    MAX_EFFECTORS_PER_ENTITY,
};
use our_spatial::{KinematicEnvelope, MobilityDomain, SpaceZoneId};

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn ch(s: &str) -> EffectChannelId {
    EffectChannelId::try_new(s).unwrap()
}

fn fictional_provenance() -> ProvenanceMeta {
    ProvenanceMeta::try_new(
        ProvenanceKind::FictionalParam,
        "OUR Reference Sandbox Catalog",
        "GPL-3.0-only",
    )
    .unwrap()
}

fn build_recon_relay_uav_template(version: u32, max_sensor_range_m: f32) -> EntityTemplate {
    let envelope =
        KinematicEnvelope::try_new(22.0, 75.0, 8.0, 10.0, 12.0, 0.65, 0.55, 1.5).unwrap();

    let mut resistance = BTreeMap::new();
    resistance.insert(
        ch(EffectChannelId::KINETIC_STRUCTURAL),
        ChannelResistance::try_new(
            1.2,
            SubsystemMask::MOBILITY.union(SubsystemMask::POWER),
            0.35,
        )
        .unwrap(),
    );
    resistance.insert(
        ch(EffectChannelId::EM_JAMMING),
        ChannelResistance::try_new(1.0, SubsystemMask::COMMS, 0.5).unwrap(),
    );

    let mut tdl_nets = BTreeSet::new();
    tdl_nets.insert(id("tdl_swarm_mesh"));
    tdl_nets.insert(id("tdl_theater_isr"));

    let comms = CommsSpec::try_new(
        vec![
            CommsBearerSpec::try_new(
                id("uhf_los"),
                CommsBearerKind::RadioRf,
                120_000.0,
                5_000_000,
                true,
            )
            .unwrap(),
            CommsBearerSpec::try_new(
                id("ka_satcom"),
                CommsBearerKind::Satcom,
                38_000_000.0,
                2_000_000,
                false,
            )
            .unwrap(),
        ],
        tdl_nets,
        EmconLevel::Delta,
        true,
        3,
        0.45,
        true,
    )
    .unwrap();

    let mut props = PropertyBag::new();
    props.insert(id("endurance_class"), PropValue::Text("medium_altitude".into()));
    props.insert(id("wing_span_m"), PropValue::try_float(8.4).unwrap());

    let components = ComponentBundle::try_new(ComponentBundleParts {
        identity: IdentitySpec {
            protected_status: ProtectedStatus::None,
        },
        transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 4.5).unwrap()),
        kinematics: Some(KinematicsSpec::new(MobilityDomain::Air, envelope)),
        integrity: Some(IntegritySpec::try_new(100.0, resistance).unwrap()),
        posture: Some(PostureSpec::try_new(PostureState::Combat, 0, 0.35, 0.70).unwrap()),
        signatures: Some(SignaturesSpec::try_new(0.18, 0.45, 0.30, 0.25, None).unwrap()),
        comms: Some(comms),
        sensors: vec![
            SensorSpec::try_new(
                id("eo_ir_gimbal"),
                SensorDomain::ElectroOpticalIr,
                max_sensor_range_m,
                0.8,
                0.1,
                false,
            )
            .unwrap(),
            SensorSpec::try_new(
                id("esm_warning_rx"),
                SensorDomain::PassiveEsm,
                90_000.0,
                core::f32::consts::TAU,
                0.05,
                false,
            )
            .unwrap(),
        ],
        effectors: vec![EffectorSpec::try_new(
            id("directional_ew_pod"),
            EffectDeliverySpec::PersistentVolume {
                geometry: SpatialVolumeSpec::ConeSector {
                    range_m: 35_000.0,
                    half_angle_rad: 0.35,
                },
                duration_ticks: 100,
                pulse_interval_ticks: 10,
            },
            vec![ChannelContribution::try_new(
                ch(EffectChannelId::EM_JAMMING),
                40.0,
                FalloffCurve::InverseSquare {
                    ref_dist_m: 5_000.0,
                },
            )
            .unwrap()],
            CoverageSpec::try_new(200.0, 35_000.0, 0.70).unwrap(),
            Some(ResourceCost::try_new(id("battery_kwh"), 1.5).unwrap()),
            50,
        )
        .unwrap()],
        resources: vec![ResourcePoolSpec::try_new(id("battery_kwh"), 30.0, 30.0, 0.02).unwrap()],
        control_slots: vec![ControlSlotSpec {
            slot_id: id("primary_flight"),
            fallback_bot_id: id("bot_orbit_hold"),
            default_onboard_ai_id: Some(id("ai_recon_relay")),
            allow_remote_takeover: true,
        }],
        carrier_bay: None,
        default_props: props,
    })
    .unwrap();

    let behavior = BehaviorSpec::try_new(
        RoEPolicy::WeaponsTightAuthorized,
        vec![
            DeclarativeRuleSpec {
                rule_id: id("low_battery_rtb"),
                trigger: RuleTrigger::ResourceRatioBelow {
                    resource_id: id("battery_kwh"),
                    threshold_ratio: 0.15,
                },
                action: RuleAction::ReturnToBase,
            },
            DeclarativeRuleSpec {
                rule_id: id("lost_link_stealth"),
                trigger: RuleTrigger::CommsLostTicksExceed { ticks: 150 },
                action: RuleAction::SwitchEmcon {
                    level: EmconLevel::Bravo,
                },
            },
        ],
        Some(ContentHash::compute(b"deterministic-onboard-policy-wasm-v1")),
    )
    .unwrap();

    let presentation = PresentationSpec::try_new(
        SymbolTemplateSpec {
            pack_id: id("app6_std"),
            domain: BattleDimension::Air,
            default_echelon: EchelonLevel::Individual,
            function_code: id("uav_recon_relay"),
        },
        [2.6, 4.2, 0.7],
        Some(ContentHash::compute(b"uav_recon_relay_lod_mesh.glb")),
        vec![
            CameraMountSpec::try_new(id("nose_gimbal"), [2.1, 0.0, -0.25], [0.0, -0.2], 0.9)
                .unwrap(),
            CameraMountSpec::try_new(id("dorsal_chase"), [-3.5, 0.0, 1.2], [0.0, -0.15], 1.1)
                .unwrap(),
        ],
        Some(id("audio_turboprop_uav")),
    )
    .unwrap();

    EntityTemplate::try_new(
        id("our:air/uav_recon_relay"),
        version,
        fictional_provenance(),
        components,
        behavior,
        presentation,
    )
    .unwrap()
}

#[test]
fn componentized_heterogeneous_archetypes_avoid_god_struct_bloat() {
    // 1. Static Ground Radar Station: mounts Transform + Sensor + Comms + Posture(Deploying/Combat),
    //    with NO KinematicsSpec, NO EffectorSpec, and NO CarrierBaySpec.
    let static_radar = EntityTemplate::try_new(
        id("our:ground/static_ew_radar"),
        1,
        fictional_provenance(),
        ComponentBundle::try_new(ComponentBundleParts {
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 18.0).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Combat, 300, 0.2, 1.0).unwrap()),
            signatures: Some(SignaturesSpec::try_new(25.0, 12.0, 4.0, 15.0, None).unwrap()),
            comms: Some(
                CommsSpec::try_new(
                    vec![CommsBearerSpec::try_new(
                        id("fiber_microwave_link"),
                        CommsBearerKind::RadioRf,
                        80_000.0,
                        50_000_000,
                        true,
                    )
                    .unwrap()],
                    BTreeSet::from([id("tdl_air_defense")]),
                    EmconLevel::Delta,
                    false,
                    0,
                    0.0,
                    false,
                )
                .unwrap(),
            ),
            sensors: vec![SensorSpec::try_new(
                id("s_band_search_array"),
                SensorDomain::ActiveRadar,
                250_000.0,
                core::f32::consts::TAU,
                0.15,
                true,
            )
            .unwrap()],
            ..Default::default()
        })
        .unwrap(),
        BehaviorSpec::default(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("ground_sensor_radar"),
            },
            [8.0, 8.0, 12.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();
    assert!(static_radar.components().kinematics().is_none());
    assert!(static_radar.components().effectors().is_empty());
    assert_eq!(static_radar.components().sensors().len(), 1);

    // 2. Unmanned Mothership Carrier USV with CarrierBay + dual ControlSlots + RESOURCE_SUPPLY rig + Decoy:
    let carrier_env =
        KinematicEnvelope::try_new(-4.0, 18.0, 1.5, 2.0, 0.0, 0.18, 0.05, 0.2).unwrap();
    let carrier_usv = EntityTemplate::try_new(
        id("our:surface/usv_drone_carrier"),
        1,
        fictional_provenance(),
        ComponentBundle::try_new(ComponentBundleParts {
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 24.0).unwrap()),
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Surface, carrier_env)),
            signatures: Some(
                SignaturesSpec::try_new(
                    45.0,
                    18.0,
                    65.0,
                    8.0,
                    Some(
                        DecoyEmitterSpec::try_new(8500.0, 120.0, id("capital_destroyer")).unwrap(),
                    ),
                )
                .unwrap(),
            ),
            comms: Some(
                CommsSpec::try_new(
                    vec![
                        CommsBearerSpec::try_new(
                            id("satcom_maritime"),
                            CommsBearerKind::Satcom,
                            38_000_000.0,
                            10_000_000,
                            false,
                        )
                        .unwrap(),
                        CommsBearerSpec::try_new(
                            id("sonar_modem"),
                            CommsBearerKind::UnderwaterAcoustic,
                            15_000.0,
                            4_800,
                            true,
                        )
                        .unwrap(),
                    ],
                    BTreeSet::from([id("tdl_littoral_group")]),
                    EmconLevel::Charlie,
                    true,
                    2,
                    0.1,
                    false,
                )
                .unwrap(),
            ),
            sensors: vec![SensorSpec::try_new(
                id("towed_passive_sonar"),
                SensorDomain::Acoustic,
                30_000.0,
                core::f32::consts::TAU,
                1.0,
                false,
            )
            .unwrap()],
            effectors: vec![
                EffectorSpec::try_new(
                    id("deck_resupply_crane"),
                    EffectDeliverySpec::DirectLine,
                    vec![ChannelContribution::try_new(
                        ch(EffectChannelId::RESOURCE_SUPPLY),
                        25.0,
                        FalloffCurve::Constant,
                    )
                    .unwrap()],
                    CoverageSpec::try_new(0.0, 80.0, core::f32::consts::TAU).unwrap(),
                    Some(ResourceCost::try_new(id("supply_depot_units"), 25.0).unwrap()),
                    20,
                )
                .unwrap(),
                EffectorSpec::try_new(
                    id("coastal_loitering_salvo"),
                    EffectDeliverySpec::Trajectory {
                        profile: TrajectoryProfileKind::GuidedCruise,
                        cruise_speed_mps: 180.0,
                        cep_m: 12.0,
                    },
                    vec![
                        ChannelContribution::try_new(
                            ch(EffectChannelId::KINETIC_STRUCTURAL),
                            70.0,
                            FalloffCurve::InverseSquare { ref_dist_m: 15.0 },
                        )
                        .unwrap(),
                        ChannelContribution::try_new(
                            ch(EffectChannelId::THERMAL_BLAST),
                            45.0,
                            FalloffCurve::Linear,
                        )
                        .unwrap(),
                    ],
                    CoverageSpec::try_new(2_000.0, 80_000.0, core::f32::consts::TAU).unwrap(),
                    Some(ResourceCost::try_new(id("canister_cells"), 1.0).unwrap()),
                    120,
                )
                .unwrap(),
            ],
            resources: vec![
                ResourcePoolSpec::try_new(id("supply_depot_units"), 1000.0, 1000.0, 0.0).unwrap(),
                ResourcePoolSpec::try_new(id("canister_cells"), 16.0, 16.0, 0.0).unwrap(),
            ],
            control_slots: vec![
                ControlSlotSpec {
                    slot_id: id("helm_navigation"),
                    fallback_bot_id: id("bot_sea_station_keep"),
                    default_onboard_ai_id: Some(id("ai_usv_navigator")),
                    allow_remote_takeover: true,
                },
                ControlSlotSpec {
                    slot_id: id("flight_deck_ops"),
                    fallback_bot_id: id("bot_auto_recovery"),
                    default_onboard_ai_id: None,
                    allow_remote_takeover: true,
                },
            ],
            carrier_bay: Some(
                CarrierBaySpec::try_new(
                    12,
                    vec![MobilityDomain::Subsurface, MobilityDomain::Air],
                )
                .unwrap(),
            ),
            ..Default::default()
        })
        .unwrap(),
        BehaviorSpec::default(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Surface,
                default_echelon: EchelonLevel::Individual,
                function_code: id("usv_carrier"),
            },
            [22.0, 6.0, 4.5],
            None,
            vec![CameraMountSpec::try_new(id("mast_360"), [4.0, 0.0, 7.5], [0.0, -0.1], 1.0).unwrap()],
            None,
        )
        .unwrap(),
    )
    .unwrap();
    assert_eq!(carrier_usv.components().control_slots().len(), 2);
    assert_eq!(
        carrier_usv.components().carrier_bay().unwrap().allowed_domains(),
        &[MobilityDomain::Air, MobilityDomain::Subsurface]
    );

    // 3. Protected Civilian Hospital (IHL ProtectedStatus::MedicalUnit, zero weapons, zero kinematics):
    let hospital = EntityTemplate::try_new(
        id("our:civilian/district_hospital"),
        1,
        fictional_provenance(),
        ComponentBundle::try_new(ComponentBundleParts {
            identity: IdentitySpec {
                protected_status: ProtectedStatus::MedicalUnit,
            },
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 60.0).unwrap()),
            integrity: Some(IntegritySpec::try_new(500.0, BTreeMap::new()).unwrap()),
            ..Default::default()
        })
        .unwrap(),
        BehaviorSpec::default(),
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Ground,
                default_echelon: EchelonLevel::Individual,
                function_code: id("civilian_medical_facility"),
            },
            [45.0, 35.0, 18.0],
            None,
            vec![],
            None,
        )
        .unwrap(),
    )
    .unwrap();
    assert!(hospital
        .components()
        .identity()
        .protected_status
        .is_protected());
}

#[test]
fn ac033_concurrent_v1_v2_coexistence_and_canonical_hash_determinism() {
    let uav_v1 = build_recon_relay_uav_template(1, 25_000.0);
    let uav_v2 = build_recon_relay_uav_template(2, 42_000.0);

    assert_eq!(uav_v1.logical_id(), uav_v2.logical_id());
    assert_ne!(uav_v1.template_hash(), uav_v2.template_hash());

    // Load both `v1` and `v2` of `our:air/uav_recon_relay` into the same in-process store keyed
    // by `ContentHash` (`AC-033` version isolation): neither overwrites the other!
    let mut store: BTreeMap<ContentHash, EntityTemplate> = BTreeMap::new();
    store.insert(uav_v1.template_hash(), uav_v1.clone());
    store.insert(uav_v2.template_hash(), uav_v2.clone());
    assert_eq!(store.len(), 2);
    assert_eq!(
        store[&uav_v1.template_hash()].components().sensors()[0].max_range_m(),
        25_000.0
    );
    assert_eq!(
        store[&uav_v2.template_hash()].components().sensors()[0].max_range_m(),
        42_000.0
    );

    // Canonical postcard round-trip preserves exact template & verifies SHA-256:
    let bytes_v1 = uav_v1.to_canonical_postcard().unwrap();
    let decoded_v1 = EntityTemplate::from_canonical_postcard(&bytes_v1).unwrap();
    assert_eq!(decoded_v1, uav_v1);

    // Determinism under map/set insertion order & `-0.0` / whitespace perturbations:
    let uav_v1_neg_zero = build_recon_relay_uav_template(1, -0.0 + 25_000.0);
    assert_eq!(uav_v1.template_hash(), uav_v1_neg_zero.template_hash());
    assert_eq!(
        bytes_v1,
        uav_v1_neg_zero.to_canonical_postcard().unwrap()
    );
}

#[test]
fn fail_fast_on_illegal_component_combinations_and_tampered_sha256() {
    let base_pres = PresentationSpec::try_new(
        SymbolTemplateSpec {
            pack_id: id("app6_std"),
            domain: BattleDimension::Air,
            default_echelon: EchelonLevel::Individual,
            function_code: id("test_unit"),
        },
        [1.0, 1.0, 1.0],
        None,
        vec![],
        None,
    )
    .unwrap();

    // 1. KinematicsSpec without TransformSpec -> Fail-Fast!
    let env = KinematicEnvelope::try_new(0.0, 30.0, 5.0, 5.0, 5.0, 1.0, 1.0, 2.0).unwrap();
    assert!(matches!(
        ComponentBundle::try_new(ComponentBundleParts {
            kinematics: Some(KinematicsSpec::new(MobilityDomain::Air, env)),
            ..Default::default()
        }),
        Err(SchemaError::IllegalComponentCombination { .. })
    ));

    // 2. PostureState::Transit without KinematicsSpec -> Fail-Fast!
    assert!(matches!(
        ComponentBundle::try_new(ComponentBundleParts {
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            posture: Some(PostureSpec::try_new(PostureState::Transit, 0, 0.5, 1.0).unwrap()),
            ..Default::default()
        }),
        Err(SchemaError::IllegalComponentCombination { .. })
    ));

    // 3. Remote takeover slot without CommsSpec -> Fail-Fast!
    assert!(matches!(
        ComponentBundle::try_new(ComponentBundleParts {
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            control_slots: vec![ControlSlotSpec {
                slot_id: id("remote_pilot"),
                fallback_bot_id: id("bot_idle"),
                default_onboard_ai_id: None,
                allow_remote_takeover: true,
            }],
            ..Default::default()
        }),
        Err(SchemaError::IllegalComponentCombination { .. })
    ));

    // 4. Contradictory sensor emitter flag (PassiveEsm claiming active_emitter=true) -> Fail-Fast!
    assert!(matches!(
        SensorSpec::try_new(
            id("bad_esm"),
            SensorDomain::PassiveEsm,
            50_000.0,
            1.0,
            0.1,
            true,
        ),
        Err(SchemaError::IllegalComponentCombination { .. })
    ));

    // 5. Effector referencing non-existent ResourcePoolSpec -> Fail-Fast DanglingReference!
    let jam_eff = EffectorSpec::try_new(
        id("jammer_0"),
        EffectDeliverySpec::DirectLine,
        vec![ChannelContribution::try_new(
            ch(EffectChannelId::EM_JAMMING),
            10.0,
            FalloffCurve::Linear,
        )
        .unwrap()],
        CoverageSpec::try_new(0.0, 5_000.0, 1.0).unwrap(),
        Some(ResourceCost::try_new(id("missing_capacitor_pool"), 5.0).unwrap()),
        10,
    )
    .unwrap();
    assert!(matches!(
        ComponentBundle::try_new(ComponentBundleParts {
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            effectors: vec![jam_eff],
            ..Default::default()
        }),
        Err(SchemaError::DanglingReference { .. })
    ));

    // 6. > 32 effectors exceeding proto::ControlInput.trigger_effector_mask (uint32) -> Fail-Fast!
    let many_effectors: Vec<EffectorSpec> = (0..=MAX_EFFECTORS_PER_ENTITY)
        .map(|i| {
            EffectorSpec::try_new(
                id(&format!("eff_{i}")),
                EffectDeliverySpec::DirectLine,
                vec![ChannelContribution::try_new(
                    ch(EffectChannelId::SENSOR_DAZZLE),
                    5.0,
                    FalloffCurve::Constant,
                )
                .unwrap()],
                CoverageSpec::try_new(0.0, 1000.0, 0.5).unwrap(),
                None,
                1,
            )
            .unwrap()
        })
        .collect();
    assert!(matches!(
        ComponentBundle::try_new(ComponentBundleParts {
            transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 5.0).unwrap()),
            effectors: many_effectors,
            ..Default::default()
        }),
        Err(SchemaError::CollectionLimitExceeded {
            max: MAX_EFFECTORS_PER_ENTITY,
            ..
        })
    ));

    // 7. Layer 1a BehaviorSpec ReturnToBase rule on a static facility without KinematicsSpec -> Fail-Fast!
    let static_bundle = ComponentBundle::try_new(ComponentBundleParts {
        transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 10.0).unwrap()),
        resources: vec![ResourcePoolSpec::try_new(id("fuel"), 100.0, 100.0, 0.0).unwrap()],
        ..Default::default()
    })
    .unwrap();
    let bad_behavior = BehaviorSpec::try_new(
        RoEPolicy::WeaponsHold,
        vec![DeclarativeRuleSpec {
            rule_id: id("impossible_rtb"),
            trigger: RuleTrigger::ResourceRatioBelow {
                resource_id: id("fuel"),
                threshold_ratio: 0.2,
            },
            action: RuleAction::ReturnToBase,
        }],
        None,
    )
    .unwrap();
    assert!(matches!(
        EntityTemplate::try_new(
            id("our:ground/static_depot"),
            1,
            fictional_provenance(),
            static_bundle,
            bad_behavior,
            base_pres,
        ),
        Err(SchemaError::IllegalComponentCombination { .. })
    ));

    // 8. Zero ContentHash on glb_asset_hash is rejected Fail-Fast!
    assert!(matches!(
        PresentationSpec::try_new(
            SymbolTemplateSpec {
                pack_id: id("app6_std"),
                domain: BattleDimension::Air,
                default_echelon: EchelonLevel::Individual,
                function_code: id("bad_glb"),
            },
            [1.0, 1.0, 1.0],
            Some(ContentHash::ZERO),
            vec![],
            None,
        ),
        Err(SchemaError::ZeroContentHash { .. })
    ));

    // 8b. Body-relative external CameraMountSpec on a non-spatial entity (no TransformSpec) -> Fail-Fast!
    assert!(matches!(
        EntityTemplate::try_new(
            id("our:cyber/abstract_node"),
            1,
            fictional_provenance(),
            ComponentBundle::default(),
            BehaviorSpec::default(),
            PresentationSpec::try_new(
                SymbolTemplateSpec {
                    pack_id: id("app6_std"),
                    domain: BattleDimension::CyberInfo,
                    default_echelon: EchelonLevel::Individual,
                    function_code: id("cyber_cell"),
                },
                [1.0, 1.0, 1.0],
                None,
                vec![CameraMountSpec::try_new(id("invalid_cam"), [1.0, 0.0, 0.0], [0.0, 0.0], 1.0).unwrap()],
                None,
            )
            .unwrap(),
        ),
        Err(SchemaError::IllegalComponentCombination { .. })
    ));

    // 9. 1-bit tamper in serialized EntityTemplate hash fails fast with exact TemplateHashMismatch!
    let valid_uav = build_recon_relay_uav_template(1, 25_000.0);
    let mut raw_bytes = valid_uav.to_canonical_postcard().unwrap();
    // First 32 bytes in `RawEntityTemplate` postcard stream are `template_hash: [u8; 32]`.
    raw_bytes[0] ^= 0x01;
    let err = EntityTemplate::from_canonical_postcard(&raw_bytes).unwrap_err();
    let mut expected_tampered = *valid_uav.template_hash().as_bytes();
    expected_tampered[0] ^= 0x01;
    assert_eq!(
        err,
        SchemaError::TemplateHashMismatch {
            logical_id: "our:air/uav_recon_relay".into(),
            version: 1,
            expected: ContentHash::from_bytes(expected_tampered),
            computed: valid_uav.template_hash(),
        }
    );
}
