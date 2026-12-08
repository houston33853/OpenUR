//! Unit, property-based, and negative Fail-Fast tests for 56B `StateFrame` & Protobuf mappings.

use std::collections::BTreeSet;

use glam::Quat;
use proptest::prelude::*;

use our_schema::{EchelonLevel, EmconLevel, FactionId, Identifier, OrgId, PostureState};
use our_sim_kernel::{
    ActiveControlMode, EffectAimTarget, EventSourceKind, FactEvent, FactPayload, ImpactZone,
    InfoKind, KernelCommand, LinkState, ProjectedTrackObservation, SyncTier, TaskVerb,
};
use our_spatial::{EcefPos, SpaceZoneId, TransformEcef};

use our_session_net::state_frame::{
    ClusterMotionRecord, StateFrame, UnitMotionRecord, WireControlMode, WireEchelonLevel,
    WireInfoKind, WireLinkState, MAX_DATAGRAM_BYTES, MAX_RECORDS_PER_FRAME,
    STATE_FRAME_HEADER_BYTES, STATE_FRAME_MAGIC_BYTES, STATE_FRAME_RECORD_BYTES,
};
use our_session_net::wire::{
    decode_command_envelope, fact_event_from_pb, fact_event_to_pb, pb, ClientSessionRole,
    DecodedWireCommand,
};

#[test]
fn unit_and_cluster_state_frame_roundtrip_and_size_bounds() {
    let pos = EcefPos::try_new(-2_400_000.5, 4_500_000.25, 3_800_000.75).unwrap();
    let rec = UnitMotionRecord::try_new(
        1001,
        pos,
        [12.5, -3.25, 0.5],
        Quat::IDENTITY,
        1.0,
        WireLinkState::Connected,
        WireControlMode::HumanRemote,
        WireInfoKind::Actual,
        SpaceZoneId(3),
    )
    .unwrap();

    let frame = StateFrame::Unit {
        is_replay_frame: true,
        tick: 4200,
        frame_seq: 77,
        reserved_crc32: 0,
        records: vec![rec],
    };
    let bytes = frame.to_bytes().unwrap();
    assert_eq!(bytes.len(), STATE_FRAME_HEADER_BYTES + STATE_FRAME_RECORD_BYTES);
    assert_eq!(&bytes[0..4], &STATE_FRAME_MAGIC_BYTES);
    let decoded = StateFrame::from_bytes(&bytes).unwrap();
    assert_eq!(decoded, frame);

    let cluster = ClusterMotionRecord::try_new(
        OrgId::try_new(100).unwrap(),
        pos,
        [1.0, 2.0, 3.0],
        1250.5,
        24,
        0.8,
        WireEchelonLevel::Brigade,
        WireInfoKind::Actual,
    )
    .unwrap();
    let cframe = StateFrame::Cluster {
        is_replay_frame: false,
        tick: 4201,
        frame_seq: 78,
        reserved_crc32: 0,
        records: vec![cluster],
    };
    let cbytes = cframe.to_bytes().unwrap();
    assert_eq!(cbytes.len(), STATE_FRAME_HEADER_BYTES + STATE_FRAME_RECORD_BYTES);
    assert_eq!(StateFrame::from_bytes(&cbytes).unwrap(), cframe);

    // Max 20 records strictly stays under 1200-byte MTU ceiling.
    let max_frame = StateFrame::Unit {
        is_replay_frame: false,
        tick: 1,
        frame_seq: 1,
        reserved_crc32: 0,
        records: vec![rec; MAX_RECORDS_PER_FRAME],
    };
    let max_bytes = max_frame.to_bytes().unwrap();
    assert_eq!(max_bytes.len(), 1144);
    assert!(max_bytes.len() < MAX_DATAGRAM_BYTES);
}

#[test]
fn state_frame_fail_fast_rejects_corrupt_and_overflow_packets() {
    let pos = EcefPos::try_new(6_378_137.0, 0.0, 0.0).unwrap();
    let rec = UnitMotionRecord::try_new(
        42,
        pos,
        [0.0, 0.0, 0.0],
        Quat::IDENTITY,
        0.5,
        WireLinkState::Degraded,
        WireControlMode::OnboardAI,
        WireInfoKind::Actual,
        SpaceZoneId::GLOBAL,
    )
    .unwrap();

    // Exceeding 20 records fails fast.
    let too_many = StateFrame::Unit {
        is_replay_frame: false,
        tick: 1,
        frame_seq: 1,
        reserved_crc32: 0,
        records: vec![rec; MAX_RECORDS_PER_FRAME + 1],
    };
    assert!(too_many.to_bytes().is_err());

    // SpaceZoneId > 255 fails fast instead of truncating.
    assert!(UnitMotionRecord::try_new(
        42,
        pos,
        [0.0, 0.0, 0.0],
        Quat::IDENTITY,
        1.0,
        WireLinkState::Connected,
        WireControlMode::ScriptedBot,
        WireInfoKind::Actual,
        SpaceZoneId(256),
    )
    .is_err());

    let valid = StateFrame::Unit {
        is_replay_frame: false,
        tick: 9,
        frame_seq: 3,
        reserved_crc32: 0,
        records: vec![rec],
    }
    .to_bytes()
    .unwrap();

    // Corrupt magic
    let mut bad_magic = valid.clone();
    bad_magic[0] = b'X';
    assert!(StateFrame::from_bytes(&bad_magic).is_err());

    // Unknown header flag bits
    let mut bad_flags = valid.clone();
    bad_flags[4] = 0x04;
    assert!(StateFrame::from_bytes(&bad_flags).is_err());

    // Non-zero reserved bits 24..31 in packed_status
    let mut bad_reserved = valid.clone();
    bad_reserved[24 + 55] = 0x01;
    assert!(StateFrame::from_bytes(&bad_reserved).is_err());

    // Trailing bytes mismatch
    let mut trailing = valid.clone();
    trailing.push(0);
    assert!(StateFrame::from_bytes(&trailing).is_err());
}

#[test]
fn projected_track_never_leaks_truth_internal_state() {
    let obs = ProjectedTrackObservation {
        track_or_entity_id: 900_001,
        info_kind: InfoKind::Observed,
        first_observed_tick: 10,
        last_observed_tick: 25,
        confidence: 0.72,
        est_transform: TransformEcef::from_global_pos(
            EcefPos::try_new(1000.0, 2000.0, 6_378_000.0).unwrap(),
        ),
        est_vel_ecef: [10.0, -5.0, 0.0],
        pos_uncertainty: ImpactZone::new_canonical(
            EcefPos::try_new(1000.0, 2000.0, 6_378_000.0).unwrap(),
            120.0,
            60.0,
            0.3,
        ),
        apparent_rcs_m2: 1.5,
        apparent_em_emission: 0.8,
        spoofed_function_code: None,
        decoy_unmasked: false,
        detected_modalities: BTreeSet::new(),
    };
    let rec = UnitMotionRecord::from_projected_track(&obs).unwrap();
    assert_eq!(rec.track_or_entity_id, 900_001);
    assert_eq!(rec.info_kind, WireInfoKind::Observed);
    assert_eq!(rec.health_u8, 0);
    assert_eq!(rec.link_state, WireLinkState::Unspecified);
    assert_eq!(rec.control_mode, WireControlMode::Unspecified);
}

#[test]
fn command_envelope_and_fact_event_wire_roundtrip() {
    let mut tdl = BTreeSet::new();
    tdl.insert(Identifier::try_new("tdl_alpha").unwrap());

    let cases: Vec<(pb::command_envelope::Payload, KernelCommand)> = vec![
        (
            pb::command_envelope::Payload::LeaseHeartbeat(pb::LeaseHeartbeatReq {
                entity_id: 10,
                slot_id: "main".to_owned(),
                lease_token: 42,
            }),
            KernelCommand::LeaseHeartbeat {
                target_entity_id: 10,
                slot_id: Identifier::try_new("main").unwrap(),
                lease_token: 42,
            },
        ),
        (
            pb::command_envelope::Payload::SetEmcon(pb::SetEmconLevelCmd {
                entity_id: 10,
                emcon_level: pb::EmconLevel::Charlie as i32,
            }),
            KernelCommand::SetEmconLevel {
                target_entity_id: 10,
                emcon_level: EmconLevel::Charlie,
            },
        ),
        (
            pb::command_envelope::Payload::SetLocalMode(pb::SetLocalControlModeCmd {
                entity_id: 10,
                slot_id: "main".to_owned(),
                use_onboard_ai: true,
            }),
            KernelCommand::SetLocalControlMode {
                target_entity_id: 10,
                slot_id: Identifier::try_new("main").unwrap(),
                use_onboard_ai: true,
            },
        ),
        (
            pb::command_envelope::Payload::SetTdlMemberships(pb::SetTdlMembershipsCmd {
                entity_id: 10,
                tdl_nets: vec!["tdl_alpha".to_owned()],
            }),
            KernelCommand::SetTdlMemberships {
                target_entity_id: 10,
                tdl_nets: tdl,
            },
        ),
        (
            pb::command_envelope::Payload::SetPosture(pb::SetPostureCmd {
                entity_id: 10,
                posture: pb::PostureState::PostureStealth as i32,
            }),
            KernelCommand::SetPosture {
                target_entity_id: 10,
                posture: PostureState::Stealth,
            },
        ),
        (
            pb::command_envelope::Payload::TriggerEffector(pb::TriggerEffectorCmd {
                entity_id: 10,
                slot_id: "ew_pod_1".to_owned(),
                aim: Some(pb::trigger_effector_cmd::Aim::TrackId(777)),
            }),
            KernelCommand::TriggerEffector {
                target_entity_id: 10,
                slot_id: Identifier::try_new("ew_pod_1").unwrap(),
                aim: EffectAimTarget::TrackId(777),
            },
        ),
    ];

    for (idx, (payload, expected_cmd)) in cases.into_iter().enumerate() {
        let env = pb::CommandEnvelope {
            client_seq: idx as u64 + 1,
            target_tick: 100,
            payload: Some(payload),
        };
        let decoded = decode_command_envelope(&env, 7, ClientSessionRole::HumanRemote).unwrap();
        assert_eq!(decoded, DecodedWireCommand::Kernel(vec![expected_cmd]));
    }

    let ob_acquire = pb::CommandEnvelope {
        client_seq: 99,
        target_tick: 100,
        payload: Some(pb::command_envelope::Payload::AcquireLease(
            pb::AcquireLeaseReq {
                entity_id: 10,
                slot_id: "main".to_owned(),
            },
        )),
    };
    assert_eq!(
        decode_command_envelope(&ob_acquire, 7, ClientSessionRole::OnboardAi).unwrap(),
        DecodedWireCommand::Kernel(vec![KernelCommand::AcquireOnboardAiLease {
            target_entity_id: 10,
            slot_id: Identifier::try_new("main").unwrap(),
            holder_session_id: 7,
        }])
    );

    let fact = FactEvent {
        tick: 55,
        seq_in_tick: 2,
        min_tier: SyncTier::Operational,
        source_kind: EventSourceKind::Player,
        payload: FactPayload::MissionOrderAssigned {
            entity_id: 10,
            order_id: 3,
            verb: TaskVerb::PatrolCap,
            target_posture: PostureState::Combat,
        },
    };
    let pb_fact = fact_event_to_pb(&fact).unwrap();
    let rt_fact = fact_event_from_pb(&pb_fact).unwrap();
    assert_eq!(rt_fact, fact);

    // Ensure EchelonLevel enum alignment
    assert_eq!(
        crate::wire_echelon_check(EchelonLevel::Theater),
        pb::EchelonLevel::EchelonTheater
    );
    let _ = FactionId::new(1);
    let _ = ActiveControlMode::HumanRemote;
    let _ = LinkState::Connected;
}

fn wire_echelon_check(e: EchelonLevel) -> pb::EchelonLevel {
    our_session_net::wire::echelon_to_pb(e)
}

proptest! {
    #[test]
    fn proptest_unit_state_frame_roundtrip(
        id in 1u64..1_000_000_000u64,
        x in -4.0e7f64..4.0e7f64,
        y in -4.0e7f64..4.0e7f64,
        z in -4.0e7f64..4.0e7f64,
        vx in -2000.0f32..2000.0f32,
        vy in -2000.0f32..2000.0f32,
        vz in -2000.0f32..2000.0f32,
        qx in -1.0f32..1.0f32,
        qy in -1.0f32..1.0f32,
        qz in -1.0f32..1.0f32,
        qw in 0.2f32..1.0f32,
        health in 0.0f32..1.0f32,
        zone in 0u32..=255u32,
        tick in 0u64..1_000_000u64,
        seq in 0u32..1_000_000u32,
        replay in any::<bool>(),
    ) {
        let pos = EcefPos::try_new(x, y, z).unwrap();
        let quat = Quat::from_xyzw(qx, qy, qz, qw);
        let rec = UnitMotionRecord::try_new(
            id,
            pos,
            [vx, vy, vz],
            quat,
            health,
            WireLinkState::Connected,
            WireControlMode::OnboardAI,
            WireInfoKind::Actual,
            SpaceZoneId(zone),
        ).unwrap();
        let frame = StateFrame::Unit {
            is_replay_frame: replay,
            tick,
            frame_seq: seq,
            reserved_crc32: 0,
            records: vec![rec],
        };
        let bytes = frame.to_bytes().unwrap();
        prop_assert_eq!(bytes.len(), 24 + 56);
        let decoded = StateFrame::from_bytes(&bytes).unwrap();
        prop_assert_eq!(decoded, frame);
    }
}
