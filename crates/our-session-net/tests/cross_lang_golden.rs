//! Cross-language Rust / C++20 / Python golden-byte verification test (`proto/README.md §3`,
//! `ROADMAP.md §1.3a` Exit Criteria).
//!
//! Writes deterministic golden `StateFrame` (`Unit` + `Cluster`) and Protobuf (`ClientEnvelope` +
//! `ServerEnvelope`) payloads from Rust, compiles and executes `proto/tests/golden_verify.cpp`
//! (C++20 + `libprotobuf`) and `proto/tests/golden_verify.py` (Python `struct.unpack` + `protobuf`),
//! and verifies every round-tripped byte output back in Rust with zero error.

use std::fs;
use std::path::PathBuf;
use std::process::Command;

use glam::Quat;
use prost::Message;

use our_schema::OrgId;
use our_spatial::{EcefPos, SpaceZoneId};

use our_session_net::state_frame::{
    ClusterMotionRecord, StateFrame, UnitMotionRecord, WireControlMode, WireEchelonLevel,
    WireInfoKind, WireLinkState,
};
use our_session_net::wire::pb;

#[test]
fn rust_cpp20_python_golden_bytes_zero_divergence() {
    let manifest_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo_root = manifest_dir.parent().unwrap().parent().unwrap();
    let proto_dir = repo_root.join("proto");
    let cpp_src = proto_dir.join("tests/golden_verify.cpp");
    let py_src = proto_dir.join("tests/golden_verify.py");

    let work_dir = repo_root.join(format!("target/tmp/golden_1_3a_{}", std::process::id()));
    let gen_dir = work_dir.join("generated");
    let _ = fs::remove_dir_all(&work_dir);
    fs::create_dir_all(&gen_dir).unwrap();

    // 1. Produce golden Unit StateFrame (2 records)
    let pos0 = EcefPos::try_new(-2_400_000.5, 4_500_000.25, 3_800_000.75).unwrap();
    let rec0 = UnitMotionRecord::try_new(
        1001,
        pos0,
        [12.5, -3.25, 0.5],
        Quat::IDENTITY,
        1.0,
        WireLinkState::Connected,
        WireControlMode::HumanRemote,
        WireInfoKind::Actual,
        SpaceZoneId(3),
    )
    .unwrap();

    let pos1 = EcefPos::try_new(-2_405_000.0, 4_502_000.0, 3_801_000.0).unwrap();
    let rec1 = UnitMotionRecord::try_new(
        900_001,
        pos1,
        [-4.0, 8.0, 0.0],
        Quat::IDENTITY,
        0.0,
        WireLinkState::Unspecified,
        WireControlMode::Unspecified,
        WireInfoKind::Observed,
        SpaceZoneId::GLOBAL,
    )
    .unwrap();

    let unit_frame = StateFrame::Unit {
        is_replay_frame: true,
        tick: 4200,
        frame_seq: 77,
        reserved_crc32: 0,
        records: vec![rec0, rec1],
    };
    let unit_bytes = unit_frame.to_bytes().unwrap();
    fs::write(work_dir.join("unit_frame.bin"), &unit_bytes).unwrap();

    // 2. Produce golden Cluster StateFrame (1 record)
    let cpos = EcefPos::try_new(-2_400_100.0, 4_500_200.0, 3_800_300.0).unwrap();
    let crec = ClusterMotionRecord::try_new(
        OrgId::try_new(100).unwrap(),
        cpos,
        [10.0, -5.0, 1.0],
        1250.5,
        24,
        0.8,
        WireEchelonLevel::Brigade,
        WireInfoKind::Actual,
    )
    .unwrap();
    let cluster_frame = StateFrame::Cluster {
        is_replay_frame: false,
        tick: 4201,
        frame_seq: 78,
        reserved_crc32: 0,
        records: vec![crec],
    };
    let cluster_bytes = cluster_frame.to_bytes().unwrap();
    fs::write(work_dir.join("cluster_frame.bin"), &cluster_bytes).unwrap();

    // 3. Produce golden Protobuf ClientEnvelope & ServerEnvelope
    let client_env = pb::ClientEnvelope {
        payload: Some(pb::client_envelope::Payload::Command(pb::CommandEnvelope {
            client_seq: 99,
            target_tick: 4205,
            payload: Some(pb::command_envelope::Payload::TriggerEffector(
                pb::TriggerEffectorCmd {
                    entity_id: 1001,
                    slot_id: "ew_pod_1".to_owned(),
                    aim: Some(pb::trigger_effector_cmd::Aim::TrackId(777)),
                },
            )),
        })),
    };
    let client_pb = client_env.encode_to_vec();
    fs::write(work_dir.join("client_envelope.pb"), &client_pb).unwrap();

    let server_env = pb::ServerEnvelope {
        payload: Some(pb::server_envelope::Payload::Welcome(pb::ServerWelcome {
            accepted: true,
            reject_reason: String::new(),
            assigned_session_id: 7,
            faction_id: 2,
            permission_mask: 0xFF,
            scenario_hash: vec![0xAB; 32],
            fixed_dt_ms: 50,
            current_tick: 4200,
            actual_speed: 1.0,
            is_paused: false,
            initial_camera: Some(pb::InitialCameraHint {
                lat_deg: 24.02,
                lon_deg: 121.02,
                alt_m: 0.0,
                half_extent_m: 45_000.0,
            }),
            template_catalog: vec![pb::TemplatePresentationMeta {
                template_hash: vec![0xCD; 32],
                logical_id: "our:air/recon_uav".to_owned(),
                version: 1,
                provenance: pb::ProvenanceKind::ProvenanceFictionalParam as i32,
                symbol: Some(pb::SymbolTemplateMeta {
                    pack_id: "app6_std".to_owned(),
                    domain: pb::BattleDimension::DomainAir as i32,
                    default_echelon: pb::EchelonLevel::EchelonIndividual as i32,
                    function_code: "uav_recon".to_owned(),
                }),
                proxy_box_half_extents_m: Some(pb::Vec3F32 {
                    x: 2.4,
                    y: 3.8,
                    z: 0.6,
                }),
                glb_asset_hash: vec![0xEE; 32],
                camera_mounts: vec![pb::CameraMountMeta {
                    mount_id: "eo_nose".to_owned(),
                    offset_body_flu_m: Some(pb::Vec3F32 {
                        x: 1.5,
                        y: 0.0,
                        z: -0.25,
                    }),
                    default_yaw_rad: 0.0,
                    default_pitch_rad: -0.2,
                    fov_vertical_rad: 0.8,
                }],
                audio_profile_id: "audio_light_prop_uav".to_owned(),
            }],
        })),
    };
    let server_pb = server_env.encode_to_vec();
    fs::write(work_dir.join("server_envelope.pb"), &server_pb).unwrap();

    // 4. Generate C++ and Python Protobuf code via protoc
    let protoc_status = Command::new("protoc")
        .arg("-I")
        .arg(&proto_dir)
        .arg(format!("--cpp_out={}", gen_dir.display()))
        .arg(format!("--python_out={}", gen_dir.display()))
        .arg(proto_dir.join("our_protocol.proto"))
        .status()
        .expect("failed to execute protoc");
    assert!(protoc_status.success(), "protoc failed");

    // 5. Discover protobuf C++ compiler/linker flags via pkg-config and build C++20 verifier
    let pkg_cflags = Command::new("pkg-config")
        .args(["--cflags", "protobuf"])
        .output()
        .expect("pkg-config --cflags protobuf failed");
    assert!(pkg_cflags.status.success(), "pkg-config --cflags protobuf failed");
    let pkg_libs = Command::new("pkg-config")
        .args(["--libs", "protobuf"])
        .output()
        .expect("pkg-config --libs protobuf failed");
    assert!(pkg_libs.status.success(), "pkg-config --libs protobuf failed");

    let cpp_bin = work_dir.join("golden_verify_cpp");
    let mut clang = Command::new("clang++");
    clang
        .arg("-std=c++20")
        .arg("-O2")
        .arg("-Wall")
        .arg("-Wextra")
        .arg("-I")
        .arg(&gen_dir);
    for flag in String::from_utf8_lossy(&pkg_cflags.stdout).split_whitespace() {
        clang.arg(flag);
    }
    clang
        .arg(&cpp_src)
        .arg(gen_dir.join("our_protocol.pb.cc"))
        .arg("-o")
        .arg(&cpp_bin);
    for flag in String::from_utf8_lossy(&pkg_libs.stdout).split_whitespace() {
        clang.arg(flag);
    }
    let clang_out = clang.output().expect("failed to execute clang++");
    assert!(
        clang_out.status.success(),
        "clang++ compile failed:\n{}",
        String::from_utf8_lossy(&clang_out.stderr)
    );

    let cpp_run = Command::new(&cpp_bin)
        .arg(&work_dir)
        .output()
        .expect("failed to run C++20 golden verifier");
    assert!(
        cpp_run.status.success(),
        "C++20 verifier failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&cpp_run.stdout),
        String::from_utf8_lossy(&cpp_run.stderr)
    );
    assert!(String::from_utf8_lossy(&cpp_run.stdout).contains("CPP20_GOLDEN_OK"));

    // 6. Run Python verifier via uv (--with protobuf)
    let py_run = Command::new("uv")
        .args(["run", "--no-project", "--with", "protobuf", "python3"])
        .arg(&py_src)
        .arg(&gen_dir)
        .arg(&work_dir)
        .output()
        .expect("failed to execute uv python golden verifier");
    assert!(
        py_run.status.success(),
        "Python verifier failed:\nstdout: {}\nstderr: {}",
        String::from_utf8_lossy(&py_run.stdout),
        String::from_utf8_lossy(&py_run.stderr)
    );
    assert!(String::from_utf8_lossy(&py_run.stdout).contains("PYTHON_GOLDEN_OK"));

    // 7. Decode C++20 & Python round-tripped outputs back in Rust and assert exact equality
    for suffix in ["cpp_roundtrip", "py_roundtrip"] {
        let u_rt = fs::read(work_dir.join(format!("unit_frame_{suffix}.bin"))).unwrap();
        assert_eq!(u_rt, unit_bytes);
        assert_eq!(StateFrame::from_bytes(&u_rt).unwrap(), unit_frame);

        let c_rt = fs::read(work_dir.join(format!("cluster_frame_{suffix}.bin"))).unwrap();
        assert_eq!(c_rt, cluster_bytes);
        assert_eq!(StateFrame::from_bytes(&c_rt).unwrap(), cluster_frame);

        let ce_rt = fs::read(work_dir.join(format!("client_envelope_{suffix}.pb"))).unwrap();
        assert_eq!(pb::ClientEnvelope::decode(ce_rt.as_slice()).unwrap(), client_env);

        let se_rt = fs::read(work_dir.join(format!("server_envelope_{suffix}.pb"))).unwrap();
        assert_eq!(pb::ServerEnvelope::decode(se_rt.as_slice()).unwrap(), server_env);
    }

    let _ = fs::remove_dir_all(&work_dir);
}
