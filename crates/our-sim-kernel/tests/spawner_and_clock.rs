use std::path::PathBuf;

use glam::Quat;
use our_schema::{CatalogManifest, FactionId, Identifier};
use our_spatial::{lla_to_ecef, LlaCoord, SpaceZoneId, TransformEcef};

use our_sim_kernel::{
    CommsRuntimeComponent, IdentityComponent, KinematicsStateComponent, SessionClock, SimWorld,
    SpawnParams, TransformComponent,
};

fn starter_catalog_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .unwrap()
        .join("our-schema/examples/starter_catalog.toml")
}

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

#[test]
fn session_clock_separates_fixed_dt_from_speed_multiplier_and_pause() {
    assert!(SessionClock::try_new(0, 1.0, false).is_err());
    assert!(SessionClock::try_new(50, -1.0, false).is_err());
    assert!(SessionClock::try_new(50, f32::NAN, false).is_err());

    let mut clk = SessionClock::try_new(50, 1.0, false).unwrap();
    assert_eq!(clk.fixed_dt_sec(), 0.05);

    // 1x over 100 ms wall time -> 2 fixed ticks of 50 ms:
    assert_eq!(clk.plan_frame_ticks(100_000_000, 100), 2);
    assert_eq!(clk.actual_speed(), 1.0);

    // Pause stops tick accumulation cleanly:
    clk.set_time_scale(true, 1.0).unwrap();
    assert_eq!(clk.plan_frame_ticks(500_000_000, 100), 0);
    assert_eq!(clk.actual_speed(), 0.0);

    // 60x over 50 ms wall time -> 60 ticks requested; if CPU cap is 20 ticks/frame, smooth
    // throttling adjusts actual_speed cleanly while NEVER modifying fixed_dt_ms!
    clk.set_time_scale(false, 60.0).unwrap();
    let capped = clk.plan_frame_ticks(50_000_000, 20);
    assert_eq!(capped, 20);
    assert_eq!(clk.fixed_dt_ms(), 50);
    assert!((clk.actual_speed() - 20.0).abs() < 1e-4);
}

#[test]
fn component_selective_spawning_no_god_struct_and_state_hash_determinism() {
    let catalog_a = CatalogManifest::load_registry_from_toml_file(&starter_catalog_path()).unwrap();
    let catalog_b = CatalogManifest::load_registry_from_toml_file(&starter_catalog_path()).unwrap();

    let uav_v1_hash = catalog_a
        .get_template_by_version(&id("our:air/recon_uav"), 1)
        .unwrap()
        .template_hash();
    let uav_v2_hash = catalog_a
        .get_template_by_version(&id("our:air/recon_uav"), 2)
        .unwrap()
        .template_hash();
    let radar_hash = catalog_a
        .latest_template(&id("our:ground/static_ew_radar"))
        .unwrap()
        .template_hash();
    let hospital_hash = catalog_a
        .latest_template(&id("our:civilian/district_hospital"))
        .unwrap()
        .template_hash();

    let pos_a = lla_to_ecef(LlaCoord::from_degrees(25.0, 121.5, 1500.0).unwrap());
    let pos_b = lla_to_ecef(LlaCoord::from_degrees(25.1, 121.6, 50.0).unwrap());
    let tf_a = TransformEcef::try_new(SpaceZoneId::GLOBAL, pos_a, Quat::IDENTITY).unwrap();
    let tf_b = TransformEcef::try_new(SpaceZoneId::GLOBAL, pos_b, Quat::IDENTITY).unwrap();

    // World A runs at 1x; World B pauses & switches to 60x — identical causal spawns MUST yield
    // bit-identical `state_hash` because host speed/pause fields never pollute causal world state!
    let mut world_a = SimWorld::new(catalog_a, SessionClock::try_new(50, 1.0, false).unwrap());
    let mut world_b = SimWorld::new(catalog_b, SessionClock::try_new(50, 60.0, true).unwrap());

    for world in [&mut world_a, &mut world_b] {
        // Entity 1: Recon UAV v1 (has KinematicsStateComponent + Comms + Posture + Resources + ControlSlot)
        let eid1 = world
            .spawn_entity(SpawnParams {
                template_hash: uav_v1_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(tf_a),
                initial_vel_ecef: Some([-0.0, 30.0, 0.0]),
                is_c2_anchor: false,
            })
            .unwrap();
        assert_eq!(eid1, 1);

        // Entity 2: Recon UAV v2 (coexists in same SimWorld cleanly, `AC-033`)
        let eid2 = world
            .spawn_entity(SpawnParams {
                template_hash: uav_v2_hash,
                faction_id: FactionId::new(1),
                initial_transform: Some(tf_a),
                initial_vel_ecef: None,
                is_c2_anchor: false,
            })
            .unwrap();
        assert_eq!(eid2, 2);

        // Entity 3: Static EW Radar (has Transform + SensorMountSet, ZERO KinematicsStateComponent!)
        let eid3 = world
            .spawn_entity(SpawnParams {
                template_hash: radar_hash,
                faction_id: FactionId::new(2),
                initial_transform: Some(tf_b),
                initial_vel_ecef: None,
                is_c2_anchor: false,
            })
            .unwrap();
        assert_eq!(eid3, 3);

        // Entity 4: Protected Civilian Hospital (has Identity + Transform, ZERO Kinematics/Comms!)
        let eid4 = world
            .spawn_entity(SpawnParams {
                template_hash: hospital_hash,
                faction_id: FactionId::NEUTRAL,
                initial_transform: Some(tf_b),
                initial_vel_ecef: None,
                is_c2_anchor: false,
            })
            .unwrap();
        assert_eq!(eid4, 4);
    }

    // Verify sparse component attachment in `hecs` (anti-God-Struct invariant!):
    let h_uav = world_a.ecs_handle(1).unwrap();
    assert!(world_a.ecs().get::<&IdentityComponent>(h_uav).is_ok());
    assert!(world_a.ecs().get::<&TransformComponent>(h_uav).is_ok());
    assert!(world_a.ecs().get::<&KinematicsStateComponent>(h_uav).is_ok());
    assert!(world_a.ecs().get::<&CommsRuntimeComponent>(h_uav).is_ok());

    let h_radar = world_a.ecs_handle(3).unwrap();
    assert!(world_a.ecs().get::<&TransformComponent>(h_radar).is_ok());
    assert!(world_a.ecs().get::<&KinematicsStateComponent>(h_radar).is_err());

    let h_hosp = world_a.ecs_handle(4).unwrap();
    assert!(world_a.ecs().get::<&TransformComponent>(h_hosp).is_ok());
    assert!(world_a.ecs().get::<&KinematicsStateComponent>(h_hosp).is_err());
    assert!(world_a.ecs().get::<&CommsRuntimeComponent>(h_hosp).is_err());

    // Fail-Fast checks on invalid spawn parameters:
    assert!(world_a
        .spawn_entity(SpawnParams {
            template_hash: radar_hash,
            faction_id: FactionId::new(2),
            initial_transform: Some(tf_b),
            initial_vel_ecef: Some([10.0, 0.0, 0.0]), // illegal for static radar!
            is_c2_anchor: false,
        })
        .is_err());
    assert!(world_a
        .spawn_entity(SpawnParams {
            template_hash: hospital_hash,
            faction_id: FactionId::NEUTRAL,
            initial_transform: None, // illegal: TransformSpec is mounted!
            initial_vel_ecef: None,
            is_c2_anchor: false,
        })
        .is_err());

    // Bit-identical `state_hash` across World A (1x running) and World B (60x paused)!
    assert_eq!(
        world_a.compute_state_hash().unwrap(),
        world_b.compute_state_hash().unwrap()
    );

    // Spatial index immediately contains all 4 physical spatial entities:
    assert_eq!(world_a.spatial_index().len(), 4);
}
