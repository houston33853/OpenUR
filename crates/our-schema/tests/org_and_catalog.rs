use our_schema::{
    Affiliation, BattleDimension, BehaviorSpec, CatalogRegistry, ComponentBundle,
    ComponentBundleParts, EchelonLevel, EntityTemplate, FactionId, Identifier, OrgHierarchy,
    OrgId, OrgNode, PresentationSpec, ProvenanceKind, ProvenanceMeta, RoEPolicy, SchemaError,
    SensorDomain, SensorSpec, SymbolTemplateSpec, TransformSpec,
};
use our_spatial::SpaceZoneId;

fn id(s: &str) -> Identifier {
    Identifier::try_new(s).unwrap()
}

fn org(n: u64) -> OrgId {
    OrgId::try_new(n).unwrap()
}

fn sample_uav_template(version: u32, sensor_range_m: f32) -> EntityTemplate {
    let prov = ProvenanceMeta::try_new(
        ProvenanceKind::FictionalParam,
        "OUR Org & Catalog Test",
        "GPL-3.0-only",
    )
    .unwrap();
    let bundle = ComponentBundle::try_new(ComponentBundleParts {
        transform: Some(TransformSpec::try_new(SpaceZoneId::GLOBAL, 3.0).unwrap()),
        sensors: vec![SensorSpec::try_new(
            id("eo_cam"),
            SensorDomain::ElectroOpticalIr,
            sensor_range_m,
            0.9,
            0.1,
            false,
        )
        .unwrap()],
        ..Default::default()
    })
    .unwrap();
    let pres = PresentationSpec::try_new(
        SymbolTemplateSpec {
            pack_id: id("app6_std"),
            domain: BattleDimension::Air,
            default_echelon: EchelonLevel::Individual,
            function_code: id("uav_recon"),
        },
        [2.0, 3.0, 0.6],
        None,
        vec![],
        None,
    )
    .unwrap();
    EntityTemplate::try_new(
        id("our:air/uav_scout"),
        version,
        prov,
        bundle,
        BehaviorSpec::default(),
        pres,
    )
    .unwrap()
}

#[test]
fn org_hierarchy_builds_tree_collects_descendants_and_is_order_invariant() {
    let blue = FactionId::new(1);
    let red = FactionId::new(2);

    let bde = OrgNode::try_new(
        org(100),
        blue,
        "  1st Unmanned Brigade  ",
        EchelonLevel::Brigade,
        None,
        [9001],
        RoEPolicy::WeaponsTightAuthorized,
    )
    .unwrap();
    assert_eq!(bde.name(), "1st Unmanned Brigade");

    let bn = OrgNode::try_new(
        org(110),
        blue,
        "Recon Battalion",
        EchelonLevel::Battalion,
        Some(org(100)),
        [5002, 5001],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();

    // Arbitrary-depth task subgroup sharing same echelon (`REQUIREMENTS.md §3.1.3`):
    let sq_a = OrgNode::try_new(
        org(111),
        blue,
        "Forward Recon Detachment A",
        EchelonLevel::Squad,
        Some(org(110)),
        [1003, 1001, 1003],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    let sq_b = OrgNode::try_new(
        org(112),
        blue,
        "Relay Detachment B",
        EchelonLevel::Squad,
        Some(org(110)),
        [2001],
        RoEPolicy::WeaponsTightAuthorized,
    )
    .unwrap();

    let red_tf = OrgNode::try_new(
        org(200),
        red,
        "Opposing Coastal Group",
        EchelonLevel::Regiment,
        None,
        [8001, 8002],
        RoEPolicy::WeaponsFree,
    )
    .unwrap();

    let h_a = OrgHierarchy::try_from_nodes([
        bde.clone(),
        bn.clone(),
        sq_a.clone(),
        sq_b.clone(),
        red_tf.clone(),
    ])
    .unwrap();
    let h_b = OrgHierarchy::try_from_nodes([red_tf, sq_b, sq_a, bn, bde]).unwrap();

    assert_eq!(h_a, h_b);
    assert_eq!(h_a.canonical_hash().unwrap(), h_b.canonical_hash().unwrap());
    assert_eq!(h_a.roots(), &[org(100), org(200)]);
    assert_eq!(h_a.children_of(org(110)), &[org(111), org(112)]);

    let all_blue_members: Vec<u64> = h_a
        .collect_subtree_members(org(100))
        .unwrap()
        .into_iter()
        .collect();
    assert_eq!(all_blue_members, vec![1001, 1003, 2001, 5001, 5002, 9001]);

    // Serde round-trip via postcard preserves rebuilt children/roots indices:
    let bytes = postcard::to_allocvec(&h_a).unwrap();
    let decoded: OrgHierarchy = postcard::from_bytes(&bytes).unwrap();
    assert_eq!(decoded, h_a);
    assert_eq!(decoded.children_of(org(110)), &[org(111), org(112)]);
}

#[test]
fn org_hierarchy_fail_fast_rejects_cycles_dangling_refs_and_cross_faction() {
    let blue = FactionId::new(1);
    let red = FactionId::new(2);

    // Zero sentinels rejected:
    assert!(matches!(
        OrgId::try_new(0),
        Err(SchemaError::InvalidNumericField { .. })
    ));
    assert!(matches!(
        OrgNode::try_new(
            org(1),
            blue,
            "Invalid Member",
            EchelonLevel::Squad,
            None,
            [0],
            RoEPolicy::WeaponsHold,
        ),
        Err(SchemaError::InvalidNumericField { .. })
    ));
    assert!(matches!(
        OrgNode::try_new(
            org(1),
            blue,
            "   ",
            EchelonLevel::Squad,
            None,
            [],
            RoEPolicy::WeaponsHold,
        ),
        Err(SchemaError::MissingRequiredText { .. })
    ));

    // 1. Direct self-parent cycle (A -> A):
    assert!(matches!(
        OrgNode::try_new(
            org(1),
            blue,
            "Self Loop",
            EchelonLevel::Company,
            Some(org(1)),
            [],
            RoEPolicy::WeaponsHold,
        ),
        Err(SchemaError::OrgCycleDetected { .. })
    ));

    // 2. Three-node detached cycle (10 -> 20 -> 30 -> 10):
    let c1 = OrgNode::try_new(
        org(10),
        blue,
        "Alpha",
        EchelonLevel::Battalion,
        Some(org(20)),
        [],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    let c2 = OrgNode::try_new(
        org(20),
        blue,
        "Bravo",
        EchelonLevel::Battalion,
        Some(org(30)),
        [],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    let c3 = OrgNode::try_new(
        org(30),
        blue,
        "Charlie",
        EchelonLevel::Battalion,
        Some(org(10)),
        [],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    assert!(matches!(
        OrgHierarchy::try_from_nodes([c1, c2, c3]),
        Err(SchemaError::OrgCycleDetected { .. })
    ));

    // 3. Duplicate org_id:
    let d1 = OrgNode::try_new(
        org(5),
        blue,
        "First",
        EchelonLevel::Company,
        None,
        [],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    let d2 = OrgNode::try_new(
        org(5),
        blue,
        "Second",
        EchelonLevel::Company,
        None,
        [],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    assert!(matches!(
        OrgHierarchy::try_from_nodes([d1.clone(), d2]),
        Err(SchemaError::DuplicateOrgId { .. })
    ));

    // 4. Dangling parent_org:
    let orphan = OrgNode::try_new(
        org(6),
        blue,
        "Orphan",
        EchelonLevel::Platoon,
        Some(org(9999)),
        [],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    assert!(matches!(
        OrgHierarchy::try_from_nodes([orphan]),
        Err(SchemaError::DanglingReference { .. })
    ));

    // 5. Cross-faction parent link:
    let red_child = OrgNode::try_new(
        org(7),
        red,
        "Cross Faction Child",
        EchelonLevel::Platoon,
        Some(org(5)),
        [],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    assert!(matches!(
        OrgHierarchy::try_from_nodes([d1.clone(), red_child]),
        Err(SchemaError::CrossFactionParent { .. })
    ));

    // 6. Cross-faction entity membership conflict (same EntityId claimed by Blue & Red):
    let blue_claim = OrgNode::try_new(
        org(8),
        blue,
        "Blue Owner",
        EchelonLevel::Squad,
        None,
        [7777],
        RoEPolicy::WeaponsHold,
    )
    .unwrap();
    let red_claim = OrgNode::try_new(
        org(9),
        red,
        "Red Claim",
        EchelonLevel::Squad,
        None,
        [7777],
        RoEPolicy::WeaponsFree,
    )
    .unwrap();
    assert!(matches!(
        OrgHierarchy::try_from_nodes([blue_claim, red_claim]),
        Err(SchemaError::CrossFactionMemberConflict {
            entity_id: 7777,
            ..
        })
    ));
    let _keep_d1 = d1;

    // Keep unused import clean by asserting Affiliation exists & aligns cleanly with FactionId usage:
    let _neutral_aff = Affiliation::Neutral;
    assert_eq!(FactionId::NEUTRAL.as_u32(), 0);
}

#[test]
fn catalog_registry_ac033_version_isolation_immutability_and_determinism() {
    let tpl_v1 = sample_uav_template(1, 20_000.0);
    let tpl_v2 = sample_uav_template(2, 38_000.0);
    let tpl_v1_tampered_content = sample_uav_template(1, 99_000.0);

    let root = OrgNode::try_new(
        org(1),
        FactionId::new(1),
        "Theater Command",
        EchelonLevel::Theater,
        None,
        [101, 102],
        RoEPolicy::WeaponsTightAuthorized,
    )
    .unwrap();

    let mut reg_a = CatalogRegistry::try_from_parts([tpl_v1.clone(), tpl_v2.clone()], [root.clone()]).unwrap();
    let reg_b = CatalogRegistry::try_from_parts([tpl_v2.clone(), tpl_v1.clone()], [root]).unwrap();

    assert_eq!(reg_a.template_count(), 2);
    assert_eq!(reg_a.catalog_hash().unwrap(), reg_b.catalog_hash().unwrap());

    // Idempotent re-registration of the identical v1 template succeeds:
    assert_eq!(reg_a.register_template(tpl_v1.clone()).unwrap(), tpl_v1.template_hash());
    assert_eq!(reg_a.template_count(), 2);

    // Mutating content under already-published `(logical_id, version=1)` fails fast:
    assert!(matches!(
        reg_a.register_template(tpl_v1_tampered_content),
        Err(SchemaError::TemplateVersionConflict { version: 1, .. })
    ));

    // Version lookup & content-addressed lookup return exact un-overwritten templates:
    let logical = id("our:air/uav_scout");
    assert_eq!(
        reg_a.get_template_by_hash(&tpl_v1.template_hash()),
        Some(&tpl_v1)
    );
    assert_eq!(
        reg_a.get_template_by_version(&logical, 1),
        Some(&tpl_v1)
    );
    assert_eq!(reg_a.latest_template(&logical), Some(&tpl_v2));
    assert_eq!(
        reg_a.versions_of(&logical),
        vec![(1, tpl_v1.template_hash()), (2, tpl_v2.template_hash())]
    );

    // Postcard serialization round-trip preserves exact catalog hash & indices:
    let encoded = postcard::to_allocvec(&reg_a).unwrap();
    let decoded: CatalogRegistry = postcard::from_bytes(&encoded).unwrap();
    assert_eq!(decoded, reg_a);
    assert_eq!(decoded.catalog_hash().unwrap(), reg_a.catalog_hash().unwrap());
}
