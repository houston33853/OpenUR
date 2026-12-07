use our_schema::{
    ChannelContribution, ContentHash, EffectChannelId, FalloffCurve, Identifier, PropValue,
    PropertyBag, ProtectedStatus, ProvenanceKind, ProvenanceMeta, SchemaError, SubsystemMask,
};

#[test]
fn content_hash_roundtrip_and_invalid_hex_fail_fast() {
    let h = ContentHash::compute(b"our-template-v1");
    let hex = h.to_hex();
    assert_eq!(hex.len(), 64);
    assert_eq!(ContentHash::from_hex(&hex).unwrap(), h);
    assert_eq!(ContentHash::from_hex(&hex.to_uppercase()).unwrap(), h);

    assert!(matches!(
        ContentHash::from_hex("abcd"),
        Err(SchemaError::InvalidHexDigest { .. })
    ));
    let mut bad_hex = hex;
    bad_hex.replace_range(10..11, "z");
    assert!(matches!(
        ContentHash::from_hex(&bad_hex),
        Err(SchemaError::InvalidHexDigest { .. })
    ));
}

#[test]
fn identifier_rejects_whitespace_and_allows_hierarchical_ascii() {
    assert!(Identifier::try_new("our:uav/recon_fixed_wing.v1-a").is_ok());
    assert!(matches!(
        Identifier::try_new("bad space"),
        Err(SchemaError::InvalidIdentifier { .. })
    ));
}

#[test]
fn subsystem_mask_orthogonal_bits_and_unknown_bit_rejection() {
    let m = SubsystemMask::MOBILITY
        .union(SubsystemMask::COMMS)
        .union(SubsystemMask::SENSOR);
    assert!(m.contains(SubsystemMask::MOBILITY));
    assert!(m.contains(SubsystemMask::COMMS));
    assert!(!m.contains(SubsystemMask::POWER));

    let repaired = m.without(SubsystemMask::COMMS);
    assert!(!repaired.contains(SubsystemMask::COMMS));
    assert!(repaired.contains(SubsystemMask::SENSOR));

    // Bit 5 (`0x20`) is undefined -> must fail fast!
    assert_eq!(
        SubsystemMask::try_from_bits(0b0010_0001),
        Err(SchemaError::InvalidSubsystemMask { raw_bits: 0x21 })
    );

    // Serde deserialization of unknown bits must also fail fast!
    use serde::de::value::{Error as ValueError, U8Deserializer};
    use serde::Deserialize;
    assert!(SubsystemMask::deserialize(U8Deserializer::<ValueError>::new(0xFF)).is_err());
    assert_eq!(
        SubsystemMask::deserialize(U8Deserializer::<ValueError>::new(0x1F)).unwrap(),
        SubsystemMask::ALL_FIVE
    );
}

#[test]
fn effect_channel_and_falloff_standalone_deserialization_fail_fast() {
    for &builtin in &EffectChannelId::BUILTIN_EIGHT {
        let ch = EffectChannelId::try_new(builtin).unwrap();
        assert!(ch.is_builtin());
    }

    // Open extension: custom creator-defined channel in UPPER_SNAKE_CASE is valid!
    let custom = EffectChannelId::try_new("EMP_TRANSIENT_PULSE").unwrap();
    assert!(!custom.is_builtin());
    assert_eq!(custom.as_str(), "EMP_TRANSIENT_PULSE");

    // Lowercase, leading digit, or empty channel names must fail fast!
    assert!(matches!(
        EffectChannelId::try_new("kinetic_lower"),
        Err(SchemaError::InvalidEffectChannel { .. })
    ));
    assert!(matches!(
        EffectChannelId::try_new("1_BAD_START"),
        Err(SchemaError::InvalidEffectChannel { .. })
    ));
    assert!(matches!(
        EffectChannelId::try_new(""),
        Err(SchemaError::InvalidEffectChannel { .. })
    ));

    // Standalone FalloffCurve deserialization also enforces positive finite ref_dist_m:
    let bad_falloff_bytes =
        postcard::to_allocvec(&FalloffCurve::InverseSquare { ref_dist_m: -5.0 }).unwrap();
    assert!(postcard::from_bytes::<FalloffCurve>(&bad_falloff_bytes).is_err());

    // ChannelContribution rejects zero/negative magnitude and non-positive InverseSquare ref_dist_m:
    assert!(matches!(
        ChannelContribution::try_new(custom.clone(), 0.0, FalloffCurve::Linear),
        Err(SchemaError::InvalidNumericField { .. })
    ));
    assert!(matches!(
        ChannelContribution::try_new(
            custom.clone(),
            50.0,
            FalloffCurve::InverseSquare { ref_dist_m: -10.0 }
        ),
        Err(SchemaError::InvalidNumericField { .. })
    ));
    let valid_contrib = ChannelContribution::try_new(
        custom,
        -0.0 + 100.0,
        FalloffCurve::InverseSquare { ref_dist_m: 250.0 },
    )
    .unwrap();
    assert_eq!(valid_contrib.base_magnitude(), 100.0);
}

#[test]
fn provenance_trimming_and_protected_status_invariants() {
    assert!(!ProtectedStatus::None.is_protected());
    assert!(ProtectedStatus::MedicalUnit.is_protected());
    assert!(ProtectedStatus::CivilianPopulation.is_protected());

    assert!(matches!(
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "   ", "CC-BY-4.0"),
        Err(SchemaError::MissingRequiredText { .. })
    ));
    assert!(matches!(
        ProvenanceMeta::try_new(ProvenanceKind::RealData, "Copernicus GLO-30", ""),
        Err(SchemaError::MissingRequiredText { .. })
    ));

    let padded = ProvenanceMeta::try_new(
        ProvenanceKind::FictionalParam,
        "  OUR Standard Pack  ",
        " GPL-3.0-only\n",
    )
    .unwrap();
    let clean =
        ProvenanceMeta::try_new(ProvenanceKind::FictionalParam, "OUR Standard Pack", "GPL-3.0-only")
            .unwrap();
    assert_eq!(padded, clean);
}

#[test]
fn property_bag_insertion_order_independence_and_float_canonicalization() {
    assert!(PropValue::try_float(f64::NAN).is_err());
    assert!(PropValue::try_float(f64::INFINITY).is_err());

    // `-0.0` and `+0.0` must produce bit-identical `PropValue` and `PropertyBag` content hashes,
    // and reversed key insertion order must yield the exact same deterministic SHA-256 digest!
    let mut bag_a = PropertyBag::new();
    bag_a.insert(
        Identifier::try_new("rcs_m2").unwrap(),
        PropValue::try_float(-0.0).unwrap(),
    );
    bag_a.insert(
        Identifier::try_new("acoustic_db").unwrap(),
        PropValue::try_float(68.5).unwrap(),
    );
    bag_a.insert(
        Identifier::try_new("amphibious").unwrap(),
        PropValue::Bool(true),
    );

    let mut bag_b = PropertyBag::new();
    bag_b.insert(
        Identifier::try_new("amphibious").unwrap(),
        PropValue::Bool(true),
    );
    bag_b.insert(
        Identifier::try_new("acoustic_db").unwrap(),
        PropValue::try_float(68.5).unwrap(),
    );
    bag_b.insert(
        Identifier::try_new("rcs_m2").unwrap(),
        PropValue::try_float(0.0).unwrap(),
    );

    assert_eq!(bag_a, bag_b);
    assert_eq!(bag_a.content_hash().unwrap(), bag_b.content_hash().unwrap());
}
