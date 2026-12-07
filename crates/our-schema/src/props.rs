//! Deterministic open key-value `PropertyBag` (`DOMAIN_AND_DATA_MODEL.md §3.1`).
//!
//! Uses `BTreeMap<Identifier, PropValue>` (never `HashMap`) so iteration order, canonical `postcard`
//! binary serialization, `ContentHash (SHA-256)`, and simulation `state_hash` are 100% deterministic
//! across runs and platforms.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use our_spatial::canonicalize_f64;

use crate::dict::Identifier;
use crate::hash::ContentHash;
use crate::SchemaError;

#[derive(Deserialize)]
enum RawPropValue {
    Bool(bool),
    Int(i64),
    Float(f64),
    Text(String),
}

/// Strongly-typed value inside a `PropertyBag`.
///
/// `Float(f64)` is strictly validated to be finite (`!is_nan && !is_infinite`) and canonicalized
/// (`-0.0 -> +0.0`) at both construction and `serde` deserialization (`#[serde(try_from = ...)]`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "RawPropValue")]
pub enum PropValue {
    Bool(bool),
    Int(i64),
    Float(f64),
    Text(String),
}

impl TryFrom<RawPropValue> for PropValue {
    type Error = SchemaError;

    #[inline]
    fn try_from(raw: RawPropValue) -> Result<Self, Self::Error> {
        match raw {
            RawPropValue::Bool(b) => Ok(Self::Bool(b)),
            RawPropValue::Int(i) => Ok(Self::Int(i)),
            RawPropValue::Float(x) => Self::try_float(x),
            RawPropValue::Text(s) => Ok(Self::Text(s)),
        }
    }
}

impl PropValue {
    #[inline]
    pub fn try_float(value: f64) -> Result<Self, SchemaError> {
        if !value.is_finite() {
            return Err(SchemaError::InvalidNumericField {
                field: "PropValue::Float",
                reason: "floating-point property value cannot be NaN or Infinity",
            });
        }
        Ok(Self::Float(canonicalize_f64(value)))
    }
}

/// Deterministic sorted custom attribute map (`DOMAIN_AND_DATA_MODEL.md §3.1`).
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct PropertyBag {
    values: BTreeMap<Identifier, PropValue>,
}

impl PropertyBag {
    pub fn new() -> Self {
        Self::default()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.values.is_empty()
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.values.len()
    }

    #[inline]
    pub fn insert(&mut self, key: Identifier, value: PropValue) -> Option<PropValue> {
        self.values.insert(key, value)
    }

    #[inline]
    pub fn get(&self, key: &Identifier) -> Option<&PropValue> {
        self.values.get(key)
    }

    #[inline]
    pub fn iter(&self) -> impl Iterator<Item = (&Identifier, &PropValue)> {
        self.values.iter()
    }

    /// Compute the deterministic `ContentHash (SHA-256)` over canonical `postcard` bytes.
    ///
    /// Uses the single canonical `postcard` serialization path shared with `EntityTemplate`
    /// (`BTreeMap` lexicographical key order + canonicalized IEEE-754 floats).
    pub fn content_hash(&self) -> Result<ContentHash, SchemaError> {
        let bytes =
            postcard::to_allocvec(self).map_err(|_| SchemaError::CanonicalEncodingFailed {
                context: "PropertyBag",
            })?;
        Ok(ContentHash::compute(&bytes))
    }
}
