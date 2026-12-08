//! Stage 2 physical communications bearer evaluation & deterministic multi-hop C2 relay graph
//! (`INFO_WAR_AND_COMMS.md §1–§3`, `DYNAMIC_ARCHITECTURE.md §2 Stage 2`, Step `1.2c.1`).
//!
//! Architectural separation (`Lesson 11`):
//! - **Layer 1 (`CommsBearer`)**: Physical RF, SATCOM, Free-Space Optical, and Underwater Acoustic
//!   links governed by 3D range, medium boundaries, geometric DEM/curvature LOS (`EnvProvider::query_los`),
//!   `EmconLevel`, `EM_JAMMING` suppression (`jamming_ratio`), and `COMMS | POWER` subsystem health.
//! - **C2 Multi-Hop Relay Topology**: Computes deterministic best paths from Faction C2 anchors
//!   (`is_c2_anchor`) and active `Satcom` uplinks across relay-capable nodes (`is_relay_capable`,
//!   bounded by `max_relay_hops`), updating `LinkState`, `active_relay_hops`, `rtt_ms`, and
//!   `effective_bandwidth_bps`, and emitting `FactPayload::CommsLinkChanged` on state transitions.

use std::cmp::Ordering;
use std::collections::{BTreeMap, BTreeSet, BinaryHeap};

use our_schema::{CommsBearerKind, CommsBearerSpec, CommsSpec, EmconLevel, FactionId, SubsystemMask};
use our_spatial::{ecef_to_lla, BoundingSphereEcef, DemTileKey, EcefPos, EntityId, SpaceZoneId};

use crate::components::{
    CommsRuntimeComponent, EmbarkedInComponent, IdentityComponent, IntegrityComponent, LinkState,
    TransformComponent,
};
use crate::events::{EventSourceKind, FactPayload, SyncTier};
use crate::{KernelError, SimWorld};

/// Jamming ratio at or above which physical receiver SNR lock is completely severed (`LinkState::Lost`).
pub const SEVERED_JAMMING_RATIO: f32 = 0.95;

/// Jamming ratio at or above which a connected link becomes `LinkState::Degraded`.
pub const DEGRADED_JAMMING_RATIO: f32 = 0.40;

/// Effective bottleneck bandwidth below which a C2 link is marked `LinkState::Degraded` (`10 kbps`).
pub const DEGRADED_MIN_BW_BPS: u64 = 10_000;

/// Round-trip latency above which a C2 link is marked `LinkState::Degraded` (`1,000 ms`).
pub const DEGRADED_MAX_RTT_MS: u32 = 1_000;

const SPEED_OF_LIGHT_MPS: f64 = 299_792_458.0;
const SPEED_OF_SOUND_WATER_MPS: f64 = 1_500.0;
const SATCOM_GEO_BASE_RTT_MS: u32 = 250;

pub(crate) struct Stage2Outcome {
    pub missing_dem_tiles: BTreeSet<DemTileKey>,
    pub link_events: Vec<(SyncTier, EventSourceKind, FactPayload)>,
}

#[derive(Clone, Copy)]
struct SpatialCommsSite {
    zone: SpaceZoneId,
    pos: EcefPos,
    is_submerged: bool,
    is_strictly_underwater: bool,
    env_gnss_available: bool,
}

struct CommsNodeEntry {
    entity_id: EntityId,
    handle: hecs::Entity,
    faction_id: FactionId,
    spec: CommsSpec,
    is_c2_anchor: bool,
    emcon_level: EmconLevel,
    jamming_ratio: f32,
    prev_link_state: LinkState,
    prev_gnss_locked: bool,
    embarked_parent: Option<EntityId>,
    power_intact: bool,
    intact: bool,
    site: Option<SpatialCommsSite>,
}

#[derive(Clone, Copy)]
struct PeerEdge {
    to_idx: usize,
    bandwidth_bps: u64,
    rtt_ms: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ResolvedLink {
    link_state: LinkState,
    active_relay_hops: u8,
    rtt_ms: u32,
    effective_bandwidth_bps: u64,
}

impl ResolvedLink {
    const LOST: Self = Self {
        link_state: LinkState::Lost,
        active_relay_hops: 0,
        rtt_ms: 0,
        effective_bandwidth_bps: 0,
    };
}

/// Priority-queue state ordered by:
/// 1. Non-degraded (`Connected` > `Degraded`),
/// 2. Fewer `relay_hops`,
/// 3. Higher `bandwidth_bps`,
/// 4. Lower `rtt_ms`,
/// 5. Lower `via_entity_id` + `node_idx` deterministic tie-breaker.
#[derive(Clone, Copy, Eq, PartialEq)]
struct PathState {
    node_idx: usize,
    is_degraded: bool,
    relay_hops: u8,
    max_relay_cap: u8,
    is_direct_anchor_root: bool,
    bandwidth_bps: u64,
    rtt_ms: u32,
    via_entity_id: EntityId,
}

impl PathState {
    /// Strict quality comparison (`Greater` means `self` is strictly better than `other`).
    fn quality_cmp(&self, other: &Self) -> Ordering {
        other
            .is_degraded
            .cmp(&self.is_degraded)
            .then_with(|| other.relay_hops.cmp(&self.relay_hops))
            .then_with(|| self.bandwidth_bps.cmp(&other.bandwidth_bps))
            .then_with(|| other.rtt_ms.cmp(&self.rtt_ms))
            .then_with(|| other.via_entity_id.cmp(&self.via_entity_id))
            .then_with(|| other.node_idx.cmp(&self.node_idx))
    }
}

impl Ord for PathState {
    #[inline]
    fn cmp(&self, other: &Self) -> Ordering {
        self.quality_cmp(other)
    }
}

impl PartialOrd for PathState {
    #[inline]
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[inline]
fn emcon_allows_uplink(emcon: EmconLevel) -> bool {
    matches!(emcon, EmconLevel::Charlie | EmconLevel::Delta)
}

#[inline]
fn scale_bearer_bandwidth(raw_bps: u64, emcon: EmconLevel, jamming_ratio: f32) -> u64 {
    if !emcon_allows_uplink(emcon) || jamming_ratio >= SEVERED_JAMMING_RATIO {
        return 0;
    }
    let emcon_mult = match emcon {
        EmconLevel::Delta => 1.0_f64,
        EmconLevel::Charlie => 0.15_f64,
        EmconLevel::Alpha | EmconLevel::Bravo => 0.0_f64,
    };
    let jam_mult = (1.0_f64 - (jamming_ratio as f64)).clamp(0.0, 1.0);
    let scaled = (raw_bps as f64) * emcon_mult * jam_mult;
    if scaled >= 1.0 {
        scaled as u64
    } else {
        0
    }
}

#[inline]
fn classify_degraded(
    inherited_degraded: bool,
    emcon: EmconLevel,
    jamming_ratio: f32,
    bw_bps: u64,
    rtt_ms: u32,
) -> bool {
    inherited_degraded
        || emcon == EmconLevel::Charlie
        || jamming_ratio >= DEGRADED_JAMMING_RATIO
        || bw_bps < DEGRADED_MIN_BW_BPS
        || rtt_ms > DEGRADED_MAX_RTT_MS
}

#[inline]
fn bearer_medium_compatible(
    kind: CommsBearerKind,
    site_a: &SpatialCommsSite,
    site_b: &SpatialCommsSite,
) -> bool {
    match kind {
        CommsBearerKind::UnderwaterAcoustic => site_a.is_submerged && site_b.is_submerged,
        CommsBearerKind::RadioRf | CommsBearerKind::FreeSpaceOptical => {
            !site_a.is_strictly_underwater && !site_b.is_strictly_underwater
        }
        CommsBearerKind::Satcom => false,
    }
}

#[inline]
fn jamming_arq_rtt_ms(jamming_ratio: f32) -> u32 {
    if jamming_ratio < DEGRADED_JAMMING_RATIO {
        0
    } else {
        let frac = ((jamming_ratio - DEGRADED_JAMMING_RATIO)
            / (SEVERED_JAMMING_RATIO - DEGRADED_JAMMING_RATIO))
            .clamp(0.0, 1.0);
        (frac * 400.0) as u32
    }
}

#[inline]
fn hop_rtt_ms(
    dist_m: f64,
    kind: CommsBearerKind,
    emcon_a: EmconLevel,
    emcon_b: EmconLevel,
    jam_a: f32,
    jam_b: f32,
) -> u32 {
    let speed = match kind {
        CommsBearerKind::UnderwaterAcoustic => SPEED_OF_SOUND_WATER_MPS,
        CommsBearerKind::RadioRf
        | CommsBearerKind::Satcom
        | CommsBearerKind::FreeSpaceOptical => SPEED_OF_LIGHT_MPS,
    };
    let prop_ms = ((2.0 * dist_m / speed) * 1000.0) as u32;
    let framing_ms = if emcon_a == EmconLevel::Charlie || emcon_b == EmconLevel::Charlie {
        40
    } else {
        2
    };
    let arq_ms = jamming_arq_rtt_ms(jam_a.max(jam_b));
    prop_ms
        .saturating_add(framing_ms)
        .saturating_add(arq_ms)
        .max(1)
}

#[inline]
fn max_p2p_bearer_range_m(bearers: &[CommsBearerSpec]) -> f64 {
    bearers
        .iter()
        .filter(|b| b.kind() != CommsBearerKind::Satcom)
        .fold(0.0_f64, |acc, b| acc.max(b.max_range_m() as f64))
}

impl SimWorld {
    /// Evaluate Stage 2 physical communications bearers, DEM LOS occlusion, multi-hop relays, and
    /// `LinkState` transitions in strictly deterministic `EntityId` order.
    pub(crate) fn evaluate_stage_2_comms(&mut self, tick: u64) -> Result<Stage2Outcome, KernelError> {
        let sim_time_sec = (tick as f64) * self.clock.fixed_dt_sec();
        let mut missing_dem_tiles = BTreeSet::new();
        let mut nodes = Vec::new();

        // 1. Snapshot all CommsRuntimeComponent entities in strictly ascending EntityId order.
        for (&entity_id, &handle) in &self.ordered_entities {
            let Ok(comms) = self.ecs.get::<&CommsRuntimeComponent>(handle) else {
                continue;
            };
            let identity = self.ecs.get::<&IdentityComponent>(handle).map_err(|_| {
                KernelError::CorruptEntityState {
                    entity_id,
                    reason: "missing mandatory IdentityComponent in Stage 2",
                }
            })?;
            let (power_intact, intact) = match self.ecs.get::<&IntegrityComponent>(handle) {
                Ok(int) => {
                    let pwr =
                        int.overall_ratio > 0.0 && !int.subsystem_flags.contains(SubsystemMask::POWER);
                    let comms_ok = pwr && !int.subsystem_flags.contains(SubsystemMask::COMMS);
                    (pwr, comms_ok)
                }
                Err(_) => (true, true),
            };
            let embarked_parent = self
                .ecs
                .get::<&EmbarkedInComponent>(handle)
                .ok()
                .map(|e| e.parent_entity_id);

            let site = if embarked_parent.is_none() {
                if let Ok(tf) = self.ecs.get::<&TransformComponent>(handle) {
                    let zone = tf.transform.space_zone();
                    let pos = tf.transform.pos_ecef();
                    let lla = ecef_to_lla(pos)?;
                    let env_sample = self.env.query_env(zone, pos, sim_time_sec)?;
                    if let Some(tile) = env_sample.missing_tile_warning() {
                        missing_dem_tiles.insert(tile);
                    }
                    let alt = lla.alt_m();
                    let is_submerged = env_sample
                        .water_surface_alt_m
                        .is_some_and(|w| alt <= w + 1.0);
                    let is_strictly_underwater = env_sample
                        .water_surface_alt_m
                        .is_some_and(|w| alt < w - 1.0);
                    Some(SpatialCommsSite {
                        zone,
                        pos,
                        is_submerged,
                        is_strictly_underwater,
                        env_gnss_available: env_sample.gnss_available,
                    })
                } else {
                    None
                }
            } else {
                None
            };

            nodes.push(CommsNodeEntry {
                entity_id,
                handle,
                faction_id: identity.faction_id,
                spec: comms.spec.clone(),
                is_c2_anchor: comms.is_c2_anchor,
                emcon_level: comms.emcon_level,
                jamming_ratio: comms.effective_jamming_ratio(),
                prev_link_state: comms.link_state,
                prev_gnss_locked: comms.gnss_locked,
                embarked_parent,
                power_intact,
                intact,
                site,
            });
        }

        if nodes.is_empty() {
            return Ok(Stage2Outcome {
                missing_dem_tiles,
                link_events: Vec::new(),
            });
        }

        let mut resolved = vec![ResolvedLink::LOST; nodes.len()];
        let mut eid_to_global_idx = BTreeMap::new();
        let mut faction_groups: BTreeMap<FactionId, Vec<usize>> = BTreeMap::new();

        for (idx, n) in nodes.iter().enumerate() {
            eid_to_global_idx.insert(n.entity_id, idx);
            if n.embarked_parent.is_some() {
                continue;
            }
            let functional = n.intact
                && !n.spec.bearers().is_empty()
                && emcon_allows_uplink(n.emcon_level)
                && n.jamming_ratio < SEVERED_JAMMING_RATIO;
            if functional {
                faction_groups.entry(n.faction_id).or_default().push(idx);
            }
        }

        // 2. Solve physical bearer connectivity & multi-hop relay paths per faction.
        for (_faction, group) in faction_groups {
            let k = group.len();
            let mut eid_to_local = BTreeMap::new();
            for (local_i, &global_idx) in group.iter().enumerate() {
                eid_to_local.insert(nodes[global_idx].entity_id, local_i);
            }

            let mut adj: Vec<Vec<PeerEdge>> = vec![Vec::new(); k];

            for local_i in 0..k {
                let gi = group[local_i];
                let ni = &nodes[gi];
                let Some(site_i) = ni.site else {
                    continue;
                };
                let max_range = max_p2p_bearer_range_m(ni.spec.bearers());
                if max_range <= 0.0 {
                    continue;
                }

                let sphere = BoundingSphereEcef::try_new(site_i.zone, site_i.pos, max_range)?;
                let candidates = self.spatial_index.query_sphere(&sphere);

                for cand_eid in candidates {
                    if cand_eid <= ni.entity_id {
                        continue;
                    }
                    let Some(&local_j) = eid_to_local.get(&cand_eid) else {
                        continue;
                    };
                    let gj = group[local_j];
                    let nj = &nodes[gj];
                    let Some(site_j) = nj.site else {
                        continue;
                    };
                    if site_i.zone != site_j.zone {
                        continue;
                    }

                    let dist_m = site_i.pos.distance_m(site_j.pos);
                    let mut cached_los: Option<bool> = None;
                    let mut best_pair: Option<(u64, u32)> = None;

                    for bi in ni.spec.bearers() {
                        if bi.kind() == CommsBearerKind::Satcom {
                            continue;
                        }
                        for bj in nj.spec.bearers() {
                            if bi.kind() != bj.kind() {
                                continue;
                            }
                            let pair_range = bi.max_range_m().min(bj.max_range_m()) as f64;
                            if dist_m > pair_range {
                                continue;
                            }
                            if !bearer_medium_compatible(bi.kind(), &site_i, &site_j) {
                                continue;
                            }
                            if bi.requires_los() || bj.requires_los() {
                                let clear = match cached_los {
                                    Some(c) => c,
                                    None => {
                                        let los = self.env.query_los(
                                            site_i.zone,
                                            site_i.pos,
                                            site_j.zone,
                                            site_j.pos,
                                            sim_time_sec,
                                        )?;
                                        if let Some(tile) = los.first_missing_tile {
                                            missing_dem_tiles.insert(tile);
                                        }
                                        cached_los = Some(los.clear);
                                        los.clear
                                    }
                                };
                                if !clear {
                                    continue;
                                }
                            }

                            let bw_i = scale_bearer_bandwidth(
                                bi.max_bandwidth_bps(),
                                ni.emcon_level,
                                ni.jamming_ratio,
                            );
                            let bw_j = scale_bearer_bandwidth(
                                bj.max_bandwidth_bps(),
                                nj.emcon_level,
                                nj.jamming_ratio,
                            );
                            let edge_bw = bw_i.min(bw_j);
                            if edge_bw == 0 {
                                continue;
                            }
                            let edge_rtt = hop_rtt_ms(
                                dist_m,
                                bi.kind(),
                                ni.emcon_level,
                                nj.emcon_level,
                                ni.jamming_ratio,
                                nj.jamming_ratio,
                            );

                            let replace = match best_pair {
                                None => true,
                                Some((cur_bw, cur_rtt)) => {
                                    edge_bw > cur_bw || (edge_bw == cur_bw && edge_rtt < cur_rtt)
                                }
                            };
                            if replace {
                                best_pair = Some((edge_bw, edge_rtt));
                            }
                        }
                    }

                    if let Some((bandwidth_bps, rtt_ms)) = best_pair {
                        adj[local_i].push(PeerEdge {
                            to_idx: local_j,
                            bandwidth_bps,
                            rtt_ms,
                        });
                        adj[local_j].push(PeerEdge {
                            to_idx: local_i,
                            bandwidth_bps,
                            rtt_ms,
                        });
                    }
                }
            }

            // Seed multi-source RCSP Dijkstra with 0-hop C2 anchors and active global Satcom uplinks.
            // Each node retains Pareto-undominated states across `(quality_cmp, max_relay_cap)` so a
            // high-bandwidth tight-TTL relay never masks a wider-TTL path needed by deeper hops.
            let mut pareto_states: Vec<Vec<PathState>> = vec![Vec::new(); k];
            let mut heap = BinaryHeap::new();

            let dominates = |a: &PathState, b: &PathState| -> bool {
                a.quality_cmp(b) != Ordering::Less && a.max_relay_cap >= b.max_relay_cap
            };

            let try_insert_state = |states: &mut Vec<PathState>, cand: PathState| -> bool {
                if states.iter().any(|existing| dominates(existing, &cand)) {
                    return false;
                }
                states.retain(|existing| !dominates(&cand, existing));
                states.push(cand);
                true
            };

            for (local_i, &gi) in group.iter().enumerate() {
                let n = &nodes[gi];

                if n.is_c2_anchor {
                    let max_bw = n
                        .spec
                        .bearers()
                        .iter()
                        .map(|b| {
                            scale_bearer_bandwidth(
                                b.max_bandwidth_bps(),
                                n.emcon_level,
                                n.jamming_ratio,
                            )
                        })
                        .max()
                        .unwrap_or(0);
                    if max_bw > 0 {
                        let rtt = if n.emcon_level == EmconLevel::Charlie {
                            40
                        } else {
                            1
                        };
                        let is_degraded =
                            classify_degraded(false, n.emcon_level, n.jamming_ratio, max_bw, rtt);
                        let anchor_state = PathState {
                            node_idx: local_i,
                            is_degraded,
                            relay_hops: 0,
                            max_relay_cap: u8::MAX,
                            is_direct_anchor_root: true,
                            bandwidth_bps: max_bw,
                            rtt_ms: rtt,
                            via_entity_id: n.entity_id,
                        };
                        if try_insert_state(&mut pareto_states[local_i], anchor_state) {
                            heap.push(anchor_state);
                        }
                    }
                }

                // Check Satcom direct uplink (if not underwater and in GLOBAL open space):
                let can_use_satcom = match n.site {
                    Some(s) => s.zone == SpaceZoneId::GLOBAL && !s.is_strictly_underwater,
                    None => false,
                };
                if can_use_satcom {
                    let sat_bw = n
                        .spec
                        .bearers()
                        .iter()
                        .filter(|b| b.kind() == CommsBearerKind::Satcom)
                        .map(|b| {
                            scale_bearer_bandwidth(
                                b.max_bandwidth_bps(),
                                n.emcon_level,
                                n.jamming_ratio,
                            )
                        })
                        .max()
                        .unwrap_or(0);
                    if sat_bw > 0 {
                        let rtt = SATCOM_GEO_BASE_RTT_MS
                            .saturating_add(if n.emcon_level == EmconLevel::Charlie {
                                40
                            } else {
                                0
                            })
                            .saturating_add(jamming_arq_rtt_ms(n.jamming_ratio));
                        let is_degraded =
                            classify_degraded(false, n.emcon_level, n.jamming_ratio, sat_bw, rtt);
                        let sat_state = PathState {
                            node_idx: local_i,
                            is_degraded,
                            relay_hops: 0,
                            max_relay_cap: u8::MAX,
                            is_direct_anchor_root: false,
                            bandwidth_bps: sat_bw,
                            rtt_ms: rtt,
                            via_entity_id: n.entity_id,
                        };
                        if try_insert_state(&mut pareto_states[local_i], sat_state) {
                            heap.push(sat_state);
                        }
                    }
                }
            }

            while let Some(cur) = heap.pop() {
                // Skip if `cur` was superseded by a strictly dominating state after enqueueing:
                if !pareto_states[cur.node_idx].contains(&cur) {
                    continue;
                }
                let u_node = &nodes[group[cur.node_idx]];

                // Determine hop progression if `u_node` forwards traffic to a neighbor:
                let (next_hops, next_cap) = if cur.is_direct_anchor_root {
                    // Direct RF link out of a wired C2 anchor uses 0 intermediate relays.
                    (0u8, cur.max_relay_cap)
                } else {
                    if !u_node.spec.is_relay_capable() {
                        continue;
                    }
                    let Some(nh) = cur.relay_hops.checked_add(1) else {
                        continue;
                    };
                    let cap = cur.max_relay_cap.min(u_node.spec.max_relay_hops());
                    if nh > cap {
                        continue;
                    }
                    (nh, cap)
                };

                for edge in &adj[cur.node_idx] {
                    let v_node = &nodes[group[edge.to_idx]];
                    let next_bw = cur.bandwidth_bps.min(edge.bandwidth_bps);
                    if next_bw == 0 {
                        continue;
                    }
                    let next_rtt = cur.rtt_ms.saturating_add(edge.rtt_ms);
                    let next_degraded = classify_degraded(
                        cur.is_degraded,
                        v_node.emcon_level,
                        v_node.jamming_ratio,
                        next_bw,
                        next_rtt,
                    );
                    let cand = PathState {
                        node_idx: edge.to_idx,
                        is_degraded: next_degraded,
                        relay_hops: next_hops,
                        max_relay_cap: next_cap,
                        is_direct_anchor_root: false,
                        bandwidth_bps: next_bw,
                        rtt_ms: next_rtt,
                        via_entity_id: u_node.entity_id,
                    };

                    if try_insert_state(&mut pareto_states[edge.to_idx], cand) {
                        heap.push(cand);
                    }
                }
            }

            for (local_i, &gi) in group.iter().enumerate() {
                if let Some(st) = pareto_states[local_i]
                    .iter()
                    .max_by(|a, b| a.quality_cmp(b))
                {
                    resolved[gi] = ResolvedLink {
                        link_state: if st.is_degraded {
                            LinkState::Degraded
                        } else {
                            LinkState::Connected
                        },
                        active_relay_hops: st.relay_hops,
                        rtt_ms: st.rtt_ms,
                        effective_bandwidth_bps: st.bandwidth_bps,
                    };
                }
            }
        }

        // 2b. Resolve one-way C2 downlink / guard-channel reachability (`ALPHA` wake-up & `BRAVO` silent RX).
        let mut resolved_downlink: Vec<(bool, u32)> = vec![(false, 0); nodes.len()];
        for (idx, n) in nodes.iter().enumerate() {
            if n.embarked_parent.is_some() {
                continue;
            }
            if !n.power_intact {
                continue;
            }
            if n.is_c2_anchor {
                resolved_downlink[idx] = (true, 0);
                continue;
            }
            if resolved[idx].link_state != LinkState::Lost {
                resolved_downlink[idx] = (true, (resolved[idx].rtt_ms / 2).max(1));
                continue;
            }
            if !n.intact || n.spec.bearers().is_empty() || n.jamming_ratio >= SEVERED_JAMMING_RATIO
            {
                continue;
            }
            let Some(site_v) = n.site else {
                continue;
            };

            let mut best_one_way: Option<u32> = None;
            // Direct one-way Satcom broadcast reception (possible even while RX-only `Alpha`/`Bravo`):
            if site_v.zone == SpaceZoneId::GLOBAL
                && !site_v.is_strictly_underwater
                && n.spec
                    .bearers()
                    .iter()
                    .any(|b| b.kind() == CommsBearerKind::Satcom)
            {
                let sat_one_way = ((SATCOM_GEO_BASE_RTT_MS
                    .saturating_add(jamming_arq_rtt_ms(n.jamming_ratio)))
                    / 2)
                    .max(1);
                best_one_way = Some(sat_one_way);
            }

            // One-hop broadcast from any connected TX-capable same-faction peer/anchor/relay:
            for (u_idx, u_node) in nodes.iter().enumerate() {
                if u_idx == idx
                    || u_node.faction_id != n.faction_id
                    || resolved[u_idx].link_state == LinkState::Lost
                {
                    continue;
                }
                let Some(site_u) = u_node.site else {
                    continue;
                };
                if site_u.zone != site_v.zone {
                    continue;
                }
                let dist_m = site_u.pos.distance_m(site_v.pos);
                let mut cached_los: Option<bool> = None;
                for bu in u_node.spec.bearers() {
                    if bu.kind() == CommsBearerKind::Satcom {
                        continue;
                    }
                    for bv in n.spec.bearers() {
                        if bu.kind() != bv.kind() {
                            continue;
                        }
                        let pair_range = bu.max_range_m().min(bv.max_range_m()) as f64;
                        if dist_m > pair_range || !bearer_medium_compatible(bu.kind(), &site_u, &site_v)
                        {
                            continue;
                        }
                        if bu.requires_los() || bv.requires_los() {
                            let clear = match cached_los {
                                Some(c) => c,
                                None => {
                                    let los = self.env.query_los(
                                        site_u.zone,
                                        site_u.pos,
                                        site_v.zone,
                                        site_v.pos,
                                        sim_time_sec,
                                    )?;
                                    if let Some(tile) = los.first_missing_tile {
                                        missing_dem_tiles.insert(tile);
                                    }
                                    cached_los = Some(los.clear);
                                    los.clear
                                }
                            };
                            if !clear {
                                continue;
                            }
                        }
                        let hop_rtt = hop_rtt_ms(
                            dist_m,
                            bu.kind(),
                            u_node.emcon_level,
                            n.emcon_level,
                            u_node.jamming_ratio,
                            n.jamming_ratio,
                        );
                        let cand = (resolved[u_idx].rtt_ms / 2).saturating_add((hop_rtt / 2).max(1));
                        best_one_way = Some(best_one_way.map_or(cand, |cur| cur.min(cand)));
                    }
                }
            }

            if let Some(ms) = best_one_way {
                resolved_downlink[idx] = (true, ms.max(1));
            }
        }

        // 3. Resolve embarked children via hardwired deck umbilical to their parent carrier.
        for idx in 0..nodes.len() {
            let Some(parent_eid) = nodes[idx].embarked_parent else {
                continue;
            };
            let n = &nodes[idx];
            if let Some(&parent_idx) = eid_to_global_idx.get(&parent_eid) {
                if n.power_intact && n.intact {
                    resolved_downlink[idx] = resolved_downlink[parent_idx];
                }
                let functional = n.intact
                    && !n.spec.bearers().is_empty()
                    && emcon_allows_uplink(n.emcon_level)
                    && n.jamming_ratio < SEVERED_JAMMING_RATIO;
                if !functional {
                    continue;
                }
                let parent_res = resolved[parent_idx];
                if parent_res.link_state != LinkState::Lost {
                    let own_bw: u64 = n
                        .spec
                        .bearers()
                        .iter()
                        .map(|b| {
                            scale_bearer_bandwidth(
                                b.max_bandwidth_bps(),
                                n.emcon_level,
                                n.jamming_ratio,
                            )
                        })
                        .max()
                        .unwrap_or(0);
                    let bw = own_bw.min(parent_res.effective_bandwidth_bps);
                    if bw > 0 {
                        let degraded = classify_degraded(
                            parent_res.link_state == LinkState::Degraded,
                            n.emcon_level,
                            n.jamming_ratio,
                            bw,
                            parent_res.rtt_ms,
                        );
                        resolved[idx] = ResolvedLink {
                            link_state: if degraded {
                                LinkState::Degraded
                            } else {
                                LinkState::Connected
                            },
                            active_relay_hops: parent_res.active_relay_hops,
                            rtt_ms: parent_res.rtt_ms,
                            effective_bandwidth_bps: bw,
                        };
                    }
                }
            }
        }

        // 4. Evaluate PNT/GNSS satellite lock, commit runtime fields & emit Stage 2 events
        // in strictly ascending EntityId order.
        let mut resolved_gnss = vec![false; nodes.len()];
        for (idx, n) in nodes.iter().enumerate() {
            if n.embarked_parent.is_some() {
                continue;
            }
            if !n.power_intact || n.jamming_ratio >= DEGRADED_JAMMING_RATIO {
                resolved_gnss[idx] = false;
                continue;
            }
            resolved_gnss[idx] = match n.site {
                Some(site) => {
                    site.env_gnss_available
                        && !self
                            .gnss_denial_zones
                            .values()
                            .any(|z| z.contains(site.zone, site.pos))
                }
                None => true,
            };
        }
        // Embarked children align INS/GNSS lock to their parent carrier's deck reference:
        for (idx, n) in nodes.iter().enumerate() {
            let Some(parent_eid) = n.embarked_parent else {
                continue;
            };
            if n.power_intact && n.jamming_ratio < DEGRADED_JAMMING_RATIO {
                if let Some(&p_idx) = eid_to_global_idx.get(&parent_eid) {
                    resolved_gnss[idx] = resolved_gnss[p_idx];
                }
            }
        }

        let mut link_events = Vec::new();
        for (idx, n) in nodes.iter().enumerate() {
            let res = resolved[idx];
            let (dl_ok, dl_ms) = resolved_downlink[idx];
            let gnss_locked = resolved_gnss[idx];
            if let Ok(mut comms) = self.ecs.get::<&mut CommsRuntimeComponent>(n.handle) {
                comms.link_state = res.link_state;
                comms.comms_lost_ticks = if res.link_state == LinkState::Lost {
                    comms.comms_lost_ticks.saturating_add(1)
                } else {
                    0
                };
                comms.active_relay_hops = res.active_relay_hops;
                comms.rtt_ms = res.rtt_ms;
                comms.effective_bandwidth_bps = res.effective_bandwidth_bps;
                comms.downlink_rx_available = dl_ok;
                comms.downlink_one_way_ms = dl_ms;
                comms.gnss_locked = gnss_locked;
                if n.embarked_parent.is_some() {
                    comms.gnss_drift_offset_ecef = [0.0, 0.0, 0.0];
                }
            }
            if res.link_state != n.prev_link_state {
                link_events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Rule,
                    FactPayload::CommsLinkChanged {
                        entity_id: n.entity_id,
                        previous: n.prev_link_state,
                        current: res.link_state,
                        active_relay_hops: res.active_relay_hops,
                    },
                ));
            }
            if gnss_locked != n.prev_gnss_locked {
                link_events.push((
                    SyncTier::Tactical,
                    EventSourceKind::Rule,
                    FactPayload::GnssLockChanged {
                        entity_id: n.entity_id,
                        gnss_locked,
                    },
                ));
            }
        }

        Ok(Stage2Outcome {
            missing_dem_tiles,
            link_events,
        })
    }
}
