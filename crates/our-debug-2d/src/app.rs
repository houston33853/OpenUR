//! Main 2D situational sandbox UI layout (`ROADMAP.md §1.3c`, `UX_AND_MULTI_ECHELON_OPS.md §2–3`).
//!
//! Organizes the pure-presentation `SandboxViewState` into four focused panels, driven 100% by
//! `I18nCatalog` (`zh-TW` / `en-US`) and data-driven `CatalogTemplateEntry` descriptors with zero
//! hardcoded unit IDs, weapon slot names, or test coordinates.

use std::collections::BTreeSet;
use std::time::Duration;

use eframe::egui::{self, Color32, Key, RichText, Stroke};
use our_schema::{BattleDimension, CatalogRegistry};
use our_session_net::wire::{pb, PermissionMask};
use our_sim_kernel::SyncTier;
use our_spatial::{ecef_to_lla, lla_to_ecef, EcefPos, LlaCoord};

use crate::canvas::render_tactical_canvas;
use crate::i18n::{I18nCatalog, Lang};
use crate::session::{ConnectMode, DebugSessionBridge};
use crate::state::EntityKey;
use crate::symbology::control_mode_badge_localized;

/// Lightweight template descriptor extracted from a loaded `CatalogRegistry` so Director spawn
/// and Effector slot menus populate purely from data.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct CatalogTemplateEntry {
    pub logical_id: String,
    pub version: u32,
    pub is_aerial: bool,
    pub has_comms: bool,
    pub effector_slots: Vec<String>,
}

impl CatalogTemplateEntry {
    pub fn from_registry(registry: &CatalogRegistry) -> Vec<Self> {
        registry
            .templates()
            .map(|tpl| {
                let dom = tpl.presentation_spec().symbol().domain;
                let is_aerial = matches!(dom, BattleDimension::Air | BattleDimension::Space);
                let has_comms = tpl.components().comms().is_some();
                let effector_slots = tpl
                    .components()
                    .effectors()
                    .iter()
                    .map(|e| e.slot_id().as_str().to_owned())
                    .collect();
                Self {
                    logical_id: tpl.logical_id().as_str().to_owned(),
                    version: tpl.version(),
                    is_aerial,
                    has_comms,
                    effector_slots,
                }
            })
            .collect()
    }

    pub fn display_label(&self) -> String {
        format!("{}@v{}", self.logical_id, self.version)
    }
}

/// Interactive `eframe` application binding the localized 2D HUD, canvas, and `DebugSessionBridge`.
pub struct SandboxDebugApp {
    bridge: DebugSessionBridge,
    i18n: I18nCatalog,
    lang: Lang,
    catalog_templates: Vec<CatalogTemplateEntry>,
    known_effector_slots: Vec<String>,
    selected_template_idx: usize,
    custom_template_id: String,
    custom_template_aerial: bool,
    spawn_faction_id: u32,
    spawn_c2_anchor: bool,
    manual_throttle: f32,
    manual_yaw_rate: f32,
    manual_climb: f32,
    effector_shooter_id: Option<u64>,
    effector_slot_id: String,
    scrub_tick_draft: u64,
    last_notified_fork_addr: Option<String>,
    status_toast: Option<String>,
}

impl SandboxDebugApp {
    pub fn new(bridge: DebugSessionBridge) -> Self {
        let i18n = I18nCatalog::builtin().expect("builtin zh-TW/en-US locale packs must be valid");
        Self::with_options(bridge, i18n, Lang::ZhTw, Vec::new())
    }

    pub fn with_options(
        bridge: DebugSessionBridge,
        i18n: I18nCatalog,
        lang: Lang,
        catalog_templates: Vec<CatalogTemplateEntry>,
    ) -> Self {
        let own_faction = bridge.meta().faction_id.max(1);
        let mut slot_set = BTreeSet::new();
        for t in &catalog_templates {
            for s in &t.effector_slots {
                slot_set.insert(s.clone());
            }
        }
        let known_effector_slots: Vec<String> = slot_set.into_iter().collect();
        let initial_slot = known_effector_slots.first().cloned().unwrap_or_default();
        let default_anchor = catalog_templates.first().is_some_and(|t| t.has_comms);

        Self {
            bridge,
            i18n,
            lang,
            catalog_templates,
            known_effector_slots,
            selected_template_idx: 0,
            custom_template_id: String::new(),
            custom_template_aerial: true,
            spawn_faction_id: own_faction,
            spawn_c2_anchor: default_anchor,
            manual_throttle: 0.5,
            manual_yaw_rate: 0.0,
            manual_climb: 0.0,
            effector_shooter_id: None,
            effector_slot_id: initial_slot,
            scrub_tick_draft: 0,
            last_notified_fork_addr: None,
            status_toast: None,
        }
    }

    fn set_toast(&mut self, msg: impl Into<String>) {
        self.status_toast = Some(msg.into());
    }

    fn render_top_hud(&mut self, ui: &mut egui::Ui) {
        let (
            server_tick,
            actual_speed,
            requested_speed,
            is_paused,
            is_frozen,
            in_replay,
            active_tier,
            top_bookmark,
            last_lease_notice,
        ) = {
            let state = self.bridge.state().read().expect("state poisoned");
            (
                state.live.server_tick,
                state.live.actual_speed,
                state.live.requested_speed,
                state.live.is_paused,
                state.is_presentation_frozen(),
                state.is_in_replay_mode(),
                state.active_tier,
                state.bookmark_stack.last().map(|b| b.name.clone()),
                state.live.last_lease_notice.clone(),
            )
        };
        let meta = self.bridge.meta().clone();
        let lang = self.lang;

        ui.horizontal_wrapped(|ui| {
            // Instant zero-restart language pack toggle (`繁中 | EN`).
            ui.selectable_value(&mut self.lang, Lang::ZhTw, "繁中");
            ui.selectable_value(&mut self.lang, Lang::EnUs, "EN");
            ui.separator();

            let sid_s = meta.session_id.to_string();
            let fid_s = meta.faction_id.to_string();
            let addr_s = meta.server_addr.to_string();
            let tick_s = server_tick.to_string();
            ui.label(
                RichText::new(self.i18n.tf(
                    lang,
                    "hud_session_badge",
                    &[
                        ("session_id", &sid_s),
                        ("faction_id", &fid_s),
                        ("addr", &addr_s),
                        ("tick", &tick_s),
                    ],
                ))
                .strong(),
            );
            if meta.permissions.contains(PermissionMask::DIRECTING) {
                ui.colored_label(
                    Color32::from_rgb(245, 190, 90),
                    self.i18n.t(lang, "hud_director_badge"),
                );
            }
            ui.separator();

            // While viewing historical `ReplayTime`, disable live room clock mutations so the
            // operator uses the dedicated bottom `ReplayTime` speed bar (`AC-023`).
            ui.add_enabled_ui(!in_replay, |ui| {
                let pause_label = if is_paused {
                    self.i18n.t(lang, "hud_resume")
                } else {
                    self.i18n.t(lang, "hud_pause")
                };
                if ui.button(pause_label).clicked() {
                    if let Err(err) = self.bridge.set_time_scale(!is_paused, requested_speed) {
                        self.set_toast(err.to_string());
                    }
                }
                let spd_s = format!("{actual_speed:.2}");
                ui.label(self.i18n.tf(lang, "hud_speed", &[("speed", &spd_s)]));
                for spd in [0.5_f32, 1.0, 4.0, 16.0] {
                    let selected = !is_paused && (requested_speed - spd).abs() < 0.05;
                    if ui.selectable_label(selected, format!("{spd}x")).clicked() {
                        if let Err(err) = self.bridge.set_time_scale(false, spd) {
                            self.set_toast(err.to_string());
                        }
                    }
                }
            });

            ui.separator();
            let freeze_text = if is_frozen {
                RichText::new(self.i18n.t(lang, "hud_frozen_active"))
                    .color(Color32::BLACK)
                    .background_color(Color32::from_rgb(245, 200, 70))
            } else {
                RichText::new(self.i18n.t(lang, "hud_freeze_view"))
            };
            if ui.button(freeze_text).clicked() {
                if let Ok(mut guard) = self.bridge.state().write() {
                    if is_frozen {
                        guard.unfreeze_presentation();
                    } else {
                        guard.freeze_presentation();
                    }
                }
            }

            ui.separator();
            ui.label(self.i18n.t(lang, "hud_tier_label"));
            for (tier, key, default_extent_m) in [
                (SyncTier::Strategic, "tier_strategic", 3_800_000.0_f64),
                (SyncTier::Operational, "tier_operational", 80_000.0_f64),
                (SyncTier::Tactical, "tier_tactical", 25_000.0_f64),
                (SyncTier::Unit, "tier_unit", 4_000.0_f64),
            ] {
                if ui
                    .selectable_label(active_tier == tier, self.i18n.t(lang, key))
                    .clicked()
                {
                    if let Ok(mut guard) = self.bridge.state().write() {
                        guard.active_tier = tier;
                        guard.view_half_extent_m = default_extent_m;
                    }
                    let _ = self.bridge.sync_subscription_from_state();
                }
            }

            if let Some(bm_name) = top_bookmark {
                ui.separator();
                let btn_txt = self
                    .i18n
                    .tf(lang, "hud_return_bookmark", &[("name", &bm_name)]);
                if ui.button(RichText::new(btn_txt).strong()).clicked() {
                    let popped = self
                        .bridge
                        .state()
                        .write()
                        .ok()
                        .and_then(|mut g| g.pop_bookmark());
                    if popped.is_some() {
                        let _ = self.bridge.sync_subscription_from_state();
                    }
                }
            }

            if let Some(notice) = last_lease_notice {
                ui.separator();
                let eid_s = notice.entity_id.to_string();
                let msg = if notice.granted {
                    let tok_s = notice.lease_token.to_string();
                    self.i18n.tf(
                        lang,
                        "hud_lease_granted",
                        &[
                            ("entity_id", &eid_s),
                            ("slot", &notice.slot_id),
                            ("token", &tok_s),
                        ],
                    )
                } else {
                    self.i18n.tf(
                        lang,
                        "hud_lease_rejected",
                        &[
                            ("entity_id", &eid_s),
                            ("slot", &notice.slot_id),
                            ("reason", &notice.reject_reason),
                        ],
                    )
                };
                ui.colored_label(Color32::from_rgb(130, 220, 255), msg);
            }
        });
    }

    fn render_left_panel(&mut self, ui: &mut egui::Ui) {
        let lang = self.lang;
        ui.heading(self.i18n.t(lang, "left_layers_heading"));
        let (mut merge_on, mut l_sensor, mut l_comms, mut l_eff, events, units) = {
            let state = self.bridge.state().read().expect("state poisoned");
            let snap = state.displayed();
            (
                state.enable_coverage_merge,
                state.layer_sensor,
                state.layer_comms,
                state.layer_effectors,
                snap.events.clone(),
                snap.units.clone(),
            )
        };

        let mut layer_changed = false;
        layer_changed |= ui
            .checkbox(&mut merge_on, self.i18n.t(lang, "left_enable_merge"))
            .changed();
        ui.indent("layer_channels", |ui| {
            layer_changed |= ui
                .checkbox(&mut l_sensor, self.i18n.t(lang, "left_layer_sensor"))
                .changed();
            layer_changed |= ui
                .checkbox(&mut l_comms, self.i18n.t(lang, "left_layer_comms"))
                .changed();
            layer_changed |= ui
                .checkbox(&mut l_eff, self.i18n.t(lang, "left_layer_effectors"))
                .changed();
        });
        if layer_changed {
            if let Ok(mut guard) = self.bridge.state().write() {
                guard.enable_coverage_merge = merge_on;
                guard.layer_sensor = l_sensor;
                guard.layer_comms = l_comms;
                guard.layer_effectors = l_eff;
            }
            let _ = self.bridge.sync_subscription_from_state();
        }

        ui.separator();
        let cnt_s = events.len().to_string();
        ui.heading(self.i18n.tf(lang, "left_events_heading", &[("count", &cnt_s)]));
        ui.label(
            RichText::new(self.i18n.t(lang, "left_events_hint"))
                .small()
                .weak(),
        );

        let mut drill_request: Option<(String, EntityKey, EcefPos)> = None;
        egui::ScrollArea::vertical()
            .id_salt("alert_ticker_scroll")
            .show(ui, |ui| {
                for ev in events.iter().rev() {
                    let row_color = if ev.is_alert {
                        Color32::from_rgb(255, 130, 110)
                    } else {
                        Color32::from_rgb(205, 215, 225)
                    };
                    let ev_title = self.i18n.event_label(lang, &ev.event_type);
                    ui.group(|ui| {
                        ui.horizontal(|ui| {
                            let tag = if ev.is_alert {
                                self.i18n.t(lang, "tag_alert")
                            } else {
                                self.i18n.t(lang, "tag_fact")
                            };
                            ui.colored_label(
                                row_color,
                                RichText::new(format!("[{tag} T{}]", ev.tick)).small().strong(),
                            );
                            ui.label(RichText::new(ev_title).small().strong());
                        });
                        let resp = ui.add(
                            egui::Label::new(
                                RichText::new(format!("[t={}] {ev_title}", ev.tick))
                                    .color(row_color)
                                    .small(),
                            )
                            .sense(egui::Sense::click()),
                        );

                        if let Some(eid) = ev.related_entity_id {
                            let target_entry = units
                                .get(&EntityKey {
                                    is_track: false,
                                    id: eid,
                                })
                                .or_else(|| {
                                    units.get(&EntityKey {
                                        is_track: true,
                                        id: eid,
                                    })
                                });
                            if let Some(unit) = target_entry {
                                if resp.double_clicked()
                                    || ui.small_button(self.i18n.t(lang, "btn_drill_unit")).clicked()
                                {
                                    drill_request = Some((
                                        format!("{ev_title} #{eid}"),
                                        unit.key,
                                        unit.pos_ecef,
                                    ));
                                }
                            }
                        }
                    });
                }
            });

        if let Some((bm_name, key, pos)) = drill_request {
            if let Ok(mut guard) = self.bridge.state().write() {
                if guard
                    .drill_down_to_ecef(bm_name, pos, SyncTier::Unit, 4_000.0)
                    .is_ok()
                {
                    guard.selected_unit = Some(key);
                }
            }
            let _ = self.bridge.sync_subscription_from_state();
        }
    }

    fn render_right_panel(&mut self, ui: &mut egui::Ui) {
        let lang = self.lang;
        let meta = self.bridge.meta().clone();
        let (
            selected,
            active_leases,
            requires_fallback,
            units,
            camera_center_ecef,
            bookmark_nonempty,
            in_replay,
        ) = {
            let state = self.bridge.state().read().expect("state poisoned");
            let snap = state.displayed();
            let sel_entry = state
                .selected_unit
                .and_then(|k| snap.units.get(&k).cloned());
            (
                sel_entry,
                state.live.active_leases.clone(),
                state.takeover_requires_speed_fallback(),
                snap.units.clone(),
                state.local_en_to_ecef(0.0, 0.0),
                !state.bookmark_stack.is_empty(),
                state.is_in_replay_mode(),
            )
        };

        ui.heading(self.i18n.t(lang, "right_inspector_heading"));
        if let Some(unit) = selected {
            let kind_tag = if unit.key.is_track {
                self.i18n.t(lang, "inspector_kind_track")
            } else {
                self.i18n.t(lang, "inspector_kind_unit")
            };
            ui.label(
                RichText::new(format!(
                    "{kind_tag} #{} ({})",
                    unit.key.id, unit.function_code
                ))
                .strong(),
            );
            if let Ok(lla) = ecef_to_lla(unit.pos_ecef) {
                let lat_s = format!("{:.4}", lla.lat_deg());
                let lon_s = format!("{:.4}", lla.lon_deg());
                let alt_s = format!("{:.0}", lla.alt_m());
                ui.label(
                    RichText::new(self.i18n.tf(
                        lang,
                        "inspector_lla",
                        &[("lat", &lat_s), ("lon", &lon_s), ("alt", &alt_s)],
                    ))
                    .small(),
                );
            }
            let speed_mps = (unit.vel_mps[0].powi(2)
                + unit.vel_mps[1].powi(2)
                + unit.vel_mps[2].powi(2))
            .sqrt();
            let hp_s = format!("{:.0}", unit.health_ratio * 100.0);
            let spd_s = format!("{speed_mps:.1}");
            let conf_s = format!("{:.0}", unit.confidence * 100.0);
            let tick_s = unit.observed_tick.to_string();
            ui.label(self.i18n.tf(
                lang,
                "inspector_stats",
                &[
                    ("hp", &hp_s),
                    ("speed", &spd_s),
                    ("conf", &conf_s),
                    ("tick", &tick_s),
                ],
            ));
            let (ctrl_tag, ctrl_color) =
                control_mode_badge_localized(unit.control_mode, &self.i18n, lang);
            if !ctrl_tag.is_empty() {
                ui.horizontal(|ui| {
                    ui.label(self.i18n.t(lang, "inspector_control_label"));
                    ui.colored_label(ctrl_color, RichText::new(ctrl_tag).strong());
                });
            }

            ui.separator();
            if in_replay {
                ui.colored_label(
                    Color32::from_rgb(120, 225, 255),
                    self.i18n.t(lang, "replay_readonly_hint"),
                );
            } else if !unit.key.is_track {
                let unit_alt_m = ecef_to_lla(unit.pos_ecef)
                    .map(|l| l.alt_m())
                    .unwrap_or(1_500.0);
                self.render_own_unit_controls(
                    ui,
                    unit.key.id,
                    unit_alt_m,
                    &active_leases,
                    requires_fallback,
                    camera_center_ecef,
                    bookmark_nonempty,
                );
            } else {
                self.render_track_engagement_controls(ui, unit.key.id, &units);
            }
        } else {
            ui.label(
                RichText::new(self.i18n.t(lang, "inspector_empty_hint"))
                    .weak()
                    .small(),
            );
        }

        if meta.permissions.contains(PermissionMask::DIRECTING) && !in_replay {
            ui.separator();
            self.render_director_panel(ui, &meta, camera_center_ecef);
        }

        if let Some(toast) = &self.status_toast {
            ui.separator();
            ui.colored_label(Color32::from_rgb(160, 230, 175), toast);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn render_own_unit_controls(
        &mut self,
        ui: &mut egui::Ui,
        entity_id: u64,
        unit_alt_m: f64,
        active_leases: &std::collections::BTreeMap<(u64, String), u64>,
        requires_fallback: bool,
        camera_center_ecef: EcefPos,
        bookmark_nonempty: bool,
    ) {
        let lang = self.lang;
        let slot_id = "flight_primary";
        ui.label(RichText::new(self.i18n.t(lang, "ctrl_section_title")).strong());
        if let Some(&token) = active_leases.get(&(entity_id, slot_id.to_owned())) {
            let tok_s = token.to_string();
            ui.colored_label(
                Color32::from_rgb(90, 240, 255),
                self.i18n.tf(lang, "ctrl_lease_active", &[("token", &tok_s)]),
            );
            ui.add(
                egui::Slider::new(&mut self.manual_throttle, -1.0..=1.0)
                    .text(self.i18n.t(lang, "ctrl_slider_throttle")),
            );
            ui.add(
                egui::Slider::new(&mut self.manual_yaw_rate, -1.5..=1.5)
                    .text(self.i18n.t(lang, "ctrl_slider_yaw")),
            );
            ui.add(
                egui::Slider::new(&mut self.manual_climb, -15.0..=15.0)
                    .text(self.i18n.t(lang, "ctrl_slider_climb")),
            );
            ui.horizontal(|ui| {
                if ui.button(self.i18n.t(lang, "btn_send_stick")).clicked() {
                    if let Err(err) = self.bridge.send_control_input(
                        entity_id,
                        slot_id,
                        token,
                        self.manual_throttle,
                        self.manual_yaw_rate,
                        self.manual_climb,
                    ) {
                        self.set_toast(err.to_string());
                    }
                }
                if ui.button(self.i18n.t(lang, "btn_release_lease")).clicked() {
                    let _ = self.bridge.release_lease(entity_id, slot_id, token);
                }
            });
            if bookmark_nonempty
                && ui
                    .button(self.i18n.t(lang, "btn_release_and_return"))
                    .clicked()
            {
                let _ = self.bridge.release_lease(entity_id, slot_id, token);
                let popped = self
                    .bridge
                    .state()
                    .write()
                    .ok()
                    .and_then(|mut g| g.pop_bookmark());
                if popped.is_some() {
                    let _ = self.bridge.sync_subscription_from_state();
                }
            }
        } else if requires_fallback {
            ui.colored_label(
                Color32::from_rgb(255, 195, 75),
                self.i18n.t(lang, "ctrl_speed_guard_warn"),
            );
            if ui
                .button(self.i18n.t(lang, "btn_emergency_takeover"))
                .clicked()
            {
                let _ = self.bridge.set_time_scale(false, 1.0);
                if let Err(err) = self.bridge.acquire_lease(entity_id, slot_id) {
                    self.set_toast(err.to_string());
                }
            }
        } else if ui.button(self.i18n.t(lang, "btn_takeover_slot")).clicked() {
            if let Err(err) = self.bridge.acquire_lease(entity_id, slot_id) {
                self.set_toast(err.to_string());
            }
        }

        ui.separator();
        ui.label(RichText::new(self.i18n.t(lang, "posture_emcon_title")).strong());
        ui.horizontal_wrapped(|ui| {
            for (posture, key) in [
                (pb::PostureState::PostureTransit, "posture_transit"),
                (pb::PostureState::PostureCombat, "posture_combat"),
                (pb::PostureState::PostureStealth, "posture_stealth"),
                (pb::PostureState::PostureDeploying, "posture_deploying"),
            ] {
                if ui.small_button(self.i18n.t(lang, key)).clicked() {
                    if let Err(err) = self.bridge.set_posture(entity_id, posture) {
                        self.set_toast(err.to_string());
                    }
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            for (emcon, key) in [
                (pb::EmconLevel::Alpha, "emcon_alpha"),
                (pb::EmconLevel::Bravo, "emcon_bravo"),
                (pb::EmconLevel::Charlie, "emcon_charlie"),
                (pb::EmconLevel::Delta, "emcon_delta"),
            ] {
                if ui.small_button(self.i18n.t(lang, key)).clicked() {
                    if let Err(err) = self.bridge.set_emcon(entity_id, emcon) {
                        self.set_toast(err.to_string());
                    }
                }
            }
        });

        ui.separator();
        ui.label(RichText::new(self.i18n.t(lang, "mission_tasks_title")).strong());
        ui.horizontal_wrapped(|ui| {
            let wp_ecef = ecef_with_msl_alt(camera_center_ecef, unit_alt_m);
            let wp = [wp_ecef.x(), wp_ecef.y(), wp_ecef.z()];
            for (verb, key) in [
                (pb::TaskVerb::PatrolCap, "task_patrol_cap"),
                (pb::TaskVerb::ReconZone, "task_recon_zone"),
                (pb::TaskVerb::ReturnToBase, "task_rtb"),
            ] {
                if ui.small_button(self.i18n.t(lang, key)).clicked() {
                    if let Err(err) = self.bridge.mission_task_waypoints(
                        vec![entity_id],
                        verb,
                        vec![wp],
                        4_000.0,
                        45.0,
                    ) {
                        self.set_toast(err.to_string());
                    }
                }
            }
        });
    }

    fn render_track_engagement_controls(
        &mut self,
        ui: &mut egui::Ui,
        track_id: u64,
        units: &std::collections::BTreeMap<EntityKey, crate::state::EntityViewEntry>,
    ) {
        let lang = self.lang;
        ui.label(RichText::new(self.i18n.t(lang, "engage_track_title")).strong());
        let own_ids: Vec<u64> = units
            .values()
            .filter(|u| !u.key.is_track)
            .map(|u| u.key.id)
            .collect();
        if let Some(&first_id) = own_ids.first() {
            let shooter_id = self
                .effector_shooter_id
                .filter(|id| own_ids.contains(id))
                .unwrap_or(first_id);
            self.effector_shooter_id = Some(shooter_id);

            ui.horizontal(|ui| {
                ui.label(self.i18n.t(lang, "engage_shooter_label"));
                egui::ComboBox::from_id_salt("effector_shooter_select")
                    .selected_text(format!("#{shooter_id}"))
                    .show_ui(ui, |ui| {
                        for id in &own_ids {
                            ui.selectable_value(
                                &mut self.effector_shooter_id,
                                Some(*id),
                                format!("#{id}"),
                            );
                        }
                    });
            });

            if !self.known_effector_slots.is_empty() {
                ui.horizontal_wrapped(|ui| {
                    for slot_opt in &self.known_effector_slots {
                        if ui
                            .selectable_label(&self.effector_slot_id == slot_opt, slot_opt)
                            .clicked()
                        {
                            self.effector_slot_id.clone_from(slot_opt);
                        }
                    }
                });
            }

            ui.horizontal(|ui| {
                ui.label(self.i18n.t(lang, "engage_slot_label"));
                ui.add(
                    egui::TextEdit::singleline(&mut self.effector_slot_id).desired_width(135.0),
                );
            });

            let tid_s = track_id.to_string();
            let btn_label = self.i18n.tf(
                lang,
                "btn_trigger_effector",
                &[("slot", &self.effector_slot_id), ("track_id", &tid_s)],
            );
            if ui.button(btn_label).clicked() {
                let slot = self.effector_slot_id.trim().to_owned();
                if slot.is_empty() {
                    self.set_toast(self.i18n.t(lang, "toast_empty_slot").to_owned());
                } else {
                    match self.bridge.trigger_effector_track(shooter_id, &slot, track_id) {
                        Ok(seq) => {
                            let seq_s = seq.to_string();
                            let msg = self.i18n.tf(
                                lang,
                                "toast_effector_triggered",
                                &[("slot", &slot), ("seq", &seq_s)],
                            );
                            self.set_toast(msg);
                        }
                        Err(err) => self.set_toast(err.to_string()),
                    }
                }
            }
        } else {
            ui.label(
                RichText::new(self.i18n.t(lang, "engage_no_own_unit"))
                    .weak()
                    .small(),
            );
        }
    }

    fn render_director_panel(
        &mut self,
        ui: &mut egui::Ui,
        meta: &crate::session::SessionMeta,
        camera_center_ecef: EcefPos,
    ) {
        let lang = self.lang;
        ui.label(RichText::new(self.i18n.t(lang, "director_title")).strong());

        let (logical_id, version, is_aerial, has_comms) = if !self.catalog_templates.is_empty() {
            let idx = self
                .selected_template_idx
                .min(self.catalog_templates.len() - 1);
            self.selected_template_idx = idx;
            let selected_label = self.catalog_templates[idx].display_label();

            ui.horizontal(|ui| {
                ui.label(self.i18n.t(lang, "director_template_label"));
                egui::ComboBox::from_id_salt("director_template_combo")
                    .selected_text(selected_label)
                    .show_ui(ui, |ui| {
                        for (i, tpl) in self.catalog_templates.iter().enumerate() {
                            if ui
                                .selectable_value(
                                    &mut self.selected_template_idx,
                                    i,
                                    tpl.display_label(),
                                )
                                .changed()
                            {
                                self.spawn_c2_anchor = tpl.has_comms;
                            }
                        }
                    });
            });
            let cur = &self.catalog_templates[self.selected_template_idx];
            if !cur.has_comms {
                self.spawn_c2_anchor = false;
            }
            (
                cur.logical_id.clone(),
                Some(cur.version),
                cur.is_aerial,
                cur.has_comms,
            )
        } else {
            ui.horizontal(|ui| {
                ui.label(self.i18n.t(lang, "director_template_label"));
                ui.add(
                    egui::TextEdit::singleline(&mut self.custom_template_id).desired_width(160.0),
                );
            });
            ui.checkbox(
                &mut self.custom_template_aerial,
                self.i18n.t(lang, "director_aerial_check"),
            );
            (
                self.custom_template_id.trim().to_owned(),
                None,
                self.custom_template_aerial,
                true,
            )
        };

        ui.horizontal(|ui| {
            ui.label(self.i18n.t(lang, "director_faction_label"));
            ui.add(egui::DragValue::new(&mut self.spawn_faction_id).range(1..=16));
            let own = meta.faction_id.max(1);
            let opp = if own == 1 { 2 } else { 1 };
            if ui.small_button(format!("F{own}")).clicked() {
                self.spawn_faction_id = own;
            }
            if ui.small_button(format!("F{opp}")).clicked() {
                self.spawn_faction_id = opp;
            }
        });

        ui.add_enabled(
            has_comms,
            egui::Checkbox::new(
                &mut self.spawn_c2_anchor,
                self.i18n.t(lang, "director_c2_anchor_check"),
            ),
        );

        if ui
            .button(self.i18n.t(lang, "btn_director_spawn"))
            .clicked()
        {
            if logical_id.is_empty() {
                self.set_toast(self.i18n.t(lang, "toast_empty_template").to_owned());
            } else {
                let alt_m = if is_aerial { 1_500.0 } else { 0.0 };
                let spawn_ecef = ecef_with_msl_alt(camera_center_ecef, alt_m);
                let pos = [spawn_ecef.x(), spawn_ecef.y(), spawn_ecef.z()];
                if let Err(err) = self.bridge.spawn_entity_director_version(
                    &logical_id,
                    version,
                    self.spawn_faction_id,
                    pos,
                    self.spawn_c2_anchor && has_comms,
                ) {
                    self.set_toast(err.to_string());
                }
            }
        }

        let selected_own_id = self
            .bridge
            .state()
            .read()
            .ok()
            .and_then(|g| g.selected_unit)
            .filter(|k| !k.is_track)
            .map(|k| k.id);
        if let Some(eid) = selected_own_id {
            ui.horizontal(|ui| {
                if ui
                    .small_button(self.i18n.t(lang, "btn_inject_jamming"))
                    .clicked()
                {
                    if let Err(err) = self.bridge.set_jamming_director(eid, 1.0) {
                        self.set_toast(err.to_string());
                    }
                }
                if ui
                    .small_button(self.i18n.t(lang, "btn_clear_jamming"))
                    .clicked()
                {
                    if let Err(err) = self.bridge.set_jamming_director(eid, 0.0) {
                        self.set_toast(err.to_string());
                    }
                }
            });
        }
    }

    fn render_bottom_replay_bar(&mut self, ui: &mut egui::Ui) {
        let lang = self.lang;
        let (replay_status, chapters, fork_notice, anchor_lla, half_extent_m) = {
            let state = self.bridge.state().read().expect("state poisoned");
            (
                state.replay_status.clone(),
                state.chapters.clone(),
                state.last_fork_notice.clone(),
                state.camera_anchor_lla,
                state.view_half_extent_m,
            )
        };

        if let Some(ref reason) = replay_status.last_reject_reason {
            let msg = self
                .i18n
                .tf(lang, "toast_replay_rejected", &[("reason", reason)]);
            self.set_toast(msg);
            if let Ok(mut g) = self.bridge.state().write() {
                g.replay_status.last_reject_reason = None;
            }
        }

        if let Some(ref fk) = fork_notice {
            if fk.accepted && self.last_notified_fork_addr.as_deref() != Some(&fk.quic_addr) {
                self.last_notified_fork_addr = Some(fk.quic_addr.clone());
                let t_s = fk.forked_tick.to_string();
                let msg = self.i18n.tf(
                    lang,
                    "toast_fork_ready",
                    &[
                        ("name", &fk.session_name),
                        ("tick", &t_s),
                        ("addr", &fk.quic_addr),
                    ],
                );
                self.set_toast(msg);
            } else if !fk.accepted && !fk.reject_reason.is_empty() {
                let msg = self
                    .i18n
                    .tf(lang, "toast_fork_rejected", &[("reason", &fk.reject_reason)]);
                self.set_toast(msg);
                if let Ok(mut g) = self.bridge.state().write() {
                    if let Some(ref mut n) = g.last_fork_notice {
                        n.reject_reason.clear();
                    }
                }
            }
        }

        let earliest = replay_status.earliest_available_tick;
        let latest = replay_status.latest_available_tick.max(earliest);
        let active_tick = if replay_status.in_replay_mode {
            replay_status.replay_tick.clamp(earliest, latest)
        } else {
            latest
        };
        self.scrub_tick_draft = active_tick;

        let mut join_fork_target: Option<(std::net::SocketAddr, String, u64)> = None;

        ui.horizontal_wrapped(|ui| {
            if replay_status.in_replay_mode {
                let t_s = replay_status.replay_tick.to_string();
                let spd_s = format!("{:.1}", replay_status.replay_speed);
                let badge = self.i18n.tf(
                    lang,
                    "replay_bar_replay_badge",
                    &[("tick", &t_s), ("speed", &spd_s)],
                );
                ui.colored_label(
                    Color32::from_rgb(95, 225, 255),
                    RichText::new(badge).strong(),
                );
                if ui
                    .button(RichText::new(self.i18n.t(lang, "replay_btn_catchup")).strong())
                    .clicked()
                {
                    if let Err(err) = self.bridge.replay_seek(false, latest, 1.0) {
                        self.set_toast(err.to_string());
                    }
                }
            } else {
                ui.colored_label(
                    Color32::from_rgb(120, 235, 145),
                    RichText::new(self.i18n.t(lang, "replay_bar_live_badge")).strong(),
                );
                if ui.button(self.i18n.t(lang, "replay_btn_enter")).clicked() {
                    let jump_back = latest.saturating_sub(200).max(earliest);
                    if let Err(err) = self.bridge.replay_seek(true, jump_back, 0.0) {
                        self.set_toast(err.to_string());
                    }
                }
            }

            ui.separator();
            let slider_resp = ui.add(
                egui::Slider::new(&mut self.scrub_tick_draft, earliest..=latest)
                    .show_value(true),
            );
            if slider_resp.changed() {
                let spd = if replay_status.in_replay_mode {
                    replay_status.replay_speed
                } else {
                    0.0
                };
                if let Err(err) = self.bridge.replay_seek(true, self.scrub_tick_draft, spd) {
                    self.set_toast(err.to_string());
                }
            }

            for (spd, label) in [(0.0_f32, "⏸ 0x"), (1.0, "1x"), (4.0, "4x"), (16.0, "16x")] {
                let selected = replay_status.in_replay_mode
                    && (replay_status.replay_speed - spd).abs() < 0.05;
                if ui.selectable_label(selected, label).clicked() {
                    let target = if replay_status.in_replay_mode {
                        replay_status.replay_tick
                    } else {
                        latest.saturating_sub(200).max(earliest)
                    };
                    if let Err(err) = self.bridge.replay_seek(true, target, spd) {
                        self.set_toast(err.to_string());
                    }
                }
            }

            ui.separator();
            ui.label(self.i18n.t(lang, "replay_chapter_label"));
            let mut jump_chapter_tick: Option<u64> = None;
            let selected_chapter_txt = if chapters.is_empty() {
                self.i18n.t(lang, "replay_chapter_none").to_owned()
            } else {
                format!("({})", chapters.len())
            };
            egui::ComboBox::from_id_salt("replay_chapter_combo")
                .selected_text(selected_chapter_txt)
                .show_ui(ui, |ui| {
                    for ch in chapters.iter().rev() {
                        if ch.tick < earliest || ch.tick > latest {
                            continue;
                        }
                        let ev_lbl = self.i18n.event_label(lang, &ch.event_type);
                        let item = match ch.related_entity_id {
                            Some(eid) => format!("[T{}] {} #{}", ch.tick, ev_lbl, eid),
                            None => format!("[T{}] {}", ch.tick, ev_lbl),
                        };
                        if ui.selectable_label(false, item).clicked() {
                            jump_chapter_tick = Some(ch.tick);
                        }
                    }
                });
            if let Some(ch_t) = jump_chapter_tick {
                if let Err(err) = self.bridge.replay_seek(true, ch_t, 0.0) {
                    self.set_toast(err.to_string());
                }
            }

            ui.separator();
            let fork_tick_s = active_tick.to_string();
            let fork_btn = self
                .i18n
                .tf(lang, "replay_btn_fork", &[("tick", &fork_tick_s)]);
            if ui.button(fork_btn).clicked() {
                let name = format!("fork-t{active_tick}");
                if let Err(err) = self.bridge.fork_session(active_tick, &name) {
                    self.set_toast(err.to_string());
                }
            }

            if let Some(ref fk) = fork_notice {
                if fk.accepted {
                    if let Ok(parsed_addr) = fk.quic_addr.parse::<std::net::SocketAddr>() {
                        let join_lbl = self
                            .i18n
                            .tf(lang, "replay_btn_join_fork", &[("addr", &fk.quic_addr)]);
                        if ui
                            .button(
                                RichText::new(join_lbl)
                                    .color(Color32::BLACK)
                                    .background_color(Color32::from_rgb(130, 235, 190)),
                            )
                            .clicked()
                        {
                            join_fork_target =
                                Some((parsed_addr, fk.cert_sha256.clone(), fk.forked_tick));
                        }
                    }
                }
            }
        });

        if let Some((addr, cert_sha256_hex, forked_tick)) = join_fork_target {
            let preserved_prefs = self.bridge.state().read().ok().map(|st| {
                (
                    st.active_tier,
                    st.enable_coverage_merge,
                    st.layer_sensor,
                    st.layer_comms,
                    st.layer_effectors,
                )
            });
            let meta = self.bridge.meta().clone();
            let mode = ConnectMode::RemotePinned {
                server_addr: addr,
                server_name: "localhost".to_owned(),
                cert_sha256_hex,
                auth_token: meta.auth_token,
                client_id: format!("{}-fork", meta.client_id),
            };
            match DebugSessionBridge::connect_blocking(mode, anchor_lla, half_extent_m) {
                Ok(mut new_bridge) => {
                    if let Some((tier, cov, ls, lc, le)) = preserved_prefs {
                        if let Ok(mut guard) = new_bridge.state().write() {
                            guard.active_tier = tier;
                            guard.enable_coverage_merge = cov;
                            guard.layer_sensor = ls;
                            guard.layer_comms = lc;
                            guard.layer_effectors = le;
                        }
                        let _ = new_bridge.sync_subscription_from_state();
                    }
                    if let Some(embedded) = self.bridge.take_embedded_server() {
                        new_bridge.attach_embedded_server(embedded);
                    }
                    self.bridge = new_bridge;
                    self.last_notified_fork_addr = None;
                    let addr_s = addr.to_string();
                    let t_s = forked_tick.to_string();
                    let msg = self.i18n.tf(
                        lang,
                        "toast_joined_fork",
                        &[("addr", &addr_s), ("tick", &t_s)],
                    );
                    self.set_toast(msg);
                }
                Err(err) => self.set_toast(err.to_string()),
            }
        }
    }

    fn handle_keyboard_shortcuts(&mut self, ctx: &egui::Context) {
        if ctx.egui_wants_keyboard_input() {
            return;
        }
        let (space, w, s, a, d) = ctx.input(|i| {
            (
                i.key_pressed(Key::Space),
                i.key_down(Key::W),
                i.key_down(Key::S),
                i.key_down(Key::A),
                i.key_down(Key::D),
            )
        });
        let replay_snapshot = self.bridge.state().read().ok().map(|st| {
            (
                st.is_in_replay_mode(),
                st.replay_status.replay_tick,
                st.replay_status.replay_speed,
                st.live.is_paused,
                st.live.requested_speed,
            )
        });
        if let Some((in_replay, replay_tick, replay_speed, live_paused, live_speed)) =
            replay_snapshot
        {
            if in_replay {
                // In `ReplayTime` mode, `Space` pauses/resumes local `ReplayTime` (`0.0x <-> 1.0x`)
                // and `W/A/S/D` flight inputs are suppressed (`AC-023`).
                if space {
                    let next_spd = if replay_speed < 0.05 { 1.0 } else { 0.0 };
                    let _ = self.bridge.replay_seek(true, replay_tick, next_spd);
                }
                return;
            }
            if space {
                let _ = self.bridge.set_time_scale(!live_paused, live_speed);
            }
        }
        if !(w || s || a || d) {
            return;
        }
        let lease_target = self.bridge.state().read().ok().and_then(|st| {
            let sel = st.selected_unit.filter(|k| !k.is_track)?;
            st.live
                .active_leases
                .get(&(sel.id, "flight_primary".to_owned()))
                .map(|&tok| (sel.id, tok))
        });
        if let Some((entity_id, token)) = lease_target {
            if w {
                self.manual_throttle = (self.manual_throttle + 0.05).clamp(-1.0, 1.0);
            }
            if s {
                self.manual_throttle = (self.manual_throttle - 0.05).clamp(-1.0, 1.0);
            }
            self.manual_yaw_rate = match (a, d) {
                (true, false) => -0.6,
                (false, true) => 0.6,
                _ => 0.0,
            };
            let _ = self.bridge.send_control_input(
                entity_id,
                "flight_primary",
                token,
                self.manual_throttle,
                self.manual_yaw_rate,
                self.manual_climb,
            );
        }
    }
}

fn ecef_with_msl_alt(pos: EcefPos, alt_m: f64) -> EcefPos {
    ecef_to_lla(pos)
        .and_then(|lla| LlaCoord::from_degrees(lla.lat_deg(), lla.lon_deg(), alt_m))
        .map(lla_to_ecef)
        .unwrap_or(pos)
}

impl eframe::App for SandboxDebugApp {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        ui.ctx().request_repaint_after(Duration::from_millis(33));
        self.handle_keyboard_shortcuts(ui.ctx());

        let (is_frozen, in_replay) = self
            .bridge
            .state()
            .read()
            .map(|s| (s.is_presentation_frozen(), s.is_in_replay_mode()))
            .unwrap_or((false, false));
        let has_analysis = self
            .bridge
            .meta()
            .permissions
            .contains(PermissionMask::ANALYSIS);

        egui::Panel::top("top_hud").show(ui, |ui| {
            self.render_top_hud(ui);
        });

        if has_analysis {
            egui::Panel::bottom("bottom_replay_bar").show(ui, |ui| {
                self.render_bottom_replay_bar(ui);
            });
        }

        egui::Panel::left("left_layers_alerts")
            .default_size(285.0)
            .show(ui, |ui| {
                self.render_left_panel(ui);
            });

        egui::Panel::right("right_inspector")
            .default_size(305.0)
            .show(ui, |ui| {
                self.render_right_panel(ui);
            });

        let lang = self.lang;
        let i18n = self.i18n.clone();
        egui::CentralPanel::default().show(ui, |ui| {
            render_tactical_canvas(ui, &self.bridge, &i18n, lang, &mut self.status_toast);
            if is_frozen {
                let rect = ui.max_rect().shrink(2.0);
                ui.painter().rect_stroke(
                    rect,
                    0.0,
                    Stroke::new(4.0, Color32::from_rgb(245, 200, 70)),
                    egui::StrokeKind::Inside,
                );
            } else if in_replay {
                let rect = ui.max_rect().shrink(2.0);
                ui.painter().rect_stroke(
                    rect,
                    0.0,
                    Stroke::new(4.0, Color32::from_rgb(75, 215, 255)),
                    egui::StrokeKind::Inside,
                );
            }
        });
    }
}
