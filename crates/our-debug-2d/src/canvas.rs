//! Interactive 2D Floating Origin ENU Tactical Map Canvas (`ROADMAP.md §1.3c`,
//! `UX_AND_MULTI_ECHELON_OPS.md §2`).
//!
//! Maps global `f64` ECEF coordinates cleanly into local ENU meters (`ecef_to_local_en`)
//! before converting to screen pixels (`f32`), rendering merged coverage polygons (`outer_rings` &
//! `hole_rings`), grid lines, adaptive metric scale bar, and composite `SymbolSpec` entities.

use eframe::egui::{self, Color32, FontId, Pos2, Rect, Sense, Stroke, Vec2};
use our_session_net::wire::pb;
use our_sim_kernel::SyncTier;
use our_spatial::{ecef_to_lla, lla_to_ecef, EcefPos, LlaCoord};

use crate::i18n::{I18nCatalog, Lang};
use crate::session::DebugSessionBridge;
use crate::state::EntityKey;
use crate::symbology::{draw_cluster_symbol, draw_unit_symbol};

/// Linear screen projection derived from a `SandboxViewState` camera extent and viewport rect.
#[derive(Debug, Clone, Copy)]
pub struct CanvasProjection {
    pub rect: Rect,
    pub meters_per_px: f64,
}

impl CanvasProjection {
    pub fn from_rect(rect: Rect, half_extent_m: f64) -> Self {
        let min_half_px = (rect.width().min(rect.height()) * 0.5).max(1.0) as f64;
        Self {
            rect,
            meters_per_px: half_extent_m / min_half_px,
        }
    }

    #[inline]
    pub fn en_to_screen(&self, east_m: f64, north_m: f64) -> Pos2 {
        let c = self.rect.center();
        let dx = (east_m / self.meters_per_px) as f32;
        let dy = (north_m / self.meters_per_px) as f32;
        Pos2::new(c.x + dx, c.y - dy)
    }

    #[inline]
    pub fn screen_to_en(&self, pos: Pos2) -> [f64; 2] {
        let c = self.rect.center();
        let dx = (pos.x - c.x) as f64;
        let dy = (c.y - pos.y) as f64;
        [dx * self.meters_per_px, dy * self.meters_per_px]
    }
}

/// Paint and handle pointer interaction on the central 2D ENU tactical map.
pub fn render_tactical_canvas(
    ui: &mut egui::Ui,
    bridge: &DebugSessionBridge,
    i18n: &I18nCatalog,
    lang: Lang,
    status_toast: &mut Option<String>,
) {
    let desired = ui.available_size().max(Vec2::new(240.0, 240.0));
    let (rect, response) = ui.allocate_exact_size(desired, Sense::click_and_drag());
    let proj = {
        let state = bridge.state().read().expect("state poisoned");
        CanvasProjection::from_rect(rect, state.view_half_extent_m)
    };

    // 1. Handle zoom wheel & drag pan on the ENU tangent plane.
    let mut subscription_dirty = false;
    let scroll_y = ui.input(|i| i.smooth_scroll_delta.y);
    if response.hovered() && scroll_y.abs() > 0.5 {
        let factor = if scroll_y > 0.0 { 0.85 } else { 1.18 };
        if let Ok(mut state) = bridge.state().write() {
            state.view_half_extent_m = (state.view_half_extent_m * factor).clamp(500.0, 6_000_000.0);
            subscription_dirty = true;
        }
    }
    if response.dragged() {
        let delta = response.drag_delta();
        if delta.length_sq() > 0.1 {
            if let Ok(mut state) = bridge.state().write() {
                let d_east = -(delta.x as f64) * proj.meters_per_px;
                let d_north = (delta.y as f64) * proj.meters_per_px;
                let new_center = state.local_en_to_ecef(d_east, d_north);
                let _ = state.set_camera_center_ecef(new_center);
                subscription_dirty = true;
            }
        }
    }
    if subscription_dirty {
        let _ = bridge.sync_subscription_from_state();
    }

    // Snapshot display data briefly while keeping painter lock-free.
    let (displayed, active_tier, camera_enu, anchor_lla, half_extent_m, selected_unit, in_replay) = {
        let guard = bridge.state().read().expect("state poisoned");
        (
            guard.displayed().clone(),
            guard.active_tier,
            guard.camera_enu,
            guard.camera_anchor_lla,
            guard.view_half_extent_m,
            guard.selected_unit,
            guard.is_in_replay_mode(),
        )
    };

    // 2. Hit-test left click (Cluster drill-down in Strategic, or visible Unit/Track selection)
    //    or right-click MoveWaypoints dispatch preserving unit MSL altitude on curved WGS84.
    if response.clicked() {
        if let Some(click_pos) = response.interact_pointer_pos() {
            if active_tier == SyncTier::Strategic && !displayed.clusters.is_empty() {
                let mut hit_cluster: Option<(u64, EcefPos)> = None;
                let mut best_dist_sq = 26.0f32 * 26.0f32;
                for cluster in displayed.clusters.values() {
                    let en = camera_enu.ecef_to_enu_f64(cluster.centroid_ecef);
                    let s = proj.en_to_screen(en.x, en.y);
                    let d_sq = (s - click_pos).length_sq();
                    if d_sq < best_dist_sq {
                        best_dist_sq = d_sq;
                        hit_cluster = Some((cluster.org_id.as_u64(), cluster.centroid_ecef));
                    }
                }
                if let Some((org_id, centroid)) = hit_cluster {
                    if let Ok(mut guard) = bridge.state().write() {
                        let _ = guard.drill_down_to_ecef(
                            format!("ORG {org_id}"),
                            centroid,
                            SyncTier::Operational,
                            80_000.0,
                        );
                    }
                    let _ = bridge.sync_subscription_from_state();
                }
            } else {
                let mut hit: Option<EntityKey> = None;
                let mut best_dist_sq = 20.0f32 * 20.0f32;
                for (key, unit) in &displayed.units {
                    if unit.embarked_in_parent != 0 {
                        continue;
                    }
                    let en = camera_enu.ecef_to_enu_f64(unit.pos_ecef);
                    let s = proj.en_to_screen(en.x, en.y);
                    let d_sq = (s - click_pos).length_sq();
                    if d_sq < best_dist_sq {
                        best_dist_sq = d_sq;
                        hit = Some(*key);
                    }
                }
                if let Ok(mut guard) = bridge.state().write() {
                    guard.selected_unit = hit;
                }
            }
        }
    }

    if response.secondary_clicked() {
        if in_replay {
            *status_toast = Some(i18n.t(lang, "replay_readonly_hint").to_owned());
        } else if let Some(click_pos) = response.interact_pointer_pos() {
            if let Some(sel) = selected_unit {
                if !sel.is_track {
                    let [e, n] = proj.screen_to_en(click_pos);
                    let surface_ecef = camera_enu.enu_f64_to_ecef(glam::DVec3::new(e, n, 0.0));
                    let target_alt_m = displayed
                        .units
                        .get(&sel)
                        .and_then(|u| ecef_to_lla(u.pos_ecef).ok())
                        .map(|lla| lla.alt_m())
                        .unwrap_or(1_500.0);
                    let target = ecef_to_lla(surface_ecef)
                        .and_then(|lla| {
                            LlaCoord::from_degrees(lla.lat_deg(), lla.lon_deg(), target_alt_m)
                        })
                        .map(lla_to_ecef)
                        .unwrap_or(surface_ecef);
                    match bridge.mission_task_waypoints(
                        vec![sel.id],
                        pb::TaskVerb::MoveWaypoints,
                        vec![[target.x(), target.y(), target.z()]],
                        2_500.0,
                        45.0,
                    ) {
                        Ok(seq) => {
                            let id_s = sel.id.to_string();
                            let seq_s = seq.to_string();
                            *status_toast = Some(i18n.tf(
                                lang,
                                "toast_waypoint_dispatched",
                                &[("id", &id_s), ("seq", &seq_s)],
                            ));
                        }
                        Err(err) => {
                            let err_s = err.to_string();
                            *status_toast =
                                Some(i18n.tf(lang, "toast_waypoint_error", &[("err", &err_s)]));
                        }
                    }
                }
            }
        }
    }

    // 3. Paint background, grid, CoverageMerge polygons, clusters/units, and HUD scale bar.
    let painter = ui.painter_at(rect);
    painter.rect_filled(rect, 0.0, Color32::from_rgb(13, 19, 28));
    draw_metric_grid(&painter, proj, half_extent_m);

    // Draw merged CoverageMerge outer rings and explicit interior hole boundaries.
    for gfx in &displayed.graphics {
        let stroke_color = coverage_channel_color(&gfx.channel_id);
        let outline = Stroke::new(1.5, stroke_color);
        for ring in &gfx.outer_rings {
            draw_ecef_closed_ring(&painter, &proj, &camera_enu, ring, outline);
        }
        let hole_stroke = Stroke::new(
            1.4,
            Color32::from_rgba_unmultiplied(255, 165, 90, 210),
        );
        for hole in &gfx.hole_rings {
            draw_ecef_closed_ring(&painter, &proj, &camera_enu, hole, hole_stroke);
        }
    }

    if active_tier == SyncTier::Strategic && !displayed.clusters.is_empty() {
        for cluster in displayed.clusters.values() {
            let en = camera_enu.ecef_to_enu_f64(cluster.centroid_ecef);
            let s = proj.en_to_screen(en.x, en.y);
            draw_cluster_symbol(&painter, s, cluster, proj.meters_per_px, i18n, lang);
        }
    } else {
        for (key, unit) in &displayed.units {
            if unit.embarked_in_parent != 0 {
                continue;
            }
            let en = camera_enu.ecef_to_enu_f64(unit.pos_ecef);
            let s = proj.en_to_screen(en.x, en.y);
            if rect.expand(60.0).contains(s) {
                draw_unit_symbol(
                    &painter,
                    s,
                    unit,
                    selected_unit == Some(*key),
                    proj.meters_per_px,
                    &camera_enu,
                    i18n,
                    lang,
                );
            }
        }
    }

    // Bottom overlay readout: Floating Origin anchor LLA + scale bar + usage hint.
    let lat_s = format!("{:.4}", anchor_lla.lat_deg());
    let lon_s = format!("{:.4}", anchor_lla.lon_deg());
    let ext_s = format!("{:.1}", half_extent_m / 1000.0);
    painter.text(
        rect.left_bottom() + Vec2::new(10.0, -10.0),
        egui::Align2::LEFT_BOTTOM,
        i18n.tf(
            lang,
            "canvas_footer",
            &[("lat", &lat_s), ("lon", &lon_s), ("extent_km", &ext_s)],
        ),
        FontId::monospace(11.0),
        Color32::from_gray(170),
    );
}

fn draw_metric_grid(painter: &egui::Painter, proj: CanvasProjection, half_extent_m: f64) {
    let step_m = pick_grid_step_m(half_extent_m);
    let max_idx = ((half_extent_m * 1.5) / step_m).ceil().min(25.0) as i32;
    let grid_stroke = Stroke::new(1.0, Color32::from_rgba_unmultiplied(60, 82, 108, 70));
    let axis_stroke = Stroke::new(1.2, Color32::from_rgba_unmultiplied(95, 130, 165, 110));

    for i in -max_idx..=max_idx {
        let offset = (i as f64) * step_m;
        let stroke = if i == 0 { axis_stroke } else { grid_stroke };
        let v_top = proj.en_to_screen(offset, half_extent_m * 2.0);
        let v_bot = proj.en_to_screen(offset, -half_extent_m * 2.0);
        painter.line_segment([v_top, v_bot], stroke);

        let h_left = proj.en_to_screen(-half_extent_m * 2.0, offset);
        let h_right = proj.en_to_screen(half_extent_m * 2.0, offset);
        painter.line_segment([h_left, h_right], stroke);
    }
}

fn pick_grid_step_m(half_extent_m: f64) -> f64 {
    let target = (half_extent_m * 2.0) / 8.0;
    for step in [
        100.0, 500.0, 1_000.0, 5_000.0, 10_000.0, 25_000.0, 50_000.0, 100_000.0, 250_000.0,
        500_000.0, 1_000_000.0,
    ] {
        if step >= target {
            return step;
        }
    }
    1_000_000.0
}

fn coverage_channel_color(channel_id: &str) -> Color32 {
    match channel_id {
        "SENSOR" => Color32::from_rgb(55, 205, 240),
        "COMMS" => Color32::from_rgb(80, 225, 145),
        "EM_JAMMING" => Color32::from_rgb(235, 115, 255),
        _ => Color32::from_rgb(255, 175, 70),
    }
}

fn draw_ecef_closed_ring(
    painter: &egui::Painter,
    proj: &CanvasProjection,
    camera_enu: &our_spatial::LocalEnuFrame,
    ring: &[EcefPos],
    stroke: Stroke,
) {
    if ring.len() < 3 {
        return;
    }
    let pts: Vec<Pos2> = ring
        .iter()
        .map(|&p| {
            let en = camera_enu.ecef_to_enu_f64(p);
            proj.en_to_screen(en.x, en.y)
        })
        .collect();
    let mut closed = pts;
    closed.push(closed[0]);
    painter.add(egui::Shape::line(closed, stroke));
}
