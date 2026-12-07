//! Orthogonal composite military symbology renderer (`REQUIREMENTS.md §3.2`,
//! `DOMAIN_AND_DATA_MODEL.md §3.4`, Step `1.3c.3`).
//!
//! Renders symbols dynamically from `Affiliation` × `BattleDimension` × `EchelonLevel` ×
//! `InfoKind` (solid `Actual`, dashed `Observed/Estimated` + `ImpactZone` error ellipse,
//! faded `Historical` ghost) × `LinkState` × `ActiveControlMode` × health bar × velocity vector.

use eframe::egui::{self, Color32, CornerRadius, FontId, Pos2, Rect, Stroke, Vec2};
use our_session_net::wire::pb;
use our_spatial::LocalEnuFrame;

use crate::i18n::{I18nCatalog, Lang};
use crate::state::{ClusterViewEntry, EntityViewEntry};

/// Map `(affiliation, info_kind)` to accessible high-contrast tactical palette with opacity fade
/// for stale `Historical` ghosts.
pub fn affiliation_color(affiliation: i32, info_kind: i32) -> Color32 {
    let alpha = if info_kind == pb::InfoKind::Historical as i32 {
        115
    } else {
        240
    };
    match pb::Affiliation::try_from(affiliation) {
        Ok(pb::Affiliation::Friendly) => Color32::from_rgba_unmultiplied(70, 185, 255, alpha),
        Ok(pb::Affiliation::Hostile) | Ok(pb::Affiliation::Assumed) => {
            Color32::from_rgba_unmultiplied(255, 85, 85, alpha)
        }
        Ok(pb::Affiliation::Neutral) => Color32::from_rgba_unmultiplied(90, 220, 130, alpha),
        Ok(pb::Affiliation::Simulated) => Color32::from_rgba_unmultiplied(220, 110, 240, alpha),
        _ => Color32::from_rgba_unmultiplied(255, 200, 75, alpha),
    }
}

/// Echelon symbol marker text rendered above the main unit frame.
pub fn echelon_marker(echelon: i32) -> &'static str {
    match pb::EchelonLevel::try_from(echelon) {
        Ok(pb::EchelonLevel::EchelonSquad) => "*",
        Ok(pb::EchelonLevel::EchelonPlatoon) => "***",
        Ok(pb::EchelonLevel::EchelonCompany) => "|",
        Ok(pb::EchelonLevel::EchelonBattalion) => "||",
        Ok(pb::EchelonLevel::EchelonRegiment) => "|||",
        Ok(pb::EchelonLevel::EchelonBrigade) => "X",
        Ok(pb::EchelonLevel::EchelonDivision) => "XX",
        Ok(pb::EchelonLevel::EchelonCorps) => "XXX",
        Ok(pb::EchelonLevel::EchelonTheater) => "XXXXX",
        _ => "",
    }
}

/// Compact `ControlSlot` controller tag for HUD / symbol badge (`UX §2`).
pub fn control_mode_badge(mode: i32) -> (&'static str, Color32) {
    match pb::ActiveControlMode::try_from(mode) {
        Ok(pb::ActiveControlMode::ControlModeHumanRemote) => {
            ("HUMAN", Color32::from_rgb(80, 240, 255))
        }
        Ok(pb::ActiveControlMode::ControlModeSimulatedOperatorAi) => {
            ("SIM_AI", Color32::from_rgb(190, 140, 255))
        }
        Ok(pb::ActiveControlMode::ControlModeOnboardAi) => {
            ("ONBOARD", Color32::from_rgb(110, 235, 160))
        }
        Ok(pb::ActiveControlMode::ControlModeScriptedBot) => {
            ("BOT", Color32::from_rgb(175, 185, 195))
        }
        _ => ("", Color32::GRAY),
    }
}

/// Localized `ControlSlot` controller tag for HUD / symbol badge (`UX §2`).
pub fn control_mode_badge_localized(
    mode: i32,
    i18n: &I18nCatalog,
    lang: Lang,
) -> (&str, Color32) {
    match pb::ActiveControlMode::try_from(mode) {
        Ok(pb::ActiveControlMode::ControlModeHumanRemote) => {
            (i18n.t(lang, "ctrl_human"), Color32::from_rgb(80, 240, 255))
        }
        Ok(pb::ActiveControlMode::ControlModeSimulatedOperatorAi) => (
            i18n.t(lang, "ctrl_sim_ai"),
            Color32::from_rgb(190, 140, 255),
        ),
        Ok(pb::ActiveControlMode::ControlModeOnboardAi) => (
            i18n.t(lang, "ctrl_onboard"),
            Color32::from_rgb(110, 235, 160),
        ),
        Ok(pb::ActiveControlMode::ControlModeScriptedBot) => {
            (i18n.t(lang, "ctrl_bot"), Color32::from_rgb(175, 185, 195))
        }
        _ => ("", Color32::GRAY),
    }
}

/// Render an individual `ObservedEntity` / `TrackTable` contact at screen position `center`.
#[allow(clippy::too_many_arguments)]
pub fn draw_unit_symbol(
    painter: &egui::Painter,
    center: Pos2,
    unit: &EntityViewEntry,
    selected: bool,
    meters_per_px: f64,
    camera_enu: &LocalEnuFrame,
    i18n: &I18nCatalog,
    lang: Lang,
) {
    let color = affiliation_color(unit.affiliation, unit.info_kind);
    let is_uncertain = matches!(
        pb::InfoKind::try_from(unit.info_kind),
        Ok(pb::InfoKind::Observed) | Ok(pb::InfoKind::Estimated) | Ok(pb::InfoKind::Historical)
    );

    // 1. Render `ImpactZone` confidence error ellipse when present on uncertain tracks.
    if let Some(ref unc) = unit.pos_uncertainty {
        let rx = ((unc.semi_major_m as f64) / meters_per_px).clamp(8.0, 240.0) as f32;
        let ry = ((unc.semi_minor_m as f64) / meters_per_px).clamp(6.0, 240.0) as f32;
        let fill = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 26);
        let stroke = Stroke::new(1.2, Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 150));
        draw_ellipse_dashed(painter, center, rx, ry, unc.orientation_rad, fill, stroke);
    }

    // 2. Render velocity vector arrow in local ENU screen projection.
    let vel_ecef = glam::DVec3::new(
        unit.vel_mps[0] as f64,
        unit.vel_mps[1] as f64,
        unit.vel_mps[2] as f64,
    );
    let speed = vel_ecef.length();
    if speed > 0.5 {
        let e = vel_ecef.dot(camera_enu.east_axis()) as f32;
        let n = vel_ecef.dot(camera_enu.north_axis()) as f32;
        let dir = Vec2::new(e, -n).normalized();
        let arrow_len = ((speed / meters_per_px) * 12.0).clamp(12.0, 42.0) as f32;
        let tip = center + dir * arrow_len;
        painter.line_segment([center, tip], Stroke::new(1.5, color));
    }

    // 3. Draw affiliation frame (Friendly rect, Hostile diamond, Neutral square, Unknown dashed).
    let half = 11.0f32;
    let frame_fill = Color32::from_rgba_unmultiplied(color.r(), color.g(), color.b(), 36);
    let stroke = Stroke::new(if selected { 2.4 } else { 1.6 }, color);
    let is_hostile_diamond = matches!(
        pb::Affiliation::try_from(unit.affiliation),
        Ok(pb::Affiliation::Hostile) | Ok(pb::Affiliation::Assumed) | Ok(pb::Affiliation::Unknown)
    );

    if is_hostile_diamond {
        let pts = vec![
            center + Vec2::new(0.0, -half * 1.15),
            center + Vec2::new(half * 1.15, 0.0),
            center + Vec2::new(0.0, half * 1.15),
            center + Vec2::new(-half * 1.15, 0.0),
        ];
        if is_uncertain {
            painter.add(egui::Shape::convex_polygon(pts.clone(), frame_fill, Stroke::NONE));
            draw_closed_dashed(painter, &pts, stroke);
        } else {
            painter.add(egui::Shape::convex_polygon(pts, frame_fill, stroke));
        }
    } else {
        let rect = Rect::from_center_size(center, Vec2::splat(half * 2.0));
        if is_uncertain {
            painter.rect_filled(rect, CornerRadius::same(2), frame_fill);
            let pts = vec![
                rect.left_top(),
                rect.right_top(),
                rect.right_bottom(),
                rect.left_bottom(),
            ];
            draw_closed_dashed(painter, &pts, stroke);
        } else {
            painter.rect(rect, CornerRadius::same(2), frame_fill, stroke, egui::StrokeKind::Middle);
        }
    }

    // 4. Domain modifier glyph inside frame (Air arch, Ground base bar, Surface wave).
    match pb::BattleDimension::try_from(unit.domain) {
        Ok(pb::BattleDimension::DomainAir) => {
            painter.line_segment(
                [center + Vec2::new(-6.0, -2.0), center + Vec2::new(0.0, -6.0)],
                Stroke::new(1.4, color),
            );
            painter.line_segment(
                [center + Vec2::new(0.0, -6.0), center + Vec2::new(6.0, -2.0)],
                Stroke::new(1.4, color),
            );
        }
        Ok(pb::BattleDimension::DomainGround) => {
            painter.circle_stroke(center, 4.0, Stroke::new(1.3, color));
        }
        Ok(pb::BattleDimension::DomainSurface) | Ok(pb::BattleDimension::DomainSubsurface) => {
            painter.line_segment(
                [center + Vec2::new(-6.0, 3.0), center + Vec2::new(6.0, 3.0)],
                Stroke::new(1.4, color),
            );
        }
        _ => {}
    }

    // 5. Echelon pips & function label.
    let echelon_txt = echelon_marker(unit.echelon);
    if !echelon_txt.is_empty() {
        painter.text(
            center + Vec2::new(0.0, -half - 7.0),
            egui::Align2::CENTER_CENTER,
            echelon_txt,
            FontId::monospace(10.0),
            color,
        );
    }

    let short_id = if unit.key.is_track {
        format!("T#{} ({:.0}%)", unit.key.id, unit.confidence * 100.0)
    } else {
        format!("#{} {}", unit.key.id, compact_fn_code(&unit.function_code))
    };
    painter.text(
        center + Vec2::new(0.0, half + 12.0),
        egui::Align2::CENTER_CENTER,
        short_id,
        FontId::monospace(10.5),
        color,
    );

    // 6. Health bar & Comms / ControlSlot status modifiers for friendly/actual units.
    if !unit.key.is_track {
        let bar_w = 22.0f32;
        let ratio = unit.health_ratio.clamp(0.0, 1.0);
        let bar_rect = Rect::from_min_size(center + Vec2::new(-bar_w * 0.5, half + 3.0), Vec2::new(bar_w, 3.0));
        painter.rect_filled(bar_rect, CornerRadius::ZERO, Color32::from_gray(40));
        let hp_color = if ratio > 0.6 {
            Color32::from_rgb(70, 220, 120)
        } else if ratio > 0.3 {
            Color32::from_rgb(245, 195, 65)
        } else {
            Color32::from_rgb(240, 75, 75)
        };
        let fill_rect = Rect::from_min_size(bar_rect.min, Vec2::new(bar_w * ratio, 3.0));
        painter.rect_filled(fill_rect, CornerRadius::ZERO, hp_color);

        // Broken link alert X vs degraded vs connected dot.
        let link_pos = center + Vec2::new(half + 5.0, -half + 2.0);
        match pb::LinkState::try_from(unit.comms_state) {
            Ok(pb::LinkState::Lost) => {
                painter.text(
                    link_pos,
                    egui::Align2::CENTER_CENTER,
                    "X",
                    FontId::monospace(11.0),
                    Color32::from_rgb(255, 65, 65),
                );
            }
            Ok(pb::LinkState::Degraded) => {
                painter.circle_filled(link_pos, 3.2, Color32::from_rgb(255, 185, 50));
            }
            Ok(pb::LinkState::Connected) => {
                painter.circle_filled(link_pos, 2.8, Color32::from_rgb(80, 230, 130));
            }
            _ => {}
        }

        let (badge, badge_col) = control_mode_badge_localized(unit.control_mode, i18n, lang);
        if !badge.is_empty() {
            painter.text(
                center + Vec2::new(half + 6.0, 2.0),
                egui::Align2::LEFT_CENTER,
                badge,
                FontId::monospace(9.5),
                badge_col,
            );
        }
    }

    if selected {
        painter.circle_stroke(
            center,
            half + 6.0,
            Stroke::new(1.6, Color32::from_rgb(255, 240, 120)),
        );
    }
}

/// Render strategic-tier organization cluster marker.
pub fn draw_cluster_symbol(
    painter: &egui::Painter,
    center: Pos2,
    cluster: &ClusterViewEntry,
    meters_per_px: f64,
    i18n: &I18nCatalog,
    lang: Lang,
) {
    let color = Color32::from_rgb(85, 200, 255);
    let disp_px = ((cluster.dispersion_radius_m as f64) / meters_per_px).clamp(16.0, 160.0) as f32;
    painter.circle_stroke(
        center,
        disp_px,
        Stroke::new(1.2, Color32::from_rgba_unmultiplied(85, 200, 255, 110)),
    );
    let rect = Rect::from_center_size(center, Vec2::new(42.0, 24.0));
    painter.rect(
        rect,
        CornerRadius::same(3),
        Color32::from_rgba_unmultiplied(70, 185, 255, 50),
        Stroke::new(2.0, color),
        egui::StrokeKind::Middle,
    );
    painter.text(
        center + Vec2::new(0.0, -19.0),
        egui::Align2::CENTER_CENTER,
        echelon_marker(cluster.echelon),
        FontId::monospace(11.0),
        color,
    );
    let org_str = cluster.org_id.as_u64().to_string();
    let cnt_str = cluster.active_member_count.to_string();
    painter.text(
        center,
        egui::Align2::CENTER_CENTER,
        i18n.tf(
            lang,
            "cluster_label",
            &[("org_id", &org_str), ("count", &cnt_str)],
        ),
        FontId::monospace(10.5),
        Color32::WHITE,
    );
}

/// Data-driven compact label derivation without hardcoding specific unit names.
fn compact_fn_code(code: &str) -> String {
    let leaf = code.rsplit('/').next().unwrap_or(code);
    let mut out: String = leaf.chars().take(10).collect();
    out.make_ascii_uppercase();
    out
}

fn draw_closed_dashed(painter: &egui::Painter, pts: &[Pos2], stroke: Stroke) {
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        let mid1 = a + (b - a) * 0.35;
        let mid2 = a + (b - a) * 0.65;
        painter.line_segment([a, mid1], stroke);
        painter.line_segment([mid2, b], stroke);
    }
}

fn draw_ellipse_dashed(
    painter: &egui::Painter,
    center: Pos2,
    rx: f32,
    ry: f32,
    rot_rad: f32,
    fill: Color32,
    stroke: Stroke,
) {
    const SEGMENTS: usize = 24;
    let cos_r = rot_rad.cos();
    let sin_r = rot_rad.sin();
    let mut pts = Vec::with_capacity(SEGMENTS);
    for i in 0..SEGMENTS {
        let a = (i as f32) * (std::f32::consts::TAU / (SEGMENTS as f32));
        let lx = rx * a.cos();
        let ly = ry * a.sin();
        let gx = lx * cos_r - ly * sin_r;
        let gy = lx * sin_r + ly * cos_r;
        pts.push(center + Vec2::new(gx, -gy));
    }
    painter.add(egui::Shape::convex_polygon(pts.clone(), fill, Stroke::NONE));
    for i in (0..SEGMENTS).step_by(2) {
        painter.line_segment([pts[i], pts[(i + 1) % SEGMENTS]], stroke);
    }
}
