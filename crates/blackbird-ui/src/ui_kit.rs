// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Reusable engineering UI component kit (`docs/UI_DESIGN.md`).
//!
//! Every panel, dialog, toolbar, and menu item in `blackbird-ui` builds its
//! controls from these helpers so spacing, radii, typography, and dark/light
//! colours come from one authority (`crate::design::Tokens`).

use egui::{
    Align, Align2, Color32, CornerRadius, FontId, Frame, Layout, Margin, Response, RichText,
    Sense, Stroke, Ui, Vec2,
};

use crate::design::{icons, Density, Tokens};

/// Semantic tone for [`status_badge`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BadgeTone {
    Neutral,
    Accent,
    Success,
    Warning,
    Error,
    Modded,
}

impl BadgeTone {
    pub fn colors(self, t: &Tokens) -> (Color32, Color32, Color32) {
        match self {
            BadgeTone::Neutral => (t.bg_raised, t.border, t.text_secondary),
            BadgeTone::Accent => (t.accent_soft, t.accent, t.accent),
            BadgeTone::Success => (t.success.gamma_multiply(0.16), t.success, t.success),
            BadgeTone::Warning => (t.warning.gamma_multiply(0.16), t.warning, t.warning),
            BadgeTone::Error => (t.error.gamma_multiply(0.16), t.error, t.error),
            BadgeTone::Modded => (t.modded.gamma_multiply(0.18), t.modded, t.modded),
        }
    }
}

/// Framed card container using `Tokens::bg_card` and hairline `Tokens::border`.
pub fn card<R>(ui: &mut Ui, t: &Tokens, density: Density, add_contents: impl FnOnce(&mut Ui) -> R) -> R {
    let pad = if density == Density::Compact { 8 } else { 12 };
    Frame::new()
        .fill(t.bg_card)
        .stroke(Stroke::new(1.0, t.border))
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CARD))
        .inner_margin(Margin::same(pad))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            add_contents(ui)
        })
        .inner
}

/// Collapsible card with a persistent open/closed state stored in egui memory.
/// Returns the inner value when open.
pub fn collapsible_card<R>(
    ui: &mut Ui,
    id: impl std::hash::Hash + std::fmt::Debug,
    title: &str,
    default_open: bool,
    t: &Tokens,
    density: Density,
    add_contents: impl FnOnce(&mut Ui) -> R,
) -> Option<R> {
    let state_id = ui.make_persistent_id(id);
    let mut open = ui.ctx().data(|d| d.get_temp::<bool>(state_id)).unwrap_or(default_open);
    let pad = if density == Density::Compact { 8 } else { 11 };

    let res = Frame::new()
        .fill(t.bg_card)
        .stroke(Stroke::new(1.0, t.border))
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CARD))
        .inner_margin(Margin::symmetric(pad, if open { pad } else { pad.saturating_sub(2) }))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            let header_h = if density == Density::Compact { 18.0 } else { 22.0 };
            let (rect, resp) = ui.allocate_exact_size(
                Vec2::new(ui.available_width(), header_h),
                Sense::click(),
            );
            if resp.clicked() {
                open = !open;
                ui.ctx().data_mut(|d| d.insert_temp(state_id, open));
            }
            if resp.hovered() {
                ui.painter().rect_filled(
                    rect.expand2(Vec2::new(4.0, 2.0)),
                    CornerRadius::same(Tokens::RADIUS_CONTROL),
                    t.bg_hover.gamma_multiply(0.5),
                );
            }
            let chevron = if open {
                icons::CHEVRON_DOWN
            } else {
                icons::CHEVRON_RIGHT
            };
            let title_col = if resp.hovered() {
                t.text_primary
            } else {
                t.text_secondary
            };
            ui.painter().text(
                rect.left_center(),
                Align2::LEFT_CENTER,
                chevron,
                FontId::proportional(11.0),
                t.text_muted,
            );
            ui.painter().text(
                rect.left_center() + Vec2::new(14.0, 0.0),
                Align2::LEFT_CENTER,
                title.to_uppercase(),
                FontId::proportional(10.5),
                title_col,
            );
            if open {
                ui.add_space(4.0);
                Some(add_contents(ui))
            } else {
                None
            }
        });
    res.inner
}

/// Primary filled accent button (main CTA: Run, Apply, Open).
pub fn primary_button(ui: &mut Ui, label: &str, t: &Tokens, density: Density) -> Response {
    let h = density.button_height();
    let btn = egui::Button::new(RichText::new(label).color(t.text_on_accent).strong().size(12.0))
        .fill(t.accent)
        .stroke(Stroke::new(1.0, t.accent_hover))
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CONTROL))
        .min_size(Vec2::new(0.0, h));
    ui.add(btn)
}

/// Secondary outlined button for normal actions.
pub fn secondary_button(ui: &mut Ui, label: &str, t: &Tokens, density: Density) -> Response {
    let h = density.button_height();
    let btn = egui::Button::new(RichText::new(label).color(t.text_primary).size(12.0))
        .fill(t.bg_raised)
        .stroke(Stroke::new(1.0, t.border))
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CONTROL))
        .min_size(Vec2::new(0.0, h));
    ui.add(btn)
}

/// Danger button (Stop, Cancel, Delete, Reset).
pub fn danger_button(ui: &mut Ui, label: &str, t: &Tokens, density: Density) -> Response {
    let h = density.button_height();
    let btn = egui::Button::new(RichText::new(label).color(t.error).strong().size(12.0))
        .fill(t.error.gamma_multiply(0.14))
        .stroke(Stroke::new(1.0, t.error.gamma_multiply(0.65)))
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CONTROL))
        .min_size(Vec2::new(0.0, h));
    ui.add(btn)
}

/// Compact ghost icon button (toolbar, panel headers, theme/density toggles).
pub fn ghost_icon_button(
    ui: &mut Ui,
    glyph: &str,
    active: bool,
    tooltip: &str,
    t: &Tokens,
    density: Density,
) -> Response {
    let side = density.button_height();
    let fill = if active {
        t.accent_soft
    } else {
        Color32::TRANSPARENT
    };
    let stroke = if active {
        Stroke::new(1.0, t.accent)
    } else {
        Stroke::NONE
    };
    let fg = if active { t.accent } else { t.text_secondary };
    let btn = egui::Button::new(RichText::new(glyph).color(fg).size(13.0))
        .fill(fill)
        .stroke(stroke)
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CONTROL))
        .min_size(Vec2::new(side, side));
    ui.add(btn).on_hover_text(tooltip)
}

/// Segmented workspace / dock tab with crisp bottom accent bar when active.
pub fn segmented_tab(
    ui: &mut Ui,
    label: &str,
    active: bool,
    tooltip: &str,
    t: &Tokens,
    density: Density,
) -> Response {
    let h = density.button_height();
    let fill = if active {
        t.accent_soft
    } else {
        Color32::TRANSPARENT
    };
    let fg = if active {
        t.text_primary
    } else {
        t.text_secondary
    };
    let mut text = RichText::new(label).color(fg).size(12.0);
    if active {
        text = text.strong();
    }
    let btn = egui::Button::new(text)
        .fill(fill)
        .stroke(Stroke::NONE)
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CONTROL))
        .min_size(Vec2::new(0.0, h));
    let resp = ui.add(btn).on_hover_text(tooltip);
    if active {
        let r = resp.rect;
        ui.painter().rect_filled(
            egui::Rect::from_min_max(
                egui::pos2(r.left() + 6.0, r.bottom() - 2.0),
                egui::pos2(r.right() - 6.0, r.bottom()),
            ),
            CornerRadius::same(1),
            t.accent,
        );
    }
    resp
}

/// Compact pill status badge (e.g. `OK`, `WARN`, `FAIL`, `MODDED`, GPU tier).
pub fn status_badge(ui: &mut Ui, text: &str, tone: BadgeTone, t: &Tokens) -> Response {
    let (bg, border, fg) = tone.colors(t);
    Frame::new()
        .fill(bg)
        .stroke(Stroke::new(1.0, border))
        .corner_radius(CornerRadius::same(Tokens::RADIUS_CONTROL))
        .inner_margin(Margin::symmetric(6, 2))
        .show(ui, |ui| {
            ui.label(RichText::new(text).color(fg).strong().size(10.0))
        })
        .response
}

/// Monospace keyboard shortcut keycap chip (`Ctrl+K`, `F`, `Ctrl+B`).
pub fn keycap(ui: &mut Ui, shortcut: &str, t: &Tokens) {
    if shortcut.is_empty() {
        return;
    }
    Frame::new()
        .fill(t.bg_raised)
        .stroke(Stroke::new(1.0, t.border_strong))
        .corner_radius(CornerRadius::same(3))
        .inner_margin(Margin::symmetric(4, 1))
        .show(ui, |ui| {
            ui.label(
                RichText::new(shortcut)
                    .monospace()
                    .size(10.0)
                    .color(t.text_secondary),
            );
        });
}

/// Label + slider pair that never clips its left edge inside narrow panels.
pub fn property_slider<Num: egui::emath::Numeric>(
    ui: &mut Ui,
    label: &str,
    value: &mut Num,
    range: std::ops::RangeInclusive<Num>,
    suffix: &str,
    t: &Tokens,
) -> Response {
    ui.vertical(|ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        ui.horizontal(|ui| {
            ui.label(RichText::new(label).size(11.5).color(t.text_secondary));
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                let txt = format!("{:.2}{}", value.to_f64(), suffix);
                ui.label(RichText::new(txt).monospace().size(11.0).color(t.text_primary));
            });
        });
        let prev_w = ui.spacing().slider_width;
        ui.spacing_mut().slider_width = (ui.available_width() - 8.0).max(80.0);
        let r = ui.add(egui::Slider::new(value, range).show_value(false));
        ui.spacing_mut().slider_width = prev_w;
        r
    })
    .inner
}

/// Full-width clickable menu or palette row with optional checkmark/icon, label,
/// and right-aligned shortcut keycap.
pub fn menu_item_row(
    ui: &mut Ui,
    label: &str,
    shortcut: &str,
    checked: Option<bool>,
    highlighted: bool,
    t: &Tokens,
) -> Response {
    let h = 24.0;
    let w = ui.available_width().max(180.0);
    let (rect, resp) = ui.allocate_exact_size(Vec2::new(w, h), Sense::click());
    if highlighted || resp.hovered() {
        let fill = if highlighted { t.accent_soft } else { t.bg_hover };
        let stroke = if highlighted {
            Stroke::new(1.0, t.accent)
        } else {
            Stroke::NONE
        };
        ui.painter().rect(
            rect,
            CornerRadius::same(Tokens::RADIUS_CONTROL),
            fill,
            stroke,
            egui::StrokeKind::Inside,
        );
    }
    let mut x = rect.left() + 8.0;
    if let Some(is_on) = checked {
        if is_on {
            ui.painter().text(
                egui::pos2(x, rect.center().y),
                Align2::LEFT_CENTER,
                icons::CHECK,
                FontId::proportional(11.0),
                t.accent,
            );
        }
        x += 16.0;
    }
    let fg = t.text_primary;
    ui.painter().text(
        egui::pos2(x, rect.center().y),
        Align2::LEFT_CENTER,
        label,
        FontId::proportional(12.0),
        fg,
    );
    if !shortcut.is_empty() {
        let chip_font = FontId::monospace(10.0);
        let galley = ui
            .painter()
            .layout_no_wrap(shortcut.to_string(), chip_font.clone(), t.text_secondary);
        let chip_w = galley.size().x + 8.0;
        let chip_h = 16.0;
        let chip_rect = egui::Rect::from_min_size(
            egui::pos2(rect.right() - chip_w - 6.0, rect.center().y - chip_h * 0.5),
            Vec2::new(chip_w, chip_h),
        );
        ui.painter().rect(
            chip_rect,
            CornerRadius::same(3),
            t.bg_raised,
            Stroke::new(1.0, t.border_strong),
            egui::StrokeKind::Inside,
        );
        ui.painter().galley(
            chip_rect.center() - galley.size() * 0.5,
            galley,
            t.text_secondary,
        );
    }
    resp
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn badge_tones_are_distinct_for_status_levels() {
        let t = Tokens::DARK;
        let (_, _, ok) = BadgeTone::Success.colors(&t);
        let (_, _, warn) = BadgeTone::Warning.colors(&t);
        let (_, _, err) = BadgeTone::Error.colors(&t);
        let (_, _, modded) = BadgeTone::Modded.colors(&t);
        assert_eq!(ok, t.success);
        assert_eq!(warn, t.warning);
        assert_eq!(err, t.error);
        assert_eq!(modded, t.modded);
    }
}
