// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Blackbird design system (`docs/UI_DESIGN.md`).
//!
//! One authority for colour grading, elevation, corner radii, spacing,
//! typography, density, and UI scale across both Dark (`Obsidian Pro`) and
//! Light (`Daylight Studio`) themes. Panels read tokens from [`DesignTheme`]
//! and [`Tokens`] instead of inline colour literals.
//!
//! Honesty rule: status colours mean the same thing everywhere — in the
//! HUD, in panels and in receipts. A red gate (validation S2/S4) stays red.

use egui::epaint::Shadow;
use egui::{
    Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, Margin, Stroke, Style,
    TextStyle, Vec2, Visuals,
};

/// Colour tokens for one theme. Both [`Tokens::DARK`] and [`Tokens::LIGHT`]
/// meet WCAG AA contrast for primary text on panels/cards, and popups/palette
/// use opaque [`Tokens::bg_elevated`] so background text never bleeds through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tokens {
    /// Root window background / viewport gutter.
    pub bg_canvas: Color32,
    /// Menu bar, toolbar, status bar chrome.
    pub bg_chrome: Color32,
    /// Docked panel surface (outliner, inspector, bottom dock).
    pub bg_panel: Color32,
    /// Grouped card surface inside panels.
    pub bg_card: Color32,
    /// Raised controls / inputs / inactive tabs.
    pub bg_raised: Color32,
    /// Hovered control fill.
    pub bg_hover: Color32,
    /// Opaque elevated surface for Command Palette, menus, and popups.
    pub bg_elevated: Color32,
    /// 1px hairline separators.
    pub border: Color32,
    /// Stronger rim for cards, focused inputs, and elevated windows.
    pub border_strong: Color32,
    pub text_primary: Color32,
    pub text_secondary: Color32,
    pub text_muted: Color32,
    /// Primary aerospace-blue accent — selection, focus, primary CTAs only.
    pub accent: Color32,
    pub accent_hover: Color32,
    /// Subtle tinted fill behind active rows/tabs/badges.
    pub accent_soft: Color32,
    /// Text drawn on top of filled `accent` buttons.
    pub text_on_accent: Color32,
    pub success: Color32,
    pub warning: Color32,
    pub error: Color32,
    /// Override/wrap active — same amber the receipt badge uses.
    pub modded: Color32,
    /// Solver live state (Solve workspace).
    pub solver_running: Color32,
    /// Elevation drop shadow for menus/palette/windows.
    pub shadow_color: Color32,
    /// Dimming scrim behind modal Command Palette.
    pub modal_scrim: Color32,
}

const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

const fn rgba(r: u8, g: u8, b: u8, a: u8) -> Color32 {
    let pr = ((r as u16 * a as u16 + 127) / 255) as u8;
    let pg = ((g as u16 * a as u16 + 127) / 255) as u8;
    let pb = ((b as u16 * a as u16 + 127) / 255) as u8;
    Color32::from_rgba_premultiplied(pr, pg, pb, a)
}

impl Tokens {
    /// Dark professional theme (`Obsidian Pro`, shipped default).
    pub const DARK: Self = Self {
        bg_canvas: rgb(14, 16, 20),       // #0E1014
        bg_chrome: rgb(19, 22, 27),       // #13161B
        bg_panel: rgb(24, 28, 35),        // #181C23
        bg_card: rgb(30, 35, 44),         // #1E232C
        bg_raised: rgb(37, 43, 54),       // #252B36
        bg_hover: rgb(46, 54, 68),        // #2E3644
        bg_elevated: rgb(28, 32, 41),     // #1C2029 (opaque)
        border: rgb(42, 48, 60),          // #2A303C
        border_strong: rgb(58, 67, 84),   // #3A4354
        text_primary: rgb(230, 234, 240), // #E6EAF0
        text_secondary: rgb(156, 166, 181), // #9CA6B5
        text_muted: rgb(109, 119, 135),   // #6D7787
        accent: rgb(78, 161, 255),        // #4EA1FF
        accent_hover: rgb(107, 179, 255), // #6BB3FF
        accent_soft: rgb(26, 49, 80),     // #1A3150
        text_on_accent: rgb(10, 14, 22),  // high contrast on #4EA1FF
        success: rgb(61, 214, 140),       // #3DD68C
        warning: rgb(245, 166, 35),       // #F5A623
        error: rgb(242, 92, 102),         // #F25C66
        modded: rgb(255, 176, 32),        // #FFB020 — receipt MODDED amber
        solver_running: rgb(78, 161, 255),
        shadow_color: rgba(0, 0, 0, 160),
        modal_scrim: rgba(0, 0, 0, 115),
    };

    /// Light professional theme (`Daylight Studio`).
    pub const LIGHT: Self = Self {
        bg_canvas: rgb(238, 241, 245),    // #EEF1F5
        bg_chrome: rgb(230, 233, 239),    // #E6E9EF
        bg_panel: rgb(255, 255, 255),     // #FFFFFF
        bg_card: rgb(246, 248, 250),      // #F6F8FA
        bg_raised: rgb(235, 238, 242),    // #EBEEF2
        bg_hover: rgb(223, 228, 236),     // #DFE4EC
        bg_elevated: rgb(255, 255, 255),  // #FFFFFF (opaque)
        border: rgb(208, 215, 222),       // #D0D7DE
        border_strong: rgb(177, 187, 200), // #B1BBC8
        text_primary: rgb(23, 26, 33),    // #171A21
        text_secondary: rgb(82, 93, 107), // #525D6B
        text_muted: rgb(122, 133, 148),   // #7A8594
        accent: rgb(11, 102, 214),        // #0B66D6
        accent_hover: rgb(25, 118, 232),  // #1976E8
        accent_soft: rgb(220, 235, 255),  // #DCEBFF
        text_on_accent: rgb(255, 255, 255),
        success: rgb(18, 122, 74),        // #127A4A
        warning: rgb(154, 103, 0),        // #9A6700
        error: rgb(198, 40, 57),          // #C62839
        modded: rgb(154, 103, 0),
        solver_running: rgb(11, 102, 214),
        shadow_color: rgba(15, 23, 42, 42),
        modal_scrim: rgba(15, 23, 42, 55),
    };

    /// Corner radius tokens (4px grid).
    pub const RADIUS_CONTROL: u8 = 4;
    pub const RADIUS_CARD: u8 = 6;
    pub const RADIUS_ELEVATED: u8 = 8;

    /// Elevated shadow for floating windows, menus, and the Command Palette.
    pub fn popup_shadow(&self) -> Shadow {
        Shadow {
            offset: [0, 6],
            blur: 18,
            spread: 0,
            color: self.shadow_color,
        }
    }

    /// Subtle shadow for docked/floating windows.
    pub fn window_shadow(&self) -> Shadow {
        Shadow {
            offset: [0, 8],
            blur: 24,
            spread: 0,
            color: self.shadow_color,
        }
    }

    /// Convenience lookup from [`ThemeKind`].
    pub fn for_kind(kind: ThemeKind) -> Self {
        match kind {
            ThemeKind::Dark => Self::DARK,
            ThemeKind::Light => Self::LIGHT,
        }
    }
}

/// Which token set a [`DesignTheme`] resolves to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum ThemeKind {
    #[default]
    Dark,
    Light,
}

impl ThemeKind {
    pub fn from_pref(pref: &str) -> Self {
        match pref.trim().to_ascii_lowercase().as_str() {
            "light" => Self::Light,
            _ => Self::Dark,
        }
    }

    pub fn as_pref(self) -> &'static str {
        match self {
            Self::Dark => "dark",
            Self::Light => "light",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            Self::Dark => Self::Light,
            Self::Light => Self::Dark,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Dark => "Dark",
            Self::Light => "Light",
        }
    }
}

/// Panel density. Compact is the default (1366x768 laptops); comfortable
/// trades space for larger click targets.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Density {
    #[default]
    Compact,
    Comfortable,
}

impl Density {
    pub fn from_pref(pref: &str) -> Self {
        match pref.trim().to_ascii_lowercase().as_str() {
            "comfortable" => Self::Comfortable,
            _ => Self::Compact,
        }
    }

    pub fn as_pref(self) -> &'static str {
        match self {
            Self::Compact => "compact",
            Self::Comfortable => "comfortable",
        }
    }

    pub fn toggle(self) -> Self {
        match self {
            Self::Compact => Self::Comfortable,
            Self::Comfortable => Self::Compact,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Compact => "Compact",
            Self::Comfortable => "Comfortable",
        }
    }

    /// Item spacing along a row/column (4px grid).
    pub fn item_spacing(&self) -> f32 {
        match self {
            Self::Compact => 4.0,
            Self::Comfortable => 8.0,
        }
    }

    /// Window margin padding.
    pub fn window_margin(&self) -> f32 {
        match self {
            Self::Compact => 10.0,
            Self::Comfortable => 14.0,
        }
    }

    /// Row height target for dense controls.
    pub fn button_height(&self) -> f32 {
        match self {
            Self::Compact => 22.0,
            Self::Comfortable => 28.0,
        }
    }

    /// Minimum interactive height.
    pub fn interact_height(&self) -> f32 {
        match self {
            Self::Compact => 20.0,
            Self::Comfortable => 26.0,
        }
    }
}

/// Supported UI scale presets (zoom factor).
pub const UI_SCALE_MIN: f32 = 0.85;
pub const UI_SCALE_MAX: f32 = 2.0;
pub const UI_SCALE_PRESETS: [f32; 7] = [0.85, 1.0, 1.1, 1.25, 1.5, 1.75, 2.0];

/// Step UI scale to the next/previous preset (`dir > 0` zooms in, `dir < 0` zooms out).
pub fn step_ui_scale(current: f32, dir: i32) -> f32 {
    if dir == 0 {
        return current.clamp(UI_SCALE_MIN, UI_SCALE_MAX);
    }
    if dir > 0 {
        for &p in &UI_SCALE_PRESETS {
            if p > current + 0.01 {
                return p;
            }
        }
        UI_SCALE_MAX
    } else {
        for &p in UI_SCALE_PRESETS.iter().rev() {
            if p < current - 0.01 {
                return p;
            }
        }
        UI_SCALE_MIN
    }
}

/// Format UI scale factor as percentage label (`"100%"`, `"125%"`).
pub fn format_ui_scale(scale: f32) -> String {
    format!("{}%", (scale * 100.0).round() as u32)
}

/// The applied theme: tokens + density + UI zoom scale.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DesignTheme {
    pub kind: ThemeKind,
    pub density: Density,
    pub scale: f32,
}

impl Default for DesignTheme {
    fn default() -> Self {
        Self {
            kind: ThemeKind::Dark,
            density: Density::Compact,
            scale: 1.0,
        }
    }
}

impl DesignTheme {
    pub fn from_prefs(theme_pref: &str, density_pref: &str, scale: f32) -> Self {
        Self {
            kind: ThemeKind::from_pref(theme_pref),
            density: Density::from_pref(density_pref),
            scale: if scale.is_finite() {
                scale.clamp(UI_SCALE_MIN, UI_SCALE_MAX)
            } else {
                1.0
            },
        }
    }

    pub fn tokens(&self) -> Tokens {
        Tokens::for_kind(self.kind)
    }

    /// Build egui `Visuals` for a given `ThemeKind`. Every panel, widget, popup,
    /// and shadow derives from [`Tokens`] so both dark and light modes stay crisp.
    pub fn visuals_for(kind: ThemeKind) -> Visuals {
        let t = Tokens::for_kind(kind);
        let mut v = match kind {
            ThemeKind::Dark => Visuals::dark(),
            ThemeKind::Light => Visuals::light(),
        };
        v.panel_fill = t.bg_panel;
        v.window_fill = t.bg_elevated;
        v.window_stroke = Stroke::new(1.0, t.border_strong);
        v.window_corner_radius = CornerRadius::same(Tokens::RADIUS_ELEVATED);
        v.window_shadow = t.window_shadow();
        v.menu_corner_radius = CornerRadius::same(Tokens::RADIUS_CARD);
        v.popup_shadow = t.popup_shadow();
        v.extreme_bg_color = t.bg_canvas;
        v.faint_bg_color = t.bg_card;
        v.override_text_color = None;
        v.weak_text_color = Some(t.text_secondary);
        v.hyperlink_color = t.accent;
        v.warn_fg_color = t.warning;
        v.error_fg_color = t.error;
        v.selection.bg_fill = t.accent_soft;
        v.selection.stroke = Stroke::new(1.0, t.accent);
        v.resize_corner_size = 10.0;
        v.handle_shape = egui::style::HandleShape::Circle;
        v.slider_trailing_fill = true;

        let cr = CornerRadius::same(Tokens::RADIUS_CONTROL);

        v.widgets.noninteractive.bg_fill = t.bg_panel;
        v.widgets.noninteractive.weak_bg_fill = t.bg_panel;
        v.widgets.noninteractive.bg_stroke = Stroke::new(1.0, t.border);
        v.widgets.noninteractive.fg_stroke = Stroke::new(1.0, t.text_primary);
        v.widgets.noninteractive.corner_radius = cr;

        v.widgets.inactive.bg_fill = t.bg_raised;
        v.widgets.inactive.weak_bg_fill = t.bg_raised;
        v.widgets.inactive.bg_stroke = Stroke::new(1.0, t.border_strong);
        v.widgets.inactive.fg_stroke = Stroke::new(1.0, t.text_primary);
        v.widgets.inactive.corner_radius = cr;

        v.widgets.hovered.bg_fill = t.bg_hover;
        v.widgets.hovered.weak_bg_fill = t.bg_hover;
        v.widgets.hovered.bg_stroke = Stroke::new(1.0, t.accent);
        v.widgets.hovered.fg_stroke = Stroke::new(1.2, t.text_primary);
        v.widgets.hovered.corner_radius = cr;

        // `Visuals::strong_text_color()` reads `widgets.active.fg_stroke`, so
        // keep this `text_primary` (primary CTA buttons pass `text_on_accent` explicitly).
        v.widgets.active.bg_fill = t.accent;
        v.widgets.active.weak_bg_fill = t.accent;
        v.widgets.active.bg_stroke = Stroke::new(1.0, t.accent_hover);
        v.widgets.active.fg_stroke = Stroke::new(1.2, t.text_primary);
        v.widgets.active.corner_radius = cr;

        v.widgets.open.bg_fill = t.accent_soft;
        v.widgets.open.weak_bg_fill = t.accent_soft;
        v.widgets.open.bg_stroke = Stroke::new(1.0, t.accent);
        v.widgets.open.fg_stroke = Stroke::new(1.0, t.text_primary);
        v.widgets.open.corner_radius = cr;

        v
    }

    /// Build egui `Visuals` for this theme's active `kind`.
    pub fn visuals(&self) -> Visuals {
        Self::visuals_for(self.kind)
    }

    /// Build a full `Style` for `kind` using this theme's `density`.
    pub fn build_style(&self, kind: ThemeKind) -> Style {
        let mut spacing = egui::Spacing {
            item_spacing: Vec2::new(self.density.item_spacing(), self.density.item_spacing()),
            button_padding: Vec2::new(
                self.density.item_spacing() * 2.0,
                self.density.item_spacing() * 0.5 + 1.5,
            ),
            window_margin: Margin::same(self.density.window_margin() as i8),
            interact_size: Vec2::new(40.0, self.density.interact_height()),
            slider_width: 120.0,
            menu_width: 240.0,
            menu_margin: Margin::same(6),
            indent: 14.0,
            ..Default::default()
        };
        spacing.scroll.floating = true;
        spacing.scroll.bar_width = 7.0;
        spacing.scroll.bar_inner_margin = 2.0;

        Style {
            visuals: Self::visuals_for(kind),
            spacing,
            text_styles: type_scale(),
            ..Default::default()
        }
    }

    /// Register BOTH Dark and Light styles, activate `self.kind`, and apply `self.scale`.
    pub fn apply(&self, ctx: &egui::Context) {
        ctx.set_style_of(egui::Theme::Dark, self.build_style(ThemeKind::Dark));
        ctx.set_style_of(egui::Theme::Light, self.build_style(ThemeKind::Light));
        ctx.set_theme(match self.kind {
            ThemeKind::Dark => egui::Theme::Dark,
            ThemeKind::Light => egui::Theme::Light,
        });
        ctx.set_zoom_factor(self.scale.clamp(UI_SCALE_MIN, UI_SCALE_MAX));
    }
}

/// Type scale (points, before UI zoom): caption 10.5, body 12.5, heading 14.5.
/// Monospace is reserved for numbers/console so Cl/Cd/residual columns align.
pub fn type_scale() -> std::collections::BTreeMap<TextStyle, FontId> {
    let mut m = std::collections::BTreeMap::new();
    m.insert(TextStyle::Small, FontId::proportional(10.5));
    m.insert(TextStyle::Body, FontId::proportional(12.5));
    m.insert(TextStyle::Button, FontId::proportional(12.0));
    m.insert(TextStyle::Heading, FontId::proportional(14.5));
    m.insert(TextStyle::Monospace, FontId::monospace(11.5));
    m
}

/// Bundled font bytes, embedded at compile time (no downloads, works offline).
pub const INTER_BYTES: &[u8] = include_bytes!("../assets/fonts/Inter-Regular.ttf");
pub const INTER_BOLD_BYTES: &[u8] = include_bytes!("../assets/fonts/Inter-Bold.ttf");
pub const PLEX_MONO_BYTES: &[u8] = include_bytes!("../assets/fonts/IBMPlexMono-Regular.ttf");
pub const ICONS_BYTES: &[u8] = include_bytes!("../assets/fonts/SegoeSymbols-subset.ttf");

/// Font names registered in [`font_definitions`].
pub const FONT_INTER: &str = "inter";
pub const FONT_INTER_BOLD: &str = "inter_bold";
pub const FONT_PLEX_MONO: &str = "plex_mono";
pub const FONT_ICONS: &str = "icons";

/// Build `FontDefinitions` with bundled faces first and geometric icons as fallback.
pub fn font_definitions() -> FontDefinitions {
    let mut fonts = FontDefinitions::default();
    fonts.font_data.insert(
        FONT_INTER.to_owned(),
        std::sync::Arc::new(FontData::from_static(INTER_BYTES)),
    );
    fonts.font_data.insert(
        FONT_INTER_BOLD.to_owned(),
        std::sync::Arc::new(FontData::from_static(INTER_BOLD_BYTES)),
    );
    fonts.font_data.insert(
        FONT_PLEX_MONO.to_owned(),
        std::sync::Arc::new(FontData::from_static(PLEX_MONO_BYTES)),
    );
    fonts.font_data.insert(
        FONT_ICONS.to_owned(),
        std::sync::Arc::new(FontData::from_static(ICONS_BYTES)),
    );
    fonts.families.insert(
        FontFamily::Proportional,
        vec![
            FONT_INTER.to_owned(),
            FONT_INTER_BOLD.to_owned(),
            FONT_ICONS.to_owned(),
        ],
    );
    fonts.families.insert(
        FontFamily::Monospace,
        vec![FONT_PLEX_MONO.to_owned(), FONT_ICONS.to_owned()],
    );
    fonts
}

/// Crisp geometric icon glyphs (covered by bundled fonts; no emoji, no private-use).
pub mod icons {
    /// Frame/fit model (`F`).
    pub const FRAME: &str = "\u{2316}"; // ⌖
    /// Open project / disclose right.
    pub const OPEN: &str = "\u{25B8}"; // ▸
    /// Save.
    pub const SAVE: &str = "\u{25AB}"; // ▫
    /// Run/solve.
    pub const RUN: &str = "\u{25B6}"; // ▶
    /// Pause.
    pub const PAUSE: &str = "\u{23F8}"; // ⏸
    /// Stop.
    pub const STOP: &str = "\u{25A0}"; // ■
    /// Reset layout.
    pub const RESET: &str = "\u{21BA}"; // ↺
    /// Command palette / search.
    pub const PALETTE: &str = "\u{2318}"; // ⌘
    /// Visibility on.
    pub const EYE: &str = "\u{25C9}"; // ◉
    /// Visibility off / hidden.
    pub const EYE_OFF: &str = "\u{25CB}"; // ○
    /// Section/clip plane.
    pub const SECTION: &str = "\u{2295}"; // ⊕
    /// Wireframe.
    pub const WIREFRAME: &str = "\u{25A6}"; // ▦
    /// Contour/field map.
    pub const CONTOUR: &str = "\u{25F0}"; // ◰
    /// Probe/measure.
    pub const PROBE: &str = "\u{2319}"; // ⌙
    /// Light mode indicator (sun-like geometric glyph).
    pub const SUN: &str = "\u{2600}"; // ☀
    /// Dark mode indicator (crescent/circle glyph).
    pub const MOON: &str = "\u{25D1}"; // ◑
    /// Checkmark for active menu item.
    pub const CHECK: &str = "\u{2713}"; // ✓
    /// Close / collapse panel.
    pub const CLOSE: &str = "\u{00D7}"; // ×
    /// Disclosure right.
    pub const CHEVRON_RIGHT: &str = "\u{25B8}"; // ▸
    /// Disclosure down.
    pub const CHEVRON_DOWN: &str = "\u{25BE}"; // ▾
    /// Left panel toggle.
    pub const PANEL_LEFT: &str = "\u{25E7}"; // ◧
    /// Right panel toggle.
    pub const PANEL_RIGHT: &str = "\u{25E8}"; // ◨
    /// Bottom panel toggle.
    pub const PANEL_BOTTOM: &str = "\u{25E9}"; // ◩
    /// Solid body / cube.
    pub const BODY: &str = "\u{25C6}"; // ◆
    /// Layers / density.
    pub const DENSITY: &str = "\u{2630}"; // ☰
    /// Warning marker.
    pub const WARN: &str = "\u{26A0}"; // ⚠
    /// Minus zoom out.
    pub const MINUS: &str = "\u{2212}"; // −
    /// Plus zoom in.
    pub const PLUS: &str = "+";
}

/// Relative luminance (sRGB -> linear) for WCAG contrast tests.
#[cfg(test)]
fn relative_luminance(c: Color32) -> f32 {
    let ch = |v: u8| {
        let s = v as f32 / 255.0;
        if s <= 0.03928 {
            s / 12.92
        } else {
            ((s + 0.055) / 1.055).powf(2.4)
        }
    };
    let [r, g, b, _] = c.to_array();
    0.2126 * ch(r) + 0.7152 * ch(g) + 0.0722 * ch(b)
}

#[cfg(test)]
fn contrast_ratio(a: Color32, b: Color32) -> f32 {
    let la = relative_luminance(a);
    let lb = relative_luminance(b);
    let (hi, lo) = if la >= lb { (la, lb) } else { (lb, la) };
    (hi + 0.05) / (lo + 0.05)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dark_tokens_match_the_design_doc() {
        let t = Tokens::DARK;
        assert_eq!(t.accent, rgb(0x4E, 0xA1, 0xFF));
        assert_eq!(t.modded, rgb(255, 176, 32), "MODDED amber must stay the receipt amber");
        assert_eq!(t.bg_elevated.a(), 255, "elevated surfaces must be opaque");
        assert_eq!(t.bg_panel.a(), 255, "panel surfaces must be opaque");
    }

    #[test]
    fn light_tokens_are_opaque_and_high_contrast() {
        let l = Tokens::LIGHT;
        assert_eq!(l.bg_elevated.a(), 255);
        assert_eq!(l.bg_panel.a(), 255);
        assert!(contrast_ratio(l.text_primary, l.bg_panel) >= 4.5);
        assert!(contrast_ratio(l.text_primary, l.bg_card) >= 4.5);
        assert!(contrast_ratio(l.text_secondary, l.bg_panel) >= 4.5);
        assert!(contrast_ratio(l.text_on_accent, l.accent) >= 4.5);
    }

    #[test]
    fn dark_tokens_meet_wcag_aa_contrast() {
        let d = Tokens::DARK;
        assert!(contrast_ratio(d.text_primary, d.bg_panel) >= 4.5);
        assert!(contrast_ratio(d.text_primary, d.bg_card) >= 4.5);
        assert!(contrast_ratio(d.text_secondary, d.bg_panel) >= 4.5);
        assert!(contrast_ratio(d.text_on_accent, d.accent) >= 4.5);
    }

    #[test]
    fn visuals_derive_from_tokens_in_both_themes() {
        for kind in [ThemeKind::Dark, ThemeKind::Light] {
            let t = Tokens::for_kind(kind);
            let v = DesignTheme::visuals_for(kind);
            assert_eq!(v.panel_fill, t.bg_panel);
            assert_eq!(v.window_fill, t.bg_elevated);
            assert_eq!(v.extreme_bg_color, t.bg_canvas);
            assert_eq!(v.hyperlink_color, t.accent);
            assert_eq!(v.weak_text_color, Some(t.text_secondary));
            assert_eq!(v.error_fg_color, t.error);
        }
    }

    #[test]
    fn density_changes_spacing_and_height() {
        assert!(Density::Compact.item_spacing() < Density::Comfortable.item_spacing());
        assert!(Density::Compact.window_margin() < Density::Comfortable.window_margin());
        assert!(Density::Compact.button_height() < Density::Comfortable.button_height());
        assert_eq!(Density::Compact.item_spacing(), 4.0);
    }

    #[test]
    fn ui_scale_stepping_clamps_to_bounds() {
        assert_eq!(step_ui_scale(1.0, 1), 1.1);
        assert_eq!(step_ui_scale(1.0, -1), 0.85);
        assert_eq!(step_ui_scale(2.0, 1), 2.0);
        assert_eq!(step_ui_scale(0.85, -1), 0.85);
        assert_eq!(format_ui_scale(1.25), "125%");
    }

    #[test]
    fn type_scale_is_the_documented_scale() {
        let m = type_scale();
        assert_eq!(m[&TextStyle::Body].size, 12.5);
        assert_eq!(m[&TextStyle::Heading].size, 14.5);
        assert_eq!(m[&TextStyle::Small].size, 10.5);
        assert_eq!(m[&TextStyle::Monospace].family, FontFamily::Monospace);
    }

    #[test]
    fn bundled_fonts_are_real_font_files() {
        for (name, bytes) in [
            ("inter", INTER_BYTES),
            ("inter_bold", INTER_BOLD_BYTES),
            ("plex_mono", PLEX_MONO_BYTES),
        ] {
            assert!(bytes.len() > 10_000, "{name}: suspiciously small ({})", bytes.len());
            let magic = &bytes[0..4];
            assert!(
                magic == [0x00, 0x01, 0x00, 0x00] || magic == b"OTTO",
                "{name}: not a TTF/OTF (magic {magic:02x?})"
            );
        }
    }

    #[test]
    fn font_definitions_register_bundled_faces_with_fallback() {
        let f = font_definitions();
        assert!(f.font_data.contains_key(FONT_INTER));
        assert!(f.font_data.contains_key(FONT_PLEX_MONO));
        assert!(f.font_data.contains_key(FONT_ICONS));
        assert_eq!(f.families[&FontFamily::Proportional][0], FONT_INTER);
        assert_eq!(f.families[&FontFamily::Monospace][0], FONT_PLEX_MONO);
        assert_eq!(
            f.families[&FontFamily::Proportional].last().unwrap(),
            FONT_ICONS
        );
    }

    #[test]
    fn icons_are_non_empty_and_not_emoji() {
        for g in [
            icons::FRAME, icons::OPEN, icons::SAVE, icons::RUN, icons::PAUSE, icons::STOP,
            icons::RESET, icons::PALETTE, icons::EYE, icons::EYE_OFF, icons::SECTION,
            icons::WIREFRAME, icons::CONTOUR, icons::PROBE, icons::SUN, icons::MOON,
            icons::CHECK, icons::CLOSE, icons::CHEVRON_RIGHT, icons::CHEVRON_DOWN,
            icons::PANEL_LEFT, icons::PANEL_RIGHT, icons::PANEL_BOTTOM, icons::BODY,
            icons::DENSITY, icons::WARN, icons::MINUS, icons::PLUS,
        ] {
            assert!(!g.is_empty());
            let c = g.chars().next().unwrap();
            assert!(c as u32 <= 0x2FFF, "{g} is outside the geometric range");
        }
    }
}
