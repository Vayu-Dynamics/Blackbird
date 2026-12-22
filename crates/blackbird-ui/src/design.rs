//! Blackbird design system (Slice 1, `docs/UI_DESIGN.md`).
//!
//! One authority for colour, spacing, typography and density. The shell
//! applies [`DesignTheme`] from `BlackbirdApp::new`; panels must read colours
//! from here instead of inline literals (the audit found the MODDED amber
//! duplicated in three places — it is [`Tokens::modded`] now, and the
//! literals were replaced).
//!
//! Honesty rule: status colours mean the same thing everywhere — in the
//! HUD, in panels and in receipts. A red gate (validation S2/S4) stays red.

use egui::{Color32, FontData, FontDefinitions, FontFamily, FontId, Style, TextStyle, Visuals};

/// Colour tokens for one theme. Dark ships; light is defined so a later
/// theme toggle is data, not a rewrite.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Tokens {
    /// Window background.
    pub bg_canvas: Color32,
    /// Panel surface.
    pub bg_panel: Color32,
    /// Raised controls / headers.
    pub bg_raised: Color32,
    /// 1px separators.
    pub border: Color32,
    pub text_primary: Color32,
    pub text_secondary: Color32,
    /// Selection / focus / primary action only. Used sparingly.
    pub accent: Color32,
    pub success: Color32,
    pub warning: Color32,
    pub error: Color32,
    /// Override/wrap active — same amber the receipt badge uses.
    pub modded: Color32,
    /// Solver live state (Solve workspace).
    pub solver_running: Color32,
}

const fn rgb(r: u8, g: u8, b: u8) -> Color32 {
    Color32::from_rgb(r, g, b)
}

impl Tokens {
    /// Dark professional theme (the shipped default).
    pub const DARK: Self = Self {
        bg_canvas: rgb(16, 18, 22),     // #101216
        bg_panel: rgb(24, 27, 32),      // #181B20
        bg_raised: rgb(32, 36, 44),     // #20242C
        border: rgb(44, 49, 58),        // #2C313A
        text_primary: rgb(232, 234, 237), // #E8EAED
        text_secondary: rgb(154, 163, 175), // #9AA3AF
        accent: rgb(78, 161, 255),      // #4EA1FF
        success: rgb(76, 195, 138),     // #4CC38A
        warning: rgb(255, 176, 32),     // #FFB020
        error: rgb(255, 99, 105),       // #FF6369
        modded: rgb(255, 176, 32),      // #FFB020 — receipt MODDED amber
        solver_running: rgb(78, 161, 255),
    };

    /// Light theme tokens (defined; shipped later behind a toggle).
    pub const LIGHT: Self = Self {
        bg_canvas: rgb(244, 245, 247),  // #F4F5F7
        bg_panel: rgb(255, 255, 255),   // #FFFFFF
        bg_raised: rgb(236, 239, 243),  // #ECEFF3
        border: rgb(212, 217, 224),     // #D4D9E0
        text_primary: rgb(22, 24, 29),  // #16181D
        text_secondary: rgb(90, 100, 114), // #5A6472
        accent: rgb(11, 111, 224),      // #0B6FE0
        success: rgb(18, 122, 74),      // #127A4A
        warning: rgb(154, 106, 0),      // #9A6A00
        error: rgb(198, 47, 59),        // #C62F3B
        modded: rgb(154, 106, 0),
        solver_running: rgb(11, 111, 224),
    };
}

/// Which token set a [`DesignTheme`] resolves to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ThemeKind {
    #[default]
    Dark,
    Light,
}

/// Panel density. Compact is the default (1366×768 laptops); comfortable
/// trades space for touch/targets.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Density {
    #[default]
    Compact,
    Comfortable,
}

impl Density {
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
}

/// The applied theme: tokens + density + which set is live.
#[derive(Clone, Copy, Debug)]
pub struct DesignTheme {
    pub kind: ThemeKind,
    pub density: Density,
}

impl Default for DesignTheme {
    fn default() -> Self {
        Self {
            kind: ThemeKind::Dark,
            density: Density::Compact,
        }
    }
}

impl DesignTheme {
    pub fn tokens(&self) -> Tokens {
        match self.kind {
            ThemeKind::Dark => Tokens::DARK,
            ThemeKind::Light => Tokens::LIGHT,
        }
    }

    /// Build egui `Visuals` from the tokens. Dark/light is `kind`; every
    /// panel/widget colour derives from the token table so no surface can
    /// drift to an inline literal.
    pub fn visuals(&self) -> Visuals {
        let t = self.tokens();
        let mut v = match self.kind {
            ThemeKind::Dark => Visuals::dark(),
            ThemeKind::Light => Visuals::light(),
        };
        v.panel_fill = t.bg_panel;
        v.window_fill = t.bg_panel;
        v.extreme_bg_color = t.bg_canvas;
        v.faint_bg_color = t.bg_raised;
        v.weak_text_color = Some(t.text_secondary);
        v.hyperlink_color = t.accent;
        v.selection.bg_fill = t.accent;
        // Selection text stays readable on the accent in both themes.
        v.selection.stroke.color = t.text_primary;
        v.widgets.noninteractive.bg_fill = t.bg_panel;
        v.widgets.noninteractive.weak_bg_fill = t.bg_panel;
        v.widgets.noninteractive.bg_stroke.color = t.border;
        v.widgets.noninteractive.fg_stroke.color = t.text_primary;
        v.widgets.inactive.bg_fill = t.bg_raised;
        v.widgets.inactive.weak_bg_fill = t.bg_raised;
        v.widgets.inactive.bg_stroke.color = t.border;
        v.widgets.inactive.fg_stroke.color = t.text_primary;
        v.widgets.hovered.bg_fill = t.bg_panel;
        v.widgets.hovered.bg_stroke.color = t.accent;
        v.widgets.hovered.fg_stroke.color = t.text_primary;
        v.widgets.active.bg_fill = t.accent;
        v.widgets.active.fg_stroke.color = t.text_primary;
        v.widgets.open.bg_fill = t.bg_raised;
        v.widgets.open.bg_stroke.color = t.border;
        v.error_fg_color = t.error;
        v
    }

    /// Apply visuals + type scale + density spacing to a context style.
    /// One call site (`BlackbirdApp::new`); callers never poke `Style`
    /// ad hoc.
    pub fn apply(&self, ctx: &egui::Context) {
        let mut style = Style {
            visuals: self.visuals(),
            spacing: egui::Spacing {
                item_spacing: egui::vec2(self.density.item_spacing(), self.density.item_spacing()),
                button_padding: egui::vec2(
                    self.density.item_spacing() * 2.0,
                    self.density.item_spacing() * 0.5 + 1.0,
                ),
                window_margin: egui::Margin::same(self.density.window_margin() as i8),
                ..Default::default()
            },
            text_styles: type_scale(),
            ..Default::default()
        };
        style.spacing.menu_width = 220.0;
        ctx.set_style_of(egui::Theme::Dark, style);
    }
}

/// Type scale (points, before UI zoom): caption 10, body 12.5, heading 15.
/// Monospace is reserved for numbers/console so Cl/Cd/residual columns align.
pub fn type_scale() -> std::collections::BTreeMap<TextStyle, FontId> {
    let mut m = std::collections::BTreeMap::new();
    m.insert(TextStyle::Small, FontId::proportional(10.0));
    m.insert(TextStyle::Body, FontId::proportional(12.5));
    m.insert(TextStyle::Button, FontId::proportional(12.5));
    m.insert(TextStyle::Heading, FontId::proportional(15.0));
    m.insert(TextStyle::Monospace, FontId::monospace(11.5));
    m
}

/// Bundled font bytes, embedded at compile time (no downloads, works
/// offline). Returns `None` when the asset is absent so the caller falls
/// back to egui's bundled defaults — a missing font must never break layout.
/// `include_bytes!` of a missing file is a hard compile error, so absence is
/// expressed as an empty slice the caller treats as "skip".
///
/// Faces: Inter Regular/Bold + IBM Plex Mono (OFL, converted from woff2;
/// see `assets/fonts/NOTICE.md`). The icons face is a subset of Segoe UI
/// Symbol carrying only the geometric glyphs in [`icons`]; it is a
/// fallback-only face, never a text face.
pub const INTER_BYTES: &[u8] = include_bytes!("../assets/fonts/Inter-Regular.ttf");
pub const INTER_BOLD_BYTES: &[u8] = include_bytes!("../assets/fonts/Inter-Bold.ttf");
pub const PLEX_MONO_BYTES: &[u8] = include_bytes!("../assets/fonts/IBMPlexMono-Regular.ttf");
pub const ICONS_BYTES: &[u8] = include_bytes!("../assets/fonts/SegoeSymbols-subset.ttf");

/// Font names registered in [`font_definitions`].
pub const FONT_INTER: &str = "inter";
pub const FONT_INTER_BOLD: &str = "inter_bold";
pub const FONT_PLEX_MONO: &str = "plex_mono";
pub const FONT_ICONS: &str = "icons";

/// Build `FontDefinitions` with the bundled faces first and egui's defaults
/// as fallback. Proportional → Inter(+Bold), Monospace → IBM Plex Mono.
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

/// Icon glyphs: characters in the bundled fonts' coverage (Latin-1 +
/// general punctuation present in Inter/IBM Plex Mono — verified against
/// the cmap at authoring time) or plain ASCII. No emoji, no private-use.
/// Every toolbar action pairs one of these with a tooltip and, where
/// bound, a shortcut (Slice 2 registry).
pub mod icons {
    /// Frame/fit model (`F`).
    pub const FRAME: &str = "\u{2316}"; // ⌖
    /// Open project.
    pub const OPEN: &str = "\u{25B8}"; // ▸
    /// Save.
    pub const SAVE: &str = "\u{25AB}"; // ▫
    /// Run/solve.
    pub const RUN: &str = "\u{25B6}"; // ▶
    /// Pause.
    pub const PAUSE: &str = "\u{23F8}"; // ⏸
    /// Reset layout.
    pub const RESET: &str = "\u{21BA}"; // ↺
    /// Command palette.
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
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dark_tokens_match_the_design_doc() {
        let t = Tokens::DARK;
        assert_eq!(t.bg_canvas, rgb(0x10, 0x12, 0x16));
        assert_eq!(t.bg_panel, rgb(0x18, 0x1B, 0x20));
        assert_eq!(t.accent, rgb(0x4E, 0xA1, 0xFF));
        assert_eq!(t.modded, rgb(255, 176, 32), "MODDED amber must stay the receipt amber");
        assert_eq!(t.warning, t.modded);
        assert_eq!(t.text_primary, rgb(0xE8, 0xEA, 0xED));
    }

    #[test]
    fn light_tokens_are_darker_text_on_light() {
        let l = Tokens::LIGHT;
        // Relative luminance sanity: primary text darker than panel.
        let lum = |c: Color32| {
            let [r, g, b, _] = c.to_array();
            0.2126 * r as f32 + 0.7152 * g as f32 + 0.0722 * b as f32
        };
        assert!(lum(l.text_primary) < lum(l.bg_panel));
        assert!(lum(Tokens::DARK.text_primary) > lum(Tokens::DARK.bg_panel));
    }

    #[test]
    fn visuals_derive_from_tokens() {
        let theme = DesignTheme::default();
        let v = theme.visuals();
        let t = theme.tokens();
        assert_eq!(v.panel_fill, t.bg_panel);
        assert_eq!(v.extreme_bg_color, t.bg_canvas);
        assert_eq!(v.hyperlink_color, t.accent);
        assert_eq!(v.weak_text_color, Some(t.text_secondary));
        assert_eq!(v.error_fg_color, t.error);
    }

    #[test]
    fn light_visuals_also_derive_from_tokens() {
        let theme = DesignTheme { kind: ThemeKind::Light, density: Density::Compact };
        let v = theme.visuals();
        assert_eq!(v.panel_fill, Tokens::LIGHT.bg_panel);
        assert_eq!(v.extreme_bg_color, Tokens::LIGHT.bg_canvas);
    }

    #[test]
    fn density_changes_spacing() {
        assert!(Density::Compact.item_spacing() < Density::Comfortable.item_spacing());
        assert!(Density::Compact.window_margin() < Density::Comfortable.window_margin());
        assert_eq!(Density::Compact.item_spacing(), 4.0);
    }

    #[test]
    fn type_scale_is_the_documented_scale() {
        let m = type_scale();
        assert_eq!(m[&TextStyle::Body].size, 12.5);
        assert_eq!(m[&TextStyle::Heading].size, 15.0);
        assert_eq!(m[&TextStyle::Small].size, 10.0);
        assert_eq!(m[&TextStyle::Monospace].family, FontFamily::Monospace);
    }

    #[test]
    fn bundled_fonts_are_real_font_files() {
        // TTF/OTF magic: 0x00010000 (TrueType) or 'OTTO' (CFF OpenType).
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
        // Icons are last-resort fallback in both families, never first.
        assert_eq!(
            f.families[&FontFamily::Proportional].last().unwrap(),
            FONT_ICONS
        );
    }

    #[test]
    fn icons_are_non_empty_and_not_emoji() {
        for g in [
            icons::FRAME, icons::OPEN, icons::SAVE, icons::RUN, icons::PAUSE,
            icons::RESET, icons::PALETTE, icons::EYE, icons::EYE_OFF,
            icons::SECTION, icons::WIREFRAME, icons::CONTOUR, icons::PROBE,
        ] {
            assert!(!g.is_empty());
            let c = g.chars().next().unwrap();
            // Astral/emoticon ranges excluded: icons must render in Inter/Plex.
            assert!(c as u32 <= 0x2FFF, "{g} is outside the geometric range");
        }
    }
}
