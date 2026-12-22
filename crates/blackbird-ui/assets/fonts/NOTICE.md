# Bundled UI fonts — provenance and licences

These files are embedded into `blackbird-ui` at compile time
(`include_bytes!` in `src/design.rs`). No download at runtime; the GUI
works offline.

| File | Face | Source | Licence |
|---|---|---|---|
| `Inter-Regular.ttf` | Inter Regular (400) | Google Fonts (`fonts.gstatic.com/s/inter/v21`, OFL) | SIL Open Font License 1.1 (`OFL.txt`) |
| `Inter-Bold.ttf` | Inter Bold (700) | Google Fonts (`fonts.gstatic.com/s/inter/v21`, OFL) | SIL Open Font License 1.1 (`OFL.txt`) |
| `IBMPlexMono-Regular.ttf` | IBM Plex Mono Regular (400) | Google Fonts (`fonts.gstatic.com/s/ibmplexmono/v23`, OFL) | SIL Open Font License 1.1 (`OFL.txt`) |
| `SegoeSymbols-subset.ttf` | Segoe UI Symbol (subset: the 13 icon glyphs in `design::icons` only) | Microsoft Windows system font, subsetted with `fontTools` | **Microsoft proprietary — do not redistribute outside this project.** Licence risk accepted for this repo's internal prototype; replace before any public binary distribution. |

All four were served as woff2 by Google Fonts (Inter/Plex) or read from
the host (Segoe); Inter and Plex Mono were decompressed from woff2 to TTF
with `fontTools` (brotli). The glyphs are unchanged; only the container
format differs.

## Why a symbol subset

Inter and IBM Plex Mono carry no geometric shapes (U+25xx/U+23xx), so the
icon set (`design::icons`) needs a symbols face as last-resort fallback.
The subset is 11.7 KB versus 2.5 MB for the full font.

To replace it with an OFL symbols font (e.g. subsetted Noto Sans Symbols
2), drop the file in, change `ICONS_BYTES`/`FONT_ICONS` in `design.rs`,
and update this table.
