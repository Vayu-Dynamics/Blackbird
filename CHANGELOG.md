# Changelog

All notable changes to Project Blackbird are recorded here.
Format follows Keep a Changelog; versions are pre-1.0 (see
`docs/KNOWN_LIMITATIONS.md` for what is not yet promised).

## [Unreleased]

### Added
- `doctor` command and `dev` command grouping with hidden aliases.
- Persistent OCCT worker, resident GPU block CSR, binary
  RansCheckpoint v2, `[profile.release]` ThinLTO/strip.

### Changed
- README statistics are measured from the shipped tree and must be
  regenerated with the listed source commands before quoting.

### Fixed
- License-header coverage across the workspace.
- Roadmap no longer lists the passing S3 gate as unresolved.
