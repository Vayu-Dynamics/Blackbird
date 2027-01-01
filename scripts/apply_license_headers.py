#!/usr/bin/env python3
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0

"""Apply and verify canonical copyright and license headers across Project Blackbird.

Usage:
    python3 scripts/apply_license_headers.py --check
    python3 scripts/apply_license_headers.py --apply

Preserves:
    - UTF-8 encoding (without adding a BOM)
    - Exact line endings per `.editorconfig` (CRLF for `.ps1`, LF for all other code)
    - Line-1 shebangs (`#!/...`) in `.sh` and `.py` scripts
    - PowerShell `#requires` directives in `.ps1` scripts
    - Existing module documentation (`//!`, `\"\"\"`, `/* ... */`, `<# ... #>`) directly below
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

HEADER_LINES = [
    "Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).",
    "Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice",
    "and the NOTICE attribution in modified copies.",
    "SPDX-License-Identifier: Apache-2.0",
]

SLASH_EXTS = {".rs", ".wgsl", ".rn"}
HASH_EXTS = {".py", ".sh", ".ps1"}
TARGET_EXTS = SLASH_EXTS | HASH_EXTS
CRLF_EXTS = {".ps1"}


def comment_prefix(ext: str) -> str:
    return "//" if ext in SLASH_EXTS else "#"


def build_header_block(ext: str, newline: str) -> str:
    prefix = comment_prefix(ext)
    return newline.join(f"{prefix} {line}" for line in HEADER_LINES) + newline


def tracked_code_files(repo_root: Path) -> list[Path]:
    result = subprocess.run(
        [
            "git",
            "-C",
            str(repo_root),
            "ls-files",
            "--cached",
            "--others",
            "--exclude-standard",
        ],
        check=True,
        capture_output=True,
        text=True,
        encoding="utf-8",
    )
    files: list[Path] = []
    for raw in result.stdout.splitlines():
        path = repo_root / raw
        if path.suffix.lower() in TARGET_EXTS and path.is_file():
            files.append(path)
    self_path = Path(__file__).resolve()
    if self_path not in {p.resolve() for p in files} and self_path.is_file():
        files.append(self_path)
    return sorted(files)


def split_preserved_prefix(text: str, ext: str, newline: str) -> tuple[str, str]:
    """Return `(preserved_prefix, rest)` so shebangs and `#requires` stay valid."""
    lines = text.splitlines(keepends=True)
    if not lines:
        return "", ""
    first = lines[0]
    first_norm = first.rstrip("\r\n")
    if ext in {".sh", ".py"} and first_norm.startswith("#!"):
        return first_norm + newline, "".join(lines[1:])
    if ext == ".ps1" and first_norm.lower().startswith("#requires "):
        return first_norm + newline, "".join(lines[1:])
    return "", text


def has_canonical_header(text: str, ext: str, newline: str) -> bool:
    _, rest = split_preserved_prefix(text, ext, newline)
    header = build_header_block(ext, newline)
    return rest.startswith(header)


def has_author_header(text: str, ext: str, newline: str) -> bool:
    """Author-owned variant, accepted only under `extensions/**`.

    User mods are author-owned: a scaffolded file either names its
    author (`Copyright (c) <year> <author>.`) or stamps nobody, and in
    both cases keeps the Apache/SPDX lines verbatim after it.
    """
    _, rest = split_preserved_prefix(text, ext, newline)
    prefix = comment_prefix(ext)
    tail = newline.join(f"{prefix} {line}" for line in HEADER_LINES[1:]) + newline
    if rest.startswith(tail):
        return True
    first, _, remainder = rest.partition(newline)
    return (
        first.startswith(f"{prefix} Copyright (c) ")
        and first.endswith(".")
        and "Project Blackbird" not in first
        and remainder.startswith(tail)
    )


def is_extension_path(path: Path, repo_root: Path) -> bool:
    try:
        rel = path.resolve().relative_to(repo_root.resolve())
    except ValueError:
        return False
    return len(rel.parts) > 1 and rel.parts[0] == "extensions"


def strip_old_header(rest: str, ext: str, newline: str) -> str:
    """Remove an outdated canonical header (same copyright anchor) if present."""
    prefix = comment_prefix(ext)
    lines = rest.splitlines(keepends=True)
    if len(lines) >= len(HEADER_LINES):
        lead = lines[0].rstrip("\r\n")
        if lead.startswith(f"{prefix} Copyright (c) ") and "Project Blackbird" in lead:
            idx = 0
            while idx < len(lines) and lines[idx].lstrip().startswith(prefix):
                body = lines[idx].rstrip("\r\n")
                if any(
                    marker in body
                    for marker in (
                        "Copyright (c)",
                        "LICENSE.txt",
                        "LICENSE-MIT",
                        "SPDX-License-Identifier",
                        "Vayu-Dynamics/Blackbird",
                        "governs your use",
                        "Licensed under the Apache License",
                        "retain this notice",
                        "NOTICE attribution",
                        "Kalpajit Bepary",
                        "Redistributions and derivative",
                    )
                ):
                    idx += 1
                else:
                    break
            while idx < len(lines) and lines[idx].strip() == "":
                idx += 1
            return "".join(lines[idx:])
    return rest


def apply_header_to_text(raw: str, ext: str, author_owned: bool = False) -> str:
    newline = "\r\n" if ext in CRLF_EXTS else "\n"
    # Normalize line endings only for the inserted header/prefix; preserve body newlines cleanly.
    prefix_line, rest = split_preserved_prefix(raw, ext, newline)
    header = build_header_block(ext, newline)
    if rest.startswith(header):
        return raw
    if author_owned and has_author_header(raw, ext, newline):
        return raw
    cleaned = strip_old_header(rest, ext, newline)
    separator = "" if not cleaned or cleaned.startswith(("\r\n", "\n")) else newline
    return prefix_line + header + separator + cleaned


def main() -> int:
    parser = argparse.ArgumentParser(description="Check or apply Blackbird license headers.")
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--check", action="store_true", help="Fail if any tracked code file lacks the canonical header.")
    mode.add_argument("--apply", action="store_true", help="Idempotently insert or update headers in tracked code files.")
    parser.add_argument("--repo", type=Path, default=Path(__file__).resolve().parent.parent)
    args = parser.parse_args()

    repo_root = args.repo.resolve()
    files = tracked_code_files(repo_root)
    missing: list[Path] = []
    updated = 0

    for path in files:
        ext = path.suffix.lower()
        newline = "\r\n" if ext in CRLF_EXTS else "\n"
        raw_bytes = path.read_bytes()
        text = raw_bytes.decode("utf-8-sig")
        author_owned = is_extension_path(path, repo_root)
        if (
            has_canonical_header(text, ext, newline)
            or (author_owned and has_author_header(text, ext, newline))
        ) and not raw_bytes.startswith(b"\xef\xbb\xbf"):
            continue
        if args.check:
            missing.append(path.relative_to(repo_root))
        else:
            new_text = apply_header_to_text(text, ext, author_owned)
            if new_text.encode("utf-8") != raw_bytes:
                path.write_bytes(new_text.encode("utf-8"))
                updated += 1

    if args.check:
        if missing:
            print(f"ERROR: {len(missing)} of {len(files)} code file(s) missing canonical license header:", file=sys.stderr)
            for rel in missing:
                print(f"  - {rel.as_posix()}", file=sys.stderr)
            return 1
        print(f"OK: {len(files)} code files carry the canonical Project Blackbird license header.")
        return 0

    print(f"Applied canonical license header to {updated} of {len(files)} code files.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
