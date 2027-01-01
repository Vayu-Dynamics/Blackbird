# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics).
# Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice
# and the NOTICE attribution in modified copies.
# SPDX-License-Identifier: Apache-2.0

"""Tests for the author-owned header variant under `extensions/**`."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import apply_license_headers as headers  # noqa: E402

TAIL = (
    "// Licensed under the Apache License, Version 2.0 (LICENSE); retain this notice\n"
    "// and the NOTICE attribution in modified copies.\n"
    "// SPDX-License-Identifier: Apache-2.0\n"
)


class AuthorHeaderTests(unittest.TestCase):
    def test_named_author_header_passes(self):
        text = "// Copyright (c) 2026 Ada Lovelace.\n" + TAIL + "\nfn main() {}\n"
        self.assertTrue(headers.has_author_header(text, ".rs", "\n"))
        self.assertEqual(headers.apply_header_to_text(text, ".rs", author_owned=True), text)

    def test_unset_author_header_passes(self):
        text = TAIL + "\nfn main() {}\n"
        self.assertTrue(headers.has_author_header(text, ".rs", "\n"))
        self.assertEqual(headers.apply_header_to_text(text, ".rs", author_owned=True), text)

    def test_author_header_is_not_canonical(self):
        text = "// Copyright (c) 2026 Ada Lovelace.\n" + TAIL
        self.assertFalse(headers.has_canonical_header(text, ".rs", "\n"))
        # Outside extensions/**, --apply still prepends the canonical header.
        applied = headers.apply_header_to_text(text, ".rs")
        self.assertTrue(applied.startswith("// Copyright (c) 2026 Kalpajit Bepary"))

    def test_missing_apache_lines_fail(self):
        text = "// Copyright (c) 2026 Ada Lovelace.\nfn main() {}\n"
        self.assertFalse(headers.has_author_header(text, ".rs", "\n"))

    def test_extension_path_scope(self):
        root = Path("/repo")
        self.assertTrue(headers.is_extension_path(root / "extensions/user.demo/mod.rn", root))
        self.assertFalse(headers.is_extension_path(root / "crates/x/src/lib.rs", root))
        self.assertFalse(headers.is_extension_path(root / "extensions", root))

    def test_tracked_code_files_includes_untracked_files(self):
        import subprocess
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            subprocess.run(["git", "init", "-q", str(root)], check=True)
            untracked = root / "new_worker.py"
            untracked.write_text("print('hi')\n", encoding="utf-8")
            found = {p.name for p in headers.tracked_code_files(root)}
            self.assertIn("new_worker.py", found)


if __name__ == "__main__":
    unittest.main()
