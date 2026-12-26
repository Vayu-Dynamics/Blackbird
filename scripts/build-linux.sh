#!/usr/bin/env bash
# Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
# Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
# (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
# Kalpajit Bepary or Vayu Dynamics governs your use.

set -euo pipefail

MODE="${1:-all}"

case "$MODE" in
  headless)
    cargo build --workspace --exclude blackbird-ui --release
    ;;
  ui)
    cargo build -p blackbird-ui --release
    ;;
  all)
    cargo build --workspace --release
    ;;
  verify)
    cargo test --workspace --locked
    cargo clippy --workspace --all-targets -- -D warnings
    cargo run --release --bin blackbird -- verify
    ;;
  *)
    echo "Usage: $0 [headless|ui|all|verify]" >&2
    exit 1
    ;;
esac
