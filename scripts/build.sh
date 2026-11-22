#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
echo "[build] Rust workspace + C++ flight model"
cargo build --workspace
