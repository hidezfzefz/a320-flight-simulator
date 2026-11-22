#!/usr/bin/env bash
# Build a reproducible release directory for the A320 simulator.
# Usage: ./scripts/package.sh [output-directory]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

TARGET_TRIPLE="${TARGET_TRIPLE:-$(rustc -vV | sed -n 's/^host: //p')}"
VERSION="$(sed -n 's/^version = "\([^"]*\)"/\1/p' Cargo.toml | head -n 1)"
VERSION="${VERSION:-unknown}"
OUT_DIR="${1:-$ROOT/release/a320-simulator-${VERSION}-${TARGET_TRIPLE}}"

# Resolve relative output paths against the repository root, then refuse any
# destination outside it so a typo cannot delete unrelated directories.
if [[ "$OUT_DIR" != /* ]]; then
    OUT_DIR="$ROOT/$OUT_DIR"
fi
case "$OUT_DIR" in
    "$ROOT"/*) ;;
    *)
        echo "[package] refusing to write outside $ROOT: $OUT_DIR" >&2
        exit 2
        ;;
esac
if [[ -e "$OUT_DIR" && ! -d "$OUT_DIR" ]]; then
    echo "[package] output path exists and is not a directory: $OUT_DIR" >&2
    exit 2
fi

TARGET_DIR="${CARGO_TARGET_DIR:-$ROOT/target}"

echo "[package] building release workspace (locked) for $TARGET_TRIPLE"
CARGO_TARGET_DIR="$TARGET_DIR" cargo build --release --locked --workspace

BIN="$TARGET_DIR/release/a320-sim"
if [[ ! -x "$BIN" ]]; then
    echo "[package] expected binary not found or not executable: $BIN" >&2
    exit 1
fi

rm -rf -- "$OUT_DIR"
mkdir -p "$OUT_DIR/bin"
cp -p -- "$BIN" "$OUT_DIR/bin/a320-sim"

for dir in data assets docs; do
    if [[ -d "$ROOT/$dir" ]]; then
        cp -R -- "$ROOT/$dir" "$OUT_DIR/$dir"
    else
        echo "[package] note: no $dir/ directory to copy"
    fi
done
for file in README.md LICENSE; do
    if [[ -f "$ROOT/$file" ]]; then
        cp -p -- "$ROOT/$file" "$OUT_DIR/$file"
    else
        echo "[package] note: no $file to copy"
    fi
done

# Sorted, relative paths make the manifest byte-for-byte reproducible for a
# given release tree. SHA256SUMS does not list itself.
(
    cd "$OUT_DIR"
    find . -type f ! -name SHA256SUMS -print0 \
        | LC_ALL=C sort -z \
        | while IFS= read -r -d '' file; do
            sha256sum -- "${file#./}"
        done
) > "$OUT_DIR/SHA256SUMS"

(cd "$OUT_DIR" && sha256sum -c SHA256SUMS >/dev/null)

echo "[package] release directory: $OUT_DIR"
echo "[package] checksummed files: $(wc -l < "$OUT_DIR/SHA256SUMS" | tr -d ' ')"
echo "[package] verify with: cd '$OUT_DIR' && sha256sum -c SHA256SUMS"
