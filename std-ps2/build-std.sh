#!/usr/bin/env bash
# Apply the std patch series to the toolchain's rust-src, run a command
# (default: cargo build), and always restore the tree.
#
# Usage (from the directory where the command should run):
#   ../std-ps2/build-std.sh cargo build --release -p std-sample --bin hello_std
#
# The patches are plain unified diffs against `library/` and are applied
# with `patch -p1` from the rust-src root. The series is listed in
# patches/series (one file per line, '#' comments allowed).
set -euo pipefail

HERE=$(cd "$(dirname "$0")" && pwd)
SYSROOT=$(rustc --print sysroot)
RUST_SRC="$SYSROOT/lib/rustlib/src/rust"
SERIES="$HERE/patches/series"
APPLIED="$HERE/.applied"

if [ ! -d "$RUST_SRC/library" ]; then
    echo "build-std.sh: rust-src not found at $RUST_SRC/library" >&2
    exit 1
fi

restore() {
    if [ -f "$APPLIED" ]; then
        tac "$APPLIED" | while read -r p; do
            patch -p1 -R -d "$RUST_SRC" < "$HERE/patches/$p" >/dev/null || true
        done
        rm -f "$APPLIED"
    fi
}

# Recover from an interrupted run before applying anything.
if [ -f "$APPLIED" ]; then
    restore
fi
trap restore EXIT INT TERM

: > "$APPLIED"
while read -r p; do
    case "$p" in
        ''|'#'*) continue ;;
    esac
    patch -p1 -d "$RUST_SRC" --forward < "$HERE/patches/$p" >/dev/null
    echo "$p" >> "$APPLIED"
done < "$SERIES"

if [ "$#" -eq 0 ]; then
    set -- cargo build --release
fi
"$@"
