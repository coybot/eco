#!/usr/bin/env bash
# Build ArduCopter 4.7.1 (dbe79216) with the Neural-Fly patches and the neuralfly Rust library.
#
#   scripts/build_ardupilot.sh [sitl|CubeOrange|all]      (default: sitl)
#
# Environment:
#   NFLY_AP_DIR   ArduPilot checkout to use or create (default: <eco>/../eco-edge-wind-ardupilot)
#   CARGO         cargo binary (default: `cargo`, with rustup's stable toolchain first on PATH)
#
# Steps: clone ArduPilot at dbe79216 with submodules (if missing); on a clean checkout at
# dbe79216, create branch neuralfly-4.7.1 and apply ardupilot-patches/*.patch (plus
# ardupilot-patches/mac-build-only/*.patch on macOS); build the Rust static library for
# the target; configure waf with NFLY_RUST_LIB and build the copter.
# The Cube Orange build needs the Rust target thumbv7em-none-eabihf and arm-none-eabi-gcc;
# it is skipped (not installed) when either is missing.
set -euo pipefail

TARGET="${1:-sitl}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"           # drone/firmware/neuralfly
ECO="$(cd "$HERE/../../.." && pwd)"
AP_DIR="${NFLY_AP_DIR:-$ECO/../eco-edge-wind-ardupilot}"
AP_COMMIT=dbe792162d06cab66c3475fd5556bf7a120f119e   # Copter-4.7.1
PATCHES="$HERE/ardupilot-patches"
CRATE="$HERE/rust"

# rustup's stable toolchain first on PATH (cargo needs rustc next to it).
tc="$(rustup which cargo --toolchain stable 2>/dev/null || true)"
[[ -n "$tc" ]] && export PATH="$(dirname "$tc"):$PATH"
CARGO="${CARGO:-cargo}"

say() { printf '\n== %s\n' "$*"; }

# 1. ArduPilot checkout
if [[ ! -d "$AP_DIR/.git" ]]; then
    say "cloning ArduPilot into $AP_DIR"
    git clone -q https://github.com/ArduPilot/ardupilot "$AP_DIR"
    git -C "$AP_DIR" checkout -q "$AP_COMMIT"
    git -C "$AP_DIR" submodule update -q --init --recursive --depth 1
fi

# 2. Patches
if [[ -d "$AP_DIR/libraries/AC_NeuralFly" ]]; then
    say "patches already applied ($(git -C "$AP_DIR" rev-parse --short HEAD) on $(git -C "$AP_DIR" rev-parse --abbrev-ref HEAD))"
else
    [[ "$(git -C "$AP_DIR" rev-parse HEAD)" == "$AP_COMMIT" ]] || { echo "ArduPilot is not at $AP_COMMIT and not patched; refusing"; exit 1; }
    [[ -z "$(git -C "$AP_DIR" status --porcelain --untracked-files=no)" ]] || { echo "ArduPilot checkout has local changes; refusing"; exit 1; }
    say "applying patches"
    git -C "$AP_DIR" checkout -q -b neuralfly-4.7.1
    git -C "$AP_DIR" -c user.name=neuralfly -c user.email=neuralfly@localhost am -q "$PATCHES"/0*.patch
    if [[ "$(uname)" == Darwin ]]; then
        git -C "$AP_DIR" -c user.name=neuralfly -c user.email=neuralfly@localhost am -q "$PATCHES"/mac-build-only/*.patch
    fi
fi
cmp -s "$CRATE/include/neuralfly.h" "$AP_DIR/libraries/AC_NeuralFly/neuralfly.h" \
    || { echo "neuralfly.h differs between the crate and the patched ArduPilot; update the patch"; exit 1; }

# 3. waf's Python environment
VENV="$AP_DIR/.venv-build"
if [[ ! -x "$VENV/bin/python" ]]; then
    say "creating waf venv"
    uv venv -q "$VENV" --python 3.12
    uv pip install -q --python "$VENV/bin/python" empy==3.3.4 pexpect future pymavlink "setuptools<70"
fi
export PATH="$VENV/bin:$PATH"

build_board() {
    local board="$1" rust_target="$2"
    say "Rust static library for $board (${rust_target:-host})"
    local libdir="$AP_DIR/build-nfly-lib/$board"
    mkdir -p "$libdir"
    if [[ -n "$rust_target" ]]; then
        (cd "$CRATE" && RUSTFLAGS="-C target-cpu=cortex-m7" "$CARGO" build -q --release --lib --target "$rust_target")
        cp "$CRATE/target/$rust_target/release/libneuralfly.a" "$libdir/"
    else
        (cd "$CRATE" && "$CARGO" build -q --release --lib)
        cp "$CRATE/target/release/libneuralfly.a" "$libdir/"
    fi
    say "waf configure + build ($board)"
    (cd "$AP_DIR" && NFLY_RUST_LIB="$libdir/libneuralfly.a" ./waf configure --board "$board" \
        && rm -f "build/$board/bin/arducopter" "build/$board/bin/arducopter.apj" \
        && ./waf copter)
    ls -la "$AP_DIR/build/$board/bin/" | grep arducopter
}

if [[ "$TARGET" == sitl || "$TARGET" == all ]]; then
    build_board sitl ""
fi
if [[ "$TARGET" == CubeOrange || "$TARGET" == all ]]; then
    if ! rustup target list --installed 2>/dev/null | grep -qx thumbv7em-none-eabihf; then
        say "SKIP CubeOrange: Rust target thumbv7em-none-eabihf is not installed (needs: rustup target add thumbv7em-none-eabihf)"
    elif ! command -v arm-none-eabi-gcc >/dev/null; then
        say "SKIP CubeOrange: arm-none-eabi-gcc not found"
    else
        build_board CubeOrange thumbv7em-none-eabihf
    fi
fi
