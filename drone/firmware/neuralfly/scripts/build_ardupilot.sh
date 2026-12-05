#!/usr/bin/env bash
# Build ArduCopter 4.7.1 (dbe79216) with the Neural-Fly patches and the neuralfly Rust library.
#
#   scripts/build_ardupilot.sh [sitl|CubeOrange|all|CubeOrange-stock|sitl-stock]   (default: sitl)
#
#   sitl, CubeOrange, all   patched build with the Rust library (AP_NEURALFLY_ENABLED 1),
#                           into build/<board>
#   <board>-stock           the same checkout configured WITHOUT the library
#                           (AP_NEURALFLY_ENABLED 0, i.e. stock 4.7.1), into build-stock/<board>
#
# Environment:
#   NFLY_AP_DIR          ArduPilot checkout to use or create (default: <eco>/../eco-edge-wind-ardupilot)
#   NFLY_PREBUILT_LIB    path to an already built libneuralfly.a for the board being built; cargo is
#                        not run (for build machines without Rust: build the crate elsewhere with
#                        `cargo build --release --lib --target thumbv7em-none-eabihf` and copy it over)
#   ARM_GCC_DIR          Arm GNU toolchain root; its bin/ is put first on PATH (default: whatever
#                        arm-none-eabi-gcc is on PATH)
#   NFLY_JOBS            waf -j (default: waf's own choice)
#   CARGO                cargo binary (default: `cargo`, with rustup's stable toolchain first on PATH)
#
# Steps: clone ArduPilot at dbe79216 with submodules (if missing); on a clean checkout at
# dbe79216, create branch neuralfly-4.7.1 and apply ardupilot-patches/0*.patch (plus
# ardupilot-patches/mac-build-only/*.patch on macOS); build (or take) the Rust static library
# for the target; configure waf with NFLY_RUST_LIB and build the copter.
# Cube Orange needs the Rust target thumbv7em-none-eabihf (or NFLY_PREBUILT_LIB) and
# arm-none-eabi-gcc; it is skipped when either is missing.
set -euo pipefail

TARGET="${1:-sitl}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"           # drone/firmware/neuralfly
ECO="$(cd "$HERE/../../.." && pwd)"
AP_DIR="${NFLY_AP_DIR:-$ECO/../eco-edge-wind-ardupilot}"
AP_COMMIT=dbe792162d06cab66c3475fd5556bf7a120f119e   # Copter-4.7.1
PATCHES="$HERE/ardupilot-patches"
CRATE="$HERE/rust"
JOBS=()
[[ -n "${NFLY_JOBS:-}" ]] && JOBS=(-j "$NFLY_JOBS")
[[ -n "${ARM_GCC_DIR:-}" ]] && export PATH="$ARM_GCC_DIR/bin:$PATH"

# rustup's stable toolchain first on PATH (cargo needs rustc next to it).
if [[ -z "${NFLY_PREBUILT_LIB:-}" ]] && command -v rustup >/dev/null; then
    tc="$(rustup which cargo --toolchain stable 2>/dev/null || true)"
    [[ -n "$tc" ]] && export PATH="$(dirname "$tc"):$PATH"
fi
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

show_bins() {
    ls -la "$1" | grep arducopter || true
}

# A no_std Rust staticlib carries its own compiler_builtins, which on thumbv7em defines about
# 1,350 global symbols: libm (sinf, cosf, powf, fmod, ...), memcpy/memcmp/strlen and the
# __aeabi_* helpers. Linked as is, those come before newlib on the line and REPLACE newlib's
# versions for the whole firmware (measured: -17.8 kB of newlib, +30.9 kB of Rust builtins),
# so even NFLY_ENABLE 0 would not be stock maths. Pre-link the archive into one relocatable
# object that pulls only what nf_* needs, make every symbol but nf_* local, and re-archive.
hide_non_api_symbols() {
    local lib="$1" tmp
    tmp="$(mktemp -d)"
    arm-none-eabi-ld -r -o "$tmp/neuralfly.o" \
        -u nf_state_size -u nf_weights_id -u nf_init -u nf_reset -u nf_step -u nf_basis "$lib"
    arm-none-eabi-objcopy --wildcard --keep-global-symbol='nf_*' "$tmp/neuralfly.o"
    local undef exported
    undef="$(arm-none-eabi-nm -u "$tmp/neuralfly.o" || true)"
    exported="$(arm-none-eabi-nm -g --defined-only "$tmp/neuralfly.o" | awk '{print $3}' | tr '\n' ' ')"
    [[ -z "$undef" ]] || { echo "pre-linked neuralfly.o has undefined symbols: $undef"; exit 1; }
    say "Rust library pre-linked; exported symbols: $exported"
    rm -f "$lib"
    arm-none-eabi-ar rcs "$lib" "$tmp/neuralfly.o"
    rm -rf "$tmp"
}

build_board() {
    local board="$1" rust_target="$2"
    local libdir="$AP_DIR/build-nfly-lib/$board"
    mkdir -p "$libdir"
    if [[ -n "${NFLY_PREBUILT_LIB:-}" ]]; then
        say "prebuilt Rust static library for $board: $NFLY_PREBUILT_LIB"
        cp "$NFLY_PREBUILT_LIB" "$libdir/libneuralfly.a"
    elif [[ -n "$rust_target" ]]; then
        say "Rust static library for $board ($rust_target)"
        (cd "$CRATE" && RUSTFLAGS="-C target-cpu=cortex-m7" "$CARGO" build -q --release --lib --target "$rust_target")
        cp "$CRATE/target/$rust_target/release/libneuralfly.a" "$libdir/"
    else
        say "Rust static library for $board (host)"
        (cd "$CRATE" && "$CARGO" build -q --release --lib)
        cp "$CRATE/target/release/libneuralfly.a" "$libdir/"
    fi
    if [[ "$board" != sitl ]]; then
        hide_non_api_symbols "$libdir/libneuralfly.a"
    fi
    say "waf configure + build ($board, Neural-Fly)"
    (cd "$AP_DIR" && NFLY_RUST_LIB="$libdir/libneuralfly.a" ./waf configure --board "$board" \
        && rm -f "build/$board/bin/arducopter" "build/$board/bin/arducopter.apj" "build/$board/bin/arducopter.bin" \
        && ./waf copter ${JOBS[@]+"${JOBS[@]}"})
    show_bins "$AP_DIR/build/$board/bin/"
}

build_stock() {
    local board="$1"
    say "waf configure + build ($board, stock: no Rust library, AP_NEURALFLY_ENABLED 0)"
    (cd "$AP_DIR" && env -u NFLY_RUST_LIB ./waf configure --board "$board" --out build-stock \
        && ./waf copter ${JOBS[@]+"${JOBS[@]}"})
    show_bins "$AP_DIR/build-stock/$board/bin/"
}

cube_ok() {
    local need_rust="${1:-yes}"
    if [[ "$need_rust" == yes && -z "${NFLY_PREBUILT_LIB:-}" ]] && ! rustup target list --installed 2>/dev/null | grep -qx thumbv7em-none-eabihf; then
        say "SKIP CubeOrange: Rust target thumbv7em-none-eabihf is not installed (rustup target add thumbv7em-none-eabihf, or set NFLY_PREBUILT_LIB)"
        return 1
    fi
    if ! command -v arm-none-eabi-gcc >/dev/null; then
        say "SKIP CubeOrange: arm-none-eabi-gcc not found (set ARM_GCC_DIR)"
        return 1
    fi
    say "arm-none-eabi-gcc: $(arm-none-eabi-gcc --version | head -1)"
}

case "$TARGET" in
    sitl) build_board sitl "" ;;
    CubeOrange) cube_ok && build_board CubeOrange thumbv7em-none-eabihf ;;
    all) build_board sitl ""; cube_ok && build_board CubeOrange thumbv7em-none-eabihf ;;
    sitl-stock) build_stock sitl ;;
    CubeOrange-stock) cube_ok no && build_stock CubeOrange ;;
    *) echo "unknown target $TARGET"; exit 2 ;;
esac
