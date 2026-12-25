#!/usr/bin/env bash
# The cascade / cascade-split TWIN DIFFERENTIAL (#575, SWREQ-FALCON-SPLIT-P01).
#
# Builds the monolithic `cascade` component exactly as scripts/build-components.sh
# publishes it (no_std, wasm32-unknown-unknown, 8 KiB shadow stack, relocations),
# builds the three split components, composes the split with `wac plug`, and
# flies both through tests/cascade-sitl-wasm in twin mode: one input stream,
# every motor command and every published flight-state field compared BIT FOR
# BIT, every tick, through an event-driven scenario that visits every mode and
# raises the failsafe bits (see tests/cascade-sitl-wasm/src/twin.rs).
#
# Both sides are SUPERVISED: both are components exporting `pilot`. There is no
# native mirror in this comparison to fall out of step with.
#
# ALL FOUR BUILDS ARE THE DEPLOYMENT BUILD: no_std (falcon-cm-rt bump arena,
# a CallScope opened by every export, #574), wasm32-unknown-unknown, an 8 KiB shadow stack,
# relocations and the extent markers — so the composed split is the
# multi-module artifact meld fuses (`--memory shared`), and what flies here is
# that build, not a std stand-in.
#
# FOUR CHECKS, all of which must pass:
#   1. the twin (cascade vs cascade-split, bit-exact) at 400 Hz and 1000 Hz;
#   2. the #609/#586 seam lifecycle tests against BOTH components
#      (tests/cascade-sitl-wasm/src/seam_tests.rs, `wasm_*` and `split_*`,
#      including the split's core-level arena soaks);
#   3. each component against the native mirror (DIFFERENTIAL=1), hold and
#      rotor-out, which must be bit-identical.
#   4. the estimator and control components, each alone, against the reference
#      vectors the native partitions record (refvec_gen.rs, REFVEC-P01).
#
# Needs cargo-component and wac. CI runs it in ci.yml's `cascade-split` job,
# which installs both (#638 finding 6).
#
# Usage:
#   scripts/split-differential.sh              # build, compose, compare
#   OUT=<dir> scripts/split-differential.sh    # keep the .wasm files in <dir>
#
# Honours CARGO_TARGET_DIR (one shared target dir keeps the disk cost down).
set -euo pipefail

HERE="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${OUT:-$(mktemp -d)}"
mkdir -p "$OUT"
TARGET=wasm32-unknown-unknown

# artifact <crate-dir> — the built .wasm, selected BY NAME (build-components.sh
# explains why a glob over a shared target dir picks the wrong crate).
artifact() {
  local dir="$1" name
  name=$(grep -m1 '^name *= *"' "$dir/Cargo.toml" | sed -E 's/.*"(.*)".*/\1/')
  name="${name//-/_}.wasm"
  for base in "${CARGO_TARGET_DIR:-}" "$dir/target"; do
    if [ -n "$base" ] && [ -f "$base/$TARGET/release/$name" ]; then
      echo "$base/$TARGET/release/$name"
      return
    fi
  done
  echo "ERROR: no $name built for $dir" >&2
  exit 1
}

DEPLOY_FLAGS="-C link-arg=--emit-relocs -C link-arg=-zstack-size=8192 -C link-arg=--export=__heap_base -C link-arg=--export=__data_end"
for c in cascade cascade-estimator cascade-control cascade-split; do
  echo "== $c (no_std, 8 KiB stack, relocations)"
  ( cd "$HERE/wasm/cm/$c" && \
    RUSTFLAGS="${RUSTFLAGS:-} $DEPLOY_FLAGS" \
    cargo component build --locked --release --target "$TARGET" --no-default-features )
  cp "$(artifact "$HERE/wasm/cm/$c")" "$OUT/$c.wasm"
done

echo "== wac plug"
wac plug "$OUT/cascade-split.wasm" \
  --plug "$OUT/cascade-estimator.wasm" \
  --plug "$OUT/cascade-control.wasm" \
  -o "$OUT/cascade-split-composed.wasm"

echo "== harness"
( cd "$HERE/tests/cascade-sitl-wasm" && cargo build --locked --release )
HARNESS="${CARGO_TARGET_DIR:-$HERE/tests/cascade-sitl-wasm/target}/release/cascade-sitl-wasm"

# TWO RATES. 400 Hz is the rate the rest of the wasm evidence flies at. 1000 Hz
# is the supervisor's design rate, the only one at which the armed-hold stage is
# DECISIVE for `keep_warm` (elsewhere the first control tick rebuilds the gyro
# filter and erases what `keep_warm` kept) — see twin.rs `F1ArmedHold`.
for DT in 0.0025 0.001; do
  echo "== twin @ dt=$DT: cascade (A, drives the plant) vs cascade-split (B)"
  DIFF_AGAINST="$OUT/cascade-split-composed.wasm" "$HARNESS" "$OUT/cascade.wasm" "" "$DT"
done

echo "== seam lifecycle tests (#609, #586) against cascade AND cascade-split"
( cd "$HERE/tests/cascade-sitl-wasm" && \
  CASCADE_WASM="$OUT/cascade.wasm" CASCADE_SPLIT_WASM="$OUT/cascade-split-composed.wasm" \
  cargo test --locked --release -- --include-ignored seam_tests )

echo "== reference vectors: both partition components replay every recorded tick (REFVEC-P01)"
( cd "$HERE/tests/cascade-sitl-wasm" && \
  CASCADE_ESTIMATOR_WASM="$OUT/cascade-estimator.wasm" CASCADE_CONTROL_WASM="$OUT/cascade-control.wasm" \
  cargo test --locked --release -- --include-ignored --nocapture refvec_gen )

for W in cascade.wasm cascade-split-composed.wasm; do
  echo "== $W vs the native mirror (DIFFERENTIAL=1): hold, then rotor-out"
  DIFFERENTIAL=1 "$HARNESS" "$OUT/$W" 6250 0.004
  FAIL_ROTOR=0@12 DIFFERENTIAL=1 "$HARNESS" "$OUT/$W" 6250 0.004
done
