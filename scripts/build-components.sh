#!/usr/bin/env bash
# Build ALL falcon Component-Model components and emit a versioned bundle into
# dist/falcon-components-vMM/:
#
#   falcon-flight-vMM.wasm        — pulseengine:falcon-flight (standalone, wasmtime-runnable)
#   falcon-iekf-vMM.wasm          — pulseengine:falcon-cascade ekf-component (IEKF SE₂(3))
#   (falcon-ekf — the legacy Mahony filter — is NO LONGER PUBLISHED, #589; see BUNDLE_DIRS)
#   falcon-attitude-vMM.wasm      — pulseengine:falcon-cascade attitude-component
#   falcon-rate-vMM.wasm          — pulseengine:falcon-cascade rate-component
#   falcon-position-vMM.wasm      — pulseengine:falcon-cascade position-component
#   falcon-mixer-vMM.wasm         — pulseengine:falcon-cascade mixer-component
#   falcon-cascade-vMM.wasm       — pulseengine:falcon-cascade orchestrator
#   falcon-cascade-{split,estimator,control}-vMM.wasm
#                                 — the same vehicle in three parts, one file
#                                   each (SWREQ-FALCON-SPLIT-P02)
#   manifest.json                 — name + file + sha256 + bytes + toolchain
#   SHA256SUMS                    — canonical checksums for all .wasm artifacts
#
# The flight component is also smoke-tested in wasmtime after building:
# run-stabilization < 0.1 rad, run-position-hold < 0.6 m — the same gate
# scripts/build-flight-component.sh uses.
#
# This emission is MANUAL/bench (the CI gate runner lacks the wasm32-wasip2
# component toolchain — cargo-component — like the gz / meld steps). Run it at
# release time and attach the dist/ directory to the GitHub release.
#
# Usage:
#   scripts/build-components.sh <MAJOR.MINOR>           # build all + bundle into dist/
#   scripts/build-components.sh <MAJOR.MINOR> <tag>     # …then attach to <tag>
#     e.g. scripts/build-components.sh 1.56 falcon-v1.56.0
#
# Requires: cargo-component (0.21.1+), wasmtime.
# Compatible with bash 3 (macOS system bash).
set -euo pipefail

MM="${1:?usage: build-components.sh <MAJOR.MINOR> [release-tag]}"
TAG="${2:-}"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
BUNDLE_DIR="$HERE/dist/falcon-components-v$MM"
# START FROM AN EMPTY BUNDLE. SHA256SUMS below globs ./*.wasm, so anything left
# here by an earlier build — e.g. a falcon-ekf from before #589 — would be
# checksummed and cosign-signed as if it were part of this release. The
# manifest/SHA256SUMS agreement guard further down would catch that and fail,
# but a release should not depend on a guard to undo a stale directory.
rm -rf "$BUNDLE_DIR"
mkdir -p "$BUNDLE_DIR"

# THE PUBLISHED COMPONENT SET — defined ONCE. It used to be spelled out in three
# separate loops (build listing, manifest, release upload), which is how a list
# drifts. falcon-ekf is deliberately ABSENT (#589, maintainer decision
# 2026-10-21): it is the legacy Mahony filter, not the estimator falcon-core
# flies, and it exported the IDENTICAL `pulseengine:falcon-cascade/ekf@0.11.0`
# interface as falcon-iekf — so a consumer resolving by interface could not tell
# the flight estimator from the legacy one, and pinning the wrong one passed
# every downstream check (measured by the integrator, pulseengine/jess#293).
# The crate (wasm/cm/ekf) and the Bazel legacy pipeline that still fuse it are
# #411's scope; this removes it only from what we PUBLISH.
# The three cascade-* parts are separate files, not composed and not fused:
# the estimator runs on the M4, the other two on the M7.
BUNDLE_DIRS="flight iekf attitude rate position falcon-mixer cascade cascade-estimator cascade-control cascade-split"

RUSTC_VER=$(rustc --version 2>/dev/null | cut -d' ' -f2)
CC_VER=$(cargo component --version 2>/dev/null | awk '{print $NF}')
TOOLCHAIN_STR="rustc=$RUSTC_VER cargo-component=$CC_VER"

# ---------------------------------------------------------------------------
# build_component <dir>
# Builds the component in wasm/cm/<dir>, finds the output .wasm, copies it
# to the bundle dir as falcon-<dir>-vMM.wasm, and prints the destination path.
# ---------------------------------------------------------------------------
# Components that are `no_std` build for wasm32-unknown-unknown, NOT
# wasm32-wasip2 (v1.131). `target_env = "p2"` is the wasip2 RUST TARGET, which
# links wasi-libc — and wasi-libc's cabi_realloc goes through malloc, which
# emits `memory.grow`. `memory.grow` is what makes
# `meld fuse --memory shared --address-rebase` reject a component (gale#89,
# meld#299), so it blocks the single-address-space MCU lowering these
# components exist for. A component does NOT need the wasip2 target to be a
# valid Component-Model P2 component: falcon-rate built for
# wasm32-unknown-unknown is a component (0061736d0d000100) with ZERO wasi
# imports. gale provides gust:os/gust:hal, not WASI, so nothing on this path
# should be linking wasi-libc at all.
#
# Add a component here as it is converted to no_std (jess's per-stage lowering
# report is the priority order). A std component still needs wasip2.
NOSTD_COMPONENTS=" flight iekf attitude rate position falcon-mixer cascade cascade-estimator cascade-control cascade-split "

# STACK SIZE (v1.134, OCI-P06). Components shipped an UNTUNED 1 MB shadow stack
# — the wasm-ld default, never set. `__stack_pointer` init IS the stack size:
# the stack is [0, SP) growing down and static data begins exactly at SP, so an
# untuned component reserves 1 MB before its first byte of data.
#
# That is fatal for the MCU lowering these components exist for. meld's
# `--share-stack` (v0.48.0) places ONE region sized max_i(stack_i) across the
# fused set, so a single untuned participant sizes the region for everyone:
# 1 MB vs the F100's 8 KB SRAM, or 4x the M7's 256 KB DTCM (jess, meld#370).
#
# PER-STAGE rather than uniform, because the two sizings differ by 8x in the
# world where --share-stack is NOT used (total = sum, not max) and are a wash
# in the world where it is — and --share-stack's precondition holds only for
# the five LEAVES (the `cascade` orchestrator's frame is live across all of
# them, so fusing it in breaks the one-live-at-a-time envelope).
#
# Values: scry static bounds (jess) rounded generously — 5-32x headroom on the
# small stages, 2x on iekf. The method was corroborated independently here:
# scry bounds `flight` at 10688, and a build-and-execute bisection put the real
# floor between 10240 (traps) and 12288 (passes, output bit-identical to the
# 1 MB control). So the bound sits inside the measured bracket.
#
# MEASURED HERE, not inherited: rate passes its through-wasm closed-loop proof
# at 512 B with convergence identical to the 1 MB build (0.193 s). flight needs
# 12288 and gets 16384 — it is the standalone demo with every stage nested in
# ONE component, is NOT in the fuse set, and must not be used to size the leaves.
#
# ekf and cascade have no published bound; both get 8192 (iekf's tier) as the
# conservative choice. Tighten when they get an execution oracle.
component_stack() {
  case "$1" in
    rate|attitude|position|falcon-mixer) echo 512   ;;
    iekf|ekf|cascade)                    echo 8192  ;;
    cascade-estimator|cascade-control|cascade-split) echo 8192 ;;
    flight)                              echo 16384 ;;
    *)                                   echo 16384 ;;
  esac
}

component_target() {
  case "$NOSTD_COMPONENTS" in
    *" $1 "*) echo "wasm32-unknown-unknown" ;;
    *)        echo "wasm32-wasip2" ;;
  esac
}

build_component() {
  local dir="$1"
  local wasm_dir="$HERE/wasm/cm/$dir"
  local target
  target=$(component_target "$dir")
  printf "  building %-16s (%s)..." "$dir" "$target" >&2
  # FAIL LOUD (v1.130): this used to end in `|| true`, so a build error was
  # printed and then IGNORED — the script fell through to a stale artifact from
  # a previous build and shipped it. That is exactly how falcon-rate:1.129.0 was
  # published as a raw CORE MODULE: the no_std wasip2 build failed
  # ("module does not export a function named `cabi_realloc`"), the failure was
  # swallowed, and the fallback picked up a pre-componentization module.
  # A build failure must stop the bundle, not degrade it silently.
  # RELOCATION METADATA (v1.134, OCI-P05). meld's shared-memory fusion places
  # each module at a non-zero base and REBASES its absolute addresses. It can
  # only do that if the module carries `linking` / `reloc.*` sections. Without
  # them it refuses — correctly, since silently mis-rebasing would produce a
  # component that links and then misbehaves at runtime:
  #
  #   component 'mixer.wasm' module 0 is placed at a non-zero shared-memory base
  #   but carries no relocation metadata (linking/reloc.*); its absolute
  #   addresses cannot be rebased safely.
  #
  # Measured by jess on the v1.133 components (jess#167): ALL SIX had
  # reloc-sections=0, so `meld fuse --memory shared --address-rebase` rejected
  # the cascade. Zero `memory.grow` (OCI-P02) was NECESSARY but NOT SUFFICIENT;
  # this is the second, independent blocker.
  #
  # It must be on the FINAL link. `wasm-ld -r` (an unresolved relocatable
  # object) is NOT sufficient: its stored values are addends, not final
  # addresses, so a consumer cannot rebase from them.
  #
  # EXPORT THE EXTENT MARKERS EXPLICITLY (v1.134.1). meld reads `__heap_base`
  # to learn a component's true static end — data AND .bss — so it can pack the
  # shared region without under-reserving. Do NOT rely on the toolchain
  # exporting it as a side effect of --emit-relocs.
  #
  # MEASURED, and it cost us a release: on rustc 1.96.1 the markers ARE exported
  # with --emit-relocs alone, which is what I verified locally and then told meld
  # (meld#370) made their second flag unnecessary. The release runner builds with
  # rustc 1.98.0, where they are NOT — so falcon-v1.134.0 shipped with relocation
  # metadata and NO `__heap_base`/`__data_end`, falsifying its own criterion (1).
  # meld's original two-flag ask was right; my one-flag conclusion was an artifact
  # of a local toolchain that happened to be two minors behind CI.
  #
  # Explicit is cheap and version-proof: redundant on 1.96, load-bearing on 1.98.
  if ! ( cd "$wasm_dir" && RUSTFLAGS="${RUSTFLAGS:-} -C link-arg=--emit-relocs -C link-arg=-zstack-size=$(component_stack "$dir") -C link-arg=--export=__heap_base -C link-arg=--export=__data_end" cargo component build --locked --release --target "$target" --no-default-features 2>&1 ) \
       | tee /tmp/falcon-build-$dir.log | grep -E "^error" | sed 's/^/    /' >&2; then
    : # grep found no "^error" lines — that is the success path
  fi
  if grep -qE "^error" /tmp/falcon-build-$dir.log 2>/dev/null; then
    echo " ERROR: cargo component build failed for $dir (see above)" >&2
    exit 1
  fi
  # Prefer the wasip2 path; cargo-component <0.20 emits wasip1.
  # Select the artifact BY NAME, never `ls *.wasm | head -1` (v1.130). The old
  # glob picked whatever sorted first in the target dir — with a shared
  # CARGO_TARGET_DIR (a common CI disk-saving setting) that is a DIFFERENT
  # crate's component: building `rate` picked up falcon_flight_component.wasm
  # because "flight" < "rate". It would then be published under the wrong name.
  # cargo turns - into _ for the artifact filename.
  local crate_name artifact src
  crate_name=$(grep -m1 '^name *= *"' "$wasm_dir/Cargo.toml" | sed -E 's/.*"(.*)".*/\1/')
  artifact="${crate_name//-/_}.wasm"
  src=""
  for tgt in "$target" wasm32-wasip2 wasm32-wasip1; do
    if [ -f "$wasm_dir/target/$tgt/release/$artifact" ]; then
      src="$wasm_dir/target/$tgt/release/$artifact"; break
    fi
    # honour a shared CARGO_TARGET_DIR if one is set
    if [ -n "${CARGO_TARGET_DIR:-}" ] && [ -f "$CARGO_TARGET_DIR/$tgt/release/$artifact" ]; then
      src="$CARGO_TARGET_DIR/$tgt/release/$artifact"; break
    fi
  done
  if [ -z "$src" ]; then
    echo " ERROR: no .wasm found" >&2
    exit 1
  fi
  # Artifact slug: strip leading "falcon-" from dir if present (avoids
  # "falcon-falcon-mixer") so all 8 names are falcon-<slug>-vMM.wasm.
  local slug="${dir#falcon-}"
  local dest="$BUNDLE_DIR/falcon-$slug-v$MM.wasm"
  cp "$src" "$dest"
  # ASSERT the payload really is a Component, not a core module (v1.130).
  # jess found falcon-rate:1.129.0 shipped as a core module — `meld fuse`
  # rejected it outright. The OCI config mediaType says "component" regardless
  # of the bytes, so metadata cannot catch this; check the 8-byte header.
  #   core module : 00 61 73 6d 01 00 00 00
  #   component   : 00 61 73 6d 0d 00 01 00
  magic=$(od -An -tx1 -N8 "$dest" | tr -d ' \n')
  if [ "$magic" != "0061736d0d000100" ]; then
    echo " ERROR: $dest is NOT a wasm component (header $magic)" >&2
    echo "        expected 0061736d0d000100; a core module is 0061736d01000000" >&2
    exit 1
  fi
  local bytes
  bytes=$(wc -c < "$dest" | tr -d ' ')
  printf " %s bytes\n" "$bytes" >&2
  # stdout: only the dest path (captured by callers)
  echo "$dest"
}

smoke_test_flight() {
  local wasm="$1"
  # Install, don't skip: the release job installs wasmtime so this smoke-test
  # RUNS and validates the component before shipping; dev hosts have it too. This
  # branch is only a FALLBACK for an ad-hoc bundle build on a box without wasmtime
  # — it warns loudly rather than aborting (caught: v1.57.0 release exit 127 when
  # wasmtime wasn't installed). To validate locally: `cargo install wasmtime-cli`.
  if ! command -v wasmtime >/dev/null 2>&1; then
    echo "== skipping flight smoke-test (wasmtime not on PATH) =="
    return 0
  fi
  echo "== smoke-testing flight component in wasmtime =="
  local stab pos
  stab=$(wasmtime run --invoke 'run-stabilization()' "$wasm" 2>/dev/null)
  pos=$(wasmtime run --invoke 'run-position-hold()' "$wasm" 2>/dev/null)
  awk -v s="$stab" -v p="$pos" \
    'BEGIN{ if (s<0.1 && p<0.6) printf("   PASS: stab %.4f<0.1 rad, pos %.4f<0.6 m\n", s, p); \
             else { printf("   FAIL: stab %s pos %s\n", s, p); exit 1 } }'
}

# ---------------------------------------------------------------------------
# Build every component of BUNDLE_DIRS in order
# ---------------------------------------------------------------------------
echo "== building the falcon CM components: $BUNDLE_DIRS =="

for dir in $BUNDLE_DIRS; do
  build_component "$dir" > /dev/null
done
FLIGHT_WASM="$BUNDLE_DIR/falcon-flight-v$MM.wasm"

# P3 STREAM artifacts (bazel-built, not cargo-component): the composed
# flight-control stream pipeline + its Meld-lowered runnable CORE module. Added
# to the bundle so the bundle SHA256SUMS (cosign-signed in release.yml) attests
# them — closing the FV-RELAY-STREAM-014 gap (v1.77). The cascade CI job already
# builds these targets, so a build failure here is loud, not silent.
# PRECONDITION is not "bazel exists" — it is "bazel can RESOLVE this workspace".
# MODULE.bazel local_path_override's four sibling rules_* repos, so on any
# machine without them checked out beside relay, bazel is present and the build
# fails at fetch:
#     ERROR: An error occurred during the fetch of repository 'rules_verus+'
# GitHub's ubuntu-latest ships bazelisk, so `command -v bazel` alone was true on
# a runner that cannot possibly resolve the graph — the gazebo workflow (#386)
# failed on exactly this after its comment asserted bazel would be absent.
_stream_prereqs_ok() {
  command -v bazel >/dev/null 2>&1 || return 1
  for r in rules_verus rules_wasm_component rules_rocq_rust rules_lean; do
    [ -d "$HERE/../$r" ] || return 1
  done
  return 0
}
if _stream_prereqs_ok; then
  echo "== building P3 stream artifacts (bazel) =="
  # Composed only: //:falcon-cascade-stream-fused is not built or bundled
  # until meld can fuse stream built-ins (#715; meld ADR-10 step 6). Through
  # v1.142 the bundled fused artifact carried four unresolved stream shim
  # imports ("" "0".."3", meld#558) and could not run. meld 0.71 fuses it, but no host
  # runs it yet (kiln#621). bazel.yml fails when it starts to fuse.
  bazel build //:falcon-cascade-stream-composed
  tgt=falcon-cascade-stream-composed
  src=$(bazel cquery --output=files "//:$tgt" 2>/dev/null | grep -E '\.wasm$' | head -1)
  [ -n "$src" ] && [ -f "$src" ] || { echo " ERROR: no .wasm for //:$tgt" >&2; exit 1; }
  cp "$src" "$BUNDLE_DIR/$tgt-v$MM.wasm"
  echo "  $tgt-v$MM.wasm  <-  $src"
else
  echo "== WARNING: bazel or the sibling rules_* repos unavailable — P3 stream artifacts NOT bundled =="
fi

# Helper: artifact filename from dir name (strips leading "falcon-")
artifact_name() { local s="${1#falcon-}"; echo "falcon-$s-v$MM.wasm"; }

# Re-list with sizes
echo ""
echo "artifacts:"
for dir in $BUNDLE_DIRS; do
  fname=$(artifact_name "$dir")
  f="$BUNDLE_DIR/$fname"
  printf "  %-34s  %s bytes\n" "$fname" "$(wc -c < "$f" | tr -d ' ')"
done

# ---------------------------------------------------------------------------
# Smoke-test the flight component (it has wasmtime-invokable exports)
# ---------------------------------------------------------------------------
smoke_test_flight "$FLIGHT_WASM"

# ---------------------------------------------------------------------------
# Emit SHA256SUMS
# ---------------------------------------------------------------------------
echo "== writing SHA256SUMS =="
( cd "$BUNDLE_DIR" && shasum -a 256 ./*.wasm > SHA256SUMS )
cat "$BUNDLE_DIR/SHA256SUMS"

# ---------------------------------------------------------------------------
# Emit manifest.json (hand-written JSON — avoids jq dependency)
# ---------------------------------------------------------------------------
echo "== writing manifest.json =="
MANIFEST="$BUNDLE_DIR/manifest.json"
{
  printf '{\n'
  printf '  "bundle_version": "%s",\n' "$MM"
  printf '  "toolchain": "%s",\n' "$TOOLCHAIN_STR"
  printf '  "components": [\n'
  first=1
  json_escape() { sed -e 's/\\/\\\\/g' -e 's/"/\\"/g'; }
  emit_entry() {  # $1=name $2=file $3=kind $4=role $5=description
    local dest="$BUNDLE_DIR/$2" sha bytes desc
    sha=$(shasum -a 256 "$dest" | awk '{print $1}')
    bytes=$(wc -c < "$dest" | tr -d ' ')
    desc=$(printf '%s' "$5" | json_escape)
    if [ "$first" = "1" ]; then first=0; else printf ',\n'; fi
    printf '    { "name": "%s", "file": "%s", "kind": "%s", "role": "%s", "description": "%s", "sha256": "%s", "bytes": %s, "toolchain": "%s" }' \
      "$1" "$2" "$3" "$4" "$desc" "$sha" "$bytes" "$TOOLCHAIN_STR"
  }
  # ROLE (#411, SWREQ-FALCON-CLAIMS-P01). `kind` said "flight-component" for all
  # eight cargo components — the undrivable demo, four legacy stages the flight
  # core does not fly, and the flight core itself alike. `role` says which is
  # which; `description` is the component's Cargo.toml description (the same
  # text published as its OCI description, held honest by
  # scripts/check-component-claims.rs).
  role_of() {
    case "$1" in
      cascade)                    echo "flight-core" ;;
      cascade-estimator|cascade-control|cascade-split) echo "flight-core-part" ;;
      iekf|falcon-mixer)          echo "flight-core-stage" ;;
      attitude|rate|position)     echo "legacy-stage" ;;
      flight)                     echo "demo" ;;
      *)                          echo "unclassified" ;;
    esac
  }
  for dir in $BUNDLE_DIRS; do
    slug="${dir#falcon-}"
    cdesc=$(sed -n 's/^description *= *"\(.*\)"$/\1/p' "$HERE/wasm/cm/$dir/Cargo.toml" 2>/dev/null | head -1)
    emit_entry "falcon-$slug" "falcon-$slug-v$MM.wasm" "flight-component" "$(role_of "$dir")" "$cdesc"
  done
  # The P3 stream artifacts are IN the bundle and therefore covered by the
  # cosign-signed SHA256SUMS — but until v1.136 they were absent from this
  # manifest. A consumer read 8 components, unpacked 10 .wasm, and had no
  # machine-readable way to tell which was which: `falcon-cascade-v*.wasm`
  # (the cargo-component cascade jess fuses) sits beside
  # `falcon-cascade-stream-{composed,fused}-v*.wasm` (the P3 stream variants,
  # a different thing with a near-identical name). Two SIGNED artifacts the
  # manifest did not describe is exactly the "which artifact did you actually
  # verify?" ambiguity jess raised on #202. `kind` answers it mechanically
  # rather than by reading filenames.
  tgt=falcon-cascade-stream-composed   # fused dropped, #715
  if [ -f "$BUNDLE_DIR/$tgt-v$MM.wasm" ]; then   # absent on the bazel-absent path
    emit_entry "$tgt" "$tgt-v$MM.wasm" "p3-stream-artifact" "legacy-stream-demonstrator" \
      "relay P3 async stream-composition demonstrator (SWREQ-RELAY-STREAM-P15), built from the LEGACY five-stage controllers (relay-att, relay-pos, relay-rate via wasm/cm/cascade/src/orch.rs). NOT the falcon flight core, and a different control law from falcon-cascade (#411)."
  fi
  printf '\n  ]\n}\n'
} > "$MANIFEST"
echo "  manifest.json written"

# GUARD (v1.136): the signed SHA256SUMS and the manifest must describe the SAME
# set. They drifted silently from v1.77 to v1.135 — the two P3 stream artifacts
# were signed but undescribed — because nothing compared them. Asserting it here
# means the next artifact added to the bundle cannot be attested-but-anonymous.
missing=$(
  python3 - "$BUNDLE_DIR" <<'PY'
import json, sys, os
b = sys.argv[1]
declared = {c["file"] for c in json.load(open(os.path.join(b, "manifest.json")))["components"]}
summed = {l.split()[1].lstrip("./") for l in open(os.path.join(b, "SHA256SUMS")) if l.strip()}
print(" ".join(sorted(summed - declared)))
PY
)
if [ -n "$missing" ]; then
  echo " ERROR: signed by SHA256SUMS but undescribed in manifest.json: $missing" >&2
  exit 1
fi
echo "  manifest/SHA256SUMS agree on every bundled artifact"

# GUARD (#589): no two PUBLISHED components may target the same world. A consumer
# resolves by INTERFACE, so two components exporting the same interface are
# indistinguishable to it: v1.140.0 shipped falcon-ekf (legacy Mahony) and
# falcon-iekf (the flight estimator) both as `world ekf-component`, both
# exporting `pulseengine:falcon-cascade/ekf@0.11.0`, and pinning the wrong one
# passed every downstream check (pulseengine/jess#293). This checks the SOURCE
# declaration (package.metadata.component.target.world in each Cargo.toml), not
# the built artifacts — the release job has no wasm-tools — which is enough to
# stop the pair being re-added to BUNDLE_DIRS. The artifact-level form (every
# `export pulseengine:falcon-cascade/<iface>` has exactly one exporter) was run
# by hand for #589 with v1.140.0's bundle as the positive control.
dupworld=$(for dir in $BUNDLE_DIRS; do
    w=$(awk '/^\[package\.metadata\.component\.target\]/{t=1;next} /^\[/{t=0} t && /^world *=/{gsub(/[" ]/,"",$0); sub(/^world=/,"",$0); print; exit}' "$HERE/wasm/cm/$dir/Cargo.toml")
    [ -n "$w" ] && printf '%s %s\n' "$w" "$dir"
  done | sort | awk '{c[$1]++; who[$1]=who[$1]" "$2} END {for (w in c) if (c[w]>1) print w":"who[w]}')
if [ -n "$dupworld" ]; then
  echo "::error::two published components target the same world — a consumer cannot tell them apart (#589):"
  echo "$dupworld"
  exit 1
fi
echo "  every published component targets a distinct world"

echo ""
echo "== bundle: $BUNDLE_DIR =="
ls -lh "$BUNDLE_DIR"

# ---------------------------------------------------------------------------
# Optionally attach to a GitHub release
# ---------------------------------------------------------------------------
if [ -n "$TAG" ]; then
  echo "== attaching bundle to release $TAG =="
  UPLOAD_FILES=()
  for dir in $BUNDLE_DIRS; do
    UPLOAD_FILES+=("$BUNDLE_DIR/$(artifact_name "$dir")")
  done
  UPLOAD_FILES+=("$BUNDLE_DIR/SHA256SUMS" "$BUNDLE_DIR/manifest.json")
  gh release upload "$TAG" "${UPLOAD_FILES[@]}" --clobber
fi
