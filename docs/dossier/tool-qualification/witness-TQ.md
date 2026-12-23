# witness — Tool Qualification record (falcon v0.14.3)

**Tool:** witness  (MC/DC structural-coverage tool for WebAssembly)
**Version pinned:** witness 0.22.0 (via `rules_wasm_component`
toolchain pin in `MODULE.bazel`)
**Source:** PulseEngine `rules_wasm_component` repository
**Underlying runtime:** witness's embedded `wasmtime`-based runner
+ optional `--harness <cmd>` mode (used by falcon for the cascade)

## Use in falcon

Instruments Wasm core modules with branch counters, executes them,
emits LCOV + branch-counter JSON.

Falcon's witness pipeline today:

- **//:geofence-subject-coverage** (v0.13) — hand-written WAT
  module mirroring `Geofence::check`'s decision shape; smoke target
  proving the instrument → run → LCOV pipeline works end-to-end.
- **//:geofence-subject-rs-coverage** (v0.14.1) — real Rust subject
  calling `relay_lc::engine::Geofence::check` via three
  black_box-wrapped exports; WASI-free `wasm32-unknown-unknown`
  build.
- **//:falcon-cascade-coverage** (v0.13, `tags=["manual"]`) — full
  cascade target; by the latest record witness cannot parse the fused
  component
  ([#145](https://github.com/pulseengine/relay/issues/145)).
- **//:falcon-cascade-step-coverage** (v1.80) — the cascade through a
  synchronous copy of its component, run with `--harness` and
  `host/witness-wasi-harness`; 299 of 2,006 branches taken, measured
  locally, not in CI (FV-RELAY-STREAM-016).

## Cross-standard classification

| Standard                  | Falcon's classification | Rationale |
|---------------------------|-------------------------|-----------|
| IEC 61508-3 §7.4.4.7      | **T2** | Generates structural-coverage artifacts; output (LCOV + branch-counter JSON) is review-able and reproducible per the bazel build. |
| ISO 26262-8 §11           | **TCL2** — coverage tool; output influences acceptance but does not generate safety code; errors detectable by re-running. |
| ECSS-Q-ST-80C §5.4.8      | **Category B**. |
| EN 50128 §6.7.4           | **T2**. |

## Qualification approach

witness's role is **measurement**, not proof. A measuring tool can
fail in both directions: it can miss something that was run, and it
can report something as shown that was not. Falcon's
cross-confirmation, for branch counts only:

| witness claim                    | Independent confirmation                                  |
|----------------------------------|-----------------------------------------------------------|
| Branch IDs identified in module  | wasm-tools print + manual inspection of the instrumented module |
| Branch hit counts                | The smoke subject (WAT) has a known decision shape; the v0.14.1 Rust subject has three distinct entry points each exercising a known branch — observed counts match expectation |
| LCOV format conformance          | Standard LCOV consumers (lcov, genhtml) parse the output |

An undercount makes the coverage evidence look worse than it is. A
wrong "full MC/DC" or "proved" makes it look better, and nothing in
the table above would find that. Released versions of witness,
including 0.22.0 pinned here and 0.46.4, have such a known fault: they
can report a decision as fully covered, or a condition as proved, when
it is not (see the [0.46.4 release page](https://github.com/pulseengine/witness/releases/tag/v0.46.4)).
falcon therefore uses no "full" or "proved" result from witness as
evidence. It uses only counts of branches taken, and the counts on
the composed cascade have not been checked by a second method.

## Validation evidence

- `bazel build //:geofence-subject-coverage` (smoke; v0.13) — green;
  produces 4-branch JSON + LCOV.
- `bazel build //:geofence-subject-rs-coverage` (Rust subject;
  v0.14.1) — green; produces 2-branch JSON + LCOV (the
  Geofence::check call was fully inlined into the wrapper by LLVM —
  honest disposition in FV-FALCON-COV-003).
- Recipe pinned in `FV-FALCON-COV-001 / -002 / -003` `steps:`.
- witness toolchain version pinned in
  `rules_wasm_component/checksums/tools/witness.json`.

## Honestly out of scope

- A formal TQR. v1.0 work.
- Coverage of the cascade in CI: the cascade targets are
  `tags=["manual"]` and no automated check runs them.
- Source-line LCOV records: empty (`TN:wasm-bytecode` header only)
  because release-profile wasm carries no DWARF. Adding `debug =
  true` would emit DWARF but balloons the module; tracked as a
  future tightening.
