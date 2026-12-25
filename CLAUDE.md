# CLAUDE.md

## Relay: Flight Software Components

Relay is a stream-based component framework for safety-critical real-time systems.
Components are stream transformers: typed input streams in, typed output streams out.
Composition is through stream wiring (P3 async), not centralized message routing.

Part of the [PulseEngine](https://github.com/pulseengine) toolchain.

### Tagline

*Relay routes.*

### Design Principles

1. **Streams, not callbacks** — Components declare typed `stream<T>` inputs/outputs. Composition is stream wiring.
2. **Each component uses the tracks that fit it** — Kani in the flight crates, Rocq and Gappa for sine and cosine, Verus and Rocq in the mission-layer crates, Lean for models of control and timing. Say what is not proven.
3. **Domain-agnostic core** — The framework works for spacecraft, drones, automotive, industrial. Domain types are separate WIT packages.
4. **P3-native** — Designed for WASM Component Model Preview 3 async. Callback lifting mode for embedded.
5. **Gale-backed** — On embedded targets gale provides the operating system services. Its scheduler is not verified yet.

### Architecture

```
WIT interfaces (typed streams)
    ↓
Guest components (Rust, compiled to WASM)
    ↓
Meld (fuses components, wires streams at build time)
    ↓
Loom (optimizes stream access patterns)
    ↓
Kiln (std path) or Synth → Gale (embedded path)
```

### Build

```bash
cargo build
cargo test
```

### Formal Verification

The proof tools we use, each where it fits:
- **Verus**: SMT verification of component logic in the mission-layer crates. No trait objects, closures, or async in verified code.
- **Rocq**: Theorem proofs about models of five mission-layer engines (limit checker, scheduler, stored commands, health, file transfer), and error bounds for sine and cosine.
- **Lean**: Mathematical proofs about models of timing, buffer sizes and control stability. The control law in these models is not the one that flies.
- **Kani**: Bounded model checking for runtime edge cases.

```bash
bazel test //:verus_test
```

### Traceability

ASPICE V-model traceability via Rivet:
```bash
rivet validate
rivet coverage
```

### Key Rules

- Use `rivet validate` to verify changes to artifact YAML files
- Use `rivet list --format json` for machine-readable artifact queries
- Follow the [PulseEngine Formal Verification Guide](https://pulseengine.eu/guides/VERIFICATION-GUIDE.md)
- Goal: all three proof tracks for the logic that flies. No flight component has all three yet.
