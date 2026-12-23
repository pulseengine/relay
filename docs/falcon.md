# falcon — verified dual-dna flight stack

**a flight-software application built inside [relay](../).**
falcon is what relay looks like when the cFS-isomorphic mission layer
(SCH, LC, HK, SC, DS, FM, HS, CS, MD, MM, TBL, CI, TO) is fused with
the PX4-style real-time control cascade (EKF, rate, attitude, position,
mixer) into one verified organism. *leeloo, not frankenstein.*

> falcon is part of [relay](../) — a verified stream-based component
> framework. relay is the substrate; falcon is the application.
> [wohl](https://github.com/pulseengine/wohl) is a parallel
> application of relay for home supervision.

## tagline

*falcon flies. relay routes.*

## what falcon is

- **dual-dna**: cFS mission semantics + PX4 control law, sharing one
  bus, one time, one verification CI. PID gains arrive through table
  services. EKF innovation emits through event services. geofence
  trips through limit-checker. mission ops *is* the outer ring of the
  control loop, not a separate process talking to it over a pipe.
- **verified at every layer**: every component carries the
  [overdo chain](https://pulseengine.eu/blog/overdoing-the-verification-chain/)
  — Verus + Rocq + Lean + Kani + proptest + tokio-rs/loom + sanitizers
  + cargo-mutants + rivet traceability + sigil signed evidence
  + criterion regression budget. MC/DC with witness is planned; it is
  not measured on the flight component yet
  ([#145](https://github.com/pulseengine/relay/issues/145)).
- **six safety domains, one chain**: DO-178C DAL-A (EASA U-space,
  military UAS), ISO 26262 ASIL-D (automotive look-aside),
  IEC 61508 SIL-4 (general FS), IEC 62304 Class C (medical delivery),
  ECSS-Q-ST-80C Cat A (smallsat constellation), EN 50128 SIL-4
  (railway inspection).
- **airframe-agnostic substrate**: the world spec
  `pulseengine:relay-worlds/falcon-quad` is one of several intended
  variants (`falcon-hex`, `falcon-coax`, `falcon-vtol`, `falcon-fw`).
  the control-cascade components are shared; only the mixer and the
  exported motor-pwm shape differ.

## status

**falcon-v1.27** — well past the original v1.0 milestone. The verified cascade
(Invariant-EKF → geometric SE(3) → ADRC → mixer) flies autonomous waypoint
missions in Gazebo Harmonic SITL, runs bare-metal on an emulated Cortex-M, and
sits behind a backend-agnostic hardware-abstraction seam (`FlightBackend`). It
is now a **WebAssembly Component Model component that runs in wasmtime**
(`falcon-v1.26`, the component is a downloadable release asset).

Shipped since v1.0: the **v1.x HAL arc** (supervisor + failsafes, the hardware
seam, a reference IMU driver, the HITL link, a libm qualification seam, the
WCET/Lyapunov proofs sorry-free), the **v1.16–v1.25 SITL-realism arc** (wind,
drag, IMU-bias, GNSS noise/outage, barometer, battery, atmosphere, motor
dynamics, ground effect, turbulence — surfacing five real falsification→fixes),
the **WASM component** (v1.26), and a **velocity-based touchdown controller**
(v1.27). See `CHANGELOG.md` for the per-release history and
`docs/dossier/v1.0-practical-readiness.md` for the honest capability-vs-gap
matrix.

**Honest boundary:** everything above is SITL / proof / emulation complete. The
remaining gaps — real sensor/actuator drivers, on-silicon validation, flight
tuning, and the meld → loom → synth → gale integration onto hardware (a
**separate project** consuming the WASM component) — are on the hardware side of
the seam. Nothing here claims to have flown an aircraft.

## is this for you?

falcon is **for** you if any of these match:

- you ship (or want to ship) drones into regulated airspace —
  EASA U-space BVLOS, FAA part 137/91/135, military UAS programs of
  record, medical delivery, infrastructure inspection.
- you're a smallsat / CubeSat / lunar program that wants cFS-grade
  flight semantics *plus* drone-style control loops (entry-descent-
  landing, propulsive operations).
- you're a tier-1 automotive integrator who needs ASIL-D control
  components with a paper trail.
- you want a flight stack whose evidence chain you can hand to an
  assessor across six different safety standards without rebuilding
  the dossier from scratch each time.

falcon is **probably not** for you if you want:

- a 30-USD hobby drone autopilot — use
  [PX4](https://px4.io/) directly; its racing-grade tuning and
  community are unmatched.
- a quick research platform — use
  [ArduPilot](https://ardupilot.org/) or
  [Crazyflie](https://www.bitcraze.io/) for fast iteration without
  the verification overhead.
- proprietary closed-source flight software — use
  [AuterionOS](https://auterion.com/) for the most mature commercial
  stack.

## quickstart — three runnable examples

the whole pulseengine stack, which the examples aim at: WIT-typed
components → meld static fusion → kiln runtime (sim) or synth AOT
(hardware) → sigil signed bundle → rivet
traceability evidence.

### example 1: `falcon-hello` (v0.1)

minimum viable flight stack. boots, answers QGroundControl's
heartbeat, blinks status LED. no flight dynamics, no control law —
just proves the pipeline.

```sh
cd examples/falcon-hello
bazel build //...                          # compile WASM components
meld fuse falcon-hello.world.wit \
  --output target/falcon-hello.bundle.wasm # static fusion
kiln run target/falcon-hello.bundle.wasm \
  --mavlink serial:///dev/ttyUSB0          # speak MAVLink to QGC

# in QGroundControl: vehicle appears, heartbeat lights up.
```

exercises: wit-bindgen, meld, kiln, relay-mavlink, relay-software-bus.

### example 2: `falcon-ekf-bench` (v0.2)

complementary-filter attitude estimator on a synthetic IMU log.
no hardware. compares the estimate with the known attitude and fails if
the error is above its limits. it is a native test program: no WASM, no
signature and no MC/DC measurement.

```sh
cargo run -p falcon-ekf-bench --release                 # without noise
cargo run -p falcon-ekf-bench --release -- --noise 0.2  # with sensor noise
```

exercises: relay-ekf.

### example 3: `falcon-sitl-hover` (v0.3)

headless lockstep SITL — **Gazebo Harmonic** (LTS to sep-2028) with
PX4 sitl conventions (`make px4_sitl gz_x500` is the 2025 reference)
driving simulated IMU / GPS / baro into the falcon component graph.
EKF + rate stabilizer + attitude controller + mixer run inside the
WASM components; motors converge to hover thrust. byte-identical
given seed. produces a rerun.io `.rrd` file for replay and audit.

```sh
cd examples/falcon-sitl-hover
bazel test //...                            # full overdo chain green
falcon-sim run --world falcon-quad \
  --backend gazebo-harmonic --headless \
  --seed 42 --duration 30s \
  --record hover.rrd                        # deterministic SITL run
sigil sign hover.rrd                        # signed evidence artifact
rerun hover.rrd                             # replay + inspect
```

exercises: the entire control cascade (EKF → rate → att → pos → mix),
deterministic Gazebo Harmonic SITL via MAVLink lockstep, rerun.io
evidence recording, full overdo chain on every component.

## release history & forward plan

> The original v0.1 → v1.0 increment plan (a complementary-filter EKF → PID
> rate → quaternion attitude → position → mixer cascade) was **superseded** at
> v0.21: the stack was re-architected around a research-grade **Invariant-EKF
> (SE₂(3))** estimator and **geometric SE(3)** control, with kernel-checked Lean
> Lyapunov + WCET proofs. The notes below describe what actually shipped. See
> `CHANGELOG.md` for the authoritative per-release record.

**Delivered (selected):**

| arc | what shipped |
|---|---|
| v0.21 → v1.0 | IEKF estimator · geometric SE(3) (Lean Lyapunov) · ADRC inner loop · control allocation · trajectory gen · simplex shield · adaptive-Q estimator consistency · spoof FDI — autonomous SITL mission, capstone v1.0 |
| v1.1 → v1.15 (HAL arc) | the `FlightBackend` seam + backend family (Sim / Hardware / HITL-link) · supervisor + geofence-RTL + battery failsafe · relay-fsm (Kani) · bare-metal Cortex-M · meld fusion · `relay-math` libm seam · reference ICM-42688 driver · readiness dossier |
| v1.16 → v1.25 (realism) | wind · drag · IMU bias-instability · GNSS noise/outage · barometer · battery drain · atmosphere · motor dynamics · ground effect · turbulence — five real falsification→fixes |
| v1.26 | **falcon-core as a WASM Component Model component**, runs in wasmtime (the component is a release asset) |
| v1.27 | velocity-based touchdown controller (closes the v1.24 ground-effect float) |

**Forward (this repo + a separate integration project):** the next arc hardens
the practical edges and hands the verified **WASM component** to a separate
integration project that carries it onto silicon — **meld → loom → synth →
gale → board**. See `docs/research/toolchain-to-hardware-roadmap.md`. Remaining
relay-side work: gz custom realism plugins, richer autonomy (replanning,
obstacle-aware geofence), the full driver suite, and hygiene follow-ups.

## verification matrix (per new component)

each control-cascade component carries the full overdo chain. (The v0.21+
verified cascade is **relay-iekf** (estimator), **relay-geo** (geometric
attitude/position), **relay-adrc** (inner rate loop), **relay-mix-quad**
(allocation) — replacing the legacy ekf/rate/att/pos/mix column names below.
Actually landed: a kernel-checked **Lean Lyapunov** proof for relay-geo, **Kani**
harnesses for the mixer + the relay-fsm safety, NEES estimator-consistency, and
the compositional-WCET proof — see `proofs/` and `CHANGELOG.md`.)

| chain layer | relay-iekf | relay-adrc | relay-geo | relay-geo | relay-mix-quad |
|---|---|---|---|---|---|
| Lean / Rocq (math) | EKF observability theorem | Lyapunov of rate loop | quaternion-error invariants | cascade stability | mixer geometry validity |
| Verus (SMT) | numerical bounds, state invariants | PID coefficient bounds, anti-windup | quaternion normalization | setpoint bounds | matrix arithmetic |
| Kani (bounded) | f32 → q15 quantization overflow | tick-rate edge cases | small-angle approx limits | mission edge cases | edge geometries |
| Z3 translation validation | loom passes on the EKF wasm | same | same | same | same |
| abstract interpretation | MIRAI prototype (v0.9) | TBD | TBD | TBD | TBD |
| proptest | random attitude perturbations | random commanded rates | random setpoints | random missions | random thrust vectors |
| tokio-rs/loom | host-side sensor reading | n/a | n/a | n/a | n/a |
| Miri / sanitizers | unsafe-region scan | n/a | n/a | n/a | n/a |
| cargo-mutants | test-adequacy on EKF | on PID | on quaternion | on mission | on mixer |
| witness MC/DC | not measured yet | not measured yet | not measured yet | not measured yet | not measured yet |
| rivet | every req linked to evidence | same | same | same | same |

## six-domain credit alignment

the same chain earns credit in six standards. drone-specific reading:

| standard | falcon-specific use case | year credit becomes valuable |
|---|---|---|
| DO-178C DAL-A + DO-333 | EASA U-space BVLOS · military deep-strike | 2027 U-space enforcement |
| ISO 26262 ASIL-D | drone-as-coprocessor for robotaxi guidance · ADAS look-aside | now (any T1 platform) |
| IEC 61508 SIL-4 | inspection drones in nuclear / chemical / oil-gas | now |
| IEC 62304 Class C | medical delivery drones (defibrillator, blood, organs) | 2027 (FDA active) |
| EN 50128 SIL-4 | railway track + tunnel inspection drones | 2026–2028 (DB / SNCF) |
| ECSS-Q-ST-80C Cat A | CubeSat constellation flight software (cFS-DNA reuse) | already valuable |
| EU CRA | all connected drone products in EU | 2027 enforcement |

each row is a market where PX4's current posture cannot ship under
credit. falcon enters all of them on day-one of credit by inheriting
the chain.

## architecture — leeloo, not frankenstein

```
   ┌───────────────────────────────────────────────────────────┐
   │  cFS-DNA (already in relay)   — mission / ops layer       │
   │  ───────────────────────────────────────────────────────  │
   │  ground link (ci/to) ⇄ ccsds/cfdp protocols              │
   │  stored command (sc/sca) → scheduler (sch)                │
   │  limit checker (lc)  ← housekeeping (hk)                  │
   │  data storage (ds) + file manager (fm)                    │
   │  events (evs) + tables (tbl) + time + executive (es)      │
   │  health & safety (hs) + checksum (cs) + memory (md/mm)    │
   │                                                           │
   │  timescale: 1–10 hz command rate                          │
   └───────────────────────────────────────────────────────────┘
                  ▲ stream<vehicle-state>, stream<heartbeat>
                  │ stream<sensor-reading>
                  ▼ stream<command-message>, stream<setpoint>
   ┌───────────────────────────────────────────────────────────┐
   │  PX4-DNA (new in relay/falcon)   — control / dynamics     │
   │  ───────────────────────────────────────────────────────  │
   │  sensor drivers (imu, gps, mag, baro)     host services   │
   │  ↓ stream<imu-sample>                                     │
   │  ekf (state estimator)              ─ 1000 hz             │
   │  ↓ stream<vehicle-state>                                  │
   │  pos-control + navigator            ─   50 hz             │
   │  ↓ stream<attitude-setpoint>                              │
   │  att-control                        ─  250 hz             │
   │  ↓ stream<rate-setpoint>                                  │
   │  rate-control                       ─ 1000 hz             │
   │  ↓ stream<torque-setpoint>                                │
   │  control-allocator (mixer)          ─ 1000 hz             │
   │  ↓ stream<motor-pwm>                                      │
   │  pwm-out / dshot (host service)                           │
   └───────────────────────────────────────────────────────────┘
```

shared cross-DNA flows:

- PID gains via `relay-tbl` (TBL load → mixer/controller pickup).
- EKF innovation health via `relay-evs`.
- geofence violations via `relay-lc` → `relay-sc` (RTL trigger).
- stored mission via `relay-sc` → setpoint stream.
- watchdog via `relay-hs` → safe-state landing.

## testing & simulation strategy

four-tier testing pyramid. each tier closes a different blind spot
(per the [overdo principle](https://pulseengine.eu/blog/overdoing-the-verification-chain/)).
the table names the workflow and step that runs each part, or says that
nothing runs it. "PR" is a pull request, "queue" the merge queue, "main" a
push to main.

| tier | what | workflow: step | when |
|---|---|---|---|
| 1: component proofs | Verus, the cFS-DNA mission-layer crates | `verus.yml`: Run every Verus proof | PR, queue, main; skipped if no crate or Bazel file changed |
| | Rocq + Gappa | `rocq.yml`: Kernel-check every Rocq + Gappa proof | main; PR if the proofs or `relay-math` changed |
| | Lean | `lean.yml`: Kernel-check every Lean proof | main; PR if the proofs changed |
| | Kani, one job per listed crate | `kani.yml`: Kani verify | queue, if a relevant file changed |
| | unit tests + proptest | `ci.yml`: cargo test | PR, queue, main |
| | witness MC/DC on the flight component | not run in CI ([#145](https://github.com/pulseengine/relay/issues/145)) | not measured yet |
| 2: closed-loop simulation | flight core and supervisor on the repository's own simulated vehicle, with randomised campaigns | `ci.yml`: Closed-loop safety suite + dispersion campaigns | PR, queue, main |
| | the WebAssembly components against the native code on that vehicle | `ci.yml`: cascade vs cascade-split twin, seam tests on both, both vs the mirror | PR, queue, main |
| | native flight core, 25 s hover in **Gazebo Harmonic** | `gazebo.yml`: Native cascade through the real bridge | PR, queue, main |
| | the WebAssembly component, 25 s hover in Gazebo, each motor command compared with the native code | `gazebo.yml`: Compose the published cascade and fly it through gz | PR, queue, main |
| | longer hovers, analytic and in Gazebo | `soak.yml` | nightly |
| 3: differential simulation | second physics engine (**MuJoCo 3**) and comparison with ArduPilot guidance | planned, not run in CI | not built yet |
| 4: hardware in the loop | flight computer on a real board, simulator on a host | planned, not run in CI; the link code in `falcon-hitl` is tested in one process only | not built yet |

**what is reproducible**: `falcon-plant`, the repository's lockstep
simulated vehicle, gives the same bytes for the same seed and the same
motor commands; a test in `ci.yml` checks that. the Gazebo flights are not
byte-identical from run to run: the server runs in real time and the
flight code follows its sensor stream. what the Gazebo run does compare bit
for bit is the WebAssembly component against the native code, fed the same
inputs.

**why Gazebo Harmonic as primary**: PX4 uses it for its own simulation,
so its models and conventions carry over.

**why MuJoCo 3 as the planned second engine**: a second, independent
physics engine that runs on the CPU, Apache-2.0. whether it gives the same
result on every run has not been measured here.

**why not Isaac Sim / Genesis / Project AirSim**: GPU non-determinism
or closed-source. cannot produce certifiable byte-identical evidence.
(Genesis stays on the shelf for massive-batch proptest fuzzing where
throughput beats determinism — v0.5+ maybe.)

**Drake's special role**: not the runtime sim. instead, Drake derives
per-airframe `MultibodyPlant` models symbolically from URDF/SDF, and
those derivations feed the Verus mixer-geometry proofs *and* the
Gazebo SDF. one source of truth for the plant model, used by both the
simulator and the proof. **falcon would be the first published WASM
flight stack + SymPy/Drake-derived plant + Verus/Lean attestation
combination.** no public precedent.

**visualization**: [rerun.io](https://rerun.io) for live + signed
`.rrd` evidence (chunks content-addressed by sigil), Foxglove for
post-hoc mcap review by auditors, PlotJuggler for time-series diff in
CI. all three are MIT/Apache, headless-capable.

## airframe variants

| world | motors | mixer | first ship |
|---|---|---|---|
| `falcon-quad` | 4 (X-config) | 4×4 trivial | v0.1 |
| `falcon-hex` | 6 | 6×4, fault-tolerant | v1.0 |
| `falcon-coax` | 2 counter-rotating | 2×4 + servo flaps | v1.0 (Ingenuity-class) |
| `falcon-vtol` | 4 hover + 1 cruise | mode-switched | v2.x |
| `falcon-fw` | 1 thrust + 3 servo | aileron / elevator / rudder | v2.x |

motor count and mixer geometry are baked into each world's exported
`stream<motor-pwm>` type. the control-cascade components are shared
across variants; only the mixer is airframe-specific (and Verus-checked
against the airframe geometry).

## dna donors — what we steal from

the architectural decisions behind falcon are traceable to specific
prior art:

- **[PX4](https://docs.px4.io/main/en/flight_stack/controller_diagrams)**
  — cascade math (rate / attitude / position / allocator / commander
  state machine). BSD-licensed. extract module-by-module, re-express
  as WIT components with Verus contracts. MC/VTOL/FW share the same
  controllers, which matches falcon's variant strategy.
- **[Drake (TRI/MIT)](https://drake.mit.edu/)** — composition
  primitives + symbolic dynamics derivation. leaf-system + port +
  diagram pattern. SOS-based stability proofs, HJB reachability,
  MPC, QP-based control allocation. BSD-3, formal-methods-friendly.
  used in falcon to derive each airframe's verified mixer geometry
  from first principles, with the same `MultibodyPlant` feeding both
  the Verus proofs and the Gazebo SDF — single source of truth.
  external validation: [arxiv 2405.20502](https://arxiv.org/pdf/2405.20502)
  (TRI's SOS-based quadrotor safety certificates).
- **[F´ (F-Prime, NASA JPL)](https://github.com/nasa/fprime)** — port
  discipline + cmd/tlm/event/param quadrant. flew on Ingenuity (72
  successful sorties on Mars). Apache-2.0. mine FPP (F-prime prime,
  their port-type DSL) for WIT interface design lessons.
- **[NASA cFS](https://cfs.gsfc.nasa.gov/)** — the mission-layer
  isomorphism is already in relay (SCH, LC, HK, SC, DS, FM, HS, CS,
  TBL, CI, TO, MD, MM, CCSDS, CFDP).
- **[Martins et al., IJASS 2025](https://link.springer.com/article/10.1007/s42405-025-01044-z)**
  — peer-reviewed "F´ + ROS2 hybrid via protobuf bridge", motivated
  by "ROS2 lacks determinism, F´ lacks ecosystem." external validation
  of falcon's architectural bet — WIT+meld+P3-streams is the synthesis
  that doesn't need the protobuf bridge.

dishonorable mention:
- **SMACCMPilot / Ivory + Tower (Galois HACMS)** — spiritual ancestor;
  stream-typed concurrency DSL pattern; archived 2020. read their
  experience report and move on.
- **ArduPilot** — disqualified by GPL-v3 viral licensing.

## where to look in this tree

```
relay/
├── falcon/
│   └── README.md             (this file)
├── wit/
│   ├── worlds/
│   │   └── relay-falcon.wit  (the falcon-quad world spec)
│   ├── interfaces/
│   │   ├── relay-control/    (typed control-cascade streams)
│   │   └── relay-mavlink/    (MAVLink protocol bridge)
│   └── components/
│       └── {ekf,attitude-control,rate-control,pos-control,mixer}/
├── crates/
│   └── relay-{ekf,att,rate,pos,mix,mavlink}/
├── host/
│   └── relay-{imu,gps,mag,baro,pwm}/
├── examples/
│   ├── falcon-hello/         (v0.1: MAVLink heartbeat)
│   ├── falcon-ekf-bench/     (v0.2: verified EKF)
│   └── falcon-sitl-hover/    (v0.3: full cascade in SITL)
├── proofs/
│   ├── verus/control/        (numerical stability)
│   ├── lean/control/         (Lyapunov, cascade WCET)
│   └── rocq/control/         (matrix invariants)
└── artifacts/
    ├── sysreq/STKH-FALCON-001.yaml          (stakeholder req)
    ├── sysreq/SYSREQ-FALCON-*.yaml          (system reqs)
    ├── swreq/SWREQ-FALCON-*.yaml            (sw reqs / Verus properties)
    ├── swarch/SWARCH-FALCON-001.yaml        (dual-DNA architecture)
    ├── swdd/SWDD-FALCON-*.yaml              (design descriptions)
    ├── features/FEAT-FALCON-v*.yaml         (release milestones)
    └── verification/FV-FALCON-*.yaml        (formal verification)
```

## related projects

- **[relay](../)** — the substrate falcon is built on.
- **[wohl](https://github.com/pulseengine/wohl)** — home supervision
  application of relay; parallel to falcon at a different scale.
- **[meld](https://github.com/pulseengine/meld)** — static WASM
  component fusion (build-time wiring).
- **[kiln](https://github.com/pulseengine/kiln)** — WASM interpreter
  and runtime for safety-critical systems.
- **[synth](https://github.com/pulseengine/synth)** — WASM-to-ARM
  AOT transcoder with mechanized correctness proofs.
- **[gale](https://github.com/pulseengine/gale)** — verified Rust
  RTOS (Zephyr-replacement for ASIL-D); the embedded host for falcon
  on real silicon.
- **[witness](https://github.com/pulseengine/witness)** — MC/DC
  branch coverage for WASM; produces the structural-coverage evidence
  in falcon's overdo chain.
- **[sigil](https://github.com/pulseengine/sigil)** — supply-chain
  signing; produces the in-toto envelopes around falcon binaries
  and evidence artifacts.
- **[rivet](https://github.com/pulseengine/rivet)** — typed knowledge
  graph for ASPICE / V-model traceability; the evidence-to-requirement
  linker. all falcon rivet artifacts live under `artifacts/`.
- **[loom](https://github.com/pulseengine/loom)** — formally verified
  WASM optimizer; runs the Z3 translation validation between
  pre-optimization and post-optimization WASM.
- **[spar](https://github.com/pulseengine/spar)** — AADL v2.3
  toolchain + deployment solver; for v1.0+ when component-to-target
  assignment becomes formal.
- **[temper](https://github.com/pulseengine/temper)** — repository
  hardening; enforces falcon's branch protection + signed commits +
  required reviewers.

## why this exists

the safety-critical drone market is structurally vacant. PX4 ships
under experimental waivers; cFS doesn't fly drones; F´ flew one Mars
helicopter but isn't a general flight stack; ArduPilot is GPL; Auterion
is closed and commercial.

EASA U-space rules enter enforcement in 2027. EU Cyber Resilience Act
2027. FDA medical delivery drone framework in active proposal.
the certification-grade drone market doesn't yet have an open,
verified, multi-domain candidate.

falcon's bet is that the same verification chain, applied honestly
across every component, earns credit across all six safety standards
simultaneously — and that the leeloo dual-DNA framing produces a
better flight stack than either cFS-alone or PX4-alone could.

*do the work once. earn credit six times.*

---

## status of this README

this README is a *requirements artifact*, not a code artifact. it
describes what falcon will be. v0.1 is what makes the first row of
the release table green. follow `artifacts/features/FEAT-FALCON-v*`
in rivet for milestone tracking.

`rivet list --type feature --tag falcon --format json` returns the
machine-readable roadmap. `rivet coverage --tag falcon` returns the
evidence-to-requirement coverage. `rivet impact --since HEAD~1` shows
which falcon artifacts a given commit changes.

if you're reading this in 2027 and v1.0 has shipped, this README
should already have been replaced by a *facts* artifact rather than
an *intent* artifact. if not, send a PR.
