# SWREQ-FALCON-ENDURANCE-P01 — history

This file holds the history that used to sit in the `description` of
`artifacts/swreq/SWREQ-FALCON-ENDURANCE-P01.yaml`. It was moved out on
2026-12-04 because the requirement's statement was lost in it: a blind
requirement-quality review found old and current statements contradicting each
other in the one field. The requirement now carries only its current statement;
everything below is kept verbatim as the record of how it got there.

| date | event | ref |
|---|---|---|
| 2026-09-17 | moved from v1.139 to v1.140, alongside HOLD-P01 | release plan |
| 2026-09-17/18 | analytic tier found vacuous (no torque, no disturbance); fixed, `IMU_NOISE` added | #435, #452, #456 |
| 2026-10-01 | demoted verified -> implemented: three of its own clauses unmet | #497 |
| 2026-10-02..07 | native gz ladder reaches 3600 s on six scheduled nights | #507, #523 |
| 2026-10-07 | wasm leg built; found judging altitude only; horizontal bar added | run 37621040540 |
| 2026-10-07 | both legs hold the hour, horizontally judged | run 37639930795 |
| 2026-10-07/08 | promoted implemented -> verified in a code-free PR | #528 |
| 2026-10-08 | first scheduled nightly at floor 3600 on both legs | run 37764076289 |
| 2026-10-09 | gz verdict bars tightened to the requirement's own figures | #546 |

Related issues: #403, #413, #434, #435, #497, #499, #507, #523, #528, #546.
Evidence artifact: `FV-FALCON-ENDURANCE-001`.

## Original description text (verbatim, as of e58db2e)

```text
READ THE STATUS FIELD, NOT THIS PARAGRAPH. This requirement is `verified`
as of 2026-10-08 (#528). The demotion text immediately below is HISTORY,
kept because the three clauses it names are what the promotion had to
answer and deleting it would erase the reason the evidence looks as it
does. The resolution is ~340 lines down. An independent clean-room review
flagged that a reader meets "THREE CLAUSES ARE UNMET" and "NOT YET
OBSERVED to pass" at the top of a `verified` artifact and reasonably
concludes the status is wrong; this header exists so that first paragraph
cannot be read as current.

---- HISTORY FROM HERE ----

DEMOTED verified -> implemented 2026-10-01 by independent review (#497).
THREE OF THIS REQUIREMENT'S OWN "shall" CLAUSES ARE UNMET:

(1) "at least ONE HOUR on the reference Gazebo plant" HAS NEVER RUN. On a
`schedule` event `github.event.inputs` is empty, so soak.yml's
`MAX="${GZ_MAX_S:-120}"` fell back to 120 s. The job printed
"::warning::gz hold is 120s, short of the 1 h ENDURANCE-P01 target" and
SUCCEEDED, every night. Introduced when GZ_MAX_S was bound through `env:`
to close a `${{ }}` injection -- the injection fix was right, the default
was not. Now climbs to 3600 s on a schedule; NOT YET OBSERVED to pass.

(2) THE RATCHET COULD NOT CATCH A REGRESSION. `GZ_FLOOR_S` sat at 25 s
against a measured 120 s, so a 4.8x regression would have passed. Now 120.

(3) "BOTH PATHS. The soak shall run the wasm component as well as the
native binary" -- there is NO such step. `grep -in wasm soak.yml` exits 1.

This artifact's own text says "Only the gz number satisfies this
requirement; the analytic soak exists to keep the math half honest". The
analytic 12 h tier IS sound and nightly-green with the noise
(FV-FALCON-ENDURANCE-001) -- it just is not what this requirement asks
for. Re-promotion needs a gz hour actually observed, and the wasm path
built, in a code-free PR.

Commanded to hold a fixed NED position, the vehicle shall remain within
1.0 m horizontally and 0.5 m vertically of the setpoint for at least ONE
HOUR on the reference Gazebo plant, and shall be exercised nightly at
multi-hour durations on the analytic plant.

WHY IT EXISTS. The current ceiling is about 26 seconds (#403). A flight
stack whose hold is measured in seconds cannot do the job the vehicle
exists for; every mission length of interest is minutes to hours.

WHAT IS ALREADY TRUE, MEASURED. The control law and every integrator are
numerically stable over hours. On the analytic plant, flightcore scenario,
250 Hz:

  duration     final_dist   rms_steady   est_z     wall
  1 h          0.01 m       0.01 m       -1.99 m   1.32 s
  4 h          0.01 m       0.01 m       -1.99 m   5.36 s
  12 h         0.01 m       0.01 m       -1.99 m   16.01 s

Twelve hours is ~10^7 ticks with no drift in the hold, no growth in any
integrator, and no f32 degradation. So the hours problem is NOT windup,
NOT numeric drift, and NOT the controller. Whatever breaks at 26 s is in
the gz sensor path — 5 Hz aiding, real noise, the estimator's response to
them — which is where #403 must be diagnosed.

HOW MUCH THAT EVIDENCE IS WORTH, honestly. The analytic plant is close to
the mixer's own inverse, so it cannot reveal an allocation error and it
does not model sensor noise, latency or the aiding cadence. A 12 h PASS
there establishes that the MATH does not degrade. It does not establish
that a vehicle flies. Only the gz number satisfies this requirement; the
analytic soak exists to keep the math half honest cheaply, and to localise
any future regression to one side of that line.

COST, which is why this is affordable nightly. 12 h of analytic flight
costs 16 s of wall clock (~2700x real time), so the whole multi-hour tier
is seconds of compute. The gz tier runs near real time (RTF ~0.85-0.98),
so an hour of gz flight costs about an hour — nightly, not per-PR.

THE RATCHET. Until the gz hold reaches an hour, the nightly job shall
record the longest duration that holds and FAIL if it regresses below the
established floor. A number that is published every night and may not get
worse is worth more than a target nobody measures.

BOTH PATHS. The soak shall run the wasm component as well as the native
binary, per SWREQ-FALCON-WASMEQ-P01 — an endurance property that holds for
only one of the two is a seam defect, and a divergence that takes an hour
to appear is exactly what a per-PR differential cannot see.

DEPENDS ON: #403 (horizontal divergence at ~26 s) is the blocking defect.
#413 (battery defaults to a healthy 16.0 V) also matters here: a real
endurance flight must eventually trip a battery failsafe, and today it
never can.

FALSIFICATION: wrong if a 1 h stationary 2 m gz hold leaves the vehicle
more than 1.0 m horizontally or 0.5 m vertically from the setpoint, or if
the analytic 12 h soak shows any unbounded integrator.

RELEASE PLAN (2026-09-17). Moved from v1.139 to v1.140, alongside HOLD-P01. An hours-long hold is meaningless while a 60 s hold diverges, so the two land together and HOLD-P01 comes first.

CORRECTION (2026-09-17, #435), kept rather than rewritten above. The analytic plant this requirement cites (`MockPhysics`) applies NO torque: the vehicle cannot tilt, so its 12 h PASS is a one-dimensional altitude hold. It does support "no altitude-loop windup and no f32 drift over ~10^7 ticks". It does NOT support "the hours problem is NOT the controller": a plant that cannot tilt never exercises the attitude or horizontal-position loops, which is exactly where #403 fails, and #434 then showed that loop is unstable under sparse aiding. The Tier-1 soak must move to a plant that can tilt (SimBackend) and check horizontal hold.

THE ANALYTIC TIER WAS VACUOUS FOR TWO REASONS (#435, measured
2026-09-18), not the one the issue names:

  1. NO TORQUE. `MockPhysics::step` summed the motor commands into a
     collective and applied no moment at all ("the mixer's torque is
     approximated as zero in this scaffold"), so the vehicle could not
     tilt whatever the attitude loop commanded. It now applies the
     verified mixer's own allocation (`motors_to_torque_signs` scaled by
     0.25, matching `SimBackend`, so the two analytic plants respond to a
     motor command alike).

  2. NOTHING DISTURBED IT. Even with torque, the scenario starts level at
     the setpoint on a perfectly symmetric plant, so the horizontal loop
     is never excited and the hold is 0.000 m by construction at any
     duration. The bench gained an `IMU_NOISE` knob (the one #435 used
     locally and never committed); gz bakes noise into its own sensors so
     it is a no-op there, and the default 0.0 leaves every existing
     scenario byte-identical.

WHAT THE TIER MEASURES NOW (mock, gyro sigma 0.01, 250 Hz, 5 Hz aiding):

  | flight | horizontal peak | horizontal final | altitude |
  |---|---|---|---|
  | 120 s | 0.24 m | 0.11 m | 0.01 m |
  | 1 h | 0.37 m | 0.13 m | 0.01 m |
  | 12 h | 0.46 m | 0.16 m | 0.01 m |

Before the change every one of those rows was 0.000 m horizontal.

THE NIGHTLY JOB MEASURES THE SAME THING. `soak.yml`'s analytic tier runs
with `IMU_NOISE: '0.01'`, the sigma this table is measured at. Without it
the job would keep reporting a 12 h PASS at 0.000 m — the guardrail
passing vacuously while the requirement claims a measured hold (caught in
review of #456, 2026-09-18).

AND IT CATCHES THE DEFECT IT USED TO HIDE. The same torque-capable,
disturbed plant run against the PRE-#452 estimator diverges: 1 746 m
horizontal at 120 s, and 124 km at 1 h with the altitude estimate at
5e22 m. The vacuous plant concealed exactly the fault the gz plant
showed as a 40 s ceiling (#403/#434) — which is why a 12 h PASS on it
was worth nothing.


======================================================================
CLAUSE (1) IS NOW SATISFIED BY MEASUREMENT (2026-10-07). The hour has
run, on the reference Gazebo plant, FOUR NIGHTS RUNNING:

  2026-10-03  longest holding duration 3600s
  2026-10-04  longest holding duration 3600s
  2026-10-05  longest holding duration 3600s
  2026-10-06  longest holding duration 3600s

and every rung passed on the way up — 25 / 40 / 60 / 90 / 120 / 300 /
900 / 3600 s, each one PASS, read from the nightly `gz endurance watch`
job's own ladder output. #497 was right that it "HAS NEVER RUN": a
`schedule` event left `github.event.inputs` empty so
`MAX="${GZ_MAX_S:-120}"` capped every nightly at 120 s. #507 fixed that
default, and the ladder has climbed the whole way ever since.

CLAUSE (2) IS FIXED IN THE SAME CHANGE. `GZ_FLOOR_S` sat at 120 against a
measured 3600 — the SAME defect #497 caught at 25-vs-120, at a worse
ratio: the floor trailed the measurement by 30x, so a 30x endurance
regression would have passed silently. Ratcheted to 3600, which is also
the requirement's target, so from here any regression below an hour fails
the nightly.

CLAUSE (3) REMAINS UNMET, AND IT IS WHY THIS STAYS `implemented`.
"BOTH PATHS. The soak shall run the wasm component as well as the native
binary" — `grep -in wasm .github/workflows/soak.yml` still exits 1. There
is no wasm leg. An endurance property that holds for only one of the two
paths is not the property this requirement states, and the wasm harness
exists (tests/cascade-sitl-wasm, which already holds 2.00 m on gz and
carries the rotor-out verdict), so this is wiring rather than new work.

ALSO CORRECTED, because I recorded the opposite: I had written that the
nightly schedule was "unproven" and that the 03:17 slot "did not fire".
Both wrong — five consecutive successful nightlies exist, and the run I
called absent fired at 09:43 the same morning. My claim came from
`gh run list --limit 4`, where 34 broken push-event runs from the #498
outage had crowded every scheduled run out of the window. The real
schedule finding is duller: GitHub throttles this cron by ~6-7 h
(03:17 -> ~09:00-10:20). It fires daily and succeeds, so the "watched
nightly" clause is met. `scripts/soak-freshness.rs` now measures that
directly instead of by eye.

======================================================================
CLAUSE (3) IS NOT MET, AND I BRIEFLY RECORDED THAT IT WAS (2026-10-07).
The correction is kept in full because the mistake is this requirement's
own recurring shape: a gate that passes having checked less than it claims.

WHAT I DID. The wasm leg was built and its ladder flew all eight rungs to
3600 s (run 37621040540, 92 min 40 s). I read "longest holding duration
3600s", recorded clause (3) as measured, wrote that the error "SHRINKS
down the ladder ... the opposite shape from #403", and ratcheted
WASM_FLOOR_S 25 -> 3600 on the strength of it.

WHAT WAS ACTUALLY MEASURED. Altitude. The harness's nominal verdict barred
`|err| > 0.5 m` on `commanded {want} m, reached {alt} m` and printed "PASS:
closed the loop AND held the commanded altitude". Horizontal position was
computed (main.rs:515) and PRINTED (:517) but checked only for FINITENESS
(:529). The 1.0 m horizontal bar existed solely in the rotor-out branch,
gated on FAIL_ROTOR, which the ladder never sets; `peak_horiz_full` was
updated only inside `if let Some((r, at)) = fail_rotor`, so on a nominal
flight it stayed 0.0 forever. A component could have been leaving the area
at every rung and the ladder would have printed PASS at every rung.

AND THE PRINTED NUMBER NEVER REACHED THE LOG. soak.yml's own output
allowlist was `grep -E 'LOOP CLOSES|STATE RETURN|HOLD ERROR|^PASS|^FAIL'`
— no `horizontal`. FOURTH time this repo has lost a verdict line to an
output allowlist, after FDI_TRACE, RING_TRACE and ROTOR-OUT in
scripts/gz-trial.rs. So the one number that would have exposed the gap was
generated every rung and discarded by the same change that needed it.

"THE OPPOSITE SHAPE FROM #403" IS RETRACTED. #403 is a HORIZONTAL
divergence. A vertical error settling to 0.00 m says nothing about it, and
the analytic tier had already established that altitude is the easy axis
(0.01 m at 12 h). The interesting half was the one not measured.

----------------------------------------------------------------------
CLAUSE (1) WAS AUDITED FOR THE SAME DEFECT AND IS SOUND. This mattered
more than the wasm gap, because clause (1)'s evidence is already on main.
The native `--scenario=flightcore` verdict's nominal arm is

  final_dist < 0.5 && rms_steady < 0.5 && final_horiz < 1.0 && peak_horiz < 1.0

on `last_true` — PLANT TRUTH, not the estimate — with the peak taken over
the whole run. THE BARS NOW EQUAL THE REQUIREMENT'S FIGURES (#546): they read
`rms_steady < 1.0` and `peak_horiz < 2.0` until 2026-10-09. The old peak bar
was justified as covering the
climb-out. Its own comment records that it "used to be the ALTITUDE error
alone, so every gz hold verdict to date reported horizontal drift as zero
by construction". So the six nightly hours ARE horizontally judged, and
the native job's filter keeps `verdict`, so the numbers are in the logs.
At 3600 s (run 37605915444):

  final_dist 0.00  rms_steady 0.00 | final_horiz 0.02  peak_horiz 0.05  rms_horiz 0.02

Five centimetres of peak horizontal over an hour, against a 2.0 m bar — a
40x margin, six nights running. Clause (1) stands on its own evidence.

----------------------------------------------------------------------
THE FIX, AND PROOF IT CAN FAIL. The wasm harness now tracks peak
horizontal UNCONDITIONALLY on plant truth and bars the nominal hold with
the native leg's own two bars, deliberately not new ones. Measured on the
mock plant, 100 s, same component:

  IMU_NOISE   altitude |err|   horiz final   horiz peak   old verdict   now
  0.0         0.04 m           0.000 m       0.000 m      PASS          PASS
  0.05        0.02 m           0.683 m       1.251 m      PASS          PASS
  0.3         0.06 m           3.144 m       7.882 m      PASS          FAIL

The third row is the defect on demand: altitude held to 6 cm, well inside
its 0.5 m bar, while the vehicle sat 3.14 m off station having wandered
7.88 m — and the old verdict called that "held the commanded altitude".
The bar has never been live before, so it was proven to fire rather than
assumed to. Note the quiet mock plant reads 0.000 m by construction (this
artifact records why), so mock cannot validate this bar on its own; the
excitation knob is what makes the control meaningful.

WHAT IS ESTABLISHED HORIZONTALLY FOR THE WASM PATH: 25 s, at 0.014 m,
from the per-PR gazebo.yml leg. Nothing longer. WASM_FLOOR_S is therefore
back to 25 — reverting my own ratchet, because a 3600 floor backed by an
altitude measurement is worse than a 25 floor, it merely LOOKS ratcheted.

AND THERE IS A STANDING REASON TO EXPECT A GAP. gazebo.yml's wasm leg runs
25 s with the comment: "Beyond ~26 s a separate horizontal divergence takes
over, tracked in #403 — this leg stops short of it deliberately and says
so." So the component's horizontal behaviour past ~26 s is an OPEN
question, and the 3600 s ladder could not answer it. The honest position
is that clause (3) has a built, horizontally-judged leg and NO result yet.

NEXT, AND IT IS ONE RUN: dispatch the soak with gz_max_s=3600 so BOTH legs
produce a horizontally-judged hour in a single run. Then set WASM_FLOOR_S
from what the wasm leg actually holds, and only then is clause (3)
answerable either way.

#403 STAYS OPEN, AND MORE PRECISELY THAN BEFORE: fixed on the NATIVE path
(six consecutive hours at 0.05 m peak, 40x margin), UNKNOWN on the
component path, which is where its 25 s ceiling note still points.

THE NATIVE TIER'S RED IN RUN 37621040540 IS NOT THE CEILING RETURNING. It
logged "longest holding duration 25s (floor 120s)" -> REGRESSED, because I
dispatched `gz_max_s=25` from a branch cut before the floor was ratcheted:
the job honoured the input, climbed to 25 s, and the ratchet correctly
rejected it. The wasm leg ignored the same dispatch (its ladder is
hardcoded) and ran the full ladder. Recorded because a red endurance gate
is precisely what a later reader would misread as a regression.

THE NIGHT COUNT IN THE BLOCK ABOVE IS SIX, NOT FOUR. That block lists
10-03..10-06 because that is what the window held when it was written;
36991404659 (10-02) and 37605915444 (10-07) each also published 3600s.

======================================================================
THE RESULT IS IN, AND BOTH PATHS HOLD THE HOUR — HORIZONTALLY JUDGED
(run 37639930795, dispatched with gz_max_s=3600 so both legs fly the same
ladder under the same verdict in one run). This is the measurement the
block above said was missing, and it answers all three demotion clauses.

  rung     native final/peak      wasm final/peak
  25s      0.01 / 0.01 m          0.023 / 0.041 m
  40s      0.01 / 0.01 m          0.007 / 0.016 m
  60s      0.01 / 0.02 m          0.018 / 0.032 m
  90s      0.03 / 0.05 m          0.013 / 0.039 m
  120s     0.03 / 0.04 m          0.033 / 0.042 m
  300s     0.02 / 0.05 m          0.043 / 0.043 m
  900s     0.02 / 0.06 m          0.039 / 0.058 m
  3600s    0.01 / 0.06 m          0.026 / 0.066 m

Both legs: "longest holding duration 3600s". Altitude |err| 0.00 m from
the 60 s rung on, on both. The two paths agree to 0.016 m on final and
0.006 m on PEAK horizontal at the hour, and both sit 15-30x inside this
requirement's own 1.0 m horizontal and 0.5 m vertical bounds.

WHY THIS IS CITED AS MEASUREMENTS RATHER THAN "THE GATE PASSED". The
gates USED TO enforce `peak_horiz < 2.0` and
`rms_steady < 1.0`, LOOSER on both aggregates than this
requirement states. RESOLVED BY #546 on 2026-10-09: the bars are now
`peak_horiz < 1.0` and `rms_steady < 0.5`, equal to the requirement's own
figures, so a green gate IS now evidence for its words. The discipline below
stands regardless — citing measurements rather than "the gate passed" is what
let the gap be noticed at all. Matching the native bars was still right — a
BOTH-PATHS clause needs the two legs judged alike — but it means a green
gate is not by itself evidence for the requirement's own words. The
numbers above are, and they are quoted from the job logs rather than
inferred from a conclusion.

CLAUSE (1): MET. Six consecutive scheduled nightlies at 3600 s plus this
run, on a verdict that bars horizontal on plant truth.
CLAUSE (2): MET ON BOTH LEGS. GZ_FLOOR_S 3600 (#523) and WASM_FLOOR_S
ratcheted 25 -> 3600 in the same change as this record. The flake worry
that made me revert the earlier ratchet is answered by data — stated
precisely, because I first wrote it wrong. I had said the native tier "has
gone six nights at a 3600 floor with no false red"; those six nightlies
ran at floor 120, which is what their own logs print. What the history
DOES establish is the load-bearing part: all EIGHT rungs COMPLETED on each
of the six nights, every one publishing 3600 s, so a 3600 floor would have
produced zero reds across it. Same ladder, same runner class, six samples.
CLAUSE (3): MET. The leg exists, judges the horizontal half, and reaches
the hour.

FALSIFICATION, RE-EVALUATED AGAINST ITS OWN WORDS: "wrong if a 1 h
stationary 2 m gz hold leaves the vehicle more than 1.0 m horizontally or
0.5 m vertically from the setpoint, or if the analytic 12 h soak shows any
unbounded integrator." Measured: 0.026 m horizontal and 0.00 m vertical at
1 h on the component, 0.01 m / 0.00 m on native; the analytic 12 h tier is
nightly green with IMU_NOISE 0.01. Not falsified.

AND IT REFUTES A PREMISE WE HAD WRITTEN DOWN TWICE. gazebo.yml's wasm leg
carried the comment "beyond ~26 s a separate horizontal divergence takes
over, tracked in #403 — this leg stops short of it deliberately". That
ceiling is gone on this path: 0.066 m peak over a full hour. The 25 s
per-PR duration is now a COST choice, not a ceiling being avoided, and the
comment has been corrected rather than quietly dropped. #403 is therefore
fixed on BOTH paths, and stays open only until a tag ships the component
half (merged is not released).

WHAT IS STILL NOT CLAIMED: this is the gz plant, not the airframe; the
peak bar is looser than the requirement's words (above); and one
horizontally-judged ladder is one observation per path at the hour, backed
by six nights of native history and by the two legs agreeing.

======================================================================
PROMOTED implemented -> verified (2026-10-07), in a CODE-FREE PR per the
two-commit rule. #497 demoted this requirement for three unmet clauses of
its own text; all three are now measured, and the FALSIFICATION statement
is evaluated against its own words rather than against a green check.

FALSIFICATION: "wrong if a 1 h stationary 2 m gz hold leaves the vehicle
more than 1.0 m horizontally or 0.5 m vertically from the setpoint, or if
the analytic 12 h soak shows any unbounded integrator."

  1 h gz hold, native   final_horiz 0.01 m   vertical 0.00 m
  1 h gz hold, wasm     final_horiz 0.026 m  vertical 0.00 m
  analytic 12 h         nightly green at IMU_NOISE 0.01, no integrator growth

Both an order of magnitude inside both bounds. NOT FALSIFIED.

WHY THE CITATION IS MEASUREMENTS AND NOT "THE GATES PASSED", restated
here because it is the one thing that could make this promotion hollow:
the gates barred `peak_horiz < 2.0`, LOOSER than the 1.0 m this requirement
states — closed by #546 on 2026-10-09, with three gz runs measuring
peak_horiz at 0.01 / 0.02 / 0.03 m against the new 1.0 m bar. Matching the native bars across both legs was right —
a BOTH-PATHS clause needs the two judged alike — but it means a green
nightly is not by itself evidence for the requirement's own number. The
per-rung figures above and in the table earlier in this file are, and they
were read out of the job logs rather than inferred from a conclusion.

WHAT THE VERIFIER NOW EXECUTES. FV-FALCON-ENDURANCE-001's steps covered
the ANALYTIC tier only — nothing touching the gz hour, the ratchet or the
wasm leg, which are exactly the three clauses the demotion named. TEN
steps were added with this promotion (the text said "eleven"; `git show
1b4dc1b | grep -c "^+        - run:"` is 10 — corrected rather than left,
because a miscounted evidence claim is the same class as an unsourced one) so the evidence the gate runs matches
the clauses that were unmet. Promoting against the old step set would have
repeated "verified on half of itself", the error #499 caught on FAULT-005
and the reason this requirement was demoted in the first place.

WHAT REMAINS TRUE AND UNCLAIMED: this is the gz plant, not the airframe;
the hour is one horizontally-judged observation per path, backed by six
consecutive nights of native history and by the two legs agreeing to
0.006 m on peak; and the nightly now ratchets at 3600 on both legs, so a
regression below the hour fails rather than warns.

======================================================================
THE RATCHET IS NOW PROVEN ON A SCHEDULED RUN, not just a dispatched one
(2026-10-08). This requirement was promoted on run 37639930795, which was
a `workflow_dispatch`. The distinction mattered: clause (1) of its own
demotion was caused precisely by a SCHEDULE event behaving differently
from a dispatch - `github.event.inputs` is empty on a schedule, so
`MAX="${GZ_MAX_S:-120}"` capped every nightly at 120 s while the job
printed a warning and SUCCEEDED.

The first scheduled nightly at the ratcheted floor, run 37764076289
(event=schedule, 2026-10-08T10:31Z), all three jobs success:

  gz endurance    longest holding duration 3600s (floor 3600s, target 3600s)
                  10:47 -> 12:18, 1h31m
  wasm endurance  longest holding duration 3600s (floor 3600s, target 3600s)
                  10:56 -> 12:30, 1h34m
  notice          "BOTH PATHS reached the hour, HORIZONTALLY JUDGED -
                  wasm 3600s alongside the native tier"

So both legs hold the hour UNPROMPTED, at a floor equal to the target,
which means a regression below the hour now FAILS the nightly rather than
warning. That is the ratchet clause (2) asks for, observed rather than
configured.

A LOG-READING TRAP, recorded because it would have produced a confident
wrong reading: the same job logs also contain

  REGRESSED: ${BEST}s < floor ${GZ_FLOOR_S}s

with the variables UNEXPANDED. That is Actions echoing the step's source,
including the `if` branch NOT taken - not an error. The same shape appears
in verus.yml's log, where `run=true` and `run=false` both match a naive
grep. Before concluding from an error string in a step log, check whether
its variables are expanded.

```
