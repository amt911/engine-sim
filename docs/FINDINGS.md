# FINDINGS — engine-sim

> This is the repo's **non-obvious gotchas log**. `AGENTS.md` § *Start here* makes it
> mandatory reading before debugging or touching the build, and mandatory writing whenever you
> discover something that cost you time and **is not deducible from the code**.

## What goes here

An entry earns its place only if **all** of these hold:

- It cost real time to discover (a wrong path taken, a silent failure, a misleading error).
- It is **not** deducible by reading the code or the tests — a reader of the source would not
  infer it.
- It will bite again: it's a property of the stack, the environment or the tooling, not a
  one-off typo you already fixed.

Not here: how the architecture works (that's `AGENTS.md`), what a feature does (that's
`user-stories.md`), or a bug you fixed in the same change (that's the commit + its regression test).

## Format

One `###` entry per finding, newest first. Keep each to a few lines — a long entry means it
belongs in `AGENTS.md` instead.

```markdown
### <Short symptom, as you'd search for it>

**Symptom.** <What you actually saw — the error string, the wrong output, the hang.>
**Cause.** <The real mechanism, once known.>
**Fix / workaround.** <The command, flag or code change that resolves it.>
**Why it isn't obvious.** <Why the code doesn't tell you this.>

Found: <YYYY-MM-DD> · <area: build | tests | db | ci | deploy | env>
```

---

## Findings

### The open end made noise twice, and Davies' 107 dB(A) is not a tone

**Symptom.** "Estática" (hiss) on the road cars; wind -12 to -15 dB on inline-4, K20A, EJ25 against real -24.7.
**Cause.** The tail's free jet is already `sound.flow_noise` (ARP876/Lighthill, `jet_noise.rs`); the duct-flow law (W ∝ U⁴/c, Davies & Holland's law for plane-wave ducts) was also applied at the open end (`SiteAt::Exit`): the same jet counted twice, 6-12 dB louder than the first. Its K = 2.5e-5 was a one-point fit to Davies Fig. 1(c) 107 dB(A) at 0.25 m, 6000 rpm. That overall is broadband: the 2nd order is a 200 Hz line, 88 dB(A) of it; the free jet at the real exit (U 107 m/s, D 0.05 m, 622 K) gives 91 dB (ARP876), Lighthill 86-90; 107 needs 182 m/s. The fit was making up a broadband no far-field jet makes at that flow.
**Fix / workaround.** `ExhaustNet::set_duct_exit(false)` in the engine (the exit is left to `flow_noise`); wind -18.1 / -21.6 / -24.5. The Davies test is split: the 2nd order in dB Lin (99 ±6) and the tail broadband against the ARP876 hand calculation (±3 dB).
**Why it isn't obvious.** The attribution (`attribute.sh`) showed `flow_noise` moving wind < 1 dB and `duct_flow` 6-12 dB, which reads as "the duct source matters", not "it is the same jet again"; and the old anchor passed because the fit carried it.

Found: 2026-11-15 · sound

### An empty `after_collector` is not a straight pipe: it adds a packed can

**Symptom.** A "straight pipe" preset (PowerFist 212 bench) had a 300–1250 Hz hole and no pipe ring.
**Cause.** `ExhaustDef::path()`: with `after_collector` empty, the older fields build a can of
`muffler_volume_m3` lined with `muffler_packing`, then the tail. Inherited 0.003 m³: a packed silencer.
**Fix / workaround.** A straight pipe sets `muffler_volume_m3: 0.0` (or one `kind: pipe` segment).
With it, our PowerFist at 3600 rpm loaded, 2 m, sits within 3–6 dB of Ange's sim in every third-octave.
**Why it isn't obvious.** The YAML reads "no segments"; the legacy fallback is only in `path()`'s doc.

Found: 2026-11-06 · sound

### The rotaries' port exchange depends on the step: the RENESIS stalls at 96 kHz

**Symptom.** Low/Medium quality (physics at 96 kHz): the RENESIS idles high and stalls after a
blip; at 192 kHz it is fine. The 13B bridge port and the R26B idle hunt ±40–50 %.
**Cause.** `plan_exchange` caps a valve's mass per step at `VALVE_RELAX` (0.5) of the mass that
would equalise the two volumes. A rotor's huge port against the intake runner's small last cell
hits that cap (≈2.4× at 96 kHz): a per-step cap is a per-second cap ∝ 1/dt. With the cap at 1.0
the RENESIS runs at 96 kHz but the bridge port (big overlap, two open ports on a small chamber)
stalls: the cap is what keeps the explicit coupling stable.
**Fix / workaround.** Open: the intake port as a boundary of its runner solved by characteristics,
as the exhaust valve already is (`valve_boundary`, Benson), with no per-step cap.
**Why it isn't obvious.** Every test steps at 192 kHz (`DT`), where it passes.

Found: 2026-11-07 · physics

### A road LFA's limiter cut is masked by its intake

**Symptom.** Floored in neutral the LFA bounces off its 9500 rpm fuel cut (5 cycles cut, 3 fired,
~10 Hz, 9260–9600 rpm), but the road preset's level ripples only ~3 dB; straight-piped, ~10 dB.
**Cause.** At 9000 rpm WOT the intake mouth reads ~20 dB over the silenced exhaust in the 1 kHz
octave, and it keeps breathing through a fuel cut. With the intake 10 dB lower the ripple is 6 dB.
**Fix / workaround.** None yet: the intake/exhaust balance at high speed needs data (a drive-by
study has a sports car's intake dominating early in the zone, the exhaust late). The user rejected
a progressive limiter: the cut must be heard.
**Why it isn't obvious.** The limiter works; the rpm trace shows it, the sound hides it.

Found: 2026-11-07 · sound

### Normalizing clips by RMS clips straight pipes

**Symptom.** "Sounds like clipping" on straight-pipe clips.
**Cause.** Straight pipes' crest factor is 15–20 dB (a real straight-piped PowerFist: 18.8 dB); a
gain set by RMS pushed peaks to 1.6 and the export clipped them. The renders themselves are only
scaled down (`offline::normalize`), never limited.
**Fix / workaround.** Gain = min(RMS target, 0.89 / peak).

Found: 2026-11-07 · tooling

### The V10's "mosquito": its two banks were heard from one point, so their orders cancelled

**Symptom.** The LFA at full load sounds like a pure tone on the firing order (user: "muy agudo y
sintético, como un mosquito"). Held 6700 rpm WOT (`--render held:6700:1.0:3`, `ang.py`): the
half-firing orders (cycle orders 5, 15, 25, 35: 279, 837, 1395, 1953 Hz) at −40.6/−42.8/−42.7/
−52.1 dB re the firing line against a real LFA on a chassis dyno at 6060–7300 rpm at
−14.5/−15.3/−24.0/−18.8; the 250–500 Hz octave −30.6 dB re total against −17.5 real.
**Cause.** Exact symmetry at one point: the block was driven by the mean of all ten cylinders'
pressures and heard from one place (`structure::combustion_drive`), and the two bank exhausts are
identical into one junction. Two banks firing in turn cancel every odd multiple of the bank order
when summed at one point; only the 2 % cylinder imbalance was left.
**Fix / workaround.** `Listener::with_engine_at(ahead, across)`: one source per bank
(`Engine::engine_sources_across`, the head's offset (rod + stroke/2 + bore)·sin(θ/2), 0.157 m for
the LFA, a geometric estimate), the intake mouth on the centre line; each bank's side of the block
radiates 1/n of Anderton's whole-engine response driven by its own cylinders. Held 6700 after:
half orders −38.4/−24.5/−25.2/−34.2 (orders 15 and 25 within 10 dB of real; order 5 still −38:
the block passes little at 279 Hz).
**What was tried and left out, with numbers.** Splitting the ITB trumpets per bank too puts the
5th order at **+1.8 dB** re the firing line (real −14.5) and the 250–500 Hz octave at −2.9 (real
−17.5): without the surge tank between the trumpets and the air (Okamoto, SAE 2011-01-2024, Fig.
18: each bank's ITBs breathe from its own tank, "400 Hz tuned") the bank order of ten open
trumpets is 16 dB too loud, and one point hides that by cancelling it. Per-bank mouths belong
behind the surge tank model (needs `IntakeFv` per-runner drawn rates: `inducted_each` per runner,
~20 lines; the texture test `the_texture_radiates_like_a_monopole_from_the_tails` then needs the
texture per source).
**What remains (measured, same held comparison).** Firing harmonics H3–H8 at −27…−39 dB re H1
against −8…−22 real (2–8 kHz 19–21 dB short): neither the catalyst (plain pipe instead: H3 −19)
nor the merge muffler (pipe instead: H4 −19) nor the listener (ISO 362 position) changes the
trend — the pulse front itself (non-linear steepening, branch feat/wave-steepening) or the valve
pulse. Order 5 (279 Hz) needs the real bank asymmetry of the exhaust (Fig. 19: two separate systems
of different routing, no lengths published).
**Why it isn't obvious.** Each source was placed physically (engine ahead of the tails, 1/r,
delayed) and each cylinder differs by the measured few percent; nothing in the code says the sum
of identical banks at one point is a cancellation. Dyno clips carry roller/tyre noise: the
broadband share (periodic 0.30 at 4–8 kHz) is not all engine; the lines are.

Found: 2026-10-29 · physics

### cargo-mutants with a shared CARGO_TARGET_DIR gives meaningless verdicts

**Symptom.** Impossible survivors (`white() -> -1.0` survived statistical tests of `white`).
**Cause.** With `CARGO_TARGET_DIR` set, the `-j4` mutant jobs (each a separate copy of the tree)
build into one target dir and overwrite each other's binaries; tests run against another mutant.
**Fix / workaround.** `scripts/mutants.sh` unsets `CARGO_TARGET_DIR`. Gate results of PRs #4 and #5
were taken with it set; a clean re-check over main (exhaust + drivetrain diff) was stopped after 80 of
625 mutants to keep the machine's load low for another session: 77/80 caught (96 %) so far.
Mutation runs now use `-j 3` with `CARGO_BUILD_JOBS=4` (≤ ~12 threads; load must stay < 15).
**Why it isn't obvious.** The run looks normal and most mutants still get a plausible verdict.

Found: 2026-10-22 · tests

### Open (improving): FV exhaust, coast still louder than WOT at the firing order (LFA 7000)

**Symptom.** Source at the tail, firing order 583 Hz: coast vs WOT was 7.4×; a real engine is
5–10 dB quieter on overrun.
**Found and fixed so far.**
- The 0D merge junction was a u = 0 stagnation plenum: it passed 35 % of a straight pipe's tone.
  Characteristic (Benson) junction → transparent.
- Overrun manifold at 0.06 bar (fixed idle air, 8× pumping): ECU dashpot → 0.17 bar. Biggest win.
- Inviscid pipes rang forever: Darcy wall friction (f = 0.025).
- Overrun near-vacuum broke the fixed FV step's CFL (a primary reached 1000 bar): sub-cycling.
**Now.** Coast/WOT = 2.2× at the firing order. Ruled out: reverse-flow Cd (added, ratio 0.75:
no change — the coast tone is not valve-area limited). Next: compare with real recordings; the
1D intake (induction-side reversion through the cylinder).
**Tools.** `examples/{port_probe,sound_breakdown,spectrum_probe,blowup_probe}.rs`.

Found: 2026-10-22 · physics

### Other sessions run real-time gates on this machine: share the CPU lock

**Symptom.** Another project's differential gates (real-time game routes) failed while our cargo
builds/tests ran at ~1400 % CPU.
**Cause.** Load above ~15 breaks their real-time timing.
**Fix / workaround.** Timing-dependent jobs (benchmarks, real-time factor) run through
`scripts/cpu-lock.sh` (flock + owner line v2 + timeout 1800). Builds/tests/lint never take the
lock (user rule); they run via `scripts/heavy.sh` at nice 19 with cargo -j8. Agreed 2026-10-22.
**Why it isn't obvious.** Nothing in this repo tells you another session shares the box.

Found: 2026-10-22 · env
### `--quit-after` never closed the window when it was hidden

**Symptom.** Smoke GUI phase hung for minutes; several `engine-sim --quit-after 4` processes alive.
**Cause.** eframe calls `App::ui` only while the window is visible; the quit timer lived in `ui`.
The smoke window opened behind the user's windows (shared desktop) and never drew.
**Fix / workaround.** Quit timer in `App::logic` (runs even when hidden) + `request_repaint_after`;
the smoke runs the GUI under `timeout 30`.
**Why it isn't obvious.** On an idle desktop the window is visible and the bug never shows.

Found: 2026-10-22 · app

### cargo-mutants filled /tmp (tmpfs = RAM) with a 5 GB copy

**Symptom.** RAM near exhaustion during a mutation run; `shared` memory ~8 GB.
**Cause.** cargo-mutants copies the project (with its build) into `$TMPDIR`, and `/tmp` is tmpfs on
this machine, so the copy lives in RAM (and is not reclaimable without swap).
**Fix / workaround.** `scripts/mutants.sh` sets `TMPDIR=target/mutants-tmp` (disk).
**Why it isn't obvious.** The run itself was inside the 6 GB cgroup; the tmpfs pages showed up as
"shared", not as the job's RSS.

Found: 2026-10-21 · build

### Exhaust port ↔ waveguide: an explicit coupling oscillates at Nyquist

**Symptom.** Radiated sound alternated ±20 kPa every sample (hiss); closed throttle louder than WOT.
**Cause.** Valve flow used last step's port pressure; near Δp ≈ 0 the orifice law (ṁ ∝ √Δp) has a
huge slope, so the loop p⁺ → ṁ → p⁺ had gain > 1 at fs/2.
**Fix / workaround.** Solve the port implicitly: ṁ = f(p_cyl, p_base + (c/A)·ṁ) with regula falsi
(`gas::port_flow`). Regression test: `exhaust_source_has_no_sample_to_sample_oscillation`.
**Why it isn't obvious.** Every unit test of the pieces passes; only the coupled loop is unstable.

Found: 2026-10-21 · physics

### The open pipe end must hand the *outflow velocity* to the radiation stage

**Symptom.** After adding waveguides, everything hissy; sharp reversion edges dominated.
**Cause.** The open end output p + p_reflected (pressure at the end, ≈ 0 at low frequency, i.e.
already a derivative) and the voice differentiates again (monopole). Two derivatives.
**Fix / workaround.** Output p − p_reflected (∝ volume velocity); the voice's single d/dt is the
monopole far field (PASP, point source).
**Why it isn't obvious.** Both look like "the radiated pressure"; the difference is one derivative.

Found: 2026-10-21 · physics

### Known limit: WOT is not clearly louder than coasting (waveguide exhaust, v0.3)

**Symptom.** At the same rpm, closed throttle is about as loud as WOT (LFA at 7000 rpm: louder).
**Cause (hypothesis, not proven).** Linear lossless-ish waveguides without mean flow: reversion
pulses at high vacuum are sharp and the pipes ring; real exhausts damp large amplitudes (mean
flow, non-linear losses, heat). Firing-order structure is right (I4 orders 4/8, V10 order 10).
**Fix / workaround.** Partly fixed: a muffler in the tail (pipes rang without one) and a floor on
the waves (they superposed below vacuum at the port). Single/I4 now louder at WOT at high rpm; the
LFA at 7000 rpm still ~2× louder coasting. Pending: non-linear losses or the 1D FV exhaust.
**Why it isn't obvious.** Torque and the order structure look right; only the level balance is off.

Found: 2026-10-21 · physics

### egui panics on a glyph the default font lacks (e.g. "→")

**Symptom.** A kittest test panics: `No glyph for "→" (U+2192) in Proportional ... Install a font that has it`.
**Cause.** epaint 0.37 panics (instead of drawing tofu) when a label contains a character missing from the bundled fonts; arrows and the like are missing, "·", "°", "²" are fine.
**Fix / workaround.** Use ASCII ("to", "->") in UI text; check labels in a kittest run, not only by eye.
**Why it isn't obvious.** The text is only laid out when that widget is drawn, so it only fails in the state that shows it (here: while a dyno sweep runs).

Found: 2026-10-21 · tests

### `cargo llvm-cov` fails: "failed to find llvm-tools-preview"

**Symptom.** `cargo llvm-cov` asks for `rustup component add llvm-tools-preview`; there is no rustup.
**Cause.** Rust comes from Arch's `rust` package, which ships no llvm-tools component.
**Fix / workaround.** Use the system LLVM (same major as `rustc -vV`): `LLVM_COV=/usr/bin/llvm-cov
LLVM_PROFDATA=/usr/bin/llvm-profdata`. `scripts/coverage.sh` sets them.
**Why it isn't obvious.** The error points at rustup, which is not installed here at all.

Found: 2026-10-21 · build

### egui 0.37: `App::ui` replaces `update`, `Panel::left` replaces `SidePanel`

**Symptom.** Examples online use `SidePanel::left(..).show(ctx, ..)` and `fn update(ctx, frame)`.
**Cause.** egui/eframe 0.37 renamed them: `eframe::App::ui(&mut self, ui, frame)`,
`egui::Panel::{left,right,top,bottom}(id).show(ui, ..)`, `CentralPanel::default().show(ui, ..)`;
`rect_stroke` takes a `StrokeKind`.
**Fix / workaround.** Read the registry source (`~/.cargo/registry/src/*/egui-0.37*/`), not old docs.
**Why it isn't obvious.** Most tutorials and model memory predate the rename.

Found: 2026-10-21 · build

### kittest: a labelled `Slider` matches two nodes

**Symptom.** `get_by_label("Spark advance …")` panics: "Found two or more nodes".
**Cause.** `Slider::text` labels both the slider and its value box.
**Fix / workaround.** `get_by_role_and_label(egui::accesskit::Role::Slider, label)`.
**Why it isn't obvious.** Buttons and checkboxes with the same API match exactly one node.

Found: 2026-10-21 · tests

### Hand sabotage that restores the file with `mv` leaves cargo on the mutant build

**Symptom.** After a sabotage loop (mutate → `cargo test` → `mv file.bak file`), the next test run
fails exactly as the last mutant would, though the source is clean.
**Cause.** The backup's mtime is older than the mutant's, and cargo fingerprints by mtime: the
restored file looks unchanged since the last (mutant) build, so nothing is rebuilt.
**Fix / workaround.** `touch` the file after restoring it (the sabotage script does).
**Why it isn't obvious.** Each mutant does rebuild (it is newer), so every verdict is right; only
the run *after* the loop silently tests stale code.

Found: 2026-10-22 · tests

### A volume's pressure is the stagnation pressure for gas leaving it into a pipe

**Symptom.** Plenum + 1D runners read VE 1.20 at 6000 rpm, above unrestricted ITBs (0.98) on the
same runner. There was no tuning to explain it.
**Cause.** The junction ghost gave inflow `p = p_j, ρ = ρ_j` with u ≠ 0. The entering gas then had
a stagnation pressure above the volume's, so it accelerated without paying the dynamic head.
**Fix / workaround.** Treat inflow as a contact problem. The pipe side follows the outgoing
characteristic on the cell's isentrope; the volume side is adiabatic from rest (stagnation).
Solve for the shared p and u (`junction_ghost`, Illinois root in x = (p/p₀)^((γ−1)/2γ), no `powf` in
the loop). VE is now 1.00.
**Why it isn't obvious.** At u = 0 both forms agree, and every resting or small-signal test
passes. The error grows with u², so it only shows at high flow.

Found: 2026-10-22 · physics

### An explicit orifice flux from the cell pressure chatters at the FV rate

**Symptom.** The LFA with ITBs: output clipped at 1.0, RMS 20× the 0D intake, and almost no energy
in engine orders.
**Cause.** The trumpet's face flux was a quasi-steady orifice evaluated from the first cell's
pressure. Its slope dṁ/dΔp → ∞ at Δp → 0, so each FV step overshoots, and the face flux flips
sign every step. The step-to-step difference was larger than the swing.
**Fix / workaround.** A throttled characteristic end (`throttled_ghost`): the orifice limit is
solved together with the outgoing characteristic. Test
`pulsed_runners_radiate_without_step_to_step_chatter` checks diff-RMS < 0.3 × RMS.
**Why it isn't obvious.** Mass balance, VE and torque all look normal; only the sound shows it.
Look at the step-to-step difference of a source, not its mean.

Found: 2026-10-22 · physics

### `IntakeFv::last_inducted() / dt` is a spike train

**Cause.** With `substeps` > 1, the whole FV step's air arrives on the one physics step that
advances the pipes. That's exact for mass, but a sound source fed with it gets spikes `substeps`×
the flow, and hiss ∝ ṁ·u goes as substeps².
**Fix / workaround.** Sound reads `inducted_rate()` (held mean over the last FV step); mass
bookkeeping keeps `last_inducted()`.

Found: 2026-10-22 · audio

### A frozen mutation run scores its mutants as timeouts

**Symptom.** While another session held the CPU lock, a diff gate tested 6 mutants in 40 minutes,
and all 6 were timeouts.
**Cause.** `yield-cpu.sh` freezes the whole scope, cargo-mutants included. Its timeout is
wall-clock, so on thaw every running test has already used up its 90 s.
**Fix / workaround.** `mutants.sh` retries the timeouts twice by exact name (`-F '^…$'`). A
truly hung mutant times out again cheaply. cargo-mutants 27 adds its field-deletion mutants
whatever `-F` says, so only the retried names are counted.

Found: 2026-10-22 · tests

### Never run the mutation gate on the tree you are editing

**Symptom.** "The diff might be out of date with this source tree", then "FAIL: no mutants tested".
**Cause.** The run started frozen (another session held the lock). By the time cargo-mutants read
the source, `engine.rs` had changed under it, and `--in-diff` no longer matched.
**Fix / workaround.** Run gates in a detached worktree at the PR commit
(`git worktree add --detach target/wt-gate <branch>`) and keep working in the main checkout.

Found: 2026-10-22 · tests

### A sound source summed over outlets is not one outlet at the sum

**Symptom.** The LFA at 8000 rpm WOT was 87 % broadband "air"; the inline-4 was clean.
**Cause.** Jet noise took u from `radiated`, the c·ρu summed over every tail pipe. Two tails gave
one jet at twice the speed, so 4× the dynamic pressure, where two incoherent jets give √2:
+9 dB.
**Fix / workaround.** `Texture::flow_noise(radiated, outlets, …)`: per-outlet velocity, √n sum.
Any nonlinear source (∝ u², ∝ ṁ·u) has to be evaluated per outlet.

Found: 2026-10-22 · audio

### egui's default slider clamping rewrites values just by drawing them

**Symptom.** Showing the LS3 preset in the editor turned its 103.25 mm bore into 103 and marked the
engine dirty, without anyone touching it.
**Cause.** `Slider` defaults to `SliderClamping::Always`. `add_contents` calls `set_value(old)`
every frame, and `set_value` applies `step_by` rounding (egui 0.37 `slider.rs`).
**Fix / workaround.** Every editor slider goes through `editor::slider()` with
`SliderClamping::Edits`: user edits are clamped and stepped, existing values stay intact. Test:
`showing_an_engine_does_not_round_its_values`.

Found: 2026-10-22 · ui

### A fixed spark advance stalls a light, high-compression engine floored from idle

**Symptom.** The flat-plane V8 at full throttle from 900 rpm stopped within 0.1 s; it idled fine
and pulled from higher rpm.
**Cause.** Advance is fixed at 28° BTDC. At 900 rpm a full 12.5:1 charge burns early enough to
push against the crank, and a 0.08 kg·m² flywheel has too little energy to carry it through.
Real ECUs retard the spark at low rpm and high load.
**Fix / workaround.** `EngineDef::spark_advance_at(rpm)`: the configured advance applies from
4000 rpm and is retarded below that, × (0.35 + 0.65·rpm/4000), as an ECU map does. The flat-plane
is back on its 0.08 kg·m² flywheel. Tests: `every_preset_revs_up_from_idle_at_full_throttle`,
`a_retarded_idle_spark_lets_a_light_flywheel_rev_up`.

Found: 2026-10-22 · physics

### A spark angle that moves between steps misfires or fires twice; it looked like idle hunting

**Symptom.** Under closed-loop idle control, the LFA and the V8s hunted by ±40 % and stalled. Gain
sweeps hardly changed this. The same engines idled smoothly at a fixed spark advance.
**Cause.** A spark was detected as "the crank crossed the spark angle between the previous and
current step". When the ECU advanced the timing past a crank sitting just before the old angle,
the crossing never happened (misfire). Retarding it past a crank that had just fired made it fire
again, restarting the burn. In a run where it jumped one way and crept back, this measured 200
firings for the expected 100.
**Fix / workaround.** One spark per charge. Intake closing arms the cylinder, and it fires on the
first step at or past its spark angle (within the following half cycle). Test:
`a_moving_spark_fires_each_charge_exactly_once`. After the fix, idle holds within a few percent.
Lesson: when gains don't move a control symptom, look for a discontinuity in the plant first.

Found: 2026-10-22 · physics

### A constant wall heat coefficient starves a throttled engine; the idle physics was otherwise sane

**Symptom.** The cross-plane could not idle below ~1000 rpm, and falling from a blip it stalled.
**Cause.** Partly the constant 350 W/(m²·K) stand-in for Woschni: at 26 kPa manifold pressure it
over-cools the thin charge. An energy balance at 700 rpm (gross IMEP 2.07 bar, PMEP 0.76, FMEP
1.09) otherwise matched a hand calculation. Woschni added only ~3 N·m there. The falls were
mostly manifold dynamics: the manifold drains during the overrun cut and refills too late,
which real cars cover with a throttle dashpot and closed-loop idle air and spark.
**Fix / workaround.**
- `woschni_htc` and `woschni_velocity` (heat now scales as p^0.8 with load; test against the
  published correlation, and the heat-vs-load ratio within 15 % of (charge ratio)^0.8).
- A throttle dashpot (2 % hold, τ = 1 s).
- An ECU idle-speed control: PI on the bypass, scaled by the air the engine swallows at idle,
  plus spark P+D from a 10° retarded reserve.
- `idle_rpm` per engine.

Tests: `every_preset_holds_its_idle_speed`, `every_preset_starts_idles_and_survives_a_blip`.

Found: 2026-10-22 · physics

### Overrun sounded as loud as full power: three source errors, one still open

**Symptom.** Downshifts sounded wrong. The acoustic (DC-free) output on overrun with fuel cut
came out at −5 to +6 dB of full throttle at the same rpm, on both exhaust models and at every
speed. Motored tailpipe noise is well below fired. The leveler made it worse by compressing
whatever was left.
**Cause.** Three physics errors, measured one at a time:
- **Mass instead of volume.** An open end radiates volume velocity (p = ρ₀/4πr · dQ/dt). FV
  radiated c·(ρu) and the waveguide injected c·ṁ/A as if all gas were at its hot reference, so
  cold, dense reversion gas counted ~3× (+9.5 dB).
- **A fixed reversion temperature.** The waveguide pushed reversion back at a fixed 800 K, even
  when the primaries held cold pumped air.
- **FV valve chatter.** The FV valve exchanged with a port cell that only updates every pipe
  step, so on overrun its flow flipped direction every pipe step (127 reversals in 7 cycles), a
  27 kHz sawtooth heard as "air".

**Fix / workaround.**
- `exhaust_source_flow`: the volume flow, ṁ·T/T_ref, about C_PRIMARY's gas.
- FV radiates ρ_ref·c·u.
- A 0D primary gas temperature: mixing, plus cooling to a slow wall.
- The FV valve uses the waveguide's implicit port against the first cell's characteristic
  (impedance c/A).

The valve's volume source is now ≥ 8 dB down on overrun.

**Still open.** The *radiated* level on overrun stays close to full power. The tail spectrum is
dominated by the firing fundamental in both cases, so the open question is muffler acoustics
(no absorption, and frequency-independent duct losses). Data requested in the local
PAPERS.md. Tests: `the_exhaust_source_is_the_volume_flow`,
`overrun_pumps_less_volume_through_the_valve_than_full_power`,
`reversion_gas_is_as_hot_as_the_primary_holds`,
`the_fv_exhaust_valve_does_not_chatter_on_overrun`, `the_port_holds_what_the_valve_already_pushed`.

Found: 2026-10-22 · physics

### Revs swept 2.5× too fast, idle hung at the fuel cut-off, limiter fired at random

**Symptom.** Blips and downshifts sounded synthetic ("air", a siren-like smear). The spectrograms
(`drive_render` + `scripts/spectrogram.py`) showed three things:
- The LFA went from idle to 9000 rpm in 0.23 s; Tanahashi measured 0.6 s.
- After a lift-off it hung at ≈ 1500 rpm.
- The rev limiter cut random cylinders, 25–50 % of the energy off the engine orders.

**Cause.**
- **Inertia.** The preset inertias were guesses; published engine inertias are ≈ 0.15–0.25 kg·m².
- **Idle air and gating.** The rpm-proportional "decel" idle air was always on above 1500. The
  idle loop was gated off above 1500, which is the fuel cut-off speed, and the cut had no
  hysteresis.
- **Dashpot units.** `DASHPOT_HOLD = 0.02` was a fraction of plate *area*; a dashpot holds a few
  percent of *travel* (3 % travel = 0.11 % area). After every blip the engine had ~4× the idle
  air at fuel reactivation, so it surged back to the cut-off and hunted.
- **Integral freeze.** The idle integral was frozen whenever the engine was above target and
  falling, so a heavy crank's slow start-flare decay was never trimmed.

**Fix / workaround.**
- The LFA's inertia (0.28) comes from its measured snap: test
  `the_lfa_snaps_from_idle_to_9000_in_six_tenths`. That is at the top of the published range,
  which hints that our transient torque is a little high (no wall-film fuel lag on tip-in).
- Injection cut-offs with hysteresis (overrun: reactivate at idle + 300; limiter: 200 below the
  redline). The decel air applies only while the overrun cut-off holds.
- The dashpot is held in travel.
- The integral holds only if the fall reaches the target within 1 s.

Tests: `released_from_high_revs_every_engine_settles_at_its_idle`,
`the_rev_limiter_bounces_off_the_redline`, `overrun_pulls_the_manifold_to_a_deep_vacuum`.

### Overrun ≈ full power at the tail: the firing orders barely drop (open)

**Measured** (`coast_chain`, an ignored test in engine.rs; held at 0.7 × redline):
- The valve's volume source falls 14 dB on overrun (inline-4; V10 −13.6; V8 −11.4), close to
  the choked-flow estimate (−16 dB).
- At the tail it falls only 1–5 dB.
- None of these explain it:
  - the synthetic layers (±2 dB);
  - the waveguide's wave clamp (unchanged without it);
  - valve chatter (1–2 flow reversals per cycle in both states).
- **Per order**, the source drop is all in the low orders. For the inline-4 at 4900 rpm the
  source changes by −21, −16, −12, −8, −3, −2, 0, +4 dB at orders 1–8. The tail only carries the
  firing orders (4, 8, 12), which drop 2–8 dB.
- Either the full-power blowdown is too smooth (too little high-order energy), or the overrun
  valve event is too sharp. A real tailpipe drops 15–25 dBA at part throttle on the half order
  (US patent 11391195).

**Next.** Compare against a measured source or tail spectrum, and redo this under the
non-linear 1D model (temperature-dependent c, steepening of the blowdown).

## FV junction: still gas blew up to 100 Pa because a root finder gave up (2026-10-23)

**Symptom.** A still FV exhaust stayed exactly still, but only because its state was exact. Add
round-off noise (1e-14 of the energy) and within 0.05 s the junction jumped from 1e-9 Pa to
100–1500 Pa. The jump was a single step, not exponential growth. MUSCL (v0.10.1) did the same,
so WENO was not the cause. The test `quiet_system_stays_quiet` could not see it.

**Cause.** Rounding sent a junction at rest down the *inflow* branch of `junction_ghost`. That
branch's root lies within 1e-16 of x = 1, where the junction-side speed √(1 − x²) has an
infinite slope. The bracket ends had values −655 and 1.2e-26, so Illinois regula falsi
crawled. After its 40 tries `rising_root` returned the middle of the bracket: a boundary
pressure of 74 kPa instead of 101 kPa, which dealt the junction a 27 kPa blow.

**Fix.** `rising_root` takes a bisection step whenever three iterations have not halved the
bracket. It runs until the bracket is tight and returns the end with the smaller |f|.

**What misled.** Four times shorter sub-steps "fixed" it, and running the junction through
the RK3 stages halved it. Both hinted at a time-lag instability; it was not one. Print the
first boundary state that disagrees with a plain characteristic ghost before theorising.

## Measuring renders against recordings: hound writes WAVE_FORMAT_EXTENSIBLE

**Symptom.** Every render looked like flat broadband noise next to real recordings (low
line-to-floor contrast, a treble that rose to 8 kHz) — a whole afternoon chased a "noise floor"
in the physics that did not exist.
**Cause.** `hound` writes 32-bit float WAVs with format tag 0xFFFE (extensible), not 3; a loader
that keys float on tag 3 reads the floats as int16 pairs: noise. The reference recordings
(ffmpeg, tag 3) read fine, so only our side was wrong.
**Fix.** `scripts/realism.py` treats 0xFFFE at 32 bits as float and has `--self-test` (a harmonic
series written as extensible float must read back as itself and as lines). Run it before
trusting any comparison. Free reference recordings (Freesound, CC-BY/CC0) live outside the repo
in `target/refs` — compare like with like: an under-bonnet or open-header recording is not a
road car's tailpipe.

## An idling engine's "background air" was the jet model's leftover filter state (2026-10-23)

**Symptom.** Every preset at idle had a steady hiss above 500 Hz, 17–30 dB over everything else
there; its band envelopes were as flat as white noise (p98/median ≈ 7.5–8.5 dB, `scripts/realism.py`
contrast), where real idles are pulse-modulated (10–19 dB).
**Cause.** At idle the tail flow swings through zero every pulse (median exit velocity −0.7 m/s).
`JetNoise::step` returned the band-pass's raw output when nothing blew out — its state is *unit*
white noise, not pascals (~0.05 Pa ≈ 67 dB), and it re-tuned the filter to 1 kHz on the way. By
the correlation a 20 m/s idle jet is ≈ 18 dB SPL: inaudible.
**Fix.** No outflow → 0 Pa; the filter runs down on silence. Ablate one source at a time at idle
and read the contrast column: a source that is "everywhere" at noise-level contrast is a suspect.

## A cut cycle's residual is air, not burnt gas (2026-10-25)
With fuel cut-offs that leave the cylinder pumping air, the gas left at EVC is unburnt air, and a
residual after a cut is ~3× a fired one's (no blowdown). `dilution_of` counted all of it as burnt
diluent (Metghalchi–Keck 1 − 2.1 f), so the first flames after every limiter cut took 200–330°,
finished after EVO and dumped fuel into the exhaust: a steady false afterburn at the limiter.
**Fix.** Dilution = residual less its unburnt fuel and air (`residual_unburnt_kg`). Probe the
charge at IVC (trapped, residual, fresh air, fuel, carried slip) before trusting any new afterburn.

## Separate cargo workspaces sharing one target dir overwrite each other's binary (2026-10-25)
Two worktrees built with the same `CARGO_TARGET_DIR` uplift to the same `release/engine-sim`;
a build that cargo finds fresh does not re-uplift, so both "builds" can hand you one binary.
**Fix.** A/B binaries get their own target dir (`target/tgt-<name>`); check `md5sum` before
rendering comparisons.

**Libraries too, not only the binary (2026-11-08).** The workspace crates' dep-info lists their
sources by *relative* path (`crates/engine-core/src/lib.rs`) and their metadata hash does not
depend on the worktree, so worktree A's `libengine_core-<hash>.rlib` is "Fresh" for worktree B.
Symptom: a field just added to `engine-core` is "no field" in `engine-app`, while
`cargo check` passes and `touch` does not help. A branch that changes `engine-core`'s API needs its
own `CARGO_TARGET_DIR=target/tgt-<branch>`; so does any gate whose verdict counts.

## A worktree's `../../scripts/...` is the main checkout's script (2026-10-26)

Worktrees live under `target/wt-*`, so from one of them `../../scripts/mutants.sh` resolves to the
**main checkout's** `scripts/`. `mutants.sh` starts with `cd "$(dirname "$0")/.."`, so it then
mutates the main checkout's tree, not the worktree you meant. `heavy.sh` is only a wrapper and
does no harm. **Fix.** From a worktree, call its own `scripts/…`.

## FV overrun: two numerical sources, and the open question left (2026-10-25)

**Symptom.** Held at constant speed with the fuel cut and every random source off, a fully
deterministic engine, the FV exhaust's sound did not repeat from cycle to cycle. Cycle-to-cycle
correlation was 0.49 on the inline-4 and 0.81 on the LFA. It also came out 9–10 dB over full
power.

**Measured stage by stage** (LFA and inline-4 at 0.85 × redline):
- Valve flow, cylinder pressure and primary pressures repeat exactly.
- On overrun the tail's outlet flow reverses 120–300 times in half a second; at WOT it never does.
- At 192 kHz physics the output broke even at WOT (0.80). Below 5 kHz it repeated.

**Causes.**
- **The open end's inflow.** It imposed the atmosphere's *static* pressure and density on gas
  entering the pipe. The ghost jumped at every reversal: hot gas at p₀ one step, cold air at p₀
  the next. Fix: `fv::open_end`. Along the characteristic from inside, p + Z·v is the interior's.
  Outflow takes p₀. Inflow is the atmosphere's Bernoulli, p = p₀ − ½ρ₀v². Pressure and velocity
  are continuous through a reversal; only the density jumps (a contact surface).
- **A staircase.** FV held its radiated value between pipe steps (7 physics steps at 192 kHz).
  The listener's radiation filter (∝ s) turned every stair edge into a spike at the pipe rate.
  Fix: the value is interpolated on the line between the last two pipe steps, one pipe step
  late.

**Tests:** `a_motored_fv_exhaust_repeats_every_cycle`, `the_radiated_signal_moves_between_pipe_steps`,
`an_open_end_draws_the_atmosphere_in_by_bernoulli`, `an_open_end_passes_outflow_at_the_outside_pressure`.

**Still open.** Periodic now, FV still radiates about 9 dB more on overrun than at full power in
the audible band. It has the same pulse at the valve in both states: the overrun EVO back-flow
into a 0.3 bar cylinder is as strong as the WOT blowdown. Exhaust noise is generally quoted as
≈ 10 dB *below* full load at no load, a generic figure. No measured overrun-vs-WOT tail data is in
hand. Suspects, untested: the open end without the jet's vortex-shedding loss at high mean
outflow (|R| = (1 − M)/(1 + M), which the waveguide has), and no shell or muffler damping at low
mean flow.

## The FV exhaust had its own geometry and no acoustic wall loss (2026-10-26)

**Symptom.** In offline Reference renders (FV exhaust), idle and the tail after a lift-off came
out 8–12 dB louder than the waveguide's. The idle-to-WOT range was 15 dB against the
waveguide's 23 dB; at a car's tailpipe it is typically 25–30 dB.

**Measured.**
- Jets: no part of the gap.
- Valve flows: the same in both models.
- Propagation: with one exhaust geometry and a small valve flow (the linear regime, where the two
  must agree), the default system matched.

**Causes.**
- **Its own geometry.** FV built its own can and tail from the old fields, ignoring the designed
  path, catalysts included. The catalysts alone explain half of the inline-4's gap.
- **No wall loss on the waves.** FV's only wall friction is Darcy's u|u|, which vanishes for small
  oscillations. Without a mean flow (idle, overrun) its resonances were nearly undamped. The
  waveguide's 0.03/m matches Kirchhoff's boundary-layer loss in a primary at the firing orders.

**Fix.**
- FV ends at the collector. A characteristic node (`duct_node`) hands on to the designed path's
  linear duct and open end.
- `Pipe1d::acoustic_loss` adds the same per-metre loss as a momentum sink on u − ū.
- Gaps now: inline-4 idle 3.9 dB, flat-plane V8 3.6 dB, LFA 8.9 dB (open).

**Also found.** Overrun as loud as WOT is not an FV defect. The waveguide does it too, exhaust
only: inline-4 overrun +11.0 dB against WOT +9.3 dB; flat-plane V8 +19.7 against +14.7. See
"Overrun ≈ full power at the tail" above.

**Tests:** `the_collector_end_passes_pressure_and_volume_flow_to_the_duct`,
`in_the_linear_regime_the_fv_net_sounds_like_the_waveguide`,
`the_acoustic_wall_loss_wears_a_wave_by_its_rate_per_metre`, `a_one_to_one_junction_is_transparent`.

## Reference renders with the FV exhaust stuttered at idle (2026-10-26)

**Symptom.** The user heard v0.22.0's offline renders cut in and out and stutter. The audio has no
dropouts (no silent or repeated blocks, no jumps). The engine itself hunted.

**Measured.** At idle with FV (384 kHz physics, held 3 s first), the K20A ranged 559–1118 rpm
(σ 179); the waveguide holds 815–920 (σ 22). The flat-plane V8 ranged 869–1181 (σ 91). There
were no misfires: firings matched the speed.

**Cause.**
- With FV the K20A makes less torque at idle and sits at ~650 rpm against an 800 target, with the
  spark at full advance. The exhaust's mean backpressure and scavenging differ between the
  models; not yet explained.
- The idle air integral was pinned at its floor (bypass 95 % closed). With the waveguide that
  engine has torque to spare at idle (spark retarded the full 20°), and climbing out of that floor
  takes tens of seconds.

**Fix / workaround.** Reference no longer switches to FV. FV stays a choice in the editor, to
come back once it holds an idle. **Open:** FV's idle torque deficit, and the idle air integral's
slow recovery from its floor.

## Per-step helper threads collapse when cores are shared (2026-10-26)

The exhaust net and the ITB runners on their own threads trade messages every physics step
(spin, then `sched_yield`). On an idle desktop that saved ~24 % (v0.16.1). On cores shared with
anything else the partner thread loses its slot and every step waits: LFA Medium, 4 s of sound
on six shared cores took 19 s threaded vs 4.2 s on one thread (and 34 CPU-s vs 3.8). A 15 W
laptop is always in the shared case (UI, audio, browser, one power budget), which is where the
user heard underruns. They are now opt-in (`--threads`, `exhaust_thread::STEP_THREADS`). Any
future parallelism must hand off per block of steps, never per step.

## A longer cam lost torque until the cam phaser was calibrated (2026-10-26)

**Symptom.** The K20A preset with its VTEC lobes (intake and exhaust) and a guessed VTC map made
*less* torque above 6000 rpm than the old single lobe: 163/169/140 N·m at 6000/7000/8000 rpm
against 194/183/148.

**Measured, one lobe at a time** (dyno, phaser off): the exhaust VTEC lobe alone lost at every
speed (177/167/139). The intake VTEC lobe alone lost at 6000 (178) and only won at 8000 (157). Its
extra lift does little: both lobes reach the port limit (L/D 0.25). Its later closing does the
damage until the phaser moves it.

**What works.** Sweep constant VTC advances (0–50° in 10° steps) for each lobe and take each
speed's best. Then the VTEC intake lobe beats the low lobe from ~6000 rpm (195 vs 194 N·m), and by
10 N·m at 8000. That is the crossover Honda switches at. A longer cam only pays with its timing
optimised, as the real ECU's map does (Niizato & Hayashi 2000, §6.1). A guessed map hides it. To
redo it: write the engine with `--save`, set every `full_load_deg` to one value, and run `--dyno`
once per value.

**Still open.** Above 7000 rpm this model breathes less than the K20A on any cam (157 N·m at 8000
against Honda's ~193). That is a general high-speed breathing deficit, not VVT.

## The torque was right for the wrong reasons: friction ×2, cold-air cycle (2026-10-27)

**Symptom.** Above ~7000 rpm the K20A made far less than Honda's figures (158 N·m at 8000 rpm
against ~193). Its friction was 5.4 bar there.

**Two errors that hid each other.**

- *Friction.* `fmep_bar` was Barnes-Moss's whole-engine fit, 0.97 + 0.15·N + 0.05·N² bar
  (N in krpm; Heywood). That is *motored* friction, so it already holds pumping, which the model
  also simulates in the p–V loop. Its N² term was fit on 1970s engines below ~6000 rpm.
- *Cycle.* With γ = 1.4 for the cylinder's gas, the cycle was an air-standard Otto cycle. Net
  indicated efficiency came out at 45–48 % at WOT; real engines run 35–40 % (Heywood ch. 5).
- *Masking.* The doubled friction had been eating the excess work.

**Fixes.**

- Friction by components: Patton–Nitschke–Heywood as improved by Sandoval (`friction.rs`; MIT
  thesis Appendix A-2; it reproduces Fig. 3-3's components within 1 kPa).
- Real gas properties: NASA polynomials for air, the stoichiometric charge and frozen products
  (`thermo.rs`; Heywood Tables 4.7, 4.10, 4.11; Fig. 4.13's γ within 0.005).
- Result: η_net 0.36–0.41. Peak torque within ±5 % of the published value for the K20A, the LFA
  and the LS3, with no per-engine number. The equations are images in the PDFs: read the
  rendered pages, not `pdftotext`.

## A reversion of air labelled as burned gas made the valve chatter (2026-10-27)

**Symptom.** With real gas properties the FV exhaust valve flipped direction in 1–5-step bursts
on overrun: 43 reversals in 7 cycles; the bursts reached 3.6 % of the peak flow.

**Cause.** Reversion gas came back labelled as products (x_b = 1). On a fuel cut the primary
holds air. Each reversion stepped the gas constant and the internal-energy curve, and with them
the pressure.

**Fix.** The primary's gas carries its composition (`port_xb`, set by what leaves the cylinder,
like `port_t`). The fresh charge carries fuel only when the ECU injects (`Composition`). With
that, overrun reverses as it did before the change.

## High-speed power is lost in breathing, not at the valve's port model (2026-10-27)

**Symptom.** At 8000–8500 rpm, WOT, pumping reaches 1.7–1.8 bar (0.3–0.5 at mid speed). The
K20A's torque at 8000 rpm is 160 N·m against Honda's ≈ 193. At bottom dead centre, 8000 rpm, the
cylinder is still at +3.5 bar: the blowdown has not finished when the piston starts to push.

**What it is not.**

- *The linear valve port* (p = p₀ + 2p⁻ + (c/A)·ṁ). Benson's characteristic boundary
  (`feat/benson-valve`) puts a 3-bar, 1300 K blowdown into a quiet pipe at 2.38 bar where the
  linear port says 2.48: 4 %. A first diagnosis blamed the port; the decomposition behind it
  mixed the waveguide's volume-equivalent source with the valve's mass flow.
- *The exhaust bores.* A 65 mm tail adds 5 N·m at 8000 rpm; no catalyst, 2 N·m; all open, 6 N·m.
  An earlier ablation changed `tail_diameter_m`, which `after_collector` overrides, so it
  measured nothing.

**What moves it** (K20A, 8000 rpm, one change at a time):

| Change | Torque at 8000 rpm |
|---|---|
| none | 160 N·m |
| exhaust opening 20° earlier | 168 N·m |
| exhaust valve 50 mm equivalent | 167 N·m |
| intake valve 58 mm equivalent | 177 N·m |

The valve events pass too little gas at speed. The lift curve is a sin² over the duration: its
time-area is lower than a real cam's, which dwells near full lift. And the presets cap lift at
L/D 0.25, where the K20A runs ≈ 0.33. Next: a cam profile from a cam-design source. The LFA's
torque peak may sit at 5500 rather than 6800 rpm until then (the dyno test allows it).

## Real gas properties cost ≈ 10 % of a step (2026-10-27)

**Measured** under `scripts/cpu-lock.sh`, 4 s headless renders: inline4 1.79 → 2.00 s, single
0.88 → 0.94 s, LFA 5.61 → 6.12 s.

**What helps.**

- One mixture per cylinder, recomputed only when its composition changes.
- One fused c_v/u evaluation.
- A Newton stop at 0.1 % of T: quadratic convergence leaves under 0.01 K.
- Three settles a step.
- The friction's speed terms cached per 1 rpm.

**What does not.** `temperature()` alone is ≈ 12 ns a call (microbenchmark). `perf record` hangs
on this machine; use valgrind when it is installed.

## Profiling without perf or valgrind: eu-stack plus a preloaded PR_SET_PTRACER (2026-10-27)

`perf record` hangs on this machine and valgrind is not installed. `eu-stack -p` fails with
"Operation not permitted": Yama's `ptrace_scope = 1` lets a process trace only its descendants.
gdb as the parent cannot sample from Python either: the stop is never processed while the
script sleeps.

**What works.** A three-line shared library whose constructor calls `prctl(PR_SET_PTRACER,
PR_SET_PTRACER_ANY)`, preloaded into the binary. Then `eu-stack -s` can sample it.
`scripts/profile.sh [preset] [samples]` does it all: line-table build, preload, about 300
samples, a count by source line.

**Limit.** eu-stack does not show inlined frames: most samples land on the caller of
`Engine::step`. Its innermost-frame counts still compare two builds fairly.

## Overrun is a perfect tone: ~100 % of it repeats cycle to cycle (2026-10-26)

Share of each band that repeats from cycle to cycle (`periodic2.py`-style synchronous average over
4 cycles, tracked cycle by cycle): the LFA lifting off at 5000–6000 rpm, model v0.23.0, repeats
1.00 / 1.00 / 0.99 / 0.91 at 250 Hz / 500 Hz / 1 kHz / 2 kHz (4 kHz 0.64–0.78). Real LFA lift-offs
at ~4900–5400 rpm (recording yY0Fx8Thyx4, 0.8 s after the lift): 0.11–0.24 / 0.13–0.39 /
0.00–0.05 / ~0. That is the user's overrun "fly": with no combustion the pumping is identical
every cycle. Caveat: the real clips are from a moving car (road and wind noise are aperiodic too).
Candidates checked and why they do not supply it:
- **Throttle-gap jet:** the gap is choked on overrun, so its noise cannot travel upstream to the
  trumpet (sound does not cross a sonic throat against the flow).
- **Reverse valve jets:** `valve_jet_level` is silent when the port is above the cylinder. At EVO
  on overrun the backflow into a 0.13 bar cylinder is choked too: its noise is in the cylinder,
  reaching us only through the block, whose model takes the 0D cylinder pressure (no turbulence).
Open: what aperiodic source a real overrun has at 250 Hz–2 kHz (cycle-to-cycle gas exchange,
turbulence in the cylinder through the structure, pipe-flow noise).

## FV exhaust at idle, after the designed path (2026-10-26)

Measured with `ExhaustModel::Fv`, 3 s settled then 3 s held at idle (core, 192 kHz): the **LFA is
now steady** (900–966 rpm vs the waveguide's 905–982); the **K20A still hunts** (593–1065 vs
807–904). Not misfires (firings match the speed). Not the idle loop either: with the loop frozen
(pedal a hair open) the waveguide K20A settles near 860 rpm while the FV one drifts 1091 → 592 →
1062 on its own. Per cycle the FV engine scavenges better (residual 7–12 % vs 17–19 %) and does
about the same work for the same fresh charge; its residual follows the speed over ~1.5 s, a lag
in a quantity that slows the flame. A faster idle integral makes it worse (KI 2 → stalls both
engines), so the cure is not in the controller. Torque at a held speed, fixed idle air: FV 4–7
N·m below the waveguide from 550 to 1150 rpm, both falling with speed. Open: what in the FV
coupling removes the open-loop damping.
- **All presets, FV vs waveguide idle (3 s held after 3 s settled, rpm range):** single 654–1371
  vs 765–1291; inline-4 756–945 vs 768–872; K20A 593–1065 vs 807–904; flat-plane V8 859–1142 vs
  985–1040; cross-plane V8 580–760 vs 690–766; LFA 900–966 vs 905–982. FV idles worse on five
  of six. Per cycle (K20A, 800 rpm held, same idle air) pumping work is identical (−31 J) and the
  exhaust-stroke pressure the same; FV's gross work is 8 % lower (152.6 vs 166.5 J) as it traps
  ~5 % less fresh charge. Freezing the residual's effect on the flame halves the open-loop swing;
  retuning the idle spark (reserve 10–15°, KD 10–60) does not help (more KD is worse).

## Benson's valve boundary: three ways to NaN, and a closed form for C (2026-10-27)

**Symptom.** The characteristic boundary (`valve_boundary`) passed its unit tests and then put NaN
into 46 engine tests.

**Causes**, each with its regression test:

1. *The sin² lift starts from nothing.* At ψ ≈ 1e-26 the choked root sits within round-off of
   π_α, where (6.51) divides by zero. Below ψ = 1e-9 (under 1e-10 kg/s) the valve is closed.
2. *A small-ψ lower bound for the sonic bracket* overshot the root at ψ ≈ 0.5. Both ends had the
   same sign and regula falsi divided 0/0. The bound now holds for any ψ, and `root` returns the
   nearer end when there is no sign change.
3. *Eq. (6.47)'s second term has a pole* at B = √((κ−1)/2), which the bracket straddled.

**The closed form.** Benson finds C by successive substitution (6.61), solving (6.47) or (6.51)
each time. It has a closed form in π: C = 1/√(π² + d²/KM), with d = π − π_α. That leaves one
equation with no pole, since 1 − B²/KM = C²π².

**Cost.** A solve cost 322 ns cold. Closed form, a step-size convergence test and a secant from
each cylinder's last root (`valve_hint`) bring it to 71 ns warm. 4 s renders: +80 % → +5–13 %
over the linear port.

**Effect.** Torque within 1 % of the linear port's (K20A, LFA, LS3): the boundary is more correct,
not more powerful.

## A WAV reader keyed on format tag 3 misreads the app's float files (2026-10-28)

**Symptom (2026-10-28).** Third-octave distances between quality levels came out 0.2–0.6 dB and
justified a release (v0.26.7) that was then withdrawn: read correctly, the levels were 0.4–6.3 dB
apart.

**Cause.** `hound` writes 32-bit float as format tag 0xFFFE (extensible) whose subformat GUID
starts with 3; a reader that only checks `tag == 3` falls through to an integer branch and reads
the float bits as int16 or int32. A deterministic per-sample map, so the result still "looks"
like a spectrum and periodicity survives — nothing flags it.

**Fix.** Read the subformat's first two bytes when the tag is 0xFFFE (job script `wavio.py`), and
check a reader's min/max/RMS on a known render (|x| ≤ 1) before trusting any number from it.

## Steepening with the LFA's muffler: WOT right, lift-off still too loud (2026-10-29, branch feat/wave-steepening)

Steepening (both directions, 0.2 m segments) on top of the as-built LFA exhaust (bypass muffler,
engine sources ahead), `--render drive`, levels within one file (offline renders are normalized
per file, so only in-file ratios compare): WOT 6.5–7.4 s, 2–8 kHz re total −8.9 dB (linear
−24.6; real LFA blips −6…−8.5). Lift-off 7.6–8.5 s re WOT: −3.5 dB (linear −15.5; real LFA
−8…−19). The muffler did not cure the overrun shock: at 7000+ rpm its bypass valve is open (rpm
rule), so the shock takes the short way. Whether the real valve also closes on overrun (a vacuum
actuator usually answers to load too) is not published — asked the user (PAPERS.md).

Lead (coast_chain, LFA 6300 rpm held, overrun vs WOT, sound layers off = valve source → tail only):
the valve's volume-flow source falls 14.8 dB but the radiated tail only 3.7 dB even with LINEAR
pipes (orders 9–11 of the tail rise +2…+12 dB while the source's fall). With the layers on, WOT is
carried by the intake and flow noise, which hides it (−14.3 dB). So the exhaust's own overrun
excess is not steepening's: the pipes ring more when the mean flow stops (the open end's jet
reflection (1−M)/(1+M) and the friction α = f·M/D both vanish at M → 0) and the valve flow reverses
~4×/cycle with sharp edges. Steepening then lifts those edges' harmonics. Next: check the reverse
flow's sharpness at the valve (Benson boundary on inflow) and the pipes' damping at zero mean flow
(heat transfer, Kirchhoff walls on the linear pipes too) before touching steepening.

## "Sounds far": the linear waveguide's pulses had no shock front, so 2–8 kHz was 15–24 dB short (2026-10-29)

**Symptom.** The LFA's gear pull (`--render gears`) "suena muy lejos" (user). Held 6700 rpm WOT
against the chassis-dyno clip (`ruler.py`, octave deltas model − real in dB re total, 63 Hz…8 kHz):
+8.9 +8.0 +2.9 +3.7 −1.8 −14.4 −23.4 −21.6, score 12.9 dB (at 91312d5, this branch's base — not the
8.9 quoted from another branch); spectral tilt 250 Hz–8 kHz −2.2 dB/oct against the real clip's
+2.1; 2–8 kHz crest factor 18.8 dB (sparse clicks at the firing rate) against 11.5.
**Not the cause (measured one variable at a time on the same held render).** Listener geometry:
ground off 13.8 dB; on the dyno camera's spot (2.5 m, on axis, 0.5 m high, ground) 17.2; 1 m on
axis in free field 15.4 — none moved 2–8 kHz by more than 1.5 dB. Muffler chambers removed: 4 k /
8 k +5 / +10 dB, still −19. Catalyst removed: +7 / +12 dB (its viscothermal loss, Dokumaci), still
−16. The FV exhaust (`model: fv`, 4 cm cells = 7.5 per wavelength at 2 kHz) is worse: 4 k −33, 8 k
−36 (numerical dissipation of the shock it does form). Exhaust pulses alone (every `sound.*`
texture at 0): 2–8 kHz at −25 / −43 / −55 re total — the exhaust delivered nothing above 2 kHz;
what little there was came from the block and the valve jets.
**Cause.** The waveguide was linear. A 0.3–0.5 bar blowdown pulse in a 900 K primary shocks within
0.2–0.8 m (x_s = ρc³/(βωP), Hamilton & Blackstock, *Nonlinear Acoustics*, ch. 4), and a shock
front's harmonics fall at −6 dB/oct where a smooth pulse's fall at −12 or faster: the real H3…H8
sit at −7.6…−22 dB re H1, the model's at −19…−49. A dull, bass-heavy spectrum is heard as
distance (Zahorik, Brungart & Bronkhorst, *Acta Acustica united with Acustica* 91, 2005: spectral
tilt and high-frequency loss are distance cues; reverberation is the other, and there is none here).
**Fix.** Merged branch `feat/wave-steepening` (simple-wave delay of Msallam et al. 2000, Burgers'
entropy solution for the shocks, Kirchhoff walls; spec
`docs/superpowers/specs/2026-10-26-wave-steepening.md`). Held 6700 after: deltas +5.4 +5.1 +2.6 +0.6
−5.7 +1.6 −4.5 −5.2, score 7.6 dB (bands 13.2 → 4.2); tilt +1.9 dB/oct; 2–8 kHz crest 10.7 dB.
Gear pull at 20–22 s: 2 / 4 / 8 kHz re total −14 / −20 / −33 → −5 / −9 / −14, tilt −0.9 → +4.1
dB/oct. The packed silencers' perforated tubes stay linear (their loss is the packing's, by the 2D
model), the smooth pipes steepen.
**Why it isn't obvious.** "Finite-amplitude waves" was already on main (1089284: waves
*superpose* as finite-amplitude waves) and read as "steepening done"; it is not. And an offline
render is normalized per file, so the missing highs only show as band ratios, never as a level.
**What it cost.** Three of the branch's tests had never been green (round trip 441 ≠ 447, the LFA
refusing to detach, textures < 1.3× over a shocked exhaust) and two newer tests sent loud pulses
(0.2 kg/s, which steepen and arrive early). Arrivals are now timed at the half-rise of the first
lobe of a faint pulse (hand values 448 / 1038 / 68 steps met within a step); the detach test runs
the LFA linear and asserts that a steepening net is never handed to the exhaust thread (by design:
its waves arrive when their own speed says, not a fixed block later) — so a steepening engine
keeps its exhaust on the sim thread, see FACTS for the real-time cost.
**Open.** H3 (1.7 kHz) −19 dB before and after: the notch of the tips' length difference
(c/2ΔL ≈ 1.8 kHz) in the muffler's estimated geometry, not the listener. 63–125 Hz +5 dB: 4.7 dB
of it is the rigid ground's image (physics; free field +4.2 / +3.8), the rest cycle orders 1–3;
the clip is a phone on the dyno deck (video frame at 8 s: vertical, on axis, ~2.5 m behind, ~0.5 m
high, block-walled room) whose low-end response is unknown, so this band cannot be settled from it.

Found: 2026-10-29 · physics

## The LFA's bank order dominates below ~3000 rpm at full load: the 10 cm asymmetry through lossless chambers (2026-10-29)

**Symptom.** `sim::tests::firing_orders_dominate_and_output_is_not_saturated` (LFA held 3000 rpm
WOT, Ultra) went red when steepening was merged: cycle order 5 at 0.199 against the firing order
10 at 0.139. The real car at 4110 rpm has order 5 at −15 dB re the firing order (`exhaust.wav`
2.0–5.5 s).
**It predates steepening.** Held renders (Reference, `ruler.py … RPM`, order 5 re order 10):
2800 rpm linear +11.2 / steepening +10.6; 3000 rpm +5.4 / +8.5; 3200 rpm +0.7 / −1.5; with equal
bank lines (`collector_extra_length_m` all 0) at 3000: −30. The test passed on the base only at
its own point (3000 rpm, Ultra) and by a margin steepening's +3 dB there removes; at 2800 rpm or at
Reference it was already false.
**Mechanism (measured, not fixed).** The bank order survives the banks' meeting only by the 10 cm
difference of the lines (0f38888), and below 3000 rpm the muffler valve is closed, so the sum goes
round the end chambers: empty, lossless 1D chambers of 0.12–0.2 m on 50 mm pipes of 0.3–0.55 m,
Helmholtz-like at 70–120 Hz — exactly order 5 at 1700–2900 rpm — ringing with no packing, no
wall loss and no flow loss. Above 3000 rpm the valve's straight path has none of that and order 5
falls to where the real car keeps it (6700 rpm: −11 against −14.5 real). The test is left red on
purpose rather than weakened: the physics to fix is the chambered path's damping (and whether 10
cm is the right bank asymmetry), not the assertion.

Found: 2026-10-29 · physics

## The LFA's firing order at 6700 rpm WOT was the trumpets', not the exhaust's (2026-10-29)

**Symptom.** Giving the LFA its surge tank (`AirboxDef::lfa_v10_estimate`: 20 L, two Ø90 mm
ducts of 0.40 m, the trumpets drawing from the box and the induction sound radiating from the
duct mouths) sent `the_lfa_at_full_throttle_keeps_the_real_cars_orders` from 11.7 to 20.0 dB RMS,
every order *above* the real car's. Peak-picking the held 6700 rpm render: before, 558 Hz (the
firing order) was the top line; after, it is not in the top ten (2511 Hz = order 45 leads, order 5
at −9 dB). The ruler's f0 tracker then locks on 7538 rpm — read its rpm line before its score.
**Cause.** The runners' half-wave (c/2L ≈ 520 Hz) coincides with the firing frequency at 6700 rpm,
and the ten trumpets open to the air radiated it: the whole firing order of the render was the
intake's. Behind a 20 L box the duct mouths pass 1/|cos kL' − (kV/A_t) sin kL'| ≈ 0.06 (−24 dB)
of it, as a Helmholtz filter must, and the exhaust alone has no firing order at that speed.
**What it says.** The exhaust model's missing line at the firing order at high rpm was masked by
the intake, and the real car's remaining intake path is the one Yamaha built: the tank's walls,
tuned to radiate 250–500 Hz (Yamaha, 2009 release). Until that path exists, the preset keeps the
trumpets in the open air (`lfa_v10`), and the tank is an estimate ready to wire in. Numbers:
`docs/FACTS.md` (surge tank, 2026-10-29).
**Why it isn't obvious.** Every band and order test passed with the trumpets masking it; the
dyno barely moves (−2 % at 6000–8000 rpm, one dynamic head lost at the duct's exit into the box).

Found: 2026-10-29 · physics

## The exhaust net's transfer swings ±20 dB between neighbouring orders; the firing order at 6000–7400 rpm sits in a trough (2026-10-29)

**Symptom.** With the surge tank in the LFA preset (the trumpets no longer open to the air) the
held 6700 rpm WOT render loses the firing order: order 10 (558 Hz) −4.2 → −24.0 dB re total, every
other line within 1 dB; guard `the_lfa_at_full_throttle_keeps_the_real_cars_orders` 20.0 dB RMS
(≤ 12 required), ruler 7.6 → 24.9. The real car on the dyno has H1 as its top line (FACTS).
**Cause (measured, not fixed).** The exhaust net's transfer from the valves' flow to the radiated
tails, by cycle order (`engine::probe::probe_lfa_orders`): at 6700 rpm 65 dB at the firing order
against 74–96 at the others; at 6000 rpm order 20 (1 kHz) is at 52 against 105 for order 25; at
4800 order 15 (600 Hz) at 51 against 66–83. A fixed trough near 560–600 Hz and 1 kHz, i.e. a
nearly lossless 1D line ringing: the merge + bypass muffler takes 38 dB at 558 Hz (12–38 at the
other orders) where the patent measures ≈ 10–11 per order with the valve open (JP 2008-169751 A
Fig. 7A); the bare line (no merge, no catalyst) already has the firing order 13–16 dB under its
neighbours, and goes flat only with 0.5 m primaries. The source is right: both banks' valve flow
has H1 on top (H2 −15, order 5 −19). Blocking the chamber path (baffle 0.01), removing the final
chamber or equalising the tips does not bring H1 back at WOT amplitude (FACTS); only removing the
merge (+9 dB) or the whole line's tuning does. The real line is flat to ±5 dB across the orders
(Fig. 7A dashed: H2/H4/H5 −2/+2/−3 re H1 at the muffler inlet; Fig. 8 radiated +3/+9/+2) — what
damps it (temperature gradient along the pipes, losses at every bend, cone and area change with a
M ≈ 0.2 mean flow, the sub muffler, two catalysts per bank) the net does not have; its junctions
are lossless and its pipes lose 0.03 Np/m.
**What was ruled out (numbers in FACTS).** Any surge-tank geometry: the ducts pass −17…−26 dB at
558 Hz (−42 with the air-cleaner case), the "400 Hz" of Okamoto's Fig. 18 being the duct's own
half-wave; only a 0.25 m duct (half-wave at 555 Hz, half the drawing's length) passes it.
**Status.** The preset keeps the trumpets open to the air; the tank stays an estimate ready to
wire in. The physics to fix before it goes in: the exhaust line's damping (flow losses at area
changes and bends, Munjal ch. 2 / Idelchik, c(T) along the line) and the bank stub that rings at
2.5 kHz (order 45 the top line of every render at 6700) — validated against the patent's Fig. 7A/8
orders at 4800 rpm, not by ear.
**Why it isn't obvious.** Every band and order test passed because the open trumpets, by the
runners' half-wave coinciding with the firing frequency at 6700 rpm, put the firing order back
in the air; the exhaust had been without it all along.

Found: 2026-10-29 · physics

## The gear-change thump was the torque cut blanking single charges out (2026-10-30)

**Symptom.** Every upshift of the gears render had a dull LF thump: 20–200 Hz 8–13 dB over the steady
mid/high bands for ≈ 80 ms, once as the cut ramped in and once as it ramped out (peak 117–234 Hz).
**Cause (measured).** The ECU took a cut past the spark's reach (31 %) by blanking out charges,
an accumulator spreading them evenly: as the share swept 0 → 1 in 70 ms the skip pattern swept a
tone of f_firing × share through 0–333 Hz. The exhaust net carries the sub-firing orders far better
than the firing order (FINDINGS above, 2026-10-29): held at 6000 rpm with a quarter of the charges
blanked out, the 125 Hz line came out 7 dB *over* the whole engine's firing order (an ideal train
gives −12 dB); half blanked out kills one bank (they alternate) and its 250 Hz line is 9 dB over.
Spark retard alone left no thump, but with the pedal down the clutch-open engine flared into the
limiter, whose cut-off made the same thump. Ruled out: nonlinear quasi-steady losses at the duct
area changes, a second catalyst per bank, the Rao–Munjal grazing-flow resistance of the baffle
(each moved the orders < 1.5 dB with the fitted geometry).
**Fix.** The ECU's two channels (Bosch, *Gasoline Engine Management*, torque structure): the air
channel trims the electronic throttle on a charge loop to the charge whose most retarded burn
gives the cut's share; the crank-synchronous channel retards the spark on the charge it has. A
full cut is a zero-torque request — closed throttle at speed — which the overrun cut-off answers by
cutting every injection at once. No single charge is blanked out. Per shift the LF peak over the
steady level went 8.6/8.3/11.2/12.6/12.8 → 1.2/1.6/0.9/3.7/5.4 dB.

## The gear-change thump, second pass: the limiter, the muffler's 1D ripple and a cut that reached every cylinder at once (2026-10-30)

**Symptom.** After the torque cut moved to the air channel and the spark (entry above), the user
still heard a dry thump at every upshift of the LFA gears render (`ecu.wav`). The 20 ms band
metric that had passed was the wrong ruler: a 5 ms one finds a single pulse per shift, 10–60 Hz
+33…+35 dB and 60–200 Hz +21 dB over the 300 ms before it, a negative lobe of −0.4 FS (1 ms
mean) for 6 ms then a positive one — a step in the tail's mean flow radiated as dQ/dt. The real
LFA on a dyno (`real/dynogears.wav`, four upshifts found by their pitch drop) has its < 200 Hz
5 ms peak at −11…−15 dB *under* the steady full-band level (+7…+13 dB over the steady LF level);
the render had it +6…+9 dB *over* (+28…+31 over the steady LF).
**Causes (measured, per-step diagnostic through the first shift).**
1. The pulse starts the moment the engine crosses 9000 rpm: the Shift phase ramped the cut 0 → 1
   open-loop while the clutch opened in the same 0.1 s, the clutch's capacity (∝ clutch²) fell
   faster than the air channel took the torque (plate 10/s), and the engine flared 8760 → 9007 rpm
   into the limiter, whose all-cylinder injection cut silenced ten cylinders within 3 ms. Shifting
   at 93 % of the redline instead (no limiter) kept the thump: the overrun cut-off, reached when the
   air trim hit 0.01, did the same thing 20 ms later.
2. Neither layer ablation moved it (block, intake, flow noise, valve jet: identical pulse): it is
   the exhaust line's DC. The tails' outgoing wave sat at ρc·u ≈ 19 kPa (u ≈ 82 m/s hot) at WOT
   and fell to −3 kPa in 6 ms once the charges stopped burning (the waveguide's source counts a
   charge's volume at its own temperature, and a motored charge is half a burnt one's).
3. The line passes that step whole and buries the firing order: a linear tone sweep of the fitted
   LFA line (one cylinder's flow → radiated sum) gave 50–200 Hz at 55–61 dB and 400–950 Hz at
   15–31 dB; without the bypass muffler 43–66 dB flat. The 1D transfer-matrix of pipe → final
   chamber (Ø0.22 × 0.25 m) → three Ø60 outlets reproduces the ripple (−28…−7 dB), so the net
   was right for its geometry: a 1D expansion chamber is 0 dB at every half-wave and 20 dB between.
   The LFA's final chamber is a sphere precisely so that its loss is flat: JP 2008-169751 A, Fig. 6
   measures ≈ 15 dB at 100 Hz and 20–21 dB from 300 Hz to 1 kHz, against the flat chamber it is
   compared with swinging 10–33 dB. H1..H8 of `ecu.wav` at 7000–9000 rpm: 0/−11/−2/−7/−7/−18/
   −15/−10 dB; the real dyno run 0/−10/−12/−15/−11/−16/−16/−16.
**Fix.** (a) `Segment::Measured`: a silencer element carried as its published transmission loss
(graphic EQ on a straight bore, as the packed silencers' 2D transmission already is); the user's
fitted engine file takes Fig. 6 for its final chamber. The preset does **not**: with it the guard
`the_lfa_at_full_throttle_keeps_the_real_cars_orders` (held 6700 rpm, orders re the firing order
against the dyno clip) reads 14.1 dB RMS against its 12 dB ratchet — H1 up 15 dB, H3–H8 unmoved
at −24…−42 dB (real −8…−22), the half orders −14 dB off; extending Fig. 6 above 1 kHz with Fig. 7A's
shape (14/17/23/28 dB at 1.5/2.5/4/8 kHz) made it 16.6. The exhaust's highs are short by that
much; until they are found the preset keeps its 1D chamber and the ratchet its number. (b) The shift's torque cut is the slipping-opening speed loop of
Glielmo et al. 2006 §III.D (reference held at the request speed; 1 % band, ESTIMATE): the flare
stays at 8920–8990 rpm, under the limiter. (c) Port injection: a cut-off reaches a cylinder at its
next exhaust opening (the injection is made onto the closed valve during the exhaust stroke,
Bosch *Automotive Handbook*), so the cylinders stop one by one over a cycle (3.1 of 4 still burn),
not within a quarter cycle.
**Result (`thump/final.wav`, same engine file with the measured chamber).** H1..H8
0/−11/−11/−9/−14/−21/−22/−15 dB (real 0/−10/−12/−15/−11/−16/−16/−16): the firing order is the top
line again. The thump is **not gone**: the 5 ms LF peak is +9…+13 dB over the steady full-band
level (real −11…−15), +34 dB over the steady LF; the pulse is now a −0.18 FS plateau of ≈ 15 ms
(the tail DC falling 15 kPa → 0 over 20 ms) instead of −0.4 FS for 6 ms.
**Ruled out, with numbers.** Counting the source as mass flow alone (the gas's temperature riding
the path lines, Benson vol. 1 §5.1) took the LF peak to −3…+6 dB over steady and +24…+33 over the
steady LF — but it is wrong: at low Mach the column is incompressible, the outlet's volume flow
follows the inlet's at once, so a colder charge of the same mass *does* slow the tail (and it put
H2–H4 at −4/−5/−3, the orders the real car has at −10…−15). Reverted. A slow line temperature
(τ = 1 s) is the same error spread out. The injection latency alone changed the LF peak < 1 dB
(the plateau lengthens, its height stays: the tail's volume flow still falls by the burnt/motored
temperature ratio within a cycle).
**What is left (not done).** The thermal step itself is physical; what the real car does not have
is the full all-cylinder cut: a 0.2 s ASG shift asks the ECU for a torque *reduction* and Bosch's
fast path is spark retard and blanking individual cylinders, not the overrun cut-off's complete
stop with the throttle closing behind it — the air channel of the entry above is the wrong path
for a 0.2 s cut. And the muffler's total compliance (the shell, ≈ 70 L by Fig. 1) is 26 L in the
fitted file.

Found: 2026-10-30 · physics

### The two candidates after it, measured against the real car's shifts (2026-10-30, later)

Per-band 5 ms peaks at the cut-in, dB re the steady full-band level before the shift (real dyno
clip, four upshifts, in the same brackets): 10–60 Hz / 60–200 Hz / 200–800 Hz.
- As committed (measured final chamber, speed loop, injection latency): +8…+12 / −4…−9 / −7…0.
- Real: −11…−24 / −14…−17 / −7…0.
- (1) The muffler shell at the patent's ≈ 70 L (chambers 7/32/12 L, Ø0.30, short connections
  for the plates' holes and pipes 36) instead of the fitted 16.7 L + sphere: +10…+13 / −5…−18 /
  −5…+1 — no change on the thump, H2/H3 up to −7.7/−8.8 (real −10/−12). Not kept.
- (2) The torque request answered by 40° retard + Bosch's injection blank-out (even accumulator)
  with the throttle at the pedal, the air channel of c856392 removed: −3…+5 / +1…+3 / +2…+13.
  Ten dB less infrasound (the throttle stays open, only the burnt→motored volume step is left),
  but 8–10 dB more at 60–200 Hz and 5–13 at 200–800, the sub-firing beat of the skip pattern that
  c856392 had measured: louder exactly where the ear is, 15–20 dB over the real car. Not kept;
  the air channel stays. (1)+(2): the same as (2). Clips: `thump/shell.wav`, `blank.wav`,
  `blank-shell.wav`; `target/tgt-thump/gears-blanking-rejected.mp3`.
- What would meet the real numbers is a cut whose exhaust volume flow does not step within a
  cycle: neither a complete fuel stop (any path) nor a skip pattern does that. The real 0.2 s
  shift's torque trace (Glielmo Fig. 10c) is the next thing to match, with the exhaust mean
  flow's time constant measured on the real clip at a shift (its 10–60 Hz stays 20 dB under).

## The shift thump was the LFA's limiter at its red zone and an overrun cut on the ECU's own throttle (2026-10-30)

**Measured** (ECU timeline per step through the first upshift): the cut ramps in while the clutch
opens, the plate slews 0.1 s to close, the engine flares 8740 → 9046 rpm. The limiter sat at the
redline (9000) and cut every injection; before it, the overrun cut-off read the ECU's trimmed
throttle (the cut's air channel, c856392), not the pedal, and cut every injection as soon as a full
cut closed the plate. Either way ten cylinders stopped burning within a cycle and the tails' mean
flow stepped (39 → 2 kPa in 50 ms).
**Fix.** `shutoff_rpm` (the ECU's fuel shutoff, 0 = at the redline): the LFA's is 9500 over a 9000
red zone (Okamoto et al., SAE 2011-01-2024, Table 1). Overrun is the driver's lift (Bosch, torque
structure: blank-out "when the engine is overrunning"): the cut-off reads the pedal; a shift's full
cut closes the plate and keeps the charges burning, retarded. LF peak at the cut-in re the steady
level, `shiftlf.py` on the fitted LFA, upshifts: +11.5/+2.8/+5.8/+6.8 → +2.2/−7.8/−9.9/−15.9 dB
(real car on its dyno: −14…−17).

## The car's body as a screen makes the LFA heard from behind worse, not better (2026-10-30)

The LFA's 2nd firing harmonic (cycle order 20) is 6–12 dB over the recordings' through the gears
(−5 dB re H1 against −11/−17), and the block carries part of it (block off: −3 dB). The rear body
as one diffracting edge (ISO 9613-2 eq. (14), D_z = 10·lg(3 + 20z/λ); rear edge 1.0 m, engine
3.2 m ahead, ear 2.5 m behind: z ≈ 0.12 m, 6–15 dB from 125 Hz to 4 kHz) on the block *and* the
intake mouth moved order 20 by 1 dB and took H1 with it: the intake mouth carries much of H1, the
half orders rose −10.7 → −5.9 dB and H3/H4 rose to −3 dB re H1. Screening only the block (−10 dB)
gives order 20 −8 dB and leaves the rest. A real body leaks round its sides (z ≈ 0.31 m) and under
its open floor, which one top edge does not model; the remaining order-20 excess is the exhaust's
own (exhaust alone at 8000 rpm: H2 −11.5 dB, still over). Patch kept out of tree:
`body-screen.patch` (Listener::with_body_edge, VehicleDef::rear_height_m) in the session scratchpad.

## The dyno recordings' level between the LFA's firing orders is the dyno cell, not the engine (2026-10-30)

Fitting orders 1–40 to the two dyno clips left cycle orders 11–29 10–15 dB under the recordings
(median −33 against −19…−23 re H1), and no exhaust geometry moved them. In those clips the level
at the half orders between (o + ½) is only 1.5–3 dB under the integer orders (−25/−20 against
−23/−19): a broadband floor (rollers, tyres, the cell's reverb), not engine orders. The two road
clips (`accel`, `flight`) give −32/−29 at the orders and −36/−33 between, where the render sits
(−33/−39). Fit inter-harmonic orders against road clips only; from the dyno clips take the firing
harmonics alone. Tool: `offord.py` beside `ord40.py` in the session scratchpad.

## The cylinder's exhaust comes out hotter at light throttle than at full load (2026-10-31)

With `exhaust.gas_temperature` on, the inline-4 held at 3000 rpm gives a port outflow temperature
(enthalpy-weighted over the cycle) of 1275 K at 15 % throttle against 1214 K at full throttle;
counting outflow only gives the same order. Measured engines run hotter exhaust at more load at
a fixed speed. Measured on the inline-4 at 3000 rpm (throttle 0.1 / 0.15 / 0.3 / 1.0): spark
20.3 / 16.9 / 13.9 / 13.3° BTDC (not at `MAX_SPARK_ADVANCE_DEG`), cylinder gas at exhaust opening
1281 / 1336 / 1261 / 1252 K, port mean 1383 / 1292 / 1232 / 1225 K. So (1) the cylinder's gas at
opening hardly falls with load, where a real one falls by a few hundred kelvin: its heat loss or
residual at light load is the suspect; (2) at a 0.2–0.4 bar manifold the overlap pulls port gas
back into the cylinder, and a net mean (outflow less backflow) rose over the cylinder's: the
backflow's enthalpy is taken at the port model's `port_t` (≈ 500 K), far under the primary's gas,
so it took too little energy away (LFA idle: port 1657 K). Fixed: the port hands the outflow's
mean alone (LFA idle: port 1032 K, primaries 822 K; full load unchanged).

## With gas temperature on, the LFA refit does not beat the fixed-speed fit (2026-10-31)

Turning `exhaust.gas_temperature` on moves the approved LFA off its fit: the muffler and tail gas
sits at ~900–980 K instead of the 622 K the fixed 500 m/s implied, and the patent's Fig. 8 error
rises from ~2 to 21 dB. A full refit of the same seven unknowns (fit5: geometry + EVO/EVC, same
dyno-power penalty, same J) with the option on reached J 6.55 (harm 1.54, orders 8.09, patent
1.93, 485 hp) against 6.0 for the approved fixed-speed fit. The longer line (1.68 → 1.88 m) it
picks is what hotter gas asks for (c ∝ √T, same delays need longer pipes). The option stayed off
for the LFA until the user heard both and chose the refit with it on (same day, v0.32.0). Next lever if revisited: junction impedance from each pipe's ρc
(the spec's non-goal), which the fixed-speed fit never needed.

## A pipe's gas temperature jumped every cycle at idle (2026-10-31)

With `exhaust.gas_temperature` on, the LFA at idle failed the valve-flow smoothness test
(curvature 8.0e4 kg/s³ vs 2.4e3 with it off): its primaries' speed of sound swung 355–556 m/s,
the delay jumping up to 30 steps from one mean-flow update to the next. The cylinder's mean flow
is a one-pole filter over one cycle; at idle it still ripples once a cycle down to almost nothing,
and each update set the pipe's gas straight to the steady profile of that flow — the wall's
temperature one moment, the port's the next. At full load the flow never drops, so the fit runs
never saw it. Fix: the gas in each pipe is one well-stirred volume that moves toward the steady
profile at its renewal plus cooling rate, ṁ/(ρV) + hA/(ρVc_p) (`pipe_heat::gas_exchange_rate`):
idle curvature 3.4e3, delay steps ≤ 0.02 per update; the LFA fit's terms barely move (harm 1.54 →
1.60 dB, orders 8.09 → 8.19).

## A diesel with an open intake and tail hides its clatter (2026-10-31)

The first VW SDI render did not sound like a diesel ("no tiene el ralentí típico ni suena a
tractor"). The combustion was right: Anderton's 1 kHz cylinder pressure level (CPR, 1000 rpm)
came out 171 dB for the SDI and 138 for the K20A, against his averages of 156 for NA DI diesels
and 130 for petrol — the diesel's 26 dB were there. The mix was wrong: at idle the block's
radiation sat 36–45 dB under the rest below 250 Hz, 18 dB at 250–1000 Hz and 8 dB at 1–4 kHz.
Switching sources off one at a time: the intake mouth carried it from 250 Hz up (with no throttle
every intake pulse reaches an open 60 mm bore), the open tail below 250 Hz. A Golf-sized air box
with its snorkel and the road car's catalyst and two silencers (`road_exhaust`) put the block
level with the rest from 250 Hz to 4 kHz. No preset carried silencers before, which a petrol
engine's sound hides and a diesel's does not: worth revisiting for the road-car presets.

## Anderton's petrol average does not fit modern four-valve engines' recordings (2026-10-31)

Calibrating the petrol flame to Anderton's average excitation (SAE 790270: cylinder pressure
level at 1 kHz 130 dB at 1000 rpm, growing with speed^6.3) needs a reference burn of 75° instead
of 45–55°, and puts every petrol preset within ±6 dB of it (they ran 3–22 dB over). But it moves
the two engines fitted to their own recordings away from them: the LFA's full-throttle orders
13.8 dB RMS off the real car's (test `the_lfa_at_full_throttle_keeps_the_real_cars_orders`) and
455 hp, the K20A's fit error J 6.3 → 28 (harmonics 1.3 → 2.7 dB off, 206 → 191 hp). Anderton's
engines are 1970s two-valve designs; a pent-roof four-valve chamber burns faster. The engine's
own recordings win over a population average: the burn stays as it was. (Tried for the diesel's
"revving sounds like petrol": the petrol engines' high-speed excitation is not the cause to fix.)
## A straight pipe on big ports crackles with shocks (2026-10-31)

The first tuned 13B (bridge-port, peripheral exhaust, straight pipe) sounded "fatal" through the
gears: above 4 kHz its sound sat only 5 dB under the note below 1 kHz (stock RENESIS: 38 dB under).
None of the added sources (flow noise, valve jets, intake, block, mechanical) carried it; with the
exhaust's steepening off it fell to 32 dB under. The pulses of its large, early ports steepen into
shocks over the whole pipe, and a radiated shock is a crack: the sticky-particle shocks are right,
the preset was not. One packed straight-through silencer (no catalyst) brings it back to 36 dB
under. A straight-piped preset needs the same check.

## The steepening waveguide crackles on a rotary's blowdowns above ≈ 7000 rpm (2026-10-31)

The tuned 13B still "sounded bad from third gear" with a silencer: in third it runs 6500–8800 rpm
at full load, and held at 8000 rpm its sound above 4 kHz sat 8 dB under the note with a crest
factor of 3.7 (crackle); the stock RENESIS did the same above ≈ 7000 rpm. Against the exhaust's
finite-volume solver (the exact non-linear one, offline): FV 25 dB under, crest 2.0; linear
waveguide 34 dB, crest 1.9. The steepening waveguide overshoots on these pulses (a chamber of 654 cm³
blowing down through a port in a few degrees); the rotary presets run linear pipes until it is
checked against FV on strong pulses (roadmap). The ports and shocks of the preset were not the cause.

## A starved intake port froze into a 4600 K plug and halved the engine (2026-10-31)

The tuned 13B "sounded bad from third gear on" — only in the gears scene, never held on the dyno.
Cloning the engine at the moment and holding it: half the torque (99 vs 225 N·m), for good (no
recovery with the ignition off, the pedal up or 3000 rpm). Its state: one intake runner at
3500–4600 K, still (above any flame: energy made by the numerics). It formed at the 2→3 shift, at
≈ 9000 rpm with the throttle shut: the bridge port's overlap blew the cylinders' gas back into the
runners. Two faults in the valve's coupling to the 1D runner, whose cell is only updated once per
FV step (several physics steps):
1. the valve drew the port cell as the FV step began, so gas pushed back and drawn again within the
   step left at the cold cell's enthalpy and its heat stayed with no mass (`port_volume` now draws
   the backflow's mixture, at the cell's pressure);
2. a draw beyond the runner's flux limit (half the port cell per FV step) was taken by the
   cylinder but never given by the runner — mass made from nothing, which kept the hot cell from
   ever being flushed (`take_unserved`: the cylinder gives the excess back).
With both, the 13B pulls clean through the gears (above 4 kHz 35 dB under the note); the RENESIS
and the dyno figures are unchanged. Found by cloning the engine (`Engine: Clone + Debug`) at the
bad moment and diffing it against a fresh one — worth repeating for any "only in the scene" bug.

## A valve on a frozen port cell whistles at half the FV rate (2026-10-31)

The tuned 13B idled with a steady 11.3 kHz whistle (≈ 8–16 dB over its neighbours). Not a sound
source (each `sound.*` off: the same), not the exhaust (a silencer: the same): fewer intake overlap
degrees lowered it. 11 294 Hz is exactly half the intake FV rate at Reference (384 kHz / 17
substeps); FV steps every 4 substeps took it away, every 8 moved it to 24 kHz. The valve trades
with the port cell as the FV step began — a frozen reservoir — for the whole step, and the runner
then takes the lump: a port that passes more than the runner's own section (the 13B's 1.34×; every
poppet preset 0.77–0.96) empties that cell faster than the duct refills it, and the lump overshoots.
Tried and dropped: the valve seeing the cell live (less its draw, plus the refill measured over the
last FV step). It cured the whistle and kept the dyno, but the refill lags a step, so a throttled
idle starved: the RENESIS fell into a stall after its start flare and the drive scene rendered
silence (a held-speed render hid it). Seeing only the backflow live stalled it too. The cure kept:
such a port couples on an FV step of 4 physics steps (`IntakeFv::coupled_to_port`, from the
valve's largest flow area); the others keep the CFL step (4 substeps everywhere cost the LFA 23 %
CPU for ≤ 0.4 dB). Test the rotaries' free idle at Reference (`the_rotaries_idle_on_their_own…`).

## Gas the overlap pushed into the intake came back as fresh air (2026-10-31)

The tuned 13B "idled" at 950–2200 rpm whatever its idle bleed (down to a fifth): its idle sat over
the 1500 rpm overrun cut, which cut, dropped and refuelled it. The overlap pushes the chamber's gas
into the intake; drawn back, it was counted as air — metered fuel and burnt again, energy from
nothing — and not as dilution (20 % where the chamber was mostly exhaust). Now the gas pushed back
waits at the valve and comes back first (plug flow, Heywood §6.4), with its burned share
(`PortReversion`); what comes back after the exhaust closed, net, dilutes the flame and is no air
to fuel. With it the 13B stalled on its old bleed, as a bridge port does: such builds idle on a
cracked throttle (0.018, 1200 rpm: lumpy 1080–1700 rpm, CoV of its pulses 0.40 against 0.35
recorded). Every other preset's idle within 1.6 dB per band, and steadier (K20A 663–1362 →
764–922 rpm). Note: the dilution fit holds at its 40 % value beyond (`laminar_flame_speed`), so a
charge this diluted burns slowly but never misfires.

## A rotary on linear pipes sounds like a wind instrument (2026-10-31)

With linear pipes the rotaries were 98 % pure tones at 8000 rpm (share of 300–5000 Hz power in
peaks 10 dB over a 200 Hz median; spectral flatness −20 dB); recordings of ported 13Bs pulling:
29–51 %, −6 to −9 dB. The exact finite-volume exhaust is no better (99 %): their rasp is the port
jet's turbulence, which no 1D model carries, and the jet-noise models give it 35 dB under the
pulses. The steepening waveguide, as every other preset uses, lands on the recordings (70 %, −8 dB,
above 4 kHz 6 dB under the note against 5–15 dB). Its highs come from the wrong mechanism (the
shocks it forms are sharper than the exact solver's): a turbulent port-jet source at a measured
level would be the right one.

## The same render gave an idle and a stall on two runs (2026-10-31, open)

A probe of the RENESIS's free idle at Reference (`Simulation::with_quality`, seed 1, preset
vehicle) idled at 800 rpm on one run and stalled on the next with no code between them. Not
chased yet: a thread (exhaust or detached runners) whose result depends on timing would break the
determinism `engine-core` promises.

## The idles are quiet, but not for want of manifold pressure (2026-10-31)

Idle at Reference sits at 22–34 kPa in the manifold for every piston preset (K20A 29, LFA 29, the
V8s 22–29) — a warm engine's usual range — so a quiet idle is not a starved manifold. A car's
electrical load through the alternator (400 W at 55 %, 8.7 N·m at 800 rpm) raised it only 3–5
kPa and stalled the single, the RENESIS and the bridge-ported 13B: dropped. The RENESIS's quiet
idle is in its chamber: 17 kPa at intake close against 26 kPa in the manifold, about half of the
trapped mass its residual (~50 % dilution), a burn barely over the compression's (6.7 bar peak)
and the exhaust port opening below the atmosphere (0.79 bar): no blowdown to hear. Next: why the
chamber fills to only two thirds of the manifold at idle (port timing and areas are ESTIMATES).

## Idle lacks the orders above firing, 20–40 dB; not for the reasons first tried (2026-10-31, open)

Against a clean exhaust-mic recording (Sonniss, Skoda Octavia 1.6, idle and blips), the inline-4's
idle relative to its blip is right below 150 Hz (−19 vs −10/−12 dB, near) but 12–17 dB short at
500–2000 Hz, 6–8 dB at 2–6 kHz, 20 dB above. The LFA's idle at 3 m is 55 dB against the
inline-4's 76 (equal at 3000 rpm full throttle, 99 dB); its cycle orders above the firing are
22–66 dB under it where recordings of real LFAs idling have them 5–29 dB under. Ruled out, each
measured: the manifold (22–34 kPa, normal), the spark (the LFA idles 15° BTDC, 35° from its MBT),
its silencers (none: the same 54 dB), the cycle itself (pressure at exhaust opening ≈ 1 bar, as
an Otto cycle at 0.3 bar by hand gives: no blowdown at idle, in a real engine either) and cycle
variability (CoV of imep at idle 5 % i4, 8 % K20A, 17 % LFA — real 5–10 %). Left: the per-cycle
pulse is smooth (a V10's ten 245° exhaust events overlap 3–4 deep and their 75 Hz nearly cancel),
and what roughens a real idle — valvetrain and injector ticks, the idle air's hiss, the block —
is 30–40 dB under the exhaust here (block and valve seats together 45 dB at 3 m at idle). Note:
YouTube idles carry street noise in those bands; prefer the Sonniss recordings.

## Idle against its blip: the inline-4 is near, the LFA loses it in its muffler (2026-10-31, open)

Measured relative to the firing tone instead of the blip, the inline-4's idle has the recording's
balance (Skoda exhaust mic, bands 400–1000/1000–2000/2000–6000/6000+ Hz re the firing tone: real
−27/−36/−37/−43 dB, render −30/−31/−32/−49), and the 500–2000 Hz content of the real idle is
broadband, not harmonics (harmonic share at chance level): no missing orders to chase there.
Idle to free-rev blip in the drive render: inline-4 13–18 dB (Skoda 12), K20A 16–25, crossplane
V8 28–36, LFA 36–39 (YouTube LFAs, compressed, 16–27). Probed at the source (`port_flow`, raw
`Engine::step`, temporary test, removed): the LFA's valves give a firing-order flow only 6.6 dB
under the inline-4's, and its firing frequency radiates better, yet its output is 30 dB under.
Ablations at free idle: no merge +19 dB at the firing order (+22 dB rms); bypass forced open
+6.5 dB; steepening off or gas temperature off ±0–3 dB. The closed path of the rear muffler and
its measured tip loss (JP 2008-169751 A, Fig. 6: 8–15 dB at 50–100 Hz) do most of it.
The LFA's idle also burns at the dilution clamp (0.41, burn 87° against 30° at full load; the
inline-4 0.29, V8 0.31): 43° of fixed overlap at 30 kPa. The real 1LR-GUE has dual VVT-i, which
on Toyota engines closes the overlap at idle (1UR-FE: exhaust closing to 8° BTDC); 30° later
intake and 20° earlier exhaust gave dilution 0.27, burn 63°, +6.5 dB firing. Not applied: the
LFA's sound is approved, its cam ranges are not published, and a phaser at 30 °/s would slow
the measured 0.6 s snap to 9000 rpm. Every idle's pressure at exhaust opening is ≈ 0.8–1 bar:
no blowdown (fuel per cycle 5 mg in the inline-4, a 2.0 L idle's 0.6–1 L/h).

## Road silencers on the road presets: closer to recordings by the numbers, worse by ear (2026-11-01)

At full throttle through the gears the K20A, inline-4 and crossplane V8 carry 4–16 kHz at −4 to
−11 dB re their loudest octave; tail-pipe recordings (Sonniss 911 SC, Pantera, Viper race V10,
R33, V70; four K20A road clips) −10 to −41, the K20A's median −32. The excess is the steepening
shocks (K20A held 6000 WOT, steepening off: 2–16 kHz from −8…−15 to −26…−39 dB) on a tail that
is a straight pipe. `road_exhaust`'s two packed cans in the same tail length took the K20A's
highs to −14 dB at the same power (206 hp at 8000), but the user heard it as "fatal, muy
callado": reverted. A muffler that cuts the highs is not the answer the ear accepts; the shocks'
spectrum itself (sharper than the exact solver's, see "rotary on linear pipes") is the next suspect.
Also measured and not kept: the collector junctions' flow noise (Nelson–Morfey, the stalled
feat/duct-flow-noise branch) is 45–49 dB under the exhaust at 6000 WOT — inaudible.
The LFA's drive scene sits mostly on the rev limiter in neutral: its orders there are the fuel
cut's, not the engine's; judge the LFA's harmonics on `gears` or `held:`, where orders 1–40 sit
inside the spread of the real car's dyno and road clips.

## The steepening waveguide's highs are its own: the exact solver has none of them (2026-11-01)

K20A held 6000 rpm WOT, bands 2/4/8/16 kHz re the loudest octave: steepening waveguide −8/−10/−10/
−15 dB, the finite-volume exhaust −25/−36/−40/−45, linear −26/−28/−33/−39. The FV result is
converged (4 cm and 1 cm cells within 3 dB) and is not its wall friction (friction 0: within 3
dB): the exact 1D solution does not form the shocks the simple-wave line forms on these pulses.
Through the gears the FV K20A's bands (hi 4–16 kHz −28 dB) fall inside the four road clips'
(−13…−41) and match one of them band for band. The simple-wave line overshoots on strong pulses
here as on the rotaries (above). Sent to the user as an A/B (current vs FV) before changing
anything: the user's ear rejected the last cut of these highs (road silencers).

Verdict and follow-up (2026-11-01): the user's ear prefers the current steepening line ("el
exacto suena muy raro"). Checked alone, the steepening pipe is right: one right-running
sin² pulse (1.5 ms) through 2 m of 750 K pipe, at the far end, 4–16 kHz re 0.1–1 kHz,
steepening vs FV: 0.1 atm −42/−35 dB, 0.3 atm −17.3/−18.4, 0.6 atm −17.2/−17.8; rise times
21–26 µs vs 10 µs (one FV cell), peaks within 2 %. So the K20A's 20–30 dB gap is not the
simple-wave line; it is somewhere else in the two exhausts (catalyst, junction, valve
boundary, mean flow), not yet located. Kept as is (throwaway probe, not committed).


## Idle "static" and the LFA's limiter, measured (2026-11-01, open)

User: every idle sounds like static, too quiet and without thump; the LFA in `drive` sounds
synthetic at the limiter. Held idle by source (sources off one at a time): the K20A's content above
500 Hz is non-harmonic (noise share −1…−4 dB), from the combustion jitter's cycle-to-cycle
spread — as in a real exterior idle (VW Golf, Sonniss: −3…−4 dB), but the Golf has 10–12 dB more
250–1000 Hz against its firing tone. The LFA's exhaust passes nothing above 125 Hz at idle
(−79…−94 dB re its 63 Hz octave; bypass removed −23…−35): its whole 1–4 kHz is the valve seats'
clicks (−16 dB re the exhaust overall at 3 m) and the intake. The valve's closed path matches 1D
expansion-chamber theory for its ESTIMATED chambers (3 chambers, area ratio 28: ≈ 62 dB at 500
Hz by hand, 61 rendered); a 3 % leak past the shut valve lifts the exhaust's 250 Hz by 40 dB but
stays under the clicks; 55 or 70 mm tubes +0.4/+1.8 dB. Idle leveling (+12 dB) was heard as
louder static. The limiter: floored in neutral the LFA saws 9260 ↔ 9600 rpm every 105 ms (cut
70 ms, 4800 rpm/s down; fuelled 35 ms), the level dips only 3 dB in the cut because the ITB
intake (as loud as the exhaust at 8800 WOT) does not depend on combustion; YouTube LFAs at high
revs swing ±2–4 dB from one 10 ms window to the next, the render is smooth.

## The idle "static" was the valve ticking heard with no engine bay (2026-11-01)

- **By ear:** the user's A/B (LFA idle all / no valve seats / no intake) — the static goes with
  the seats. Four YouTube LFA idles (wR8FwJVFXOQ, fNuTMJDx9CM, DvbqhuOV5As, fg80tB-wApc) put
  2 kHz at −28…−40 and 4 kHz at −34…−43 dB re the total; the render had −21 / −16, ~20 dB over,
  and without the seats it sat inside the range. So the seats are about right at the engine and
  wrong at the listener: the block radiated as if the car had no body.
- **Fix:** `vehicle.engine_bay` (`engine_bay.rs`): the bay as a leaky enclosure, IL = 10 lg(1 +
  ᾱ/τ̄), a Delany–Bazley hood liner over a quarter of it and 1 % open — 4 dB at 63 Hz, 14 dB at
  4 kHz, under the 16–27 dB measured hoods take (Ibarra et al. 2017); only the block's path
  (the seats ticking in the head; combustion and the intake mouth and tails pass outside it: with the whole block behind the bay the LFA guard at 6700 WOT went 9.6 → 12.1 dB RMS off the dyno orders). Plus `friction.valve_density_kg_m3`:
  the strike scales √(ρ/ρ_steel), the LFA's titanium valves −2.5 dB. LFA idle 4 kHz −15 → −30 dB
  re the loudest octave; 6700 WOT within 2 dB. The user preferred it to the open engine ("suena
  aún raro, pero bien").
- **Not used:** a Maekawa/ISO 9613-2 diffraction over the body — with the default ear (3 m, 1.6
  m high) the line from the engine clears the LFA's deck, so it adds nothing there.
- **Still open, measured:** the render's band under the firing frequency (8 Hz–0.8 f₁) is −11.5
  dB re the total, the phone recordings −23…−41; it is the cycle-to-cycle burn (−23 dB without
  `combustion_jitter`). Phone mics roll off there, so this is not yet a finding against the
  model. The recordings also idle at 1000–1200 rpm (cold starts) against the preset's 900.
- **Shell:** the silencer's wall now has `shell_resonance_hz` (LFA 300, ESTIMATE, kept where the
  6700 lows stay at the dyno clip's; a limp wall put 12–18 dB over them).

## Turbo: what cost the K20C1 its power, in order (2026-11-01)

- **The turbo must see mean flows.** Fed each 0.33 ms block's flows, the intercooler's Δp ∝ ṁ²
  on the intake pulses sank the boost to its floor and the shaft ran away to NaN. Averaged over
  50 ms (the volumes between damp the pulses; mean-value models, Hendricks SAE 890564) it is
  stable.
- **The backswept work's flow term uses the exit density** (Dixon & Hall: c_m2 = ṁ/(ρ₂A₂)); at
  the inlet's it halves the boost a compressor can make at flow.
- **A turbine is not a narrow pipe in a linear waveguide.** A 22 mm "nozzle" pipe in the line,
  on top of the turbine's mean back pressure, reflected the pulses back to the valves: the
  K20C1 made 228 N·m at 6500 rpm with 1.4 bar of boost (trapped air 1.66× the NA engine's,
  torque 1.18×). Without it: 381 N·m. The turbine is its mean back pressure only until a
  measured turbine transmission (Tiikoja et al., SAE 2011-01-1525) is at hand.
- Not the cause (measured): friction's gas loading (+2 N·m), pumping (~9 kW), misfires (none),
  spark clamping (none), overlap (an earlier EVC lost power).
- The dyno waits 4 s a point for a turbo engine (steady boost).

## A manual upshift hung at the old gear's revs (2026-11-01) — superseded, see below

- **Reverted the same day:** the driver changes below (synchronised take-up, lift lead) treated
  symptoms; the shift burst was the turbo model's (next section). The vacuum-referenced,
  recirculating bypass valve stays.

- The gears scene's driver held the revs at where the clutch came up while it took up: every
  manual preset (K20A too) sat ~0.6 s at the old gear's speed, then the locking clutch dragged it
  down at once. With a turbo the hang was worse: the boosted manifold kept the engine pulling
  with the clutch down (6815 → 6954 rpm), and the pedal-triggered blow-off valve chattered with
  the driver's 0.3/0/0.3 throttle. Fix: the driver lets the revs fall to the next gear's speed at
  the road speed the shift began at (rpm × r_next/r_prev) and comes in under it; the blow-off
  valve opens on the manifold falling 0.3 bar under the boost (its diaphragm), not on the pedal.
  K20C1: the revs now fall 6900 → 4800 in ~0.5 s and pull up again.
- Follow-up (same day): the gears scene's driver clutched in the same step it lifted; a turbo
  engine's manifold, still at 2.4 bar, kept ~180 N·m for a tenth and flared the free engine
  250 rpm (heard as a blip at every shift). The driver now lifts first and clutches 0.1 s later.
  The turbo's bypass valve recirculates by default (factory practice): its jet is heard only
  with `bov_recirculating: false` (an aftermarket blow-off valve).

## The K20C1's shift burst was the turbo model, not the driver (2026-11-01)

- **Measure against recordings before iterating.** Three driver fixes in a row each moved the
  burst without curing it; spectrograms of real FK8 pulls showed none, ablation pinned it to the
  turbo (gone with `turbo: null`), and its spectrum gave it away: exactly 3000 and 9000 Hz.
- **A bang-bang valve on an algebraic boost is a period-two limit cycle.** The boost was the
  compressor's instant delivery: the blow-off valve opened at a turbo step, the boost fell 75 kPa,
  the valve shut at the next — a square wave at half the update rate (384 kHz / 64 / 2 = 3 kHz),
  through the wastegate into the turbine inlet too. The boost is now the charge air's pressure
  (`charge_volume_m3`, filling and emptying).
- **Anything updated every N steps and taken at once is a tone at rate/N.** At Reference (8
  substeps) the 64-step updates were a 6 kHz tone, 52 dB over a boosted exhaust's floor: the
  area changes' flow resistance stepping a 75 kPa DC wave was most of it. Slow quantities now
  follow over 2 ms (`GAIN_TAU_S`, `TURBO_SEEN_TAU_S`, `TURBINE_R_TAU_S`). A 26 dB 6 kHz line
  remains in every engine's exhaust-only render at Reference, turbo or not (each mean applied
  every step leaves it too): its cause is still open; in a full mix it is 5-16 dB over the floor.
- **A turbo engine's intake mouth is behind its charge air.** Radiated straight from the throttle
  the K20C1's intake was 10-12 dB over its tail and fell silent at every lift-off (24 dB holes);
  the charge air is a ~20 ms low-pass (`charge_tau_s`).
- **A turbine needs its acoustics, not only its mean.** Without it, a lift-off's valve blow-back
  reached the tail whole (13-16 dB over the pull); `TurbineJunction` (R = dp03/dṁ on the pulses).
- **A compressor needs its choke** (inducer sonic flow): without it boost held to the redline and
  the K20C1 made 356 hp against 306.
- **Renders are normalised to their peak**: compare levels across variants only with the
  normalisation off (a scratch switch), or a loud artefact sinks everything else.
- **Acceleration videos are onboard**: the cabin takes 15-30 dB off 1-8 kHz; compare timbre with
  outside recordings (stock-exhaust sound checks), not with 0-100 runs.
- `pgrep -f '<pattern>'` inside `bash -c "...<pattern>..."` matches its own shell: a wait loop on
  it never ends.


## The K20C1's "whistle": orders standing out of too little noise, in every engine (2026-11-02)

Heard as a strange whistle: clean orders at 1–2.8 kHz through each pull. Measure: per band, the
top 1 % of an 8192-point frame's bins over its median (noise alone: ≈ 9 dB), on the loudest quarter
of the frames. At 1–2 kHz: K20C1 render 18; six stock FK8 dyno clips 10–15, three road ones 10–12
(so not Doppler or wind); K20A dyno clips 11–18, LFA 13–17; our K20A 25, our LFA 30. The octave
balance already matched: the energy is right, its character is not.

Ruled out, measuring: cycle-to-cycle variation (already at Soltau's COV; off 22 dB, ×3 16 dB but
outside the measured COV); road silencers (lines 15 dB, but 8 kHz −17 against −30); steepening off
(20 dB); the FV exhaust (29 dB, worse); the turbine's wake by Nelson–Morfey (−50 dB, by hand).
`gas_temperature` helps (17 dB) but takes 1–2 kHz down 4–5 dB; not kept.
Then rejected by ear: a shaken jet's gain (3 below St 1), fitted so the lines matched these
recordings. Its premise was wrong: it credited all their broadband to the jet, though road clips
also hold tyres and wind, and at spool-in the hiss masked the engine. Reverted. The FK8's flow
leaves through more than one 57 mm pipe (`tail_outlets`, 2 as an ESTIMATE, the tips' feed bore not
being published), which takes the jet about 20 dB down: 2-8 kHz over 100-800 Hz is -28 dB over the
pull, against -17 to -25 in road clips. **Open:** lines at 1-2 kHz are 23 dB against 10-15, without
broadband to bury them; the main causes of the whistle were elsewhere (equal primaries, fixed by
the head's uneven tracts). The LFA's and K20A's excess of lines also remains.

The whistle's main cause: the K20C1's "headifold" casts four very uneven tracts in the head, and
equal pipes put the pulses in phase. `primary_length_deviation_m` took the strongest tone from -14
to -21 dB of the total at the end of a pull.

The bubbling at idle: the spark's idle retard was counted twice (a share of MBT plus the reserve),
for a burn so late that p_EVO reached 1.16-1.37 bar at 1400 K and each cycle's pulse swung 13 dB.
Pistons now use the reserve alone (15 deg, ESTIMATE); bursts (p95 - median, 600 Hz-3 kHz) 16-26 dB
to 3.8, recordings 2-8. Rotaries keep the share: without it the Renesis stalls, and that is not
clean physics (the flame-speed advance is a piston model).

The compressor's whine: Z·N with six main blades (Sriganesh et al. 2022), about 14.5 kHz at full
boost. Stock FK8 road clips show no tone there above their floor (under -50 dB of the whole; the
dyno clips' peaks do not track the revs), and no published level was found, so its level is an
ESTIMATE under that bound: -54 dB over the pull. Audible only as a faint top; `sound.compressor_whine`.

Also found on the way: the K20C1 inherited the K20A's port film though it is direct-injected (4.8 kJ
burnt in the exhaust after a lift-off), and its 50 mm tail (FK8: 57 mm). **Open:** the turbine inlet
reaches 3.5–4.5 bar at the top because the estimated inducer (40.6 mm, sources say 46.7) chokes and
the gate stays shut; 46.7 mm gives 371 hp without the ECU's boost taper, which has no source yet.
So the overrun is louder than the pull, where real FK8s fall 9–14 dB.

## 2026-11-02 — Idle realism is in the time structure, not in the band levels

**Symptom.** TDI idle "sounds like a fart" with band levels already within a few dB of ALH recordings.
**Measured.** Three things octave spectra hide: (1) waveform similarity between successive hits, 1.00
against 0.5–0.65 real, higher for the same cylinder four hits on: a block filter shared by all cylinders
makes copies; (2) the same cylinder's hit repeating exactly each cycle; (3) the gap between hits: 37 dB
under the hit at 1–6 kHz against 13 dB real, and the real gap is Gaussian noise (kurtosis 2.8), no impacts.
Four petrol idle recordings show the same floor, flatter still (loud-to-quiet 7–10 dB), with 250 Hz–4 kHz
some 15–25 dB over our I4s.
**Tried and rejected by ear.** A 90 ms block tail fills the gaps by the numbers and sounds like a room ("a
fart in a toilet"). Filling gaps with reverberation is wrong however well the envelope metric likes it.
**Kept.** `sound.block_modes` for (1), `spray_spread_deg` for (2). (3) is open: prototype clips only, the
source is not identified. Phone and YouTube recordings cannot judge below about 125 Hz.

## Low rpm on the measured source levels: the impacts heard as an open engine (2026-11-05)

- **Cause:** the piston/journal impacts (Part A) bypassed the engine bay, the valve ticks'
  2026-11-01 failure again. LFA free idle 2 kHz −10.7 / 4 kHz −13.1 dB re total against −27 /
  −35 on the real exhaust-mic idle and −28…−40 / −34…−43 on four YouTube idles. Through the bay:
  −22.2 / −24.8. Raff & Perry 1973 Fig. 1 (no load 2.5–5 dB under full load at 1000 rpm, ≈ 0 from
  3000) via the manifold pressure: −25.5 / −27.4; 1–3 kHz band −23.5 dB re 50–300 Hz = the real
  idle's. Load explains ≤ 5 dB, never the 16 dB excess.
- **Exposed, not caused:** the listener's rigid ground image combs the tails' highs (~1.2 kHz
  notches; LFA 6000 WOT ripple 2–7.5 kHz 20.3 dB with the ground, 8.2 without; 60 real steady
  segments median 4.5, p25–p75 2.9–6.7). The broadband impacts used to fill the notches.
- **Matched against recordings (`scripts/realism/tilt.py`, octaves re total by rpm):** the LFA at
  3000–5000 WOT is 10–20 dB short of every YouTube LFA in 2–8 kHz (3000: −28/−34/−43 at 2/4/8 kHz
  vs −8…−14/−9…−16/−12…−23), the same before this change. Not general: K20A, EJ25 and V8 at 3000
  WOT sit at or above the 209 real segments' median; inline4 a little dark. The LFA's idle-to-peak
  range is 47 dB against 21–30 dB on Sonniss stationary-mic idle+blip recordings (inline4 27.6,
  K20A 28.4, V8 36.2, TDI 15.3): the LFA's closed-valve silencer path (ESTIMATED chambers) is the
  outlier. The general defect stays the firing-rhythm modulation: 35–70 % on every preset at 3000
  WOT against 9.6 % real.
- **tilt.py's rpm:** harmonic summation picks f0/2 when the half orders are strong (our LFA's bank
  orders at 8600 rpm sit 4–5 dB under the firing ones; the real LFA's 14–17 dB, papers/recordings
  README) — an octave correction climbs while odd multiples sit 3 dB under the even ones; use held
  renders (known rpm) for our side.

## Duct flow noise: K from Davies' production exhaust, not from the modulation (2026-11-06)

- The treble's firing-rhythm modulation cannot set K: the U⁴ noise follows the pulses it rides
  on (FV, all presets: median ≥ 36 % at any gain). In the recordings the modulation depends on the
  microphone: at the pipe 25–78 % (Harley "Exhaust Pipe Mic", Softail "EXHAUST – Back", Anarchy
  "pipeside"), at the engine or a few metres away 7–12 %; ours (35–70 %) reads like a pipe mic.
  Measured outdoor IRs (EchoThief, local diagnosis only — no licence stated) take it to 33–40 %
  in open spaces, 19–23 % in a stone courtyard.
- Absolute anchor instead: Davies & Holland 1999 Fig. 1(c), production 4-cylinder at 0.25 m,
  80 / 88 / 107 dB(A) at 1000 / 3000 / 6000. Bare presets sit 7–23 dB over Davies' 104–110 dB
  Lin; with the rule-sized road silencers the pulses fall 15–20 dB from 3000 to 6000 (both
  models; not the mean-flow area-change loss, friction, steepening or gas temperature) while
  Davies' exhaust rises 19 dB(A): the flow noise carries 6000. K = 2.5·10⁻⁵ fits inline-4, K20A,
  EJ25 (6000 mean −1.2 dB; 3000 +8 dB from the pulses themselves, open). At 6000 the silenced
  exhaust's treble modulation is 7 % (real 9.6 %).
- On the FV exhaust the LFA's closed-valve path reads 75 dB Lin at 0.25 m at 3000 (Davies 104–110):
  its estimated chambers take too much (also its quiet idle).

## The free-field listener: heights kept, one outlet for a merged exhaust (2026-11-10)

- Turning the ground image off by default (PR #135) also dropped the ear's height: `Listener`
  took the heights only with the image. Now `Listener::with_heights` keeps the climb from the
  tails to the ear whether or not the ground reflects. #135 was merged with two engine-core tests
  red: `cargo test --workspace` stopped at engine-app's failure and never ran engine-core —
  run each crate (or `--no-fail-fast`) before calling a branch green.
- With the ground off, the Davies & Holland check (three road 4-cylinders, 107 dB(A) at 0.25 m)
  reads ≈ 103 dB(A): the ground's image had been adding ≈ 4 dB at the 3 m listener. The test keeps
  the ground on (its bound was set that way); the exhaust's source level against Davies in the free
  field is an open item.
- A merged exhaust (`merge`) split its one outlet's radiation equally over the branches' tails, and
  the listener placed those `tail_spacing_m` apart: one tail pipe heard as two sources 0.9 m apart
  combed every 1.3 ms (cepstrum 40 dB on the catalogue's 4-2-1 configs; a real K20A 4-2-1 reads
  24–32). With a merge the tails now radiate from one place.

## 2026-11-18 — audit of the render chain and the engine's own sources (what is sound, what is open)

Measured with probes, each against an outside reference (details on branch `scratch/cx-reffv`):
- **Sound:** the anti-alias decimation (384 → 48 kHz equals a brick-wall within 0.2 dB per band);
  the non-linear line (Fubini's B1..B4 at σ = 0.5 to 0.003; shocked, the sawtooth's harmonics,
  no floor); the packed silencer's EQ (identical at 96/192/384 kHz, on its 2D target); the
  tails' and the intake mouth's radiation (one monopole law, p = ρ₀/(4πr)·dQ/dt); steepening
  converges with the step (slowly: a shock better resolved, not noise).
- **The K20C1 "trembling" in the gears scene** was the scene's driver lifting at every clutch
  slip after bite (15 Hz limit cycle, ±190 rpm, the sound dipping 10 dB every 70 ms): fixed here.
- **Open, model:** the road exhaust heard 3 m behind falls with rpm (K20A 73 → 62 dB(A) from 4000
  to 7000) where measured exhausts rise (Raff & Perry 1973 §3.3: I ∝ N^4.5; Vineeth et al. SAE
  2018 Fig. 7): a straight pipe rises, the two packed road boxes take 40 dB at the firing order
  at 233 Hz and 73 dB at the 16th order (each box within 7.5 dB of Selamet's measured TL). The
  missing measurement: a production car's tail-pipe order levels against rpm.
- **The engine bay** already attenuates as Ibarra measured it (IJVNV 13(1) 2017: insertion loss
  3.7 dB beside, 12.9 above; his 16–27 dB is transmission loss, inside against outside).

## 2026-11-17 — "se corta como una radio": the block's combustion pulse rides the treble

- The ear-validated measure (`scripts/realism/modulation.py`, real ≈ 12 % in 0.8–5 kHz): K20A WOT
  48–55 %; with `sound.block = 0` 12 % at 6300 rpm, 5 % at 8100. Intake, jets, valves, impacts:
  none moves it (the random impacts *lower* it; at 4200 rpm without the block the intake gives the
  rest, 41 → 22 %).
- The block's combustion through the structure equals the whole of Lalor's measured engine
  curve at full load (K20A 4000 rpm: 96.7 dB(A) at 1 m vs 96.2); Anderton eq. 9 with his average
  gasoline pressure gives 89.1. Our cylinder pressure is Anderton-like from 2 kHz up but +9 / +14
  dB at 500 Hz / 1 kHz (33 whole cycles; a 33.33-cycle FFT once read a false 24–40 dB HF floor:
  leakage). The burn itself is ordinary (Wiebe 5/2, 10–90 % ≈ 27°, 2.35 bar/° at 2000 rpm).
  Open: which is wrong, the pressure's 0.5–1 kHz or the SRF level (diesel median + 6.3 dB).
- `block_modes = 1` takes the modulation to 23 % but each cylinder's random voice puts the
  cylinder-to-cylinder orders at +6.8 dB (real −15.6); common shapes make the treble periodic
  (+16 dB). Left off.
- The impacts used to fill "curve − combustion": silenced on a pull, at full level on a lift-off
  (the 'soplido al soltar' of the FV build). Now they carry the curve (Raff 1973 Fig. 11); the old
  test `the_whole_structure_reads_the_measured_curve` fails until the block's level is settled.
- K20C1 "tiembla al subir": the gears scene's driver lifted at every clutch slip after bite
  (15 Hz limit cycle, ±190 rpm); fixed in `GearPull`. Reference renders keep the preset's exhaust
  (on FV the LFA lost its shock fronts: "desastroso").

## 2026-11-17 — audit: what is numerically sound and what is model

Tested, not assumed (scratch probes, K20A 5000 rpm WOT unless said):
- **Anti-alias** (`AntiAlias`, 4th-order Butterworth at 0.42·48 kHz before keeping one step in 8):
  the decimated 384 kHz render equals an ideal brick-wall decimation within 0.2 dB per band.
  No aliasing.
- **Non-linear line** (`DelayLine::nonlinear`): a 200 Hz sine at σ = 0.5 gives Fubini's
  B1..B4 = 0.9688/0.2303/0.0821/0.0349 (0.9691/0.2298/0.0813/0.0333) at 48–384 kHz; shocked
  (σ = 3), its d/dt harmonics tend to the sawtooth's (6.6 of 7.07 at 384 kHz), no floor between.
- **Packed muffler EQ** (`transmission_eq`): the same at 96/192/384 kHz, on its 2D target
  (−25.6/−50.3/−51.2/−35.6/−12.8/−6.9/−4.3 dB at 0.5–16 kHz).
- **Steepening converges slowly**: the exhaust's 8–16 kHz re 0.5–2 kHz is +4.8/+18.4/+22.0 dB at
  96/192/384 kHz (a lone pipe +1.0/+4.5/+5.7). Live Ultra (192 kHz) and the 384 kHz Reference
  renders differ by the shock's resolution, not by a bug. Linear pipes are flat in fs.
- What gives the renders their 8–16 kHz: the shock fronts the primaries form pass the packed
  boxes, whose 2D loss falls above the tube's first cut-on (1.84c/πD ≈ 5.7 kHz hot): 51–58 dB at
  1–2 kHz, 4 dB at 16 kHz. The real S2000's spectrum keeps falling there. Model, not bug: the
  open question is the packed box's high-frequency loss.
- **Radiation**: tails and intake mouth share the monopole p = ρ₀/(4πr)·dQ/dt (tails Q = A·x/ρc).
  The K20A's intake reads 7 dB over its silenced exhaust behind the car (77.7 vs 70.6 dB(A) at
  3 m), the boxes taking 25–58 dB off the exhaust's 0.5–4 kHz against the cleaner's ≈17 dB.

## 2026-11-17 — the engine bay already attenuates as measured; 16–27 dB was the wrong quantity

Ibarra (IJVNV 13(1) 2017, Table 1, Fig. 5): a van's bay's *insertion* loss (bay closed against
open, what the bay adds) is 12.9 dB overall above it and 3.7 dB beside it (≈ 0 below 200 Hz,
5–15 dB beside and 20–27 dB above at 1–10 kHz). The 16–27 dB quoted in `engine_bay.rs` and here
before is his *transmission* loss (inside against outside). Our bay (4 dB at 63 Hz, 14 dB at
4 kHz) sits between his two positions: no evidence to raise it. With the impacts at Lalor's
level and Raff's spectrum, the K20A at 6300 rpm WOT 3 m behind reads impacts 80, intake 79,
block 76, exhaust pulses 66 (with the tail jet 70) dB(A): the engine's own noise dominates and a
lift-off drops 2.5 dB (real FK8s 9–14).

## 2026-11-18 — "se diluye a altas rpm": the road exhaust falls with rpm while the mechanism rises

- Tonal share of the K20A (held WOT renders, cycle orders over 50 Hz–10 kHz): −0.1 dB at 4200 rpm,
  −6.4 at 8100 (the LFA stays at −0.1). The impacts follow Lalor's inertia law (I ∝ M²N⁶, SAE
  800402 eq. 13; his measured slope 49.8 dB/decade), while the road exhaust heard 3 m behind goes
  68.9/73.2/71.2/67.8/62.4 dB(A) at 3000/4000/5000/6000/7000 rpm.
- Raff & Perry (JSV 28(3) 1973, §3.3): exhaust noise I ∝ N^4.5 (+13.5 dB per octave of speed);
  Vineeth et al. (SAE 2018, Fig. 7) a production car's tail-pipe overall, 1 kHz and 2 kHz bands
  rising steadily with rpm. A straight 3.2 m pipe in place of the road boxes does rise: +8.6 dB
  (steepening), +12.5 (linear), +17 (FV) from 3000 to 7000 rpm.
- What eats it: the road path's insertion loss against the straight pipe grows with the orders'
  frequency: firing order 14.5 dB at 133 Hz (4000 rpm) but 40 dB at 233 Hz (7000), the 16th order
  55 → 73 dB (533 → 933 Hz). The packing density barely matters (σ 16 000 vs 4 896). Open: why
  the road boxes and the catalyst take 40 dB at 233 Hz (the catalyst alone 14 dB there, 0 at 133).

## 2026-11-18 — judge a preset against its own engine, not the 26-car pass-by pool

The realism gates' wind (2–8 kHz off the order lines) and low-mid bounds are the median and extreme of
26 exterior recordings of many cars at many distances. They called the K20A windy (−15 against a
median −24.7), and a day of physics changes chased that median. Measured identically on stock DC5 and
EP3 chassis-dyno clips (YouTube, local only) with `scripts/realism/same_engine.py`, main's K20A at
6000–8000 rpm reads wind −13.5 (real −9 to −21), low-mid −8 to −4 (real −9 to −2), treble line share
45–55 % (real 54–72 %): in range; the user, hearing both, agreed ("suena bien el de main"). Below
5000 rpm the render is much cleaner than the dyno clips (wind −32 to −17 against −9 to −14; the dyno's
rollers and tyres add their own noise there). What the same day ruled out by measurement: the silencer
as a reflecting chamber, the collector–tail junction (one ρc by design; "fixing" it broke mass
balance), the catalyst's 14 dB (≈ 2 dB in the system), a valved DC5 silencer on a free straight-through
model (worse), shell break-out (Munjal Fig. 7.32: no measurable change), combustion variability's speed
trend (Young, SAE 810020: it rises slightly with speed, as modelled), the intake heard through the bay
(the DC5's snorkel draws behind the grille, the bay's diffuse-field loss overstates it; worse by ear).
A first version of `same_engine.py` masked lines 1.5 % wide, which covered the whole spectrum above
≈ 3.3 kHz at 6000 rpm; its self-test (a synthetic engine of known noise share) caught it.

**The entries below, to the end of the file, were measured on the research branch `fix/duct-jet-density` (PR #160, held back on 2026-11-28: it sounds worse than main by ear)**: the commit hashes they name and the code they describe live on that branch, not on main.

## The K20A "whistle": impulsive treble above 8 kHz, from two exhaust causes (2026-11-19)

**Measure it:** the gates' bands stop at 8 kHz. Take the kurtosis per band above 8 kHz (real ≈ 3).

**Symptom.** The user still heard a whistle (silbido) on the K20A render. Held 7000 rpm WOT (Reference)
against the stock DC5 / EP3 clips, band energy in dB re total: 8–12 / 12–16 / 16–20 kHz model −10.6 /
−8.9 / −11.2, real −12.8 / −17.0 / −27.4 and −22.5 / −26.0 / −33.3. The model's spectrum *rises* above
8 kHz where the real one falls. The gates never saw it: their bands stop at 8 kHz.
**Decisive measure: kurtosis per band** (50 ms blocks, median). Real clips: 3.0 in every band from 2 to
16 kHz (Gaussian noise). Model: 3.2 / 4.9 at 2–4 / 4–8 kHz, but 20.6 / 19.3 at 8–12 / 12–16 kHz: the
treble is clicks, not noise.
**Not the cause (measured).** Aliasing in the decimation: a 16th-order anti-alias filter changed nothing.
The slugs (main has it too). Switching one sound source off at a time did nothing either: two causes
each carry the band.
**Cause 1: the steepening waveguide.** Gas only (every `sound.*` at 0), its radiated pressure is a
train of one-step shocks (kurtosis > 20). With linear pipes or the FV exhaust it is smooth (8–20 kHz
≈ −45…−50 dB re total). The packed silencers pass them: by the 2D model they take 30–58 dB at
1–2 kHz but only 3–8 dB at 11–20 kHz (the tube beams its highs), so they act as a high-pass on the
shocks. The steepening line itself is right: one 0.6 m pipe carrying a 0.1–0.5 bar pulse matches
Euler (FV at 1 mm) within 1–4 dB per octave band. The FV exhaust converges at 1 cm (1 cm and 5 mm
agree): gas only, 4–8 kHz at −43.8 dB re total, against −24 for the steepening waveguide over the
same linear designed path. **The pulses were too big.** At the K20A's port (7000 rpm WOT) the
waveguide stood at 2.9 bar over the atmosphere, FV at 1.2. At the peak flow (0.25 kg/s) the valve's
own Benson boundary held 0.90 bar, but the wave the net sent read 2.83. The valve end sent
w⁺ = w⁻ + c·ṁ/A, which counts the gas at the reference density. Its waves are Blair's
finite-amplitude ones (density ρ₀·X_s⁵), so a blowdown's wave carried up to 2.6 times the valve's
mass. **Fix:** the valve end solves Blair's ṁ = 5ρ₀a₀A·(X⁺ − X⁻)·X_s⁵ for X⁺
(`valve_boundary::sent_wave`). K20A, 7000 rpm, steepening on: gas only now matches FV's total
(−55.1 dB). The whole render at 8–12 / 12–16 / 16–20 kHz is −23.6 / −26.5 / −29.8 dB re total,
kurtosis 3.1 / 3.2, inside the real range.
**Cause 2: the duct jets ran at an atmosphere's density.** `DuctFlow` took u = ṁ/(ρ_atm·A). In a
1–2 bar blowdown pulse that ran the primaries' jets into the collector at 900–1060 m/s (Mach 1.5).
Their noise goes as U⁴, above the cut-on as U⁶ with the shelf ×M/0.3, so it formed a hump at 10–20 kHz.
**Fix (branch `fix/duct-jet-density`).** u = ṁ/(ρA) with ρ on the isentrope at the site's own
pressure (`jet_noise::duct_jet_speed`). FV hands the cells' pressure; the waveguide's sites read
their waves' (`Duct::node_pressure`, `far_pressure`). Duct flow alone over linear pipes:
8–20 kHz −11.6 / −7.4 / −7.3 → −20.0 / −16.6 / −17.3 dB re total. With linear pipes and this fix,
the whole K20A sits at −22 / −21 / −22 (kurtosis 3.5 / 4.8), inside the real range. 
**The gates after the valve fix (2026-11-19).** `regress` against `b2` turned red on most presets
(low-mid residual +1.2 to +2.7 dB, wind +1.5 on the I4 and EJ25) and `physgate` failed `load` on the V8
crossplane (+5.5 → +2.5 dB(A)) and the single (+3.7 → +2.0). The duct-jet fix alone moved nothing
(gates as `b2`); the valve fix did. Judged against the converged FV exhaust (4 cm and 1 cm agree), at
each preset's `physgate` load speed, full throttle, the radiated level re FV is, linear valve → fixed
valve: below 1 kHz +3.1 → +1.4 (K20A), +2.1 → +0.2 (single), +1.7 → −0.4 (V8 flat), +1.1 → −2.6
(V8 cross), within ±1.5 dB on the rest except the K20C1 (−2.4) and the SDI (−2.0); 4–20 kHz, the old
valve sat +7 to +24 dB over FV, the fixed one within ±2 dB. The old valve's pulses (port up to
3.2–3.75 bar over the atmosphere against FV's 1.2) made the full-throttle sound louder than the gas
dynamics give it, so the load contrast and the low-mid share the gates were fitted on carried that
excess. Against stock K20A clips (`same_engine.py`, eight YouTube clips), the fixed build's low-mid
(−8.5 / −5.4 / −3.8 dB at 5–6 / 6–7 / 7–8 krpm) and wind (−16.5 / −14.9 / −12.8) sit inside the real
spread (low-mid −2.3 to −15, wind −7 to −42). Left: the V8 crossplane's low orders 3–4 dB under FV at
full throttle, and the waveguide's overrun treble over FV's (LFA +7.8, V8 cross +10.9 dB at 4–20 kHz),
which predates this fix.

## Wind and lost harmonics after the valve fix: over-silencing, still silencers, coarse cells (2026-11-19)

**Symptom.** With the valve's wave at its own density (above) the user heard the K20A "more like
wind" and the LFA "losing harmonics, more synthetic". **Measure: order profile against same-engine
recordings** (median level of firing harmonics 2–6 and of the other cycle orders re the firing
order, tracked 0.2 s windows, `target/scratch-refs/ordc/oprof.py`). Real K20A (nine stock clips,
5500–8000 rpm): −10 / −12 / −16 / −18 / −19 dB; the render −1 / −3 / −2 / −6 / −8 (main and the fix
alike). Real LFA (12 clips, 6500–8500): −16 / −20 / −24 / −28 / −32, other orders −24.
**Cause 1, over-silencing (found 2026-11-05 as spec A3, open since).** The K20A gas alone (every
`sound.*` off) had the real profile; the full mix was 10 dB louder, the block and the flow noise on
top of a tone the road exhaust had taken 33 dB off (production silencing: 18–20, Raff & Perry 1973
Fig. 15, Davies 1999 Fig. 1c). `road_exhaust` now carries one packed rear silencer of 3.9 swept
volumes (2+8 before): 22.8 dB off the open pipe, Davies' 2nd order at 104.8 dB (99 ± 6). The two
anchors pull apart (2.5 volumes give 19.5 dB but a 107.8 dB 2nd order): only 3.9 is inside both.
K20A after: −10 / −12 / −13 / −15 / −18, wind at 6–8 krpm −20 / −16 dB (real −7 … −18).
**Cause 2, silencers at rest.** A perforate grazed by the mean flow resists 1 + 72·M times more
(Rao & Munjal, JSV 108, 1986): the road silencer's dome falls 7–18 dB at 0.5–3 kHz at Mach 0.2–0.3
(the K20A's tube runs near 0.27 at full throttle). The render's silencers are designed at their
flow (Mach steps of 0.025, hysteresis: a flow riding a step boundary clicked as it switched).
**Cause 3, coarse FV cells.** 4 cm cells hold a 3.7 kHz wave in four and damp it. LFA at 7400 rpm,
harmonics 2–6: 4 cm −16 / −15 / −27 / −29 / −29, 1 cm −14 / −13 / −14 / −20 / −22 — but the gain was
the FV intake's (its trumpets); the exhaust's alone moved nothing. On 1 cm intake cells the
RENESIS starved and stalled at idle (not its port coupling's step: coupling every step still
stalled), and the intake does not converge (5 mm: −11 / −3 / −21 / −22 / −16). The render keeps
1 cm on the exhaust only, the intake on 4 cm: **open**, the LFA's upper harmonics with it.
**Gotchas.** Render-derived insertion losses read 4–5 dB low against the engine's raw output (the
render's floor): calibrate in-engine. `pgrep -f`/`pkill -f` on a pattern your own command line
contains matches (or kills) your own shell.

## The firing tone alone: a misread anchor shrank the road silencer (2026-11-19)

The user heard the K20A as "wind" and the LFA as "missing harmonics" after the render moved to
the converged FV exhaust. Measured against recordings of the same engines (two stock EP3 K20A
clips, the LFA at its tips), cycle order by cycle order in tracked 0.2 s windows
(`target/scratch-refs/look/ordtab.py`, `ordspec.py`), the firing harmonics matched, but
everything else sat 10–17 dB under the firing tone where the recordings have it: the non-firing
cycle orders (real −11…−15 dB re the firing line, ours −23…−28) and the floor between lines
(real −14…−21, ours −25…−32). Total power over the firing line: K20A real +12.8 dB, render +4.2;
LFA real +7.1, render −2.6. A tone that stands out of everything else like that is heard as a
whistle or a howl ("silbido", "viento"), not as an engine.

Part of it was the road silencer. Raff & Perry (JSV 28(3) 1973) Fig. 15 is the ISO drive-by of a
5.9 L truck with and without exhaust silencing, 97.5 → 79.5 dB(A), and the silenced figure is
the rest of the vehicle sounding under it: a floor for what a silencer takes off. Read as
"production silencing takes 18–20 dB", it shrank the ten-swept-volume rule to one box of 3.9,
which passes the 2nd order: Davies & Holland's production four-cylinder (JSV 223(3) 1999,
Fig. 1c) reads 92.9 / 97.4 / 98.8 / 99.0 dB at 0.25 m over 4500–6000 rpm (mean 97.0); the three
4-cylinders' mean over the same speeds is 97.1 with the ten-volume rule in two boxes, 104.4
with one box of 6, 107.6 with one of 3.9. One chamber also passes the tone at every half wave
of its length (0.45 m of hot gas: 556 and 1111 Hz), which is why production systems carry two
boxes of unlike lengths. One speed alone is no anchor: the K20A's two-box exhaust reads 107.7 at
4500 and 93.6 at 6000, its own standing waves.

Ruled out on the way, with numbers: excited-jet amplification of the tail jet's broadband
(Bechert & Pfizenmaier, JSV 43(3) 1975; Moore, JFM 80(2) 1977, Fig. 38: up to 0.42 dB per dB of
excitation at St 0.35, Mach 0.2–0.3). The K20A's tail at 6000 rpm carries u'/U = 3.3 % at
St 0.11 and 0.85 % at St 0.21 but under 0.1 % (Bechert's threshold) from St 0.3 up, where the
jet responds: it adds little. Davies' broadband at 0.25 m (≈ 106 dB(A)) is not a far-field
anchor either: 0.25 m is five diameters from the jet, in its hydrodynamic near field.

Still open after the silencer: the non-firing orders. With N cylinders, each non-firing line
over the firing line is ≈ σ²/(N − 1), σ the spread of the cylinders' complex pulse amplitudes at
that frequency. The recordings' −21 dB (LFA) and −13 dB (K20A) need σ ≈ 0.27 and 0.4; the
presets' primary-length deviations give ≈ 0.07.

The sin^1.4 cam lift (Heywood Fig. 6.16c) of the same day is reverted, not discarded: the suite
it had not been run against fails six fits with it (the LFA's torque band and the SDI's power
against the published figures, the diesel's light-load burn, the flat-plane V8's idle and blip
return, the launch in first). The presets' windows were fitted with the sin² lift; a real flank
needs each preset's duration restated at its checking lift and refitted.

## The LFA's open trumpets drowned its tips (2026-11-20)

The LFA rendered after the road-silencer fix still sat 13–17 dB too tonal against four
recordings of the car (rear exterior, in-car tips, YouTube, dyno; they agree within 4–8 dB on
each measure). Held at 8000 rpm WOT, source by source (`target/scratch-refs/abl3`): flow
noise, valve jets, duct flow, mechanical and block move nothing; without the intake the total
falls 12 dB and the cycle orders read firing harmonics −12.2, other orders −18.5, floor −27.0
dB re the firing line against the recording's −13.0, −22.4, −28.4. The ten ITB trumpets had
been radiating straight to the air since 2026-10-30, the car's surge tank
(`AirboxDef::lfa_v10_estimate`) left out because it cost 12 hp at the top and the render of
that day sounded the same without it. With the tank: −14.5, −20.7, −29.2, and the Ultra guard
against the real car's orders passes (it read 11.5 dB RMS against its 11.0 bound). The tank's
size moves the power by 2 hp at most (20–30 L, 9–11 cm ducts): the 12 hp are its presence, on
top of the 13 % the sin² lift already leaves at the top (`the_lfa_breathes_as_lexus_published`).

## A real cam flank, kept on each preset's fit (format 4, 2026-11-20)

Cams lift on sin^1.4 (Heywood Fig. 6.16c: 1.3, 4.5 and 8.9 mm of an 11 mm lift at 0.056, 0.177
and 0.339 of the window; sin² gave 0.35, 3.1 and 8.4). Kept whole, the sin² windows broke six
fits to published figures (LFA torque band, SDI power, diesel burn, flat-plane idle and blip,
launch): the presets' windows were fitted to those figures with sin². Each window now keeps its
duration above a tenth of the lift (Honda's 1 mm checking lift on a 10 mm valve) and its
centre: 0.9074 of its old length, opening 0.0463 of it later (`valve::from_sin2_window`);
v3 files migrate the same way, rotary ports (the rotor's edges, no cam) stay. Every published
fit holds, and the LFA with its surge tank makes its power floor again. Tried and dropped,
with the suite as judge: a 5 % or 7.5 % checking lift (each failed a different fit), and an
exponent varying along the flank as Heywood's (1.17 + 1.23·u; it fits his three points to
0.03 mm but cost the LFA 9 hp and raised its idle dilution).

Two tests the conversion moved were measuring something else than they said:
- The LFA's idle dilution (33.9 % against a bound set half a point over its own old value) was
  measured 4 s after a cold start, the exhaust ports still at 320 K (their walls relax with
  60 s and lose nothing outside): their gas, drawn back as the valve closed, left a 494 K
  residual. On walls settled where the model puts them after minutes (the flow-weighted mean
  temperature of the gas the valve sends out, 816 K), 25.9 %, inside Heywood's 20–30 %.
  Renders start cold the same way: a clip is a cold engine's for its first minutes.
- The air cleaner's insertion loss, Raff & Perry Fig. 14 (a truck's drive-by: open 89.0,
  standard cleaner 80.5, special silencer 79.5 dB(A)), is again a floor: the special one gaining
  1 dB says the rest of the truck sounded under them. One speed (3000 rpm) read 15.2 dB(A)
  against an upper bound of 15; the mean over 2000–5000 rpm reads 18.7 with either cam, a car
  intake box's usual 15–25 dB.
- The VTEC blow-through test's share sits at 14.7/15.7 = 0.936 with no overlap at all (the ECU
  meters the fresh charge as mixture, the throttle counts air); the overlap's blow-through is
  the fall from there: the VTEC lobe 1.3 %, the low lobe 1.0 % at 6500 rpm unphased.

## The LFA's lift-off "soplido": the sub muffler the patent names (2026-11-20)

With the surge tank in, the LFA's closed throttle at 6800 rpm sounded 1.6 dB(A) over its full
throttle, the treble 8–16 kHz 13 dB over (the "soplido al soltar" open since 2026-11-13: no
synthesized source moves it, it is the exhaust gas at overrun, the cylinder at ~20 kPa drawing
the pipe's gas back at each opening, 0.077 kg/s against 0.023 inducted, as a hand estimate
gives). The bare trumpets' tone had hidden it. The valve opens on speed alone, as the patent
says (JP 2008-169751 A ¶0034: above one speed, shut below another), so overrun at speed takes
the open path. What the preset lacked is the sub muffler of ¶0041 ("takes the higher orders,
mainly the 6th and above"): with a packed 105 mm can over 0.38 m on each bank line, closed
throttle drops 8.7 dB(A) and full 2 (the flow through it at full load takes much of its loss),
+5.1 dB(A) full over closed, and the cycle orders within 2.5 dB of two recordings of the car.

The real-time guards against the LFA's chassis-dyno clip measured one held speed (6700 rpm, its
orders) and 8000 rpm (its harmonic share), though the clip spans 6060–7300 rpm: at 6700 the
tips' comb left H4 and H5 20–40 dB under their neighbours and flattered the orders' RMS. Over
the clip's own five speeds (`lfa_held_through_the_clips_speeds`) the real-time model reads
12.2 dB without the sub muffler and 12.3 with it, its harmonic share 0.641 with it (0.67+
without). The user re-based the two guards there (12.3, 0.64) and kept the sub muffler for what
it does to the render.

## The K20A's whistle is its block and valvetrain heard from behind; the LFA's missing harmonic its sub muffler (2026-11-20)

Held at 7000 rpm WOT, the share of each band's energy on cycle lines (`look/hfmod.py`): stock EP3
recordings 8–12 / 7 / 6–7 % at 0.8–2 / 2–5 / 5–10 kHz; the K20A render 29 / 17 / 9 %; the exhaust
alone (block, impacts, intake off) 7 / 8 / 7 %. Source by source: the block (combustion through
the structure) carries the 0.8–2 kHz lines and the firing harmonics (without it H2–H6 fall from
−2.1 to −11.3 dB re H1; real −9.8), the impacts the 2–5 kHz ones. At the ear 3 m behind the tail
the block is as loud as the whole exhaust (A-weighted), 3 dB over it at 0.8–2 kHz. The
combustion's cycle-to-cycle spread is Heywood's (flame angles σ ≈ 12 %, Fig. 9-35), so the lines
are not too periodic; they are unmasked. The body's screen (Maekawa over the roof's rear edge,
re-applied) brings the bands to 20 / 8 / 7 %; what is left at 0.8–2 kHz is the block's level
(its structure response is the median of nine diesels, ±8 dB).

The LFA's "missing harmonic" was H3–H4 (1.7–3.3 kHz), 10–25 dB under four recordings of the car
with a 105 mm sub-muffler can (TL 21–38 dB at 1.4–2.1 kHz by the 2D model). A 76 mm shell over
the 70 mm pipe passes up to the 5th firing harmonic at 8000 rpm (≤ 4 dB to 2.1 kHz) and takes
18–27 dB above 5.6 kHz, as the patent says the sub muffler does (Fig. 7A): H3 −12, H4 −20 against
−12/−16 and −17/−13. Held closed throttle at 6800 rpm then sounds as full again (−0.4 dB(A)): the
overrun's own treble spans 2–16 kHz, and a can that keeps H3–H4 cannot take it.

Two checks on what is left of the K20A's whistle (the block's 0.8–2 kHz), 2026-11-20:
- **The exhaust is not too quiet.** HKS publishes the stock cars' close exhaust noise (Japan's
  stationary test: 0.5 m, 45° from the outlet, neutral, held at a share of the power speed):
  Accord Euro R CL7 (K20A) 79 dB, FK8 82, FL5 80. The K20A here, exhaust's own sources, ground
  under it, held with no load: 85.1 dB(A) at 4000 rpm, 76.9 at 6000. Within ±6 dB (the test
  speed for an 8000 rpm engine is not certain here): the 15 dB Davies' broadband seemed to ask
  for was his 0.25 m, the jet's near field.
- **The combustion excitation is not too sharp.** One cylinder's pressure at 2000 rpm WOT: the
  1 kHz line 68.8 dB under the cycle line; Anderton (SAE 790270, Fig. 2–3) measured 60.6 on a
  1.6 L gasoline engine. He also finds gasoline engines' combustion noise under their mechanical
  noise; here the block reads 7 dB over the valvetrain at 7000 rpm, which points at the block's
  structure response (the median of nine diesels) for a light gasoline block.

The default ear now stands 0.5 m up behind the tails (2026-11-20, by the user's choice), where
the recordings are made: at 1.6 m it grazed the roof's rear edge and the body hid little of the
block. K20A at 7000 rpm WOT: cycle-line share 10 / 7 / 7 % at 0.8–2 / 2–5 / 5–10 kHz (stock EP3
recordings 8–12 / 7 / 6–7; standing ear 20 / 8 / 7), firing harmonics −10.9 dB re H1 (real
−9.8), floor −21.3 (−21.9).

## The K20A's "soplido grave": cycle-to-cycle flow passing straight-through silencers (2026-11-20)

The user heard low wind under the K20A at high speed. Energy at 10–30 / 30–60 Hz re the total:
stock EP3 recordings −36…−46 / −25…−42 dB, the render −15…−18 / −15…−17 (the LFA likewise, −16
against −41). Held 7000 rpm WOT, exhaust sources only: without the combustion's cycle-to-cycle
spread the 5–40 Hz band falls 18 dB and the floor under order 0.5 from −20 to −39 dB re the firing
line (real −40). The spread itself is the measured one (work per cycle COV 1.6–2.0 %, p at EVO
2.1 %, pmax 9–11 %; Heywood, Soltau): it moves the mean flow at the tail by ~1 % (≈ 1 m/s at
116 m/s), while the road silencers leave the firing tone's swing there at ≈ 0.7 m/s. Straight-
through packed boxes add no mean-flow resistance (exhaust-stroke cylinder pressure 71.4 kPa with
them, 71.2 without), so nothing low-passes the slow flow (a production chambered muffler's
back pressure with the boxes' compliance would, at a few Hz). Open: what the stock EP3 muffler
is; not changed without its drawing. The stock pipe (54 mm, owners' measurements) took the
treble wind off at 7000–8000 rpm but read Davies' 2nd order at 101.4 dB (bound 97 ± 3): held back.

**Recordings cut the lows (2026-11-22).** Every reference recording falls far under its 200–400 Hz
band below 40–120 Hz (third octaves re that band: the EP3 rolling road −16 dB at 100 Hz, −36 at
50; a K20A dyno −24 at 50; two K20 clips −13…−20 at 25–31.5; the LFA's tips gentler, −9 dB/oct).
The render stood flat at −13…−17 from 12.5 to 50 Hz: the exhaust's mean flow swinging cycle to
cycle, physical, but no microphone the presets are judged against carries it, and the user
heard it as a low wind. `sound.mic_low_cut_hz` (40 Hz by default, a second-order Butterworth on
the engine's sound) is that recording chain; 0 hears the air as it moves.

## The K20A's wind: a 4-into-1 side branch on its 2nd order; the treble's missing randomness (2026-11-23)

User (2026-11-23): both presets carry a background wind. The K20A's is the tail jet (switching
`sound.flow_noise` off took `same_engine.py`'s wind at 7500 rpm from −8.4 to −24.4 dB; ARP876 at
the model's 136 m/s through 50 mm gives the jet's own level). The jet is not too loud; the tone
under it fell. Against a stock EP3 rolling-road clip the firing line stands 8–11 dB over its
5000 rpm level from 5500 to 8000 (VTEC); the render's fell 5–12 dB. Held, FV, at the tail: the
valves' summed flow keeps a flat 2nd order with speed (the choked blowdown's peak does not grow
with rpm), the road silencers' insertion loss climbs 17 dB from 133 to 233 Hz, and the 4-into-1
of 0.624 m put the three primaries shut at their valves on the 2nd order as quarter-wave side
branches: the Davies scene read 85.2 dB at 6500 rpm against 107.0 at 5000. That collapse is
shared by the inline4 and the EJ25 on the same road exhaust (−15 and −7 dB from 4500 to 6000,
where Davies' car rises 6): `a_production_exhaust_keeps_the_second_order_of_davies_from_4500_to_6000`
averages four speeds and does not see the shape. Ruled out: the time step (48–192 kHz agree),
the steepening, the pipe lengths between the boxes, an exhaust VTEC lobe.

**Fix:** the stock cast 4-2-1 (`EngineDef::with_four_two_one`: pairs 1-4 and 2-3 into two
secondaries that merge before the catalyst). Its lengths are unknown; swept on the FV exhaust
(primaries 0.30–0.45, secondaries 0.30–0.60 m), the pair path shut at a valve is the side branch
now, and short ones put it on the 2nd order at 6000–7500 rpm (0.40/0.45 m: `physgate` crescendo
FAIL at 6200). 0.40/0.60 m follows the clip's shape (a dip at 5000, then up) and every gate but
one passes: physgate, ear gate, blind2, spectral order 4.14 → 0.61, treble wind −11.9 → −25.7 dB.
`the_tail_broadband_reads_the_jet_law_at_6000` now takes every cycle order out of the broadband,
not the firing series alone: the two pairs are not alike and their orders between are lines.

**Still failing, the next work:** the spectral tier's texture — periodic 2–4 kHz +9.4 dB and
4–8 kHz +7.1 dB against the real clips' most extreme +3.1 and +0.4 (0.45/0.60 m: +17.7, +12.0 and
the treble randomness 0.8 % against ≥ 1.6 %). The model's treble repeats cycle after cycle: while
the jet covered the tone it supplied the randomness (heard as wind); with the tone back it is
too clean. The same on the LFA: equal primaries (its ±3 cm delays scramble the treble's phases)
put its firing series 5 dB over the other orders at 2–4 kHz and read better on every spectral
number, and the user heard it as "fatal, no parece ni el coche real" (as "too clean" on
2026-10-31); reverted. What a real engine has and the model lacks is cycle-to-cycle variation of
the pulses' treble. Also seen on the LFA, not changed: on the FV exhaust its firing order falls
11–17 dB at 6600–7500 rpm (the other primaries as three-quarter-wave side branches near 570 Hz;
the waveguide 1–4 dB), and the ear gate's 150–500 Hz "wind" reads against that line.

**Where the K20A's periodic treble comes from, and what it is measured against (later the same
day).** Attribution (`attribute.sh`): the intake mouth carries it (intake off: periodic 1/2/4 kHz
−15/−23/−18 dB); valve jets, duct flow, mechanical and block move it by ≤ 2 dB. Ruled out:
- Screening the intake mouth by the body (no `.unscreened(mouth)`): texture passes (1.80/2.30),
  but `physgate` load fails at 6300 rpm (+1.1 dB(A), bound +3): the exhaust alone has no load
  contrast (−0.8 dB(A); on overrun its 4–16 kHz are 9–15 dB *over* full load, lines at 12–15 kHz
  56 dB over the floor, no sound knob moves them: the open "Overrun ≈ full power at the tail").
  The LFA fails three physgate checks that way.
- The throttle's own flow noise (`DuctJet` at the bore's exit into the plenum, Davies & Holland
  1999 Fig. 1): +0.0 dB at full load (≈ 40 m/s); +6…+15 dB at 2–8 kHz at 0.4 throttle. Not kept.
Against the stock K20 dyno clips (`same_engine.py`, `yt/`), the render's treble is not too loud:
1.5–4 kHz is 8–19 dB under the firing line against −6…+7 in most clips. Its 1.5–4 kHz line share
is 76–88 % at 5000–7000 rpm against 37–72 %. Rendered as the clips were recorded, in a dyno cell
(`room: 240 m³, RT60 1.2 s`), the share drops to 65 / 80 / 48 / 35 % at 5–9k rpm; low-mid −8.5…−13
and wind −21…−27 dB sit in the clips' range. Most of the texture failure is the comparison's
conditions (the free-field render against recordings carrying a room or the road): the
reverberant tail of a sweep fills the gaps between the lines. What remains is 6000–7000 rpm
(80 % against ≤ 72 %).

**An open runner end reflected every frequency (2026-11-23, night).** The intake FV runners met the
plenum (and the ITB trumpets met the air) through `junction_ghost`, a constant-pressure end: |R| = 1
at every frequency. A real unflanged open end radiates its highs (Levine & Schwinger 1948, end
correction 0.6133 a; Silva et al., JSV 322, 2009, fit |R| = 0.894 at ka 0.5, 0.346 at ka 2), so the
runners rang at their HF standing waves on every cycle: the periodic 1–8 kHz texture that read as
"soplido". `open_end_ghost` adds the radiation impedance as ρc in parallel with the end-correction
inertance (|R| = 1/√(1+4(kl)²): 0.85 / 0.38 at ka 0.5 / 2), tested against Silva's values. The airbox
ducts keep plain ends: their lengths already carry both end corrections (L + 0.85 a + 0.6 a), and
adding the inertance again moved their Helmholtz test 57.75 → 61.59 Hz. Result, K20A 4-2-1: texture
2.20/2.30 (was 3.42; periodic 2–4 kHz 17.7 dB pull → passing), spectral, expect, physgate and
ear_gate pass. Still open: lift +5.1 dB ('soplido al soltar', the exhaust's overrun treble) and the
LFA's low-mid over its approved build (−13.7 dB against −18.4).

**The LFA's "wind" since its surge tank is exposed noise, not noisy gas (2026-11-23, night).** The
ear gate's wind (150–500 Hz between the orders) went from −22.2 dB (main) to −2…−4 on this branch,
the spectral low-mid −21 → −13; the step is `a69baa0` (the trumpets draw from the tank: lfa-ten
−19.1 → lfa-tank −7.5). Measured on held renders: the gas dynamics alone (every synthesized source
off) are periodic to −84 dB at 4500 and 6800 rpm; the floor between the lines is the stochastic
sources (tail jet noise about half, then combustion jitter and the block), and it peaks at
6000–7500 rpm (18 % of 150 Hz–2 kHz off the cycle lines at 6800, 0.04 % at 4500), where the firing
line falls (−15.8 dB re the total at 6800 against −0.7 without the tank). Both sources are on
their references: the jet's level is ARP876 applied pseudo-steadily to the instantaneous exit
velocity, as Li, Dai & Zhu (JSV 167(3), 1993) do and match against a pulsating blow-off; the
jitter is Soltau's COV (test `cycles_vary_as_measured_engines_do`). The bare trumpets' intake tone
had masked them. What is short is the firing tone at 6000–7500 rpm (the real car's dominant line
there: `lfaref/WWa441avBHs.wav`), the open "LFA FV firing notch". Also: the regress lift was a
single event on main's K20A; `regress.py` now needs three lifts each side.

**The LFA's firing tone sinks at 6500–7500 rpm on the FV exhaust: the bank lines resonate too
sharply (2026-11-24; cause found the same day, below).** Two exterior recordings of the car (`lfaref/WWa441avBHs`,
`cmP42s56PKc`) keep the firing line at −2.4…−3.0 dB of their 100 Hz–4 kHz from 5500 to 8000 rpm.
The offline render's tails (d/dt of the exit flow, held WOT, jitter off) read −1.7 at 6000 and
−10.7 at 7000. Probes (`order_probe`, Reference fidelity): the intake tank changes nothing; the
sub muffler (0ff3e4c) moves the anti-resonance onto the firing order. Its own transmission is
0.5 dB at 575 Hz; its graphic EQ's minimum phase lags 16° (3.9 cm) against the 2D model's own
12.9° (3.0 cm), so the realisation is right. What is wrong is the sensitivity: ±0.38 m of bank
line moves the firing order ±10 dB, 10 cm of either pipe 5–9 dB, and no geometry in a 0.3–0.7 ×
0.7–1.0 m grid holds the share above −5 dB at 7000 (best −5.0). The real line is smooth to
±0.3 dB, so the model's linear ducts are short of the damping a full-load exhaust has: candidates
are turbulent absorption at M ≈ 0.18 in the bank lines and the junctions' and expansions'
vortex losses with mean flow; neither is in the duct. Test kept as a patch until then
(`target/scratch-refs/lfa-firing-test.patch`, `the_lfa_firing_tone_holds_its_share_through_six_to_seven_thousand`,
RED: −1.7 / −10.7 dB; a fitted 0.85 m after the sub muffler reads −7.6).
**Correction, same day: neither candidate was missing, and the bank lines were not the cause.**
The linear duct already damps by turbulent friction (`Pipe::set_mean_flow`, α = f·M/(2D)), by the
quasi-steady loss of its area changes with mean flow (`waveguide.rs`, Ronneberger / Davies 1988
§3) and by the catalyst's capillaries, all fed at Reference (`engine.rs` → `ExhaustFv::set_mean_flow`).
The trough is the primaries': while one cylinder fires, its bank's four shut primaries are
side branches of the collector whose 3λ/4 zero (3c/4L ≈ 600 Hz at L = 0.8 m, c ≈ 640 m/s) sits on
the firing order near 7000 rpm. Measured (`order_probe`, held WOT, order 5 dB at 6000…8500):
0.80 m 30 26 20 23 35 39; 0.90 m 21 31 40 36 37 38 — the zero follows 1/L (zero rpm × L ≈ 5800).
A joining-flow loss at the FV collector junction (Bassett, Winterbone & Pearson, Proc. IMechE C
215, 2001, eqs. 3–6 generalised to N branches: R ≈ 0.54ρu_C on a shut primary) did not fill it
(−17.5 at 7500 against −11.3) and was dropped. The firing-harmonic envelope of the road
recordings is flat at −2…−3 dB from 400 to 700 Hz; the dyno clips dip at a different frequency
each (their rooms); none at a fixed 550–600 Hz, which the render had (−12/−13 against −4).
Blair's tuning estimate (0.675 m, ch. 6) leaves the held share at −0.5…−5.0 over 5500–8500 and
the torque within 2 %, yet the driving scene's gates read it worse than 0.8 m (ear_gate wind
+1.4 against −4.0, bank +4.8 against +7.3, peak +20.9 against +13.6; lift −3.1 against −0.8;
low-mid −13.6 against −13.7) and the real-time guard 15.7 against 14.1: the zeros only move
(order 5 at ≈ 2840 and 8500 rpm, order 10 at ≈ 4270), so 0.8 m stays. Open: the zeros' depth
(the 0D junction leaves the shut primaries ringing; the joining-flow loss above was not it),
and the ear's wind is the 150–500 Hz band the tank's lost intake tone exposed (entry above),
a separate gap. **Why it isn't obvious:** the bank-line lengths move the trough's depth (they
load the junction), so fitting them looks promising and is chaotic; the zero's frequency only
moves with the primaries, and moving it trades one rpm's hole for another's. Look for a fixed-frequency trough across rpm (the firing harmonics re the band total, binned by frequency over every rpm) before fitting.

**On a merged exhaust, `Engine::exit_flows` is the muffler's inflow, not the tails' (2026-11-24).**
`ExhaustFv::exit_flows` returns each branch duct's far-end flow; with a `merge` the branches end at the
merge junction, so a probe that sums them and differentiates (`order_probe`) reads what enters the main
muffler. Comparing two mufflers that way showed the LFA's taking 4.9 dB at H1 in the engine; the ear of
held renders (every synthesized source and the intake off) shows 26 dB, and 26–31 at H2–H5, against the
patent's ≈ 5–11 (FACTS). **Why it isn't obvious:** on an unmerged exhaust the same call is the tails'
flow, and the probe's name says "exit". Measure a muffler's in-situ loss at the ear of a render.

**The exhaust walls settled on the ports' 300 K placeholder, and kept it (2026-12-04).** `PipeHeat`
settles its wall at "the first operating point's steady state" on its first step, so a render does
not start with cold pipes. The engine handed `cyl_port_k` from its first step, before any cycle's
outflow mean existed, as `AMBIENT_K`: every wall settled at ≈ 300 K and, with time constants of tens
of seconds, stayed there for the whole render (a V8's primaries at 310 K at full load). Thin-walled
pipes hid it (low NTU: the gas barely felt the wall); a catalyst's monolith, whose gas leaves at the
walls' temperature, turned the tails to 307 K. The engine now hands the ports' temperatures only
after their cycle means have run three cycles, and no wall moves before. **Why it isn't obvious:**
the doc comment says the opposite, the tail temperatures at full load looked plausible (877 K), and
only a wall readout (not a gas one) shows it.

**The flat-plane V8's lift-off burst is in the exhaust's own waves after the fuel cut (2026-12-04).**
Measured on the drive scene with one change at a time (physgate burst; build `3f815e4` +3.8 dB(A)).
These do not move it: the intake mouth off (+3.7), the block and mechanical sources off (+4.0), every
synthesized source off one at a time on the LFA's lifts (±1 dB), the cam phasers held at their
full-load angles (+3.4…+4.5), and the bypass valves shut throughout (+2.2, but the pull is quieter too).
These do move it: path steepening off (+1.8; the 4–12 kHz part of the burst is the steepened
fronts), and the exhaust valve's reverse discharge coefficient at 0.5 of the forward one instead of
the estimated 0.75 (+2.2). In the burst cycle the cylinder (0.33 bar at EVO) draws the port's gas
back, and the cylinder's own suction returns from the collector as a compression. The port then
stands at 1.9 bar through the exhaust stroke (1.0–1.4 at full load) and the cylinder pumps out
against it to 3.1 bar: the primaries' tuning turns over. On the real car (`_csD0EgiWoQ`,
`X0yiRilcKME`), lifts after a steady 1 s hold give −1.2…+1.5 dB by the same window. So the gate's
premise holds. The tip-out ramp in neutral that passed it on `f386c23` (+0.8) is wrong for neutral:
it carries a blip 0.29 s on, to 7600 rpm, and the flat V8's idle is still 74 % high 2.3 s later
(`after_a_blip_the_idle_settles_instead_of_hunting`).

**Where the flat-plane V8's lift-off burst is made (2026-12-06, probe on branch 0 at 384 kHz).**
Through the lift, the port's pressure swing falls (42 → 34 kPa rms) and each primary's far end
holds (≈ 9 kPa). The collector's outlet rises +1.7 dB (11.5 → 14.1 kPa) with +1.2 dB of its first
difference, and the wave it sends into the designed path gains +2.3 dB of first difference. The
path's steepening turns that into the +10 dB at 4–12 kHz. The collectors' mixing of the
transitional cycles lifts the amplitude a little, and the steepened lines amplify it. Two
things that are not it: (1) the walk's per-cycle gas temperature. On the limiter, the whole path's
sound speed jumps 428 ↔ 616 m/s from one cycle to the next, because each walk hands the latest
cycle's port temperature (cold on a cut cycle) to every pipe at once, with no transport. Lagging
the path's sound speed by 0.2 s changes the burst only from +4.8 to +4.5, and 10 ms from +4.8 to
+5.2 (same result on 2026-12-04: +5.8). Still a modelling flaw worth fixing: the gas of one cycle
is a slug that travels the path. (2) The limiter's own events: the first firing after each
limiter cut sends ×2.5 the collector's usual rms (every ~0.11 s), and those are in the pull window
the burst is measured against. Cam phaser rate: Moriya et al. (SAE 960579, Fig. 13) measure VVT-i
at 70–145 °CA/s (1000–2000 rpm, 100 °C oil), but the ECU limits the target's rate to 25–40 °/s
(US 7,467,611); the 300 °/s that took 2.2 dB off has no source.

**A shut bypass valve's clearance passed the highs whole, and made more of them (2026-12-06).**
The flat-plane V8's steady overrun kept its 4–12 kHz only 7–12 dB under the pull with the exhaust
alone (intake, block, mechanical and flow sources off change nothing there), while its mids fell
14–18 dB. The real 458 (`_csD0EgiWoQ`, 0.7–1.5 s after three lifts) drops 4–12 kHz by 21–29 dB.
Ablations with the exhaust alone: valve sealed (no clearance) −40…−44 dB, valve held open −23…−28
dB, shut with its 0.5 mm clearance −7…−12 dB. So the gap passed more treble than the fully open
valve. Cause: the valve was a quasi-steady loss s·u|u| on the wave's velocity, with no gas in the
gap. A faint wave sees a resistance of ρK|u|, close to zero, so the highs crossed the shut valve
whole, and the √Δp law distorted the low-frequency swing at each zero crossing. Fix: the gap's gas
moves as one plug, an inertance ρ·l·(1/x − 1) with l = t + 0.75·2w (Munjal eqs. 2.49, 3.129),
plus plane Poiseuille drag through the gap (`waveguide::Plug`, `plugged_junction`,
`exhaust::valve_plug`). Exhaust alone, overrun treble now −14…−22 dB; whole scene −16…−23 (was
−10…−17). The lift-off burst is unchanged (+4.8): it peaks in the first 0.2 s, before the valve
has moved. The remaining gap to the sealed valve is the clearance itself (0.5 mm, an ESTIMATE).
The LFA's perforated baffle (3 % open) had the same quadratic loss without a plug; its holes now
carry theirs too (`exhaust::baffle_plug`: t + 0.75·d, 6e-3·ρc/σ, Sullivan & Crocker via Munjal eq.
3.129; holes 3.5 mm in a 1/16 in plate, an ESTIMATE). LFA gates: blind2 loses its hnr fail at bin 2
and its echo fail (hnr median 10.6 → 10.4), ear peak 14.6 → 14.3; low-mid wind −24.0 → −23.4 dB
(spectral bound −21.1 passes; regress vs sep1 flags +1.2).

**The real 458 keeps firing about 0.5 s after a lift; the sim cuts the fuel at once (2026-12-06).**
Tracked on `_csD0EgiWoQ` (79.85 s, 103.25 s): from 9000 rpm the engine falls to about 6400 rpm in
0.3 s (free deceleration, about 8000 rpm/s), holds 6300–6500 rpm for 0.4–0.6 s while the sound
holds its plateau, then drops about 10 dB. Holding speed takes positive torque, so the injection
is still on. ECUs delay the overrun fuel cut-off after the throttle closes, against the jolt of a
sudden torque drop: Nissan US 4395984 (0.1–0.5 s or 2–10 revolutions, lower gears), Fuji US
4870933 (0.5–1.0 s, any gear, with a dashpot on the idle air valve), Honda US 6907871 (≈0.5 s,
spark retarded progressively over the delay). Our `fuel_cutoffs` cuts on the pedal at once.
Experiment (patch `target/scratch-refs/rot/burst/dfco-delay-experiment.patch`, env-driven):
- 0.5 s delay alone: flat V8 burst +4.8 → −0.3 in one render, but the idle loop wound the bypass
  shut while the engine still fired at 5000 rpm, and the flat V8 stalled after a blip.
- Holding the idle loop through the delay (the ECU is in overrun, not idle) fixes the stall, but
  the K20A then reaches its idle about 0.5 s later, so `after_a_blip_the_idle_settles_instead_of_hunting`
  sees its 1020 rpm catch (28 %) inside its window, which starts 2 s after the release.
- Gates with delay and hold (suffix `dfcod5`): the flat V8 burst is +3.1, the crossplane goes from
  +0.9 to +2.0 (FAIL), and the LFA ear peak drops from 14.3 to 10.8. With the engine on the limiter,
  the hard cut keeps cycling through the delay, and its first firing after each cut lands in the
  burst window.
- Spark held fully retarded (40°) through the delay, as a torque-structured ECU would with zero
  torque asked: flat V8 +0.4 (pass), crossplane +2.1 (its first 0.1 s, the charges in flight
  burning late and hot). With Honda's progressive ramp: flat V8 +2.6, crossplane +1.3.
Every variant rests on ECU calibrations with no source for these cars (delay, retard profile),
and the idle test's window is the user's to move.
Implemented on 2026-12-06 with the user's choice (0.5 s, spark retarded, the idle test's window from
2.5 s): `EngineDef::overrun_fuel_cut_delay_s` (default `OVERRUN_FUEL_CUT_DELAY_S` = 0.5 s), the wait
counted from the pedal's release (a start's flare, the pedal never pressed, is cut at once: counted
from the cut-off speed instead, the Renesis stalled after its start flare), the spark held at
`MAX_RETARD_DEG` and the idle loop held while it waits. Gates (suffix `dfco2`, against `plug2`):
flat V8 burst +4.8 → +1.4, crossplane +0.9 → +2.5, 13B bridgeport (none) → +3.9; LFA ear peak 14.3
→ 11.0, lift 11.8 → 11.3. The burst now sits in the first 0.1 s after the lift: the charges already
drawn burn 40° late and hot. Against the pull's own loudest 0.1 s window instead of its mean (the
hard limiter modulates the pull ±2 dB): flat V8 +1.0, crossplane +0.7, bridgeport +2.9. The window
is fragile: the same code in two runs gave the flat V8 +0.4 and +1.4.
Then (user's choice, same day) the spark retards progressively over `OVERRUN_RETARD_RAMP_S` = 0.1 s
(Honda US 6907871; ESTIMATE of the ramp), so the charges drawn before the lift burn near their best
spark. Gates (suffix `dfco3`): lift-off burst flat V8 +0.5, crossplane −1.4, 13B bridgeport −0.6,
all passing; LFA ear peak 10.3. Every other red is the branch's earlier one.
