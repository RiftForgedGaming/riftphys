# RiftPhys real-world parity report

This report collects what RiftPhys has been measured against: textbook closed-form cases, and
three sets of real recordings (tossed cubes, a double pendulum, and a bipedal robot's jumps),
each compared with other engines on the same data. Every figure here is copied from the
project's internal parity and fidelity records. Each section names the commit or date a result
comes from where the record does.

Notation used throughout:
- **Held out** means scored on data the fit never saw.
- **(8, 6)** is the solver iteration count used for the parity runs. The first number is
  velocity iterations.
- **SE** is a standard error of the mean. Intervals in square brackets are 95% bootstrap
  intervals.

## 1. What parity means here

RiftPhys is at parity for a workload when every criterion below that the workload needs holds.
Workloads are judged separately: a six-hinge arm with reflected motor inertia (240 Hz), a biped
test body (240 Hz), and a drone (60 Hz).

**The comparison rule.** Where another engine is the reference, RiftPhys passes when its
held-out error is no worse than the best reference engine's, or worse by less than 2 standard
errors. Plain "lower is better" would let noise decide: on these datasets the spread across
trials is as large as the mean (cube-toss rotation error is 16.5 ± 20°). Each comparison below
states its exact form of the rule (paired or unpaired, how the SE is estimated). That form was
fixed before the run.

| | criterion | arm | biped | drone |
|---|---|---|---|---|
| P1 | Closed-form benchmarks within tolerance at the workload's physics rate | 240 Hz | 240 Hz | 60 Hz, the cases it uses |
| P2 | Real contact: cube tosses (ContactNets), compared with Drake, Bullet and MuJoCo under the comparison rule | | yes | |
| P3 | Real joints: a real double pendulum, compared with MuJoCo run on the same data | yes | yes | |
| P4 | Real articulated impacts: Cassie jumping, compared with MuJoCo rerun on the same public windows | | yes | |
| P5 | Joint correctness: hinge limits in radians, compliant joint rows reset each step, and a lever-arm fix if P3 or P4 shows it is needed | (lever arm only if shown) | yes | |

In plain terms:
- **P1:** the engine gets simple physics right.
- **P2:** objects hitting a table behave like real ones.
- **P3:** a real jointed mechanism swings like the real one.
- **P4:** a real robot's landing is reproduced as well as a leading engine reproduces it.
- **P5:** joint limits and springs mean what they say.

**Status (2026-11-10).**
- Arm: P1 and P3 met.
- Drone: P1 met, restitution included.
- Biped: P1, P2, P3, P4 and P5 met.

Wherever the bar is another engine run on real recordings, the result is described as
"real-world data, with MuJoCo setting the bar", not as unqualified real-world parity.

## 2. Closed-form benchmarks (P1)

**What.** Each case compares one measured quantity with its textbook value under a stated
tolerance, at 60 Hz and 240 Hz. Binary: `riftphys-fidelity` (crate `riftphys-reality`).

| Case | 60 Hz | 240 Hz | Tolerance |
|---|---|---|---|
| Free fall, 1 s drop | 0.00% | 0.01% | 1% |
| Simple pendulum period (distance joint) / amplitude after 30 s | 0.02% / 1.012 | 0.04% / 1.0003 | 1% / ±0.02 |
| Hinged rod period (real inertia) / amplitude after 30 s | 0.02% / 1.002 | 0.04% / 1.003 | 1% / ±0.02 |
| Large swing (rod released at 90°), energy after 10 s | 0.975 (range 0.973–1.029) | 0.993 | ±0.02 |
| Sliding to rest from 3 m/s (kinetic friction) | 2.5% | 0.6% | 5% |
| Static friction holds on a slope below atan(μ_s) | 0 mm | 0 mm | 5 mm |
| Incline slide, g(sin − μ_k cos) | 2.9% | 4.8% | 5% |
| Restitution, e = 0.8 rebound apex | −0.15% | −0.01% | 5% |
| Restitution, e = 0 (no bounce) | 0 mm | 0 mm | 5 mm |
| Rolling ball, a = 5/7 g sin, and no slip | 1.7%, exact | 0.4%, exact | 5% |
| Torque-free box: angular momentum, energy, intermediate-axis flip | 0.00%, 0.02%, flips | 0.01%, 0.03%, flips | 1% |
| Head-on collision: momentum, both velocities | exact | exact | 0.01 / 0.05 |
| Resting box drift over 10 s | 0 | 0 | 2 mm |

**Results.**
- **240 Hz:** 20/20 within tolerance, recorded on f2b2004. The 240 Hz suite has held 20/20 since
  SHAKE joint projection (c0ef751).
- **60 Hz:** 19/20. The one miss is the large swing, 0.975 against ±0.02 (0.9748 in the final
  regression). It is bounded within 0.973–1.029 with no trend.
- **Where the rows come from:** the pendulum amplitudes are the values after the compliant-joint
  fix (2026-11-06). The restitution row is from the final regression of 2026-11-08, after
  restitution moved to the time of impact (eee2e57). Before that change, the e = 0.8 rebound was
  +13.0% at 60 Hz and +3.5% at 240 Hz. The other rows are the fidelity table as recorded.

**The drone's cases at 60 Hz** (on f2b2004):
- free fall 0.00%;
- torque-free rotation: L 0.00%, energy 0.03%, flips;
- collision exact;
- resting 0 mm;
- restitution 0.15% from 1 m at e 0.8.

A drone-like aluminium box (pair e 0.40 on concrete) dropped flat from 2 m rebounds to e²h
within 0.13% with no spin. Dropped tilted 20°, landing on an edge, it gains no energy.

**Limits.**
- At 60 Hz, contacts on jointed bodies still bounce by the older method, including a free ball
  striking a jointed link. Only bodies in no joint get the time-of-impact bounce.
- Static friction is a velocity-level approximation. With no position-level friction, creep is
  possible under persistent tangential load on articulated bodies.

## 3. Real cube tosses against Drake, Bullet and MuJoCo (P2)

**Data.**
- The ContactNets cube-toss dataset (DAIRLab/contact-nets, BSD-3-Clause; Pfrommer, Halm & Posa,
  CoRL 2020).
- 570 tosses of a 10.48 cm, 0.37 kg acrylic cube onto a table, tracked by AprilTags at 148 Hz,
  with measured start velocities.

**Reference.**
- Acosta, Yang & Posa, "Validating Robotics Simulators on Real-World Impacts" (IEEE RA-L 2022,
  arXiv 2110.00541).
- They fitted Drake, MuJoCo and Bullet contact parameters to these tosses and scored them with
  their Eq. 3: e_q = (1/T) Σ_t ((2/l) |Δp|² + angle²).
- Every toss started from its measured first state, simulated at 1480 Hz.

**Method.**
- `tools/contactnets_to_reality.py` converts the dataset. It reads PyTorch's legacy `.pt` files
  with a restricted unpickler, so no torch is needed and a file can't run code.
- `riftphys-cube-toss` replays and scores RiftPhys, and fits contact parameters with CMA-ES.
- `tools/parity/mujoco_cube_toss.py` replays the same tosses in MuJoCo 3.17.0 with the same
  metric.
- **Fit split:** the published engines were fitted on all tosses. RiftPhys is fitted on the 285
  even-numbered tosses and scored on the 285 odd ones (held out), which is the stricter test.

**Results** (mean ± standard deviation over tosses). The headline RiftPhys rows use the implicit
compliant contact (Hunt–Crossley, as Drake's point contact uses), restated 2026-11-10 (9f60083):

| engine (contact parameters) | position, % cube width | rotation, degrees | e_q |
|---|---|---|---|
| Drake (published, fitted) | 13.5 ± 8.2 | 16.5 ± 20.0 | 0.27 ± 0.57 |
| Bullet (published, fitted) | 14.9 ± 8.9 | 16.5 ± 20.2 | 0.27 ± 0.57 |
| MuJoCo (published, fitted) | 25.1 ± 10.8 | 21.7 ± 21.4 | 0.38 ± 0.63 |
| MuJoCo 3.17.0, published fit, this harness, all | 26.9 ± 15.8 | 22.5 ± 19.9 | 0.42 ± 0.59 |
| **RiftPhys, compliant contact (implicit), fitted on even tosses, held out** | **14.0 ± 9.8** | **16.9 ± 18.6** | **0.28 ± 0.53** |
| RiftPhys, compliant contact (implicit), same fit, all tosses | 13.9 ± 9.1 | 16.5 ± 18.7 | 0.28 ± 0.53 |
| RiftPhys, rigid contact, fitted on even tosses, held out | 17.7 ± 11.7 | 17.1 ± 19.3 | 0.30 ± 0.57 |
| RiftPhys, rigid contact, same fit, all tosses | 17.4 ± 10.5 | 16.8 ± 19.5 | 0.29 ± 0.57 |
| RiftPhys, rigid, the cube's measured values (e 0.125, μ 0.18), all | 25.7 ± 13.6 | 23.0 ± 23.7 | 0.48 ± 0.72 |

- **The harness is checked.** MuJoCo run here with the paper's own fitted parameters reproduces
  its published row to within about 10%. The rest of the difference is plausibly 570 tosses
  against the paper's 550, plus this harness's table height.
- **Verdict: level with Drake and Bullet, ahead of MuJoCo.**
  - 2 SE on the 285 held-out tosses is 1.16% (position), 2.2° (rotation) and 0.063 (e_q).
  - Within that, each RiftPhys metric is no worse than the best reference.
  - The published engines' figures are in-sample. RiftPhys's are held out.
- **The fitted compliant parameters:** k 20068 N/m per contact point, d 2.976 s/m, μ_s 0.693,
  μ_k 0.185. The objective is flat in k, so more than one seed should be checked.
- **The rigid fit drives restitution to 0.000.** This matches the paper's finding that these
  engines capture inelastic impacts and miss elastic ones.
- **The earlier, explicit form** of compliant contact scored 13.2% / 17.1° / 0.29 held out. It
  was dropped for the implicit form under a rule set before the refit, because it diverged at
  240 Hz on light jointed links.

**Where the error comes from** (diagnosis with fitted parameters):
- **Flight is accurate.** The error is 2.7 mm just before first contact, and the contact arrives
  within a quarter frame of the real one.
- **The error builds after landing.**
- **Rotation error** jumps from 1.8° to 13° at the first edge or corner impact.
- **Final face:** 84% of simulated cubes end on the same face as the real one. The other 16%
  (92 tosses) land on a different face, at about 93° each. Which face comes up is decided at the
  first impact and is highly sensitive to the start state.

**Limits.**
- The paper's per-toss errors aren't published, so the comparison is unpaired.
- Rotation differences of under a degree are within noise.

## 4. A real double pendulum against MuJoCo (P3)

**Data.**
- Myers, Tempelman, Petrushenko & Khasawneh, "Low-cost double pendulum for high-quality data
  collection with open-source video tracking and analysis", HardwareX 8 (2020) e00138.
- Mendeley Data, DOI 10.17632/7yd2ntbh3w.1. Mendeley lists the dataset as CC BY 4.0; the paper
  gives the files as GNU GPL v3. Nothing from the archives is copied into the repository.
- Three free-drop trials from about [180°, 0, 180°, 0].
- **Angles come from the video tracking** (both links, 500 Hz). The encoder measures only
  the upper link and serves as a cross-check: the two disagree by 1.3–1.7° RMS, which is the
  measurement floor.

**Model.**
- Each link sums the parts in the paper's Table 6 (masses, inertias, pivot distances). The rig
  has two upper plates.
- The model's small-swing modes are 1.108 and 2.271 Hz, against 1.098 and 2.175 Hz measured.
- Each joint has viscous damping and Coulomb friction, both fitted.
- RiftPhys and MuJoCo read the same rig numbers from the converted log.

**Method** (set before the final runs).
- **Windows:** one per second from release, while the lower link still moves (smoothed rate at
  least 1 rad/s). 197 windows; 131 held out.
- **Fit:** on trial 2. Trials 1 and 3 are held out.
- **Engines:** RiftPhys at (8, 6), MuJoCo 3.17 RK4 and MuJoCo 3.17 Euler, all at 240 Hz.
- **Optimiser:** CMA-ES, seeds 1–5 at 200 evaluations. Each engine's headline is its seed with the
  lowest training objective.
- **Metric:** RMS angle error of both links at 0.1, 0.25, 0.5 and 1 s.
- **Reference:** MuJoCo RK4, the stricter integrator. Euler is reported beside it.
- **Comparison:** per horizon, the mean paired difference RiftPhys − MuJoCo over the same
  held-out windows, with a 95% block-bootstrap interval. Blocks are 10 consecutive windows within
  a trial; 10,000 resamples. RiftPhys is "no worse" at a horizon when the interval's lower end is
  at or below 0.
- **Half-step start.** RiftPhys's step is leapfrog-like: velocity sits half a step before
  position. A measured velocity handed in at the position's time starts it half a step late.
  - With the half-step start, RiftPhys and MuJoCo Euler (both semi-implicit) start from the
    measured rate less half of the first step's change. MuJoCo RK4 takes the measured state as
    it is.
  - This changes only the initial condition. It has no free parameter and needs no engine change.
  - **Replays from measured velocities use a half-step start.**

**Result with the half-step start** (2026-11-09, committed as f2b2004). Held-out mean error in
degrees:

| | 0.1 s | 0.25 s | 0.5 s | 1 s |
|---|---|---|---|---|
| RiftPhys, half-step start | 1.23 | 4.49 | 10.64 | 26.61 |
| MuJoCo RK4 (reference, measured state) | 1.31 | 4.64 | 10.24 | 24.33 |
| MuJoCo Euler, half-step start | 1.46 | 5.62 | 13.84 | 31.80 |
| **RiftPhys − RK4** | −0.08 [−0.17, −0.00] | −0.15 [−0.38, +0.09] | +0.40 [−0.89, +2.45] | +2.28 [−1.85, +6.15] |
| RiftPhys − RK4, trial 1 / 3 | +0.00 / −0.17 | +0.02 / −0.33 | +1.29 / −0.53 | −0.29 / +4.96 |
| RiftPhys − Euler | −0.23 [−0.43, −0.07] | −1.13 [−2.13, −0.31] | −3.20 [−6.72, −0.06] | −5.20 [−13.72, +1.67] |

**Verdict: no worse than MuJoCo RK4 at every horizon.**
- RiftPhys beats RK4 at 0.1 s and ties at the other horizons.
- It is better than Euler at 0.1, 0.25 and 0.5 s. At 1 s the two aren't separated.
- The verdict holds with a 0.1–0.5 s objective and with 400 evaluations.
- **The fit has two basins.** Seeds 1–2 land on shoulder Coulomb friction; seeds 3–5 on viscous
  damping (the table). Both basins are no worse than RK4 at every horizon.

**Without the half-step start** (the method as first written, also 2026-11-09):
- RiftPhys 1.69 / 5.31 / 10.80 / 25.72 against RK4's 1.31 / 4.64 / 10.24 / 24.33.
- RiftPhys − RK4 is +0.38 [+0.28, +0.48] at 0.1 s and +0.67 [+0.26, +1.17] at 0.25 s (worse).
- It is +0.56 [−0.51, +1.69] at 0.5 s and +1.39 [−1.61, +4.54] at 1 s (no worse).
- That gap is first order in the step: at fixed damping it was +0.17 and +0.34 at 480 Hz, and
  +0.09 and +0.19 at 960 Hz.

**Energy decay** (60 s free runs from each trial's first window).
- **With each engine's own fit (first method):** measured t50 is 12.9–13.8 s, RiftPhys
  20.9–21.8 s, RK4 18.8–19.2 s.
- **With shared damping (RK4's parameters):** RiftPhys t50 is 18.1–19.8 s and t10 43.1–48.8 s;
  RK4 t50 is 18.8–19.2 s and t10 45.6–47.5 s. No numerical dissipation shows.
- **Against the measurement:** both engines lose energy too slowly (measured t10 is
  39.3–41.1 s).

**Limits.**
- This is trajectory error up to 1 s from a measured state, on two held-out runs of one rig.
- 1 s windows don't identify damping, so the fitted values shouldn't be reused. RiftPhys's
  half-step fit decays with t50 6.6–7.0 s.
- Neither engine matches the measured energy decay. Matching it would need an energy term in the
  fit.
- About a 3% gap remains between the model's upper mode and the measured one. Both engines share
  it, and it probably sets part of the absolute error beyond 0.25 s.

## 5. Cassie jumping impacts against MuJoCo (P4)

**Data.**
- The DAIR Lab cassie_impact_dataset (github.com/DAIRLab/cassie_impact_dataset, BSD-3), recorded
  on Agility Robotics' Cassie biped in 2021.
- Jumps recorded at 2000 Hz around the first impact, with:
  - floating-base state from a contact-aided invariant EKF;
  - joint positions and velocities;
  - measured joint-side torques.
- **Reference paper:** Acosta, Yang & Posa, RA-L 2022 (arXiv 2110.00541). Its 22 jumps are public
  trajectories 00–03, 06–09 and 10–23.

**Why a rerun is the bar.**
- The paper's Table VI reports Drake 38.0 and MuJoCo 30.0. Those are on the paper's own windows,
  which start about 40 ms before impact and aren't public. The public trajectories start about
  5 ms before impact.
- The paper's split is also unknown, so 38.0 and 30.0 are context only.
- The bar is MuJoCo 3.17.0 rerun on the public windows. It runs Agility's MJCF
  (`cassie-mujoco-sim/model/cassie.xml` at osudrl 188d3d7), the model the paper used. It is fitted
  on the same folds with the same optimiser as RiftPhys.
- So the verdict covers engine plus model.

**Models.**
- **RiftPhys:** `cassie_v2.urdf` (dairlib, BSD-3) with dairlib's constants.
  - knee and ankle leaf springs (1500 and 1250 N m/rad);
  - reflected motor inertia on each actuated joint axis;
  - the achilles rods as anchored, damped distance joints;
  - four 1 mm contact spheres (two per foot) with implicit Hunt–Crossley contact.
- **MuJoCo:** Agility's MJCF, with rods as bodies, a capsule per foot, and PGS at 50 iterations.

**Method.**
- **Loss:** the paper's loss, a per-jump weighted mean over a 50 ms window. Joint-side torques
  are replayed open loop with a first-order hold. Replays use the half-step start.
- **Folds:** 5 folds over the 22 jumps, fixed before any run (seed 1) and stratified by recording
  day.
- **Fit:** CMA-ES over contact stiffness, dissipation and μ, 200 evaluations, seed 1, for both
  engines. Each jump's loss comes from the fold fit that left it out.
- **Pass:** at 240 Hz and (8, 6), the biped workload's rate and iterations. RiftPhys is paired
  per jump against MuJoCo's stricter integrator. It is no worse when the mean difference is at
  most 2 SE, from a bootstrap over the 22 jumps (10,000 resamples, seed 1). 2 kHz is reported
  beside it.
- **Sensitivity line:** ankle-spring rates at 0 in the start state.
- **MuJoCo at 240 Hz:** RK4 diverges at 240 Hz on Agility's model, so Euler is the 240 Hz
  reference. RK4 pairs at 2 kHz.

**History.**
- At 7c1037c, P4 failed at 240 Hz: RiftPhys 65.53 against MuJoCo Euler's 48.14, +17.40 (SE 3.74;
  [+9.92, +24.45]). It passed at 2 kHz.
- Three engine changes followed:
  - d21ba36: the geared rotor in the position pass;
  - 3f23a8e: the armature block solve;
  - 61a5db0: closed loops join the block.
- Unfitted at (8, 6) against the data, the 240 Hz loss went 65.0 → 102.2 → 123.1 → 53.66. The
  converged figure is 49.3; MuJoCo Euler unfitted is 48.4.

**Result** (rerun on 61a5db0, 2026-11-10, criteria unchanged):

| | RiftPhys, held out | MuJoCo, held out | difference (SE; 95%) | verdict |
|---|---|---|---|---|
| **240 Hz, (8, 6): the pass** | **28.90** | 48.14 (Euler; RK4 diverges at 240 Hz) | **−19.24 (3.95; [−27.48, −12.06])** | no worse, and better: **P4 met** |
| 240 Hz, sensitivity line | 28.89 | 48.14 | −19.25 (3.95) | better |
| 2 kHz, (8, 6) | 27.49 | 31.86 (RK4; Euler 31.90) | −4.37 (0.78; [−5.88, −2.85]) | better |
| 2 kHz, sensitivity line | 27.48 | 31.86 | −4.38 (0.77) | better |

- RiftPhys is lower on 20 of the 22 jumps at both rates.
- **The pass doesn't depend on an unconverged solver.** With the 240 Hz parameters fixed, the
  held-out mean is 28.90 / 29.39 / 29.53 / 29.54 at (8, 6) / (20, 20) / (80, 80) / (320, 320).
- **Fitted parameters are rate-specific, for both engines.**
  - At 240 Hz, every fold's dissipation landed at 0, with k 140–328 kN/m and μ 0.32–0.42. The
    implicit contact step supplies the damping.
  - At 2 kHz the fit gives k 26–33 kN/m, d 1.10–1.33 s/m and μ 0.37–0.45.
  - MuJoCo's own 240 Hz Euler fit spread over 468–18,342 in stiffness.
- **Cross-rate check.**
  - RiftPhys at 240 Hz with the 2 kHz parameters scores 45.52 against MuJoCo Euler's 48.14,
    −2.62 (SE 1.45; [−5.38, +0.34]): no worse, so the 240 Hz pass doesn't rest on the
    rate-specific fit.
  - The 240 Hz parameters don't carry to 2 kHz: 40.59 against 31.86 there, +8.73 (SE 1.96).
- **P5 checked on the same 22 runs** (240 Hz, (8, 6), every step):
  - no hinge past its URDF limit (largest excess 0.0000 rad);
  - largest joint anchor gap 0.80 mm;
  - the achilles rods' row residual at most 0.0013 mm.
  - Neither condition for the lever-arm fix is shown, so P5 is met without it.

**Confirming run on unused jumps** (2026-11-16; engine at eee2217, criteria registered before
the run).
- **Jumps:** the 6 public trajectories that no fit, fold or diagnosis had used:
  - 04 and 05 (2021-01-27, left out by the paper);
  - 25–28 (2021-02-26, a third recording day).
  - Trajectory 24 has no impact in its window.
- **Parameters:** each engine's 22-jump in-sample fit, frozen with no refit.
  - RiftPhys: k 356887 N/m, d 0, μ 0.374.
  - MuJoCo Euler: k 1253.5, d 240.6, μ 0.471.
- **Setup:** 240 Hz, (8, 6), paired bootstrap over the 6 jumps.

| line | RiftPhys mean | MuJoCo Euler mean | difference (SE; 95%) | verdict |
|---|---|---|---|---|
| main | 43.66 | 84.73 | **−41.07 (13.51; [−68.09, −16.55])** | no worse, and better |
| sensitivity | 43.67 | 84.73 | −41.06 (13.50) | no worse, and better |

Per jump (RiftPhys / MuJoCo):

| jump | RiftPhys | MuJoCo |
|---|---|---|
| 04 | 61.45 | 95.72 |
| 05 | 42.99 | 62.47 |
| 25 | 30.52 | 49.84 |
| 26 | 68.23 | 139.75 |
| 27 | 31.70 | 130.17 |
| 28 | 27.05 | 30.44 |

- RiftPhys is lower on all 6.
- **By day:** Jan 27 −26.87; Feb 26 −48.17. The Feb 26 jumps are a cross-day check, since
  neither engine's fit saw that day.

**Limits.**
- The bar is MuJoCo with Agility's model, not the measurement alone. The two engines' models
  differ in mass (33.005 kg against 33.312 kg), pelvis inertia, rod and foot-linkage modelling,
  joint damping and foot geometry.
- The confirming run has n = 6, so its SE is wide. "Better" holds there even at 2 SE.
- The new jumps are harder for both engines: RiftPhys 43.7 against its 22-jump 28.90, MuJoCo 84.7
  against its 48.14.
- **Contact parameters must be fitted at the rate the workload runs.**
- **Cost:** the armature block makes the Cassie replay 2.84× as costly at 240 Hz as before these
  changes (166.5 ms per simulated second). Only joints with per-axis armature pay it.

## 6. Not yet compared

- **Real quadrotor flights** (the Blackbird dataset).
  - The pipeline exists: a converter, a rotor-driven vehicle model and a fitter. On a synthetic
    flight it recovers the thrust coefficient (0.0100 against a truth of 0.01).
  - The dataset's host was unreachable when tried (2026-10-11), and the scene geometry is still a
    placeholder. The drone's parity rests on P1 only.
- **Own motion-capture recordings** (drops, tosses, sliding blocks, pendulums, a small
  quadrotor): not yet captured.
- **A real arm with per-axis armature.** The arm's optional per-axis armature mode (at (96, 6))
  hasn't been compared with a real arm. P3 covers only the default arm at (8, 6).
- **Paired comparisons with the published cube-toss and Cassie results.** They would need the
  papers' per-toss errors and raw jump windows, which only the authors hold.

## 7. Known limits overall

- **Scope of the evidence.**
  - Each real-world result covers one dataset.
  - Two of the three (double pendulum, Cassie) measure short horizons from measured states:
    1 s windows and 50 ms impact windows.
  - Where the bar is another engine, the claim is "no worse than that engine on that data", not
    agreement with the measurement to within its noise.
- **Rate.**
  - At 60 Hz the large-swing energy case misses its ±0.02 tolerance (0.975).
  - At 240 Hz the Cassie replay needed its contact parameters fitted at 240 Hz.
  - RiftPhys's error falls with step size more slowly than MuJoCo's: unfitted Cassie reads 65.0 /
    50.1 / 35.6 / 29.2 at 240 / 480 / 960 / 2000 Hz before the armature changes.
- **Damping and friction.**
  - Joint damping isn't identified by the double-pendulum windows, and neither engine matches its
    measured energy decay.
  - Static friction is velocity-level only.
- **Bounces on jointed bodies** keep the older 60 Hz restitution path.
- **Open engine issues recorded alongside these results:**
  - a sphere or capsule driven behind a terrain triangle's plane;
  - a hard impact on a tall pile moves the pile 0.34 mm at 60 Hz (gate 1 mm; the aim is 0.1 mm);
  - a chain of thin links with no armature can diverge.
- **Commits.** Results are tied to the commits named in each section. The records name no rerun
  of these comparisons after the later portable-maths change (merged 2026-12-03), which changed
  some golden step hashes.
