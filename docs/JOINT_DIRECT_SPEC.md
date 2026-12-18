# Direct solve for jointed bodies

**Why:** the OpenArm's blind replay ends 6.1% off at 1 s (limit 2%) because repeated passes don't settle a seven-joint chain.

**What:** `World::set_joint_direct(true)`. **Off by default, and then every result stays bit for bit as it was.** When on, the velocity rows of all joints in
one connected tree are solved together in each velocity pass:
- Locked axes, dampers and motor inertia have no bounds: one sparse Cholesky factor per step (f64, fixed elimination order, the code the bounce solver uses).
- Motors, limits and joint friction have bounds: solved by projected sweeps on what is left once the first group is eliminated, usually one row a joint.
- Contacts still take turns with the joints, pass by pass. A tree that touches nothing gets two passes: the first solves it, the second removes rounding.
- **Not covered:** closed loops of joints keep the old passes, because a loop can repeat a constraint and the factor would be singular. The position solve is unchanged.

## Limits, set 2026-12-14 before the first run

| # | Check | Limit |
|---|---|---|
| J1 | Off | replay hash and every test result as before the change |
| J2 | 20-link chain with a 100:1 load at its end, 200 steps, **one** velocity pass | worst joint-row velocity error at the end of the velocity solve 1e-4 m/s or rad/s; the old passes must fail this |
| J3 | Closed loop of joints | same bits on and off |
| J4 | On, twice | same bits |
| J5 | OpenArm A1 to A4, limits of ROBOT_ARM.md, at (16, 6), on the first cases **and** on new ones from seed 777 | all hold |
| J6 | Rover R1, R2 and the 80 tuning courses, on | their own limits |
| J7 | A two-legged test body (not in this release), on | all 16 checks |
| J8 | Time of the arm under control at (16, 6), on | no more than the old (96, 6) |

A failure is reported as one. No limit moves after the first run.

## Result, 2026-12-14: J1 to J6 pass, J7 fails by a hair, J8 passes after a fix

| # | Measured |
|---|---|
| J1 | holds: two-legged body's replay hash d81198c515477cda as before; world tests 137 pass and the same 3 older failures (`w1_contact_test` T5, T5b, T5c i) with the same output |
| J2 | 3.1e-5 with one pass. The old passes leave 0.68 with one and 0.25 with 96 |
| J3, J4 | hold |
| J5 | holds. Blind replay at 1 s: **1.26%** of the motion (was 6.11%), and 1.37% on the new cases (was 6.18%); MuJoCo Euler 1.27% and 1.28%. Hand 0.28 and 0.32 mm RMS |
| J6 | holds: 80 of 80 tuning courses. R3's held-out courses weren't run again |
| J7 | **FAILS**, 15 of 16: in check 11b one of six mirrored starts differs by just over 0.005 rad (it prints 0.00500; off: 0.00470). At 32 passes it is 0.0019 (off: 0.0024). Limit stops, the loaded hip (joint gap 0.022 mm, was 0.347) and the time-step check all improve |
| J8 | **failed first** (98 ms against 95 on the new cases). Then two changes: a tree that touches nothing gets two passes, and bounded rows resting at a bound cost next to nothing. Six timings each: mean 83 ms against 98, faster in 5 of 6; the first round was slower, 94 against 90 |

**Use it for:** arms and other long chains. **Not for the biped yet:** with contacts every pass is needed, so the biped takes 86 ms a simulated second against 31,
and J7 isn't met at (16, 6).
**Not shown:** Linux against Windows bits with it on, and closed loops, which still use the old passes.
