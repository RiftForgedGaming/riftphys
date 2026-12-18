# A robot arm in RiftPhys and in MuJoCo

**This compares two simulators. It can't show that either one matches a real arm.** Two public recordings of the real arm were checked for use as a real-world
test. Neither was good enough to judge a simulator by, so no real-arm result is claimed.

**The arm:** Enactic's OpenArm V1, left side, seven joints, gripper welded half open. Link masses come from its published `v1.urdf`; motor inertia, damping, friction
and torque limits come from its MuJoCo files. Both are Apache-2.0 and are not bundled. Both engines read the same exported arm. There is no contact, and no joint
reaches a stop.

**Runs:** RiftPhys takes 240 steps a second. The reference is MuJoCo with RK4 at 1,920 steps a second. Both get the same motor torque. Limits were fixed on
2026-12-14, before the first run.

| # | Test | Limit | Default solver, (96, 6) | Direct joint solve, (16, 6) |
|---|---|---|---|---|
| A1 | 100 random poses and torques: joint accelerations against the exact equations | 2% | 1.26% | 1.21% |
| A2 | 200 one-second moves, torque replayed with no feedback: error at 0.5 s and 1.0 s, as a share of the motion | 2% | 2.07% and 6.11%: **fails** | 0.44% and 1.26% |
| A3 | 20 ten-second sequences under a motor controller: hand error | 1 mm RMS | 0.29 mm | 0.28 mm |
| A4 | A2 on an arm with 5% heavier links | must fail A2 | 46%: it does | it does |

- MuJoCo's own default method (Euler) at 240 steps a second scores 0.35% and 1.27% in A2, so with the direct solve RiftPhys is **level with it, not better**.
- The direct solve was written because A2 failed. It was then also run on new moves (seed 777): 0.50% and 1.37%, against 1.28% at 1.0 s for MuJoCo's Euler.
- The direct solve is off by default: `World::set_joint_direct(true)`. See [JOINT_DIRECT_SPEC.md](JOINT_DIRECT_SPEC.md).

## Run it

You need Python with `numpy` and `mujoco`, and the arm's model files from Enactic's public OpenArm repositories, placed as `model/v1.urdf` and `model/v1/` in a
folder that `OPENARM_DATA` names. Then follow the steps at the top of `tools/parity/openarm_mujoco.py`, adding `--iters 16,6 --direct` for the last column.
