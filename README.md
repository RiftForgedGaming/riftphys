# RiftPhys

RiftPhys is a deterministic 3D rigid-body physics engine in Rust, with a C interface. Given the same inputs, it produces the same result bit for bit on Windows and Linux.

- **Deterministic:** every step can be hashed. The same test scenes gave identical hashes on Windows and Linux, on two x86-64 computers.
- **Checked against real recordings:** see the results below.
- **What's in it:** boxes, spheres, capsules, heightfield terrain, joints with limits and motors, an optional direct solver for long joint chains, rigid and springy contact, and saving and restoring state for rollback.

Before you rely on it, read [docs/STATUS.md](docs/STATUS.md), which lists what is known to be wrong or untested.

## Results, with their limits

| Test | Result | What it doesn't show |
|---|---|---|
| **Same bits on Windows and Linux:** 27 checkpoints over piles, joints and 570 cube tosses | All 27 identical | Only these scenes, x86-64 and release builds. The optional joint solver hasn't been compared yet |
| **570 real cube tosses** (ContactNets), against published figures | Level with Drake and Bullet, ahead of MuJoCo | One cube on one surface |
| **Real Cassie robot landing jumps** (DAIR Lab), error on 22 held-out jumps at 240 steps a second | 28.90 against MuJoCo's 48.14 (lower is better) | One robot, and only around the moment of landing |
| **The same, on 6 jumps neither engine had been fitted to** | 43.66 against 84.73 | Six is a small sample: the gap is 41, with a 95% interval of 17 to 68 |
| **Seven-joint robot arm, against MuJoCo** | With the optional joint solver, as close to the reference as MuJoCo's default method. **The default solver fails one of the limits** | Simulator against simulator, not a real arm |
| **A rover that drives itself** over hills, on simulated sensors | Reached the goal on 94 of 100 unseen courses. **Its position estimate missed its limit** in 1 drive of 20 | Simulation only. The driver is written by hand, not learned |

Details: [PARITY_REPORT](docs/PARITY_REPORT.md), [PHYSICS_FIDELITY](docs/PHYSICS_FIDELITY.md), [ROBOT_ARM](docs/ROBOT_ARM.md), [ROVER](docs/ROVER.md).

## Try it

You need a [Rust toolchain](https://rustup.rs).

```
cargo run --release -p riftphys-world --example falling_box
cargo test --release --workspace
```

The full test run takes a while, because the rover drives dozens of practice courses. `cargo test --release -p riftphys-world` is the quick one.

## Check determinism

Run this on two machines and compare the `OVERALL` lines:

```
cargo run --release -p riftphys-reality --bin riftphys-detcheck
```

Compare with [docs/expected_hashes.txt](docs/expected_hashes.txt), which lists the `OVERALL` line for this command and for the full run. The full run adds the cube tosses: get the ContactNets data (BSD-3, from github.com/DAIRLab/contact-nets), convert it with `tools/contactnets_to_reality.py`, and pass `--cubes cube_tosses.jsonl`.

## Use it from C or C++

`crates/riftphys-ffi` builds a static library. Its header is `crates/riftphys-ffi/src/riftphys_c.h`.

- Set every struct to zero before filling it in. Leftover memory breaks determinism.
- Apply inputs at the same step number on every machine.

## Where things are

| Crate | What it does |
|---|---|
| `riftphys-world` | The simulation: stepping, the solver, queries and hashing. Start here. |
| `riftphys-core`, `-geom`, `-materials` | Maths types, shapes and mass, friction and bounce tables |
| `riftphys-collision`, `-dynamics`, `-articulation` | Collision detection, body state, joints |
| `riftphys-terrain`, `-vox`, `-gravity`, `-vehicles`, `-controllers`, `-query` | Terrain, voxels, gravity fields, vehicles, controllers, spatial queries |
| `riftphys-ffi` | The C interface |
| `riftphys-reality` | Accuracy benchmarks, real-data replay and the determinism check |
| `riftphys-robotics` | The self-driving rover |
| `riftphys-viz` | Debug drawing data |

Some code comments and documents cite design notes and commits that aren't part of this release.

## How this was built

Written with Claude assistance.

## Licence

Apache-2.0. See [LICENSE](LICENSE), [NOTICE](NOTICE) and [THIRD_PARTY.md](THIRD_PARTY.md).

RiftForged, RIFT FORGED, RiftPhys, RiftEngine, RiftNet and NQWIC are trademarks of RiftForged Development Corp. The licence covers the code, not the names. Forks must use a different name.
