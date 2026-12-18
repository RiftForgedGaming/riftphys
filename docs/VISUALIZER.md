# RiftPhys Visualizer (tools/riftphys-vis-tool)

A window that shows RiftPhys running. By default it builds a demo scene, steps a RiftPhys
`World` in-process at a fixed rate, and draws every collider.

```
cargo run --release -p riftphys-vis-tool -- [--scene pyramid|drop|chain] [--hz 60|120|240]
cargo run --release -p riftphys-vis-tool -- --listen
```

- **Scenes:**
  - `pyramid`: 36 wooden cubes, with a steel ball rolled into the base;
  - `drop`: 75 spheres, boxes and capsules dropped onto the ground;
  - `chain`: a 10-link hinge chain released horizontal, swinging into a tower.
- **Panel:** scene, rate (60/120/240 Hz), gravity, Run/Pause, Step, Reset, plus body count, sim
  time, tick and average step time.
- **Keys:**
  - hold RMB and move the mouse to look;
  - WASD/QE to move, `[` `]` for speed, R for camera home;
  - Space to pause, `.` to step while paused, Esc to quit.
- **`--listen`** draws entities that another program streams over UDP 127.0.0.1:49111, as an
  array of `NetEnt`. Its kinds are 1 sphere (sx = r), 2 box (half-extents) and 3 capsule
  (sx = r, sy = half-height). Gravity, drop-height and reset commands go to 127.0.0.1:49112.

Dependencies: the tool uses only riftphys-render, -core, -world, -geom and -materials in code.
Its manifest also lists a few physics crates it doesn't use.

## Log

**2026-11-23.** The maintainer asked for the Visualizer to work again.

- **What was broken:**
  - **Every shape was drawn at twice its size.** The renderer's unit meshes span -1..1, but the
    viewer scaled by 2 × the half-extents, assuming a 1 m cube. Bodies looked as if they
    overlapped or floated.
  - **Capsules were drawn wrong.** They used one stretched capsule mesh, which is only correct
    when the half-height equals the radius. Cylinders had no mesh at all.
  - **Nothing in the viewer itself showed the engine.** It only listened on UDP, and the one
    program that fed it can't be part of an open core.
  - **Leftovers:** the window and panel had a non-neutral title.
- **What changed:**
  - **riftphys-render:** a `CylinderY` shape kind with a unit cylinder mesh and its draw group,
    and documentation of the unit-mesh scale rule.
  - **riftphys-vis-tool:**
    - a correct scale for every shape: a capsule is drawn as a cylinder plus two spheres, and a
      plane as a thin slab;
    - collider offsets (`local`) are applied;
    - in-process demo scenes (`src/scene.rs`), using only the public World API;
    - `--listen` keeps the old UDP mode;
    - neutral titles.
  - No physics crate changed, so the A5 goldens aren't affected.
- **The run:**
  - single-core release build in 4m 21s, with no warnings from the changed files;
  - each scene ran for 6 s at 120 Hz, with no errors, and screenshots were taken.
  - **Results:**
    - The pyramid holds. Its step time is 0.56–0.60 ms.
    - The mixed drop settles, and capsules draw correctly. Step time is 0.85–1.34 ms.
    - The chain swings and catches on the tower. Step time is about 0.2 ms.
- **Engine observation, not investigated:** in the pyramid scene, the steel
  ball (r 0.4, launched at 7 m/s along the concrete ground) slowed to about 0.3 m/s within about
  4 s, read off screenshots, and never reached the pyramid. A sliding sphere should settle into
  rolling at 5/7 of its speed (5 m/s) and keep going. No damping or rolling resistance is set
  anywhere, so the sphere-box contact friction is the suspect. It needs a headless probe.
