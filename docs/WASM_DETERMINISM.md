# RiftPhys on wasm32: the same bits as native (P4-W1)

**Question:** does a `wasm32-unknown-unknown` build of RiftPhys, run in Node or a browser, step bit-identically to the native Windows and Linux builds?

**Answer, measured 2026-11-30:** yes, with the P4 libm swap (see [P4_PORTABLE_MATH_SPEC.md](P4_PORTABLE_MATH_SPEC.md)) **and** glam on its SIMD path (`-C target-feature=+simd128`). A scalar wasm build does not match.

## The probe

- **The build:** branch `probe/libm-p4` (the P4 code), plus a gate on `std::time::Instant::now()`, built with rustc stable for `wasm32-unknown-unknown`, release.
- **The module:** `tools/p4w1-wasm`, a small `cdylib` holding detcheck's scene code copied unchanged. The cube log is passed in as bytes, and hashed floats are checked for NaN. It runs all of detcheck's checks, cube tosses included.
- **The runners:** a Node script, and a page that runs the check in a Web Worker.
- **The reference:** the native libm build's detcheck output, `OVERALL ea6ccaaab6ee49bb` (see `results/probe_windows.txt` and `results/probe_linux.txt`). That reference only applies to a P4 build; code that calls the platform maths library matches neither.
- **The pass bar, set before running:** every line identical in Node and in each browser, and no NaN hashed.

## Results

| Host | Module | Lines identical to the native libm reference | OVERALL | NaNs hashed | Time |
|---|---|---|---|---|---|
| Node 24.14 (V8 13.6) | scalar (`p4w1_scalar.wasm`) | **2 of 28** (only the two single-box drone scenes) | cc4a11d5eb5bbeed | 0 | 30.1 s |
| Node 24.14 (V8 13.6) | simd128 (`p4w1.wasm`) | **28 of 28** | **ea6ccaaab6ee49bb** | 0 | 32.8 s |
| Chromium 156 | simd128 | **28 of 28** | ea6ccaaab6ee49bb | 0 | 29.8 s |
| Edge 158 | simd128 | **28 of 28** | ea6ccaaab6ee49bb | 0 | 34.0 s |
| Firefox 161 (SpiderMonkey) | simd128 | **28 of 28** | ea6ccaaab6ee49bb | 0 | 28.1 s |

The 28 lines are the 27 checkpoints plus OVERALL.

**What it shows:**
- **The same bits everywhere.** With the P4 libm swap and glam's SIMD path, the browser gives the same bits as Windows and Linux on both test PCs.
- **Two engines are covered:** V8 and SpiderMonkey.
- **Speed:** about as fast as native on one thread (28.5 s).
- **glam's SIMD path matters, not only libm.** glam's SSE2 and simd128 code orders some sums differently from its scalar code, so the rounding differs. Native x86-64 always uses SSE2, so the native runs never exposed it.
- **The ±0 `min`/`max` risk didn't show.** Rust's `f32::min` and `max` leave the result unspecified for `-0.0` against `+0.0`, and LLVM lowers them differently on x86 and on wasm. The step uses such folds (for example `solver.rs:1106`), but 28 of 28 is bit-identical.

## Why it can hold

- **Basic arithmetic:** wasm scalar `f32` and `f64` operations (add, sub, mul, div, sqrt) are IEEE 754, round-to-nearest, and specified bit-exactly. So are x86-64's SSE2 operations.
- **No hidden fusion:** Rust never fuses a multiply and add on its own. Neither build turns on `fma` or `relaxed-simd`.
- **The P4 libm swap** is the same Rust code on wasm as on Windows and Linux.

## Building for wasm32

- **`std::time::Instant::now()`** in `world/src/world/solver.rs:1108` (`pass_clock`, inside the step) compiles but panics at runtime on wasm32-unknown-unknown. Gate it with `cfg(not(target_arch = "wasm32"))`. It's a timing statistic, not physics, so hashes don't move.
- **Build with `+simd128`** and without `+relaxed-simd`. Record the target features in the module's header, as P4-W1 does.
- **Build with `-p`, never workspace-wide:** `wgpu` and `image` (vox's `gpu-wgpu`, terrain's `image`) are optional and off, and a workspace-wide build can turn `gpu-wgpu` on.
- **Single-threaded** wasm needs no SharedArrayBuffer, so no COOP/COEP headers.

## Limits: not measured, not claimed

- **JavaScriptCore (Safari)**, ARM devices and phones.
- **ARM (NEON) and any scalar-only target:** the same SIMD-against-scalar question applies.
- **NaN bit patterns:** wasm doesn't fix the sign or payload of a NaN an operation produces, and engines may differ. No NaN was hashed in this run.
- **Maths outside the step path** (`riftphys-reality`'s replay and scoring, Tier C in P4): on wasm, std's `f64::sin`, `acos` and the rest use Rust's own libm port, while natively they use the UCRT or glibc. Error figures computed there can differ from the native ones in the last bits, and the double pendulum is chaotic, so last-bit differences in its replay can grow into visible ones.
- **JavaScript maths:** `Math.sin` and the like are implementation-defined and differ between browsers. Anything that must match should be computed in Rust/wasm, not JavaScript.
