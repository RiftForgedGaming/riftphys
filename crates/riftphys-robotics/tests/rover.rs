// SPDX-License-Identifier: Apache-2.0
//! The rover's checks R1 to R3 (docs/ROVER.md).

use riftphys_robotics::rng::Rng;
use riftphys_robotics::rover::*;
use riftphys_world::world::World;

fn go(w: &mut World, r: &mut Rover, m: &mut Motors, want: [f32; 2]) {
    for _ in 0..SUBSTEPS {
        let rate = std::array::from_fn(|k| r.wheel_rate(w, k));
        let t = m.torque(want, rate);
        r.step(w, t);
    }
}

#[test]
fn r1_body() {
    let mut w = World::with_capacity(8, 8);
    add_ground(&mut w);
    let mut r = Rover::build(&mut w, 1);
    let mut m = Motors::default();
    let (p0, _) = r.truth(&w);
    for _ in 0..5 * CONTROL_HZ { go(&mut w, &mut r, &mut m, [0.0; 2]); }
    let (p1, _) = r.truth(&w);
    for n in 0..6 * CONTROL_HZ { go(&mut w, &mut r, &mut m, mix((n as f32 / CONTROL_HZ as f32).min(1.0), 0.0)); }
    let (v, rate) = (w.get_body_vel(r.chassis).lin.x, r.wheel_rate(&w, 0) * RADIUS);
    let (p2, h) = r.truth(&w);
    println!("R1 parked: moved {:.5} m; driving: {v:.4} m/s, wheels {rate:.4} m/s, off line {:.4} m, heading {h:.5} rad", (p1 - p0).length(), p2.z);
    assert!((p1 - p0).length() < 0.001);
    assert!((v - rate).abs() <= 0.02 * rate && (v - 1.0).abs() < 0.02 && p2.z.abs() < 0.05);
    let (a, b) = (run_course(3, false, |_, _, _| {}), run_course(3, false, |_, _, _| {}));
    assert_eq!(a.hash, b.hash, "the same course must replay exactly");
}

/// Drives used up while the estimate was being fixed (worst 3.24%, seed 403; 3.13 degrees, seed 515): for practice only.
#[test]
fn r2_practice() { drives(100..120); drives(300..320); drives(400..420); drives(500..520); }

#[test]
fn r2_knows_where_it_is() { drives(600..620); }

fn drives(seeds: std::ops::Range<u64>) {
    let mut worst = (0.0f32, 0.0f32);
    for seed in seeds {
        let mut w = World::with_capacity(8, 8);
        add_ground(&mut w);
        let mut r = Rover::build(&mut w, seed);
        let (mut m, mut e, mut rng) = (Motors::default(), Estimate::default(), Rng::new(seed));
        let (mut v, mut turn, mut now) = (0.0, 0.0, [0.0f32; 2]);
        for _ in 0..PARK { e.update(&r.sense(&w)); go(&mut w, &mut r, &mut m, now); }
        for n in 0..60 * CONTROL_HZ {
            if n % (3 * CONTROL_HZ) == 0 { v = rng.range(0.3, 1.0); turn = rng.range(-0.8, 0.8); }
            let want = mix(v, turn);
            for k in 0..2 { now[k] += (want[k] - now[k]).clamp(-0.1, 0.1); }
            e.update(&r.sense(&w));
            go(&mut w, &mut r, &mut m, now);
        }
        e.update(&r.sense(&w));
        let (p, h) = r.truth(&w);
        let off = libm::hypotf(p.x - e.x, p.z - e.z) / e.driven;
        let turned = (h - e.heading).rem_euclid(std::f32::consts::TAU);
        let turned = turned.min(std::f32::consts::TAU - turned).to_degrees();
        worst = (worst.0.max(off), worst.1.max(turned));
        println!("R2 seed {seed}: drove {:.1} m, estimate off by {:.2}%, heading by {turned:.2} deg", e.driven, off * 100.0);
    }
    assert!(worst.0 <= 0.02 && worst.1 <= 3.0, "worst {worst:?}");
}

fn courses(seeds: std::ops::Range<u64>, blind: bool) -> usize {
    let n = seeds.end - seeds.start;
    let (mut ok, mut time) = (0, 0.0);
    for s in seeds {
        let o = run_course(s, blind, |_, _, _| {});
        if o.pass() { ok += 1; time += o.seconds; }
        else if !blind { println!("  seed {s}: reached {}, touched {}, {:.2} m short, lost by {:.2} m, {:.0} s", o.reached, o.touched, o.miss, o.lost, o.seconds); }
    }
    println!("{} courses, scanner {}: {ok} passed, mean {:.1} s", n, if blind { "off" } else { "on" }, time / ok.max(1) as f32);
    ok
}

/// Tuning seeds: run while the driver is being written.
#[test]
fn r3_tuning() { assert!(courses(1..81, false) >= 76); }

/// The held-out courses. Run once per finished driver: `--ignored r3_held_out`.
#[test]
#[ignore = "held-out seeds: run once per finished driver"]
fn r3_held_out() {
    let (on, off) = (courses(9000..9100, false), courses(9000..9100, true));
    assert!(on >= 90 && off < 70, "scanner on {on}, off {off}");
}

/// Writes the first three held-out courses to `ROVER_RECORD` as JSON, for a viewer. Changes no result.
#[test]
#[ignore = "writes a recording: run after r3_held_out"]
fn r4_record() {
    let Ok(path) = std::env::var("ROVER_RECORD") else { return };
    let runs: Vec<serde_json::Value> = (9000..9003u64).map(|seed| {
        let (mut frames, mut posts, mut goal, mut n) = (Vec::new(), Vec::new(), [0.0f32; 2], 0);
        let o = run_course(seed, false, |w, r, d| {
            if n == 0 {
                goal = d.goal;
                for c in w.colliders.iter().skip(1).filter(|c| c.body != r.chassis && !r.wheels.contains(&c.body)) {
                    if let riftphys_geom::Shape::Box { hx, .. } = c.shape {
                        let p = w.get_body_pose(c.body);
                        let f = p.rot * glam::Vec3::X;
                        posts.push([p.pos.x, p.pos.z, hx, f.x, f.z]);
                    }
                }
            }
            if n % 3 == 0 {
                let (p, h) = r.truth(w);
                let own = |b| b == r.chassis || r.wheels.contains(&b);
                let scan: Vec<f32> = (0..RAYS).step_by(3).map(|k| {
                    let (s, c) = libm::sincosf(h + ray_angle(k));
                    let hit = w.raycast_exact(p + glam::Vec3::Y * 0.13, glam::Vec3::new(c, 0.0, -s), REACH, own).map_or(REACH, |x| x.toi * REACH);
                    (hit * 100.0).round() / 100.0
                }).collect();
                frames.push(serde_json::json!([p.x, p.z, h, d.at.x, d.at.z, scan]));
            }
            n += 1;
        });
        serde_json::json!({ "seed": seed, "goal": goal, "posts": posts, "frames": frames, "pass": o.pass(), "seconds": o.seconds })
    }).collect();
    std::fs::write(path, serde_json::to_string(&runs).unwrap()).unwrap();
}

/// The slide over a grid of speeds and turns, steady state: `SLIP` must match it.
#[test]
fn slide_grid() {
    println!("wheels' speed, turn rate | slide / speed, slide / (speed x turn rate), forward / wheels' speed");
    let mut stale = false;
    for v in [0.3f32, 0.65, 1.0] {
        for t in [0.1f32, 0.2, 0.4, 0.6, 0.8] {
            let mut w = World::with_capacity(8, 8);
            add_ground(&mut w);
            let mut r = Rover::build(&mut w, 1);
            let mut m = Motors::default();
            let want = mix(v, t);
            let mut s = [0.0f32; 4];
            for n in 0..6 * CONTROL_HZ {
                let up = (n as f32 / CONTROL_HZ as f32).min(1.0);
                go(&mut w, &mut r, &mut m, [want[0] * up, want[1] * up]);
                if n >= 3 * CONTROL_HZ {
                    let (q, b) = (w.get_body_pose(r.chassis).rot, w.get_body_vel(r.chassis));
                    let wheels = (0..4).map(|k| r.wheel_rate(&w, k)).sum::<f32>() * 0.25 * RADIUS;
                    for (a, x) in s.iter_mut().zip([b.lin.dot(q * glam::Vec3::Z), b.lin.dot(q * glam::Vec3::X), b.ang.y, wheels]) { *a += x / (3 * CONTROL_HZ) as f32; }
                }
            }
            let (slide, lost) = slip(s[2]);
            println!("GRID {:.3} {:.3} | {:.4} {:.4} {:.4}", s[3], s[2], s[0] / s[3], s[0] / (s[3] * s[2]), s[1] / s[3]);
            stale |= (slide - s[0] / s[3]).abs() > 0.008 || (1.0 - lost - s[1] / s[3]).abs() > 0.005;
        }
    }
    assert!(!stale, "SLIP is out of date");
}
