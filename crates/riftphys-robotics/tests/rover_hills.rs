// SPDX-License-Identifier: Apache-2.0
//! The rover's checks on slopes and rough ground, H1 to H3 (docs/ROVER.md).

use riftphys_core::Vec3;
use riftphys_robotics::rng::Rng;
use riftphys_robotics::rover::*;
use riftphys_robotics::rover_hills::*;
use riftphys_world::world::World;
use std::sync::Arc;

fn go(w: &mut World, r: &mut Rover, m: &mut Motors, want: [f32; 2]) {
    for _ in 0..SUBSTEPS {
        let rate = std::array::from_fn(|k| r.wheel_rate(w, k));
        let t = m.torque(want, rate);
        r.step(w, t);
    }
}

/// On a plain slope the rover starts level, 15 degrees off the ground, so it is given a second to settle first.
/// `facing` 0 climbs, 1 descends, 2 crosses. Returns roll while held (m), speed at the end of it, speed against the wheels'
/// while driving, and how far off its line it ended.
fn plain(facing: u32) -> (f32, f32, f32, f32, [u8; 32]) {
    let a = 15f32.to_radians();
    let mut w = World::with_capacity(8, 8);
    // The slope turns under the rover, which always faces +x
    let (c, s) = [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0)][facing as usize];
    add_hills(&mut w, Arc::new(Ground::plane(a, c, s)));
    let mut r = Rover::build_above(&mut w, 1, 0.12);
    let mut m = Motors::default();
    for _ in 0..CONTROL_HZ { go(&mut w, &mut r, &mut m, [0.0; 2]); }
    let p0 = r.truth(&w).0;
    for _ in 0..5 * CONTROL_HZ { go(&mut w, &mut r, &mut m, [0.0; 2]); }
    let (p1, still) = (r.truth(&w).0, w.get_body_vel(r.chassis).lin.length());
    let (mut sum, mut n) = (0.0, 0);
    let side = w.get_body_pose(r.chassis).rot * Vec3::Z;
    let ahead = w.get_body_pose(r.chassis).rot * Vec3::X;
    for k in 0..6 * CONTROL_HZ {
        go(&mut w, &mut r, &mut m, mix(0.6 * (k as f32 / CONTROL_HZ as f32).min(1.0), 0.0));
        if k >= 2 * CONTROL_HZ {
            let wheels = (0..4).map(|k| r.wheel_rate(&w, k)).sum::<f32>() * 0.25 * RADIUS;
            sum += w.get_body_vel(r.chassis).lin.dot(ahead) / wheels;
            n += 1;
        }
    }
    ((p1 - p0).length(), still, sum / n as f32, (r.truth(&w).0 - p1).dot(side), w.step_hash())
}

#[test]
fn h1_plain_slope() {
    let mut ok = true;
    for (f, name) in [(0, "climbing"), (1, "descending"), (2, "crossing")] {
        let (roll, still, share, off, hash) = plain(f);
        println!("H1 {name}: held, rolled {:.1} mm and ends at {:.2} mm/s; drives at {:.2}% of wheel speed, {:.1} mm sideways", roll * 1e3, still * 1e3, share * 100.0, off * 1e3);
        ok &= roll < 0.05 && still < 0.002 && (share - 1.0).abs() < 0.05 && off.abs() < 0.1 && hash == plain(f).4;
    }
    assert!(ok);
}

fn drives(seeds: std::ops::Range<u64>) {
    let mut worst = (0.0f32, 0.0f32);
    for seed in seeds {
        let mut w = World::with_capacity(8, 8);
        add_hills(&mut w, Arc::new(Ground::hills(seed)));
        let mut r = Rover::build(&mut w, seed);
        let (mut m, mut e, mut rng) = (Motors::default(), Attitude::default(), Rng::new(seed));
        let (mut v, mut turn, mut now) = (0.0, 0.0, [0.0f32; 2]);
        for _ in 0..PARK { e.update(&feel(&mut r, &w)); go(&mut w, &mut r, &mut m, now); }
        for n in 0..60 * CONTROL_HZ {
            if n % (3 * CONTROL_HZ) == 0 { v = rng.range(0.3, 1.0); turn = rng.range(-0.8, 0.8); }
            let want = mix(v, turn);
            for k in 0..2 { now[k] += (want[k] - now[k]).clamp(-0.1, 0.1); }
            e.update(&feel(&mut r, &w));
            go(&mut w, &mut r, &mut m, now);
        }
        e.update(&feel(&mut r, &w));
        let (p, h) = r.truth(&w);
        let off = libm::hypotf(p.x - e.at.x, p.z - e.at.z) / e.at.driven;
        let turned = (h - e.at.heading).rem_euclid(std::f32::consts::TAU);
        let turned = turned.min(std::f32::consts::TAU - turned).to_degrees();
        worst = (worst.0.max(off), worst.1.max(turned));
        println!("H2 seed {seed}: drove {:.1} m, estimate off by {:.2}%, heading by {turned:.2} deg", e.at.driven, off * 100.0);
    }
    println!("H2 worst: {:.2}%, {:.2} deg", worst.0 * 100.0, worst.1);
    assert!(worst.0 <= 0.03 && worst.1 <= 5.0, "worst {worst:?}");
}

#[test]
fn h2_practice() { drives(120..160); }

#[test]
#[ignore = "scored drives: run once the practice ones pass"]
fn h2_scored() { drives(700..720); }

fn courses(seeds: std::ops::Range<u64>, who: Who) -> usize {
    let n = seeds.end - seeds.start;
    let (mut ok, mut time, mut belly, mut steep) = (0, 0.0, 0, 0.0f32);
    for s in seeds {
        let o = run_hill_course(s, who, |_, _, _, _| {});
        let c = &o.course;
        belly += (o.belly > 0) as u32;
        steep = steep.max(o.steepest);
        if o.pass() { ok += 1; time += c.seconds; }
        else if who == Who::Hills { println!("  seed {s}: reached {}, touched {}, tipped {}, {:.2} m short, lost by {:.2} m, {:.0} s, belly {}, lean {:.0}", c.reached, c.touched, o.tipped, c.miss, c.lost, c.seconds, o.belly, o.steepest); }
    }
    println!("{n} hill courses, {who:?}: {ok} passed, mean {:.1} s; belly touched on {belly}; leaned up to {steep:.1} deg", time / ok.max(1) as f32);
    ok
}

#[test]
fn h3_practice() { assert!(courses(1..61, Who::Hills) >= 57); }

#[test]
#[ignore = "held-out seeds: run once per finished driver"]
fn h3_held_out() {
    let (on, blind, flat) = (courses(9100..9200, Who::Hills), courses(9100..9200, Who::Blind), courses(9100..9200, Who::Flat));
    assert!(on >= 90 && blind < 70 && flat < 70, "hills {on}, blind {blind}, flat {flat}");
}

/// The scanner's shortcut must find what the engine's own ray test finds.
#[test]
fn scanner_shortcut_is_exact() {
    let mut rng = Rng::new(5);
    let (mut hits, mut worst) = (0, 0.0f32);
    for seed in 1..6u64 {
        let ground = Arc::new(Ground::hills(seed));
        let mut w = World::with_capacity(32, 32);
        add_hills(&mut w, ground.clone());
        add_course_on(&mut w, seed, |x, z| ground.height(x, z) + 0.4);
        let r = Rover::build(&mut w, seed);
        for _ in 0..1000 {
            let (x, z) = (rng.range(-8.0, 8.0), rng.range(-8.0, 8.0));
            let from = Vec3::new(x, ground.height(x, z) + rng.range(0.2, 0.4), z);
            let a = rng.range(0.0, std::f32::consts::TAU);
            let dir = Vec3::new(libm::cosf(a), rng.range(-0.4, 0.4), libm::sinf(a)).normalize();
            let exact = w.raycast_exact(from, dir, REACH, |b| b == r.chassis || r.wheels.contains(&b)).map_or(REACH, |h| h.toi * REACH);
            worst = worst.max((exact - range(&r, &w, &ground, from, dir)).abs());
            hits += (exact < REACH) as u32;
        }
    }
    println!("scanner shortcut: {hits} hits of 5000 rays, worst difference {worst:e} m");
    assert!(hits > 1000 && worst < 1e-5);
}
