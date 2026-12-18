// SPDX-License-Identifier: Apache-2.0
//! The rover on slopes and rough ground (docs/ROVER.md, H1 to H4): the ground, the extra sensors, and what
//! the driver makes of them. The steering itself is `rover::Driver`'s.

use crate::rng::Rng;
use crate::rover::*;
use riftphys_collision::environment::{EnvCollider, Sidedness, SpatialEnvironment};
use riftphys_core::{Isometry, Quat, Vec3};
use riftphys_geom::{ray_shape, Aabb, Shape, Triangle};
use riftphys_materials::materials::MaterialId;
use riftphys_world::world::World;
use std::f32::consts::TAU;
use std::sync::Arc;

/// Grid spacing (m), and cells either side of the origin.
pub const CELL: f32 = 0.25;
const SIDE: usize = 160;
const N: usize = 2 * SIDE + 1;
/// Bumps are up to this far above or below the hills (m).
pub const BUMP: f32 = 0.015;
/// How far the scanner's layers look up from the chassis' own plane (rad).
pub const LAYERS: [f32; 3] = [-0.0873, 0.0, 0.0873];
/// The scanner sits this far above the chassis centre.
const MAST: f32 = HALF.y + 0.05;

/// A height map centred on the origin.
pub struct Ground { heights: Vec<f32> }

impl Ground {
    fn from_fn(f: impl Fn(f32, f32) -> f32) -> Self {
        let at = |k: usize| (k as f32 - SIDE as f32) * CELL;
        Ground { heights: (0..N * N).map(|k| f(at(k % N), at(k / N))).collect() }
    }

    /// A plane rising by `angle` towards the direction (`x`, `z`).
    pub fn plane(angle: f32, x: f32, z: f32) -> Self { let t = libm::tanf(angle); Ground::from_fn(|a, b| (a * x + b * z) * t) }

    /// Hills and bumps, level round the origin.
    pub fn hills(seed: u64) -> Self {
        let mut rng = Rng::new(seed ^ 0x4111_5000);
        let steep = libm::tanf(rng.range(8.0, 15.0).to_radians());
        let waves: [[f32; 4]; 4] = std::array::from_fn(|_| {
            let (a, k) = (rng.range(0.0, TAU), TAU / rng.range(5.0, 9.0));
            [k * libm::cosf(a), k * libm::sinf(a), rng.range(0.0, TAU), rng.range(0.5, 1.0) / k]
        });
        let hill = |x: f32, z: f32| waves.iter().map(|w| w[3] * libm::sinf(w[0] * x + w[1] * z + w[2])).sum::<f32>();
        // Scaled so the steepest slope within reach of a course is `steep`
        let mut most = 0.0f32;
        for i in -60..=60 {
            for j in -60..=60 {
                let (x, z) = (i as f32 * CELL, j as f32 * CELL);
                let g = waves.iter().fold((0.0, 0.0), |g, w| { let c = w[3] * libm::cosf(w[0] * x + w[1] * z + w[2]); (g.0 + c * w[0], g.1 + c * w[1]) });
                most = most.max(libm::hypotf(g.0, g.1));
            }
        }
        let (scale, middle) = (steep / most, hill(0.0, 0.0));
        let mut ground = Ground::from_fn(|x, z| scale * (hill(x, z) - middle));
        for (k, h) in ground.heights.iter_mut().enumerate() {
            let r = CELL * libm::hypotf((k % N) as f32 - SIDE as f32, (k / N) as f32 - SIDE as f32);
            let t = ((r - 0.7) / 0.8).clamp(0.0, 1.0);
            *h = (*h + rng.range(-BUMP, BUMP)) * t * t * (3.0 - 2.0 * t);
        }
        ground
    }

    fn vertex(&self, c: usize, r: usize) -> Vec3 {
        Vec3::new((c as f32 - SIDE as f32) * CELL, self.heights[r * N + c], (r as f32 - SIDE as f32) * CELL)
    }

    pub fn height(&self, x: f32, z: f32) -> f32 {
        let (u, v) = ((x / CELL + SIDE as f32).clamp(0.0, (N - 2) as f32), (z / CELL + SIDE as f32).clamp(0.0, (N - 2) as f32));
        let (c, r) = (u as usize, v as usize);
        let (u, v) = (u - c as f32, v - r as f32);
        let h = |c, r| self.vertex(c, r).y;
        // The same two triangles as `query_aabb` makes
        if u + v <= 1.0 { h(c, r) + u * (h(c + 1, r) - h(c, r)) + v * (h(c, r + 1) - h(c, r)) }
        else { h(c + 1, r + 1) + (1.0 - u) * (h(c, r + 1) - h(c + 1, r + 1)) + (1.0 - v) * (h(c + 1, r) - h(c + 1, r + 1)) }
    }
}

impl Ground {
    fn triangles(&self, c: usize, r: usize) -> [Triangle; 2] {
        let (v00, v10, v01, v11) = (self.vertex(c, r), self.vertex(c + 1, r), self.vertex(c, r + 1), self.vertex(c + 1, r + 1));
        [Triangle { a: v00, b: v01, c: v10 }, Triangle { a: v10, b: v01, c: v11 }]
    }

    fn top(&self, c: usize, r: usize) -> f32 {
        let (k, g) = (r * N + c, &self.heights);
        g[k].max(g[k + 1]).max(g[k + N]).max(g[k + N + 1])
    }

    /// Distance along a ray to the ground, the same hit `World::raycast_exact` finds, but looking only at the cells under the
    /// ray (checked by `scanner_shortcut_is_exact`).
    pub fn ray(&self, from: Vec3, dir: Vec3, reach: f32) -> Option<f32> {
        let flat = Isometry { pos: Vec3::ZERO, rot: Quat::IDENTITY };
        let cell = |x: f32| ((x / CELL).floor() + SIDE as f32).clamp(0.0, (N - 2) as f32) as usize;
        // Cells are visited a few at a time: the box round each short stretch of the ray
        let stretch = CELL;
        let mut t = 0.0;
        while t < reach {
            let e = (t + stretch).min(reach);
            let (p, q) = (from + dir * t, from + dir * e);
            let (lo, hi) = (p.min(q) - Vec3::splat(1e-3), p.max(q) + Vec3::splat(1e-3));
            let mut best: Option<f32> = None;
            for r in cell(lo.z)..=cell(hi.z) {
                for c in cell(lo.x)..=cell(hi.x) {
                    if self.top(c, r) < lo.y { continue; }
                    for tri in self.triangles(c, r) {
                        if let Some((d, _)) = ray_shape(&Shape::Triangle(tri), &flat, from, dir, reach) { if best.map_or(true, |b| d < b) { best = Some(d); } }
                    }
                }
            }
            // A hit past this stretch may not be the nearest yet
            if let Some(d) = best { if d <= e { return best; } }
            t = e;
        }
        None
    }
}

struct Shared(Arc<Ground>);

impl SpatialEnvironment for Shared {
    fn sidedness(&self) -> Sidedness { Sidedness::Column }

    fn query_aabb(&self, b: &Aabb, out: &mut Vec<EnvCollider>) {
        let g = &self.0;
        let cell = |x: f32| ((x / CELL).floor() + SIDE as f32).clamp(0.0, (N - 2) as f32) as usize;
        for r in cell(b.min.z)..=cell(b.max.z) {
            for c in cell(b.min.x)..=cell(b.max.x) {
                // Nothing to meet where the ground is wholly below the box
                if g.top(c, r) < b.min.y { continue; }
                for t in g.triangles(c, r) {
                    out.push(EnvCollider { shape: Shape::Triangle(t), transform: Isometry { pos: Vec3::ZERO, rot: Quat::IDENTITY }, material: MaterialId::Concrete, user_data: (r * N + c) as u64 });
                }
            }
        }
    }
}

/// Gravity, solver settings and squashy tyres as on the flat, with `ground` in place of the floor.
pub fn add_hills(world: &mut World, ground: Arc<Ground>) {
    settings(world);
    // Parked across a 15 degree slope, 16 passes let it creep 8.3 mm/s sideways (wheels and ground not settled), 64 0.3 mm/s
    world.set_solver_iterations(64, 6);
    world.add_environment(Box::new(Shared(ground)));
}

/// What the rover can measure on rough ground, once per control tick.
#[derive(Clone, Debug)]
pub struct HillSenses {
    pub wheel: [f32; 4],
    /// Turn about its own x, y and z since the last tick (rad).
    pub spin: Vec3,
    /// Which way is up, in its own axes (tilt sensor).
    pub up: Vec3,
    /// Range per layer and ray (m); `REACH` where nothing was hit.
    pub scan: [[f32; RAYS]; 3],
}

/// Everything but the scanner, which costs the most: `scan` reads `REACH` throughout.
pub fn feel(r: &mut Rover, world: &World) -> HillSenses {
    let turn = world.get_body_pose(r.chassis).rot.conjugate();
    let n = &mut r.noise3;
    let up = (turn * Vec3::Y + Vec3::new(n.range(-0.005, 0.005), n.range(-0.005, 0.005), n.range(-0.005, 0.005))).normalize();
    HillSenses { wheel: r.marks(), spin: r.take_spin(), up, scan: [[REACH; RAYS]; 3] }
}

/// Distance to the nearest thing that isn't the rover, or `REACH`.
pub fn range(r: &Rover, world: &World, ground: &Ground, from: Vec3, dir: Vec3) -> f32 {
    let dir = dir / dir.length();
    let near = ground.ray(from, dir, REACH).unwrap_or(REACH);
    world.colliders.iter().filter(|c| c.body != r.chassis && !r.wheels.contains(&c.body))
        .filter_map(|c| ray_shape(&c.shape, &c.world_pose(world.get_body_pose(c.body)), from, dir, REACH).map(|h| h.0)).fold(near, f32::min)
}

pub fn sense(r: &mut Rover, world: &World, ground: &Ground) -> HillSenses {
    let pose = world.get_body_pose(r.chassis);
    let from = pose.pos + pose.rot * Vec3::new(0.0, MAST, 0.0);
    let scan = LAYERS.map(|e| {
        let (up, flat) = libm::sincosf(e);
        std::array::from_fn(|k| {
            let (s, c) = libm::sincosf(ray_angle(k));
            let d = range(r, world, ground, from, pose.rot * Vec3::new(flat * c, up, -flat * s));
            if d < REACH { d + r.noise3.range(-0.01, 0.01) } else { REACH }
        })
    });
    HillSenses { scan, ..feel(r, world) }
}

/// Where the rover thinks it is and how it leans, from its wheels, turn sensor and tilt sensor.
#[derive(Clone, Debug)]
pub struct Attitude { pub rot: Quat, pub at: Estimate, last: f32, parked: f32, bias: Vec3 }

impl Default for Attitude {
    fn default() -> Self { Attitude { rot: Quat::IDENTITY, at: Estimate::default(), last: 0.0, parked: 0.0, bias: Vec3::ZERO } }
}

fn turn_by(v: Vec3) -> Quat { let a = v.length(); if a > 1e-9 { let (s, c) = libm::sincosf(0.5 * a); let u = v * (s / a); Quat::from_xyzw(u.x, u.y, u.z, c) } else { Quat::IDENTITY } }

/// What turning does on hills, measured on practice drives 100 to 119 (72,000 readings) as a real rover's would be: turn rate
/// (rad/s); downhill slide to the side and lengthways per unit of lean (m/s, lean as a sine); outward slide per speed x turn
/// rate; and the share of the wheels' speed lost over the bumps. Scrubbing round uses up the tyres' grip, so the rover slides
/// downhill as it turns, and the wheels can't feel it. The tilt sensor can tell which way.
const HILL_SLIP: [[f32; 5]; 6] = [[0.0, 0.0, 0.0, 0.0, 0.012], [0.1, 0.08, 0.15, 0.021, 0.015], [0.22, 0.33, 0.27, 0.048, 0.018], [0.4, 0.64, 0.45, 0.075, 0.026], [0.6, 1.04, 0.5, 0.1, 0.039], [0.8, 1.41, 0.5, 0.1, 0.05]];

fn hill_slip(rate: f32) -> [f32; 5] {
    let w = rate.abs();
    let k = (1..HILL_SLIP.len() - 1).find(|&k| w < HILL_SLIP[k][0]).unwrap_or(HILL_SLIP.len() - 1);
    let (a, b) = (HILL_SLIP[k - 1], HILL_SLIP[k]);
    let f = ((w - a[0]) / (b[0] - a[0])).min(1.5);
    std::array::from_fn(|i| a[i] + (b[i] - a[i]) * f)
}

impl Attitude {
    pub fn update(&mut self, s: &HillSenses) {
        let mean = s.wheel.iter().sum::<f32>() * 0.25 * RADIUS;
        let d = mean - self.last;
        self.last = mean;
        // Parked: a second to settle, then the turn sensor's own error, as on the flat
        let resting = self.parked < PARK as f32;
        if resting {
            self.parked += 1.0;
            let n = self.parked - CONTROL_HZ as f32;
            if n > 0.0 { self.bias += (s.spin - self.bias) / n; }
        }
        let spin = s.spin - self.bias;
        self.rot = (self.rot * turn_by(spin)).normalize();
        // Lean it a little towards what the tilt sensor says is up; that leaves the heading alone
        let off = (self.rot * s.up).cross(Vec3::Y);
        self.rot = (turn_by(off * 0.03) * self.rot).normalize();
        let f = self.rot * Vec3::X;
        self.at.heading = libm::atan2f(-f.z, f.x);
        if resting { return; }
        let rate = spin.dot(s.up) * CONTROL_HZ as f32;
        let [_, side, long, out, lost] = hill_slip(rate);
        let (up, dt) = (self.rot.conjugate() * Vec3::Y, 1.0 / CONTROL_HZ as f32);
        let go = self.rot * Vec3::new(d * (1.0 - lost) - long * up.x * dt, 0.0, d * rate * out - side * up.z * dt);
        self.at.x += go.x;
        self.at.z += go.z;
        self.at.driven += d.abs();
    }

    /// Level distance to what stands up from the ground along each ray. An upright thing is equally far off in two
    /// neighbouring layers; rising ground is at least a sixth further off in the upper one.
    pub fn upright(&self, s: &HillSenses) -> [f32; RAYS] {
        std::array::from_fn(|k| {
            let (sn, c) = libm::sincosf(ray_angle(k));
            let level: [f32; 3] = std::array::from_fn(|l| {
                let d = s.scan[l][k];
                if d >= REACH - 0.02 { return f32::MAX; }
                let (up, flat) = libm::sincosf(LAYERS[l]);
                let v = self.rot * Vec3::new(flat * c, up, -flat * sn);
                d * libm::hypotf(v.x, v.z)
            });
            (0..2).filter(|&l| level[l] < REACH && level[l + 1] < REACH && (level[l] - level[l + 1]).abs() < 0.05 + 0.04 * level[l])
                .map(|l| level[l].min(level[l + 1])).fold(REACH, f32::min)
        })
    }
}

/// Upright things seen so far and where the rover first put them. Seeing one again shows how far its own position has drifted.
#[derive(Clone, Debug, Default)]
pub struct Landmarks { pub seen: Vec<([f32; 2], f32)> }

impl Landmarks {
    /// Moves `at` a little towards where the known landmarks in view say it is.
    pub fn correct(&mut self, clear: &[f32; RAYS], at: &mut Estimate) {
        let spot = |k: usize, d: f32| { let (s, c) = libm::sincosf(at.heading + ray_angle(k)); [at.x + d * c, at.z - d * s] };
        let (mut k, mut off, mut n) = (0, [0.0f32; 2], 0.0f32);
        let mut fresh = Vec::new();
        while k < RAYS {
            let first = k;
            while k + 1 < RAYS && clear[k] < 4.0 && (clear[k + 1] - clear[k]).abs() < 0.25 { k += 1; }
            let last = k;
            k += 1;
            // Whole posts only: two rays or more, not cut off by the edge of the scan
            if last == first || first == 0 || last == RAYS - 1 || clear[last] >= 4.0 { continue; }
            // The middle of the near side, and about half a post further in
            let mut p = [0.0f32; 2];
            for j in first..=last { let q = spot(j, clear[j] + 0.17); p[0] += q[0]; p[1] += q[1]; }
            let m = (last - first + 1) as f32;
            let p = [p[0] / m, p[1] / m];
            let dist = |l: &([f32; 2], f32)| libm::hypotf(l.0[0] - p[0], l.0[1] - p[1]);
            match self.seen.iter_mut().filter(|l| dist(l) < 0.6).min_by(|a, b| dist(a).total_cmp(&dist(b))) {
                // The first 15 sightings place it; after that it stays put
                Some(l) if l.1 < 15.0 => { l.1 += 1.0; for i in 0..2 { l.0[i] += (p[i] - l.0[i]) / l.1; } }
                Some(l) => { for i in 0..2 { off[i] += l.0[i] - p[i]; } n += 1.0; }
                None => fresh.push((p, 1.0)),
            }
        }
        self.seen.extend(fresh);
        if n > 0.0 {
            at.x += 0.05 * off[0] / n;
            at.z += 0.05 * off[1] / n;
        }
    }
}

/// Which driver runs a hill course: the one for hills, the same with its scanners off, or the one for flat ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Who { Hills, Blind, Flat }

#[derive(Clone, Debug)]
pub struct HillOutcome { pub course: Outcome, pub tipped: bool, pub belly: u32, pub steepest: f32 }

impl HillOutcome { pub fn pass(&self) -> bool { self.course.pass() && !self.tipped } }

/// One course over hills, at most 60 s. `each` sees the world after every control tick.
pub fn run_hill_course(seed: u64, who: Who, each: impl FnMut(&World, &Ground, &Rover, &Driver)) -> HillOutcome { run_tuned(seed, who, (0.14, 1.0, 0.3), each) }

/// `run_hill_course` with the driver's room beside it (m), how long it waits boxed in (s) and how far it backs out (m).
pub fn run_tuned(seed: u64, who: Who, tune: (f32, f32, f32), mut each: impl FnMut(&World, &Ground, &Rover, &Driver)) -> HillOutcome {
    let mut w = World::with_capacity(32, 32);
    let ground = Arc::new(Ground::hills(seed));
    add_hills(&mut w, ground.clone());
    let (goal, posts) = add_course_on(&mut w, seed, |x, z| ground.height(x, z) + 0.4);
    let mut r = Rover::build(&mut w, seed);
    let mut d = Driver::new(goal);
    d.blind = who == Who::Blind;
    if who != Who::Flat {
        d.room = tune.0;
        d.backs_out = Some((tune.1, tune.2));
    }
    let (mut a, mut m, mut marks) = (Attitude::default(), Motors::default(), Landmarks::default());
    let (mut touched, mut tipped, mut belly, mut steepest, mut tick) = (false, false, 0, 0.0f32, 0);
    while tick < 60 * CONTROL_HZ && !touched && !tipped {
        let want = if who == Who::Flat { d.drive(&r.sense(&w)) } else {
            let s = sense(&mut r, &w, &ground);
            a.update(&s);
            let clear = a.upright(&s);
            if who == Who::Hills { marks.correct(&clear, &mut a.at); }
            d.at = a.at.clone();
            // Downhill is against `up`; left is -z. About 1.75 m a radian per unit of lean (`HILL_SLIP`)
            let up = a.rot.conjugate() * Vec3::Y;
            d.slide = [-1.0 * up.x, 1.75 * up.z];
            d.steer(&clear)
        };
        let mut rubbed = false;
        for _ in 0..SUBSTEPS {
            let rate = std::array::from_fn(|k| r.wheel_rate(&w, k));
            let t = m.torque(want, rate);
            r.step(&mut w, t);
            for c in w.last_frame_contacts.iter().filter(|c| c.impulse > 0.0) {
                let body = |i: usize| w.colliders.get(i).map(|c| c.body);
                let (x, y) = (body(c.a_collider), body(c.b_collider));
                touched |= [x, y].iter().flatten().any(|b| posts.contains(b));
                rubbed |= x == Some(r.chassis) && y.is_none();
            }
        }
        belly += rubbed as u32;
        let lean = (w.get_body_pose(r.chassis).rot * Vec3::Y).y;
        tipped = lean < 0.5;
        steepest = steepest.max(libm::acosf(lean.clamp(-1.0, 1.0)).to_degrees());
        tick += 1;
        each(&w, &ground, &r, &d);
        if d.arrived && w.get_body_vel(r.chassis).lin.length() < 0.01 { break; }
    }
    let (p, _) = r.truth(&w);
    let course = Outcome {
        reached: d.arrived, touched, miss: libm::hypotf(p.x - goal[0], p.z - goal[1]), lost: libm::hypotf(p.x - d.at.x, p.z - d.at.z),
        seconds: tick as f32 / CONTROL_HZ as f32, posts: posts.len(), hash: w.step_hash(),
    };
    HillOutcome { course, tipped, belly, steepest }
}
