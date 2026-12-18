// SPDX-License-Identifier: Apache-2.0
//! A four-wheel rover that drives itself on its own sensors; docs/ROVER.md.
//!
//! World axes: y up. The rover faces its local +x, its left side is -z, and a positive heading turns it left.
//! `Driver` sees only `Senses`, never the world, so an episode can't succeed on knowledge the rover wouldn't have.

use crate::rng::Rng;
use riftphys_core::{BodyId, Isometry, JointId, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MaterialId};
use riftphys_world::world::World;
use std::f32::consts::{PI, TAU};

pub const CONTROL_HZ: u32 = 60;
pub const SUBSTEPS: u32 = 4;
pub const DT: f32 = 1.0 / (CONTROL_HZ * SUBSTEPS) as f32;
pub const HALF: Vec3 = Vec3::new(0.35, 0.08, 0.20);
pub const CHASSIS_KG: f32 = 20.0;
pub const WHEEL_KG: f32 = 1.0;
pub const RADIUS: f32 = 0.15;
/// Wheel centres from the chassis centre: forward and sideways.
pub const WHEEL_X: f32 = 0.25;
pub const WHEEL_Z: f32 = 0.36;
/// Tyre stiffness (N/m) and damping (s/m): about 1.2 mm of squash a wheel. With rigid tyres the weight can settle on one
/// diagonal pair and stay there, as a wobbly table's does, and every turn then drags the rover sideways.
pub const TYRE: (f32, f32) = (50_000.0, 8.0);
const SQUASH: f32 = (CHASSIS_KG + 4.0 * WHEEL_KG) * 9.81 / (4.0 * TYRE.0);
pub const MAX_TORQUE: f32 = 12.0;
/// Motor inertia seen at the wheel (kg m^2).
pub const ARMATURE: f32 = 0.02;
pub const RAYS: usize = 61;
/// The scanner covers this angle either side of straight ahead.
pub const FAN: f32 = 2.0 * PI / 3.0;
pub const REACH: f32 = 6.0;
/// Parked time before setting off (control ticks): one second to settle, two to measure the turn-rate sensor's error.
pub const PARK: u32 = 3 * CONTROL_HZ;
const MARKS: f32 = 2048.0;

/// Direction of ray `k` from straight ahead (rad, + left).
pub fn ray_angle(k: usize) -> f32 { FAN * (2.0 * k as f32 / (RAYS - 1) as f32 - 1.0) }

fn wrap(a: f32) -> f32 { a - TAU * (a / TAU).round() }

/// What the rover can measure, once per control tick.
#[derive(Clone, Debug)]
pub struct Senses {
    /// Wheel angles since the start (rad, + forward): front left, front right, rear left, rear right.
    pub wheel: [f32; 4],
    /// Heading change since the last tick by the turn-rate sensor (rad).
    pub turn: f32,
    /// Range per ray (m); `REACH` where nothing was hit.
    pub scan: [f32; RAYS],
}

pub struct Rover {
    pub chassis: BodyId,
    pub wheels: [BodyId; 4],
    joints: [JointId; 4],
    angle: [f32; 4],
    turned: f32,
    bias: f32,
    noise: Rng,
    /// Turn about the chassis' own x, y and z since the last reading, as `rover_hills` senses it, with that sensor's own noise
    spun: Vec3,
    spin_bias: Vec3,
    pub(crate) noise3: Rng,
}

/// Gravity, solver settings and squashy tyres.
pub fn settings(world: &mut World) {
    world.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    world.set_solver_iterations(16, 6);
    let mut p = world.pair_props(MaterialId::Rubber, MaterialId::Concrete);
    p.stiffness = TYRE.0;
    p.dissipation = TYRE.1;
    world.set_pair_props(MaterialId::Rubber, MaterialId::Concrete, p);
}

/// `settings`, and a concrete floor with its top at y = 0.
pub fn add_ground(world: &mut World) -> BodyId {
    settings(world);
    let g = world.add_body(Isometry { pos: Vec3::new(0.0, -0.5, 0.0), rot: Quat::IDENTITY }, Velocity::default(), MassProps::infinite(), false);
    world.add_collider(g, Shape::Box { hx: 100.0, hy: 0.5, hz: 100.0 }, material(MaterialId::Concrete));
    g
}

impl Rover {
    /// On the floor at the origin, facing +x, at rest.
    pub fn build(world: &mut World, seed: u64) -> Self { Self::build_above(world, seed, 0.0) }

    /// `build`, `lift` higher.
    pub fn build_above(world: &mut World, seed: u64, lift: f32) -> Self {
        let at = |pos| Isometry { pos, rot: Quat::IDENTITY };
        let volume = 8.0 * HALF.x * HALF.y * HALF.z;
        let chassis = world.add_body(at(Vec3::new(0.0, RADIUS - SQUASH + lift, 0.0)), Velocity::default(), MassProps::from_box_density(HALF, CHASSIS_KG / volume), true);
        world.add_collider(chassis, Shape::Box { hx: HALF.x, hy: HALF.y, hz: HALF.z }, material(MaterialId::Aluminum));
        world.set_body_sleep_allowed(chassis, false);
        let spot = |k: usize| Vec3::new(if k < 2 { WHEEL_X } else { -WHEEL_X }, 0.0, if k % 2 == 0 { -WHEEL_Z } else { WHEEL_Z });
        let wheels = std::array::from_fn(|k| {
            let mp = MassProps::from_sphere_density(RADIUS, WHEEL_KG / (4.0 / 3.0 * PI * RADIUS * RADIUS * RADIUS));
            let w = world.add_body(at(spot(k) + Vec3::new(0.0, RADIUS - SQUASH + lift, 0.0)), Velocity::default(), mp, true);
            world.add_collider(w, Shape::Sphere { r: RADIUS }, material(MaterialId::Rubber));
            world.set_body_sleep_allowed(w, false);
            w
        });
        let joints = std::array::from_fn(|k| {
            let j = world.add_hinge_joint(chassis, wheels[k], at(spot(k)), at(Vec3::ZERO), 2);
            world.set_d6_armature(j, 2, ARMATURE);
            j
        });
        let mut noise = Rng::new(seed ^ 0x5E45_0B5E);
        let bias = noise.range(-0.0005, 0.0005);
        let mut noise3 = Rng::new(seed ^ 0x3A71_5E45);
        let spin_bias = Vec3::new(noise3.range(-0.0005, 0.0005), noise3.range(-0.0005, 0.0005), noise3.range(-0.0005, 0.0005));
        Rover { chassis, wheels, joints, angle: [0.0; 4], turned: 0.0, bias, noise, spun: Vec3::ZERO, spin_bias, noise3 }
    }

    /// Wheel speed from the hinge (rad/s, + forward).
    pub fn wheel_rate(&self, world: &World, k: usize) -> f32 {
        let axis = world.get_body_pose(self.chassis).rot * Vec3::Z;
        (world.get_body_vel(self.chassis).ang - world.get_body_vel(self.wheels[k]).ang).dot(axis)
    }

    /// Applies one torque per wheel (N m, + forward) and steps the world once.
    pub fn step(&mut self, world: &mut World, torque: [f32; 4]) {
        let axis = world.get_body_pose(self.chassis).rot * Vec3::Z;
        for k in 0..4 {
            let t = axis * torque[k].clamp(-MAX_TORQUE, MAX_TORQUE) * DT;
            world.apply_torque(self.wheels[k], -t);
            world.apply_torque(self.chassis, t);
        }
        world.step(DT);
        for k in 0..4 {
            let r = world.get_joint_relative_rot(self.joints[k]).expect("joint");
            let now = -2.0 * libm::atan2f(if r.w < 0.0 { -r.z } else { r.z }, r.w.abs());
            self.angle[k] += wrap(now - self.angle[k]);
        }
        let rate = world.get_body_vel(self.chassis).ang.dot(world.get_body_pose(self.chassis).rot * Vec3::Y);
        self.turned += (rate + self.bias + self.noise.range(-0.005, 0.005)) * DT;
        let spin = world.get_body_pose(self.chassis).rot.conjugate() * world.get_body_vel(self.chassis).ang;
        let n = &mut self.noise3;
        self.spun += (spin + self.spin_bias + Vec3::new(n.range(-0.005, 0.005), n.range(-0.005, 0.005), n.range(-0.005, 0.005))) * DT;
    }

    /// Wheel angles as the sensors read them (`Senses::wheel`).
    pub(crate) fn marks(&self) -> [f32; 4] { let mark = TAU / MARKS; self.angle.map(|a| (a / mark).floor() * mark) }

    pub(crate) fn take_spin(&mut self) -> Vec3 { std::mem::take(&mut self.spun) }

    pub fn sense(&mut self, world: &World) -> Senses {
        let pose = world.get_body_pose(self.chassis);
        let from = pose.pos + pose.rot * Vec3::new(0.0, HALF.y + 0.05, 0.0);
        let own = |b: BodyId| b == self.chassis || self.wheels.contains(&b);
        let scan = std::array::from_fn(|k| {
            let (s, c) = libm::sincosf(ray_angle(k));
            let d = world.raycast_exact(from, pose.rot * Vec3::new(c, 0.0, -s), REACH, own).map_or(REACH, |h| h.toi * REACH);
            if d < REACH { d + self.noise.range(-0.01, 0.01) } else { REACH }
        });
        Senses { wheel: self.marks(), turn: std::mem::take(&mut self.turned), scan }
    }

    /// Where it really is: position and heading. For scoring only.
    pub fn truth(&self, world: &World) -> (Vec3, f32) {
        let p = world.get_body_pose(self.chassis);
        let f = p.rot * Vec3::X;
        (p.pos, libm::atan2f(-f.z, f.x))
    }
}

/// Turns wanted wheel speeds into torques (the motor drives' own loop, every physics step).
#[derive(Clone, Default)]
pub struct Motors { sum: [f32; 4] }

impl Motors {
    pub fn torque(&mut self, want: [f32; 2], rate: [f32; 4]) -> [f32; 4] {
        std::array::from_fn(|k| {
            let e = want[k % 2] - rate[k];
            self.sum[k] = (self.sum[k] + 20.0 * e * DT).clamp(-MAX_TORQUE, MAX_TORQUE);
            3.0 * e + self.sum[k]
        })
    }
}

/// The rover's own idea of where it is, from its wheels and turn-rate sensor.
#[derive(Clone, Debug, Default)]
pub struct Estimate { pub x: f32, pub z: f32, pub heading: f32, pub driven: f32, last: f32, parked: f32, bias: f32 }

/// What skid steering does at a steady turn, measured with `slide_grid` as a real rover's would be: turn rate (rad/s), outward
/// slide and forward loss, both as shares of the wheels' speed. Tyres already sliding round have little grip left to hold the
/// rover against the turn, and the wheels can't feel it.
pub const SLIP: [[f32; 3]; 6] = [[0.0, 0.0, 0.0040], [0.128, 0.0005, 0.0035], [0.209, 0.0041, 0.0026], [0.41, 0.0234, 0.0021], [0.615, 0.0525, 0.0005], [0.825, 0.0883, -0.0008]];

/// `SLIP` at a turn rate: straight lines between the rows, and the last line carried on for the slide.
pub fn slip(rate: f32) -> (f32, f32) {
    let w = rate.abs();
    let k = (1..SLIP.len() - 1).find(|&k| w < SLIP[k][0]).unwrap_or(SLIP.len() - 1);
    let (a, b) = (SLIP[k - 1], SLIP[k]);
    let f = (w - a[0]) / (b[0] - a[0]);
    ((a[1] + (b[1] - a[1]) * f) * rate.signum(), a[2] + (b[2] - a[2]) * f.min(1.0))
}

impl Estimate {
    pub fn update(&mut self, s: &Senses) {
        let mean = s.wheel.iter().sum::<f32>() * 0.25 * RADIUS;
        let d = mean - self.last;
        self.last = mean;
        // Parked before setting off: whatever the turn-rate sensor reads is its own error
        // (it stops at `PARK` ticks exactly: the first ticks of real turning, averaged in, cost up to 3 degrees a minute)
        if self.parked < PARK as f32 {
            // The first second is left out: the tyres are still settling, and that turn is real
            self.parked += 1.0;
            let n = self.parked - CONTROL_HZ as f32;
            if n > 0.0 { self.bias += (s.turn - self.bias) / n; } else { self.heading += s.turn; }
            return;
        }
        let turn = s.turn - self.bias;
        let mid = self.heading + 0.5 * turn;
        self.heading += turn;
        let (slide, lost) = slip(turn * CONTROL_HZ as f32);
        let (out, d) = (d * slide, d * (1.0 - lost));
        self.x += d * libm::cosf(mid);
        self.z -= d * libm::sinf(mid);
        self.x += out * libm::sinf(mid);
        self.z += out * libm::cosf(mid);
        self.driven += d.abs();
    }
}

/// Wheel speeds [left, right] for a forward speed and a turn rate. Sliding round needs more than rolling does: `GRIP` is how much.
pub fn mix(speed: f32, turn: f32) -> [f32; 2] {
    const GRIP: f32 = 1.5;
    [(speed - turn * WHEEL_Z * GRIP) / RADIUS, (speed + turn * WHEEL_Z * GRIP) / RADIUS]
}

/// Drives to a goal, given from where it started, and steers round what the scanner sees.
pub struct Driver { pub at: Estimate, pub goal: [f32; 2], pub blind: bool, speed: f32, dir: f32, nearest: f32, since: u32, wait: u32, pub arrived: bool,
    /// Room to keep beside it beyond its half width (m). On hills also: how long to wait boxed in (s) and how far to back out
    /// (m), and the ticks spent on each
    pub room: f32, pub backs_out: Option<(f32, f32)>, boxed: u32, back: u32,
    /// How far turning slides it downhill here (m per rad turned, ahead and to the left). Zero on the flat
    pub slide: [f32; 2] }

impl Driver {
    pub fn new(goal: [f32; 2]) -> Self { Driver { at: Estimate::default(), goal, blind: false, speed: 0.0, dir: 0.0, nearest: f32::MAX, since: 0, wait: PARK, arrived: false, room: 0.14, backs_out: None, boxed: 0, back: 0, slide: [0.0; 2] } }

    /// How far it can go straight in direction `a` before something comes within its half width plus a margin.
    fn free(&self, clear: &[f32; RAYS], a: f32) -> f32 {
        let side_room = 0.51 + self.room;
        if self.blind { return REACH; }
        if self.slide != [0.0; 2] { return self.free_sliding(clear, a, side_room); }
        (0..RAYS).filter(|&k| clear[k] < REACH - 0.02).fold(REACH, |free, k| {
            let (sn, c) = libm::sincosf(ray_angle(k) - a);
            let (along, side) = (clear[k] * c, (clear[k] * sn).abs());
            if along > 0.0 && side < side_room { free.min((along - (side_room * side_room - side * side).sqrt()).max(0.0)) } else { free }
        })
    }

    /// `free` on a slope: turning to `a` first slides the rover downhill, so what it sees is moved the other way. A turn that
    /// would slide it onto something is no way at all.
    fn free_sliding(&self, clear: &[f32; RAYS], a: f32, side_room: f32) -> f32 {
        let (sa, ca) = libm::sincosf(a);
        let slid = [self.slide[0] * a.abs(), self.slide[1] * a.abs()];
        let mut free = REACH;
        for k in (0..RAYS).filter(|&k| clear[k] < REACH - 0.02) {
            let (s, c) = libm::sincosf(ray_angle(k));
            let (x, y) = (clear[k] * c - slid[0], clear[k] * s - slid[1]);
            let (near, was) = (libm::hypotf(x, y), clear[k]);
            // 0.65 m is the rover's corner as it swings round
            if near < 0.72 && near < was - 0.01 { return 0.0; }
            let (along, side) = (x * ca + y * sa, (y * ca - x * sa).abs());
            if along > 0.0 && side < side_room { free = free.min((along - (side_room * side_room - side * side).sqrt()).max(0.0)); }
        }
        free
    }

    pub fn drive(&mut self, s: &Senses) -> [f32; 2] {
        self.at.update(s);
        self.steer(&s.scan)
    }

    /// Wheel speeds from where it is (`at`) and how far off the nearest obstacle is along each ray.
    pub fn steer(&mut self, clear: &[f32; RAYS]) -> [f32; 2] {
        if self.wait > 0 { self.wait -= 1; return [0.0; 2]; }
        let (dx, dz) = (self.goal[0] - self.at.x, self.goal[1] - self.at.z);
        let left = libm::hypotf(dx, dz);
        if left < 0.15 { self.arrived = true; }
        if self.arrived { self.speed = 0.0; return [0.0; 2]; }
        // No nearer for 4 s: for the next 6 s, pick one way round and stick to it
        if left < self.nearest - 0.2 { self.nearest = left; self.since = 0; } else { self.since += 1; }
        let stuck = self.since % (10 * CONTROL_HZ) >= 4 * CONTROL_HZ;
        let (pull, stick) = if stuck { (0.2, 1.0) } else { (1.0, 0.3) };
        let goal = wrap(libm::atan2f(-dz, dx) - self.at.heading);
        // The direction that loses least: turned away from the goal, blocked ahead, or a change of mind
        let need = left.min(2.5);
        let cost = |a: f32| pull * wrap(a - goal).abs() + stick * (a - self.dir).abs() + 2.0 * (1.0 - self.free(clear, a).min(need) / need);
        let n = 80;
        let best = (0..=n).map(|k| FAN * (2.0 * k as f32 / n as f32 - 1.0)).chain((goal.abs() < FAN).then_some(goal))
            .fold((0.0, f32::MAX), |b: (f32, f32), a| { let c = cost(a); if c < b.1 { (a, c) } else { b } }).0;
        self.dir = best;
        let ahead = self.free(clear, 0.0);
        // Boxed in: back out a little the way it came, then look again
        if let Some((patience, far)) = self.backs_out {
            self.boxed = if ahead < 0.06 && best.abs() < 0.5 { self.boxed + 1 } else { 0 };
            if self.boxed as f32 > patience * CONTROL_HZ as f32 { self.boxed = 0; self.back = (far / 0.4 * CONTROL_HZ as f32) as u32; }
            if self.back > 0 { self.back -= 1; self.speed = 0.0; return mix(-0.4, 0.0); }
        }
        let ease = libm::cosf(best).max(0.0);
        let want = (0.8 * (ease * ease)).min(0.9 * (ahead - 0.05).max(0.0)).min(0.9 * left);
        self.speed += (want - self.speed).clamp(-2.0 / CONTROL_HZ as f32, 0.8 / CONTROL_HZ as f32);
        // The direction is the rover's own, so it moves as the rover turns
        let turn = (2.5 * best).clamp(-1.5, 1.5);
        self.dir -= turn / CONTROL_HZ as f32;
        mix(self.speed, turn)
    }
}

/// Posts between the start and a goal 12 m away: boxes that leave room round the start, the goal and each other.
pub fn add_course(world: &mut World, seed: u64) -> ([f32; 2], Vec<BodyId>) { add_course_on(world, seed, |_, _| 0.5) }

/// `add_course` with each post's centre at height `centre(x, z)`.
pub fn add_course_on(world: &mut World, seed: u64, centre: impl Fn(f32, f32) -> f32) -> ([f32; 2], Vec<BodyId>) {
    let mut rng = Rng::new(seed);
    let a = rng.range(-0.8, 0.8);
    let goal = [12.0 * libm::cosf(a), -12.0 * libm::sinf(a)];
    let (mut spots, mut ids): (Vec<[f32; 2]>, Vec<BodyId>) = (vec![[0.0, 0.0], goal], Vec::new());
    while ids.len() < 12 {
        let (along, side) = (rng.range(1.5, 11.0), rng.range(-2.5, 2.5));
        let p = [along * libm::cosf(a) + side * libm::sinf(a), -along * libm::sinf(a) + side * libm::cosf(a)];
        let h = rng.range(0.12, 0.25);
        let turn = rng.range(0.0, PI);
        if spots.iter().any(|q| libm::hypotf(p[0] - q[0], p[1] - q[1]) < 1.9) {
            // A crowded course can run out of room: widen it by dropping the post after enough tries
            if rng.unit() < 0.002 { break; }
            continue;
        }
        spots.push(p);
        let id = world.add_body(Isometry { pos: Vec3::new(p[0], centre(p[0], p[1]), p[1]), rot: Quat::from_rotation_y(turn) }, Velocity::default(), MassProps::infinite(), false);
        world.add_collider(id, Shape::Box { hx: h, hy: 0.5, hz: h }, material(MaterialId::Concrete));
        ids.push(id);
    }
    (goal, ids)
}

#[derive(Clone, Debug)]
pub struct Outcome { pub reached: bool, pub touched: bool, pub miss: f32, pub lost: f32, pub seconds: f32, pub posts: usize, pub hash: [u8; 32] }

impl Outcome { pub fn pass(&self) -> bool { self.reached && !self.touched && self.miss <= 0.5 } }

/// One course, at most 60 s. `each` sees the world after every control tick.
pub fn run_course(seed: u64, blind: bool, mut each: impl FnMut(&World, &Rover, &Driver)) -> Outcome {
    let mut w = World::with_capacity(32, 32);
    add_ground(&mut w);
    let (goal, posts) = add_course(&mut w, seed);
    let mut r = Rover::build(&mut w, seed);
    let mut d = Driver::new(goal);
    d.blind = blind;
    let (mut m, mut touched, mut tick) = (Motors::default(), false, 0);
    while tick < 60 * CONTROL_HZ && !touched {
        let want = d.drive(&r.sense(&w));
        for _ in 0..SUBSTEPS {
            let rate = std::array::from_fn(|k| r.wheel_rate(&w, k));
            let t = m.torque(want, rate);
            r.step(&mut w, t);
            touched |= w.last_frame_contacts.iter().any(|c| c.impulse > 0.0 && [c.a_collider, c.b_collider].iter().any(|&i| posts.contains(&w.colliders[i].body)));
        }
        tick += 1;
        each(&w, &r, &d);
        if d.arrived && w.get_body_vel(r.chassis).lin.length() < 0.01 { break; }
    }
    let (p, _) = r.truth(&w);
    Outcome {
        reached: d.arrived, touched, miss: libm::hypotf(p.x - goal[0], p.z - goal[1]), lost: libm::hypotf(p.x - d.at.x, p.z - d.at.z),
        seconds: tick as f32 / CONTROL_HZ as f32, posts: posts.len(), hash: w.step_hash(),
    }
}
