// SPDX-License-Identifier: Apache-2.0
//! The OpenArm V1 left arm in RiftPhys, for the comparison with MuJoCo (docs/ROBOT_ARM.md).
//!
//!     riftphys-openarm arm.json cases.json out.json [--iters 96,6]
//!
//! tools/parity/openarm_mujoco.py writes the arm and the cases, runs MuJoCo and scores both.

use riftphys_core::{BodyId, Isometry, JointId, Mat3, Quat, Vec3, Velocity};
use riftphys_geom::MassProps;
use riftphys_world::world::World;
use serde::{Deserialize, Serialize};

const N: usize = 7;
const HZ: usize = 240;
const DT: f32 = 1.0 / HZ as f32;
const G: f32 = 9.81;

#[derive(Deserialize)]
struct Link { m: f32, c: [f32; 3], i: [[f32; 3]; 3] }

/// The arm at its zero pose in world axes; each link is given about its joint's point.
#[derive(Deserialize)]
struct ArmFile {
    point: [[f32; 3]; N], axis: [[f32; 3]; N], links: Vec<Link>,
    ia: [f32; N], fv: [f32; N], fc: [f32; N], limit: [f32; N], kp: [f32; N], kd: [f32; N],
}

#[derive(Deserialize)]
struct Accel { q: [f32; N], torque: [f32; N] }
#[derive(Deserialize)]
struct Blind { q: [f32; N], torque: Vec<[f32; N]> }
#[derive(Deserialize)]
struct Loop { q: [f32; N], r#ref: Vec<[f32; N]>, refd: Vec<[f32; N]> }
#[derive(Deserialize)]
struct Cases { accel: Vec<Accel>, blind: Vec<Blind>, r#loop: Vec<Loop> }

#[derive(Serialize)]
struct Out { accel: Vec<[f32; N]>, blind: Vec<Vec<[f32; N]>>, r#loop: Vec<Vec<[f32; 3]>>, gap: f32 }

struct Arm<'a> { a: &'a ArmFile, w: World, links: [BodyId; N + 1], joints: [JointId; N], frames: [(Vec3, Vec3); N], axis: [Vec3; N], q: [f32; N] }

impl<'a> Arm<'a> {
    /// At rest at `q`. Without `passive` the joints have motor inertia only.
    fn new(a: &'a ArmFile, q: [f32; N], (velocity, position, direct): (u32, u32, bool), passive: bool) -> Self {
        let mut w = World::with_capacity(N + 1, N + 1);
        w.set_gravity(Vec3::new(0.0, 0.0, -G));
        w.set_solver_iterations(velocity, position);
        w.set_joint_direct(direct);
        let mut links = [w.add_body(Isometry { pos: Vec3::ZERO, rot: Quat::IDENTITY }, Velocity::default(), MassProps::infinite(), false); N + 1];
        let axis = a.axis.map(Vec3::from_array);
        let point = a.point.map(Vec3::from_array);
        let centre: [Vec3; N] = std::array::from_fn(|j| Vec3::from_array(a.links[j].c));
        let (mut p, mut rot) = (Vec3::ZERO, Quat::IDENTITY);
        for j in 0..N {
            p += rot * (point[j] - if j > 0 { point[j - 1] } else { Vec3::ZERO });
            rot = (rot * Quat::from_axis_angle(axis[j], q[j])).normalize();
            let l = &a.links[j];
            let inertia = Mat3::from_cols(l.i[0].into(), l.i[1].into(), l.i[2].into());
            let mp = MassProps { mass: l.m, inv_mass: 1.0 / l.m, inertia };
            links[j + 1] = w.add_body(Isometry { pos: p + rot * centre[j], rot }, Velocity::default(), mp, true);
            w.set_body_sleep_allowed(links[j + 1], false);
        }
        // Where each joint sits in its parent and in its child (from their centres of mass)
        let frames: [(Vec3, Vec3); N] = std::array::from_fn(|j| (point[j] - if j > 0 { point[j - 1] + centre[j - 1] } else { Vec3::ZERO }, -centre[j]));
        let joints = std::array::from_fn(|j| {
            let turn = Quat::from_rotation_arc(Vec3::X, axis[j].normalize());
            let id = w.add_hinge_joint(links[j], links[j + 1], Isometry { pos: frames[j].0, rot: turn }, Isometry { pos: frames[j].1, rot: turn }, 0);
            if passive { w.set_d6_damping(id, true, 0, a.fv[j], a.fc[j]); }
            w.set_d6_armature(id, 0, a.ia[j]);
            id
        });
        Arm { a, w, links, joints, frames, axis, q }
    }

    /// Joint `j`'s axis in the world.
    fn axis(&self, j: usize) -> Vec3 { self.w.get_body_pose(self.links[j]).rot * self.axis[j] }

    fn rate(&self, j: usize) -> f32 {
        (self.w.get_body_vel(self.links[j + 1]).ang - self.w.get_body_vel(self.links[j]).ang).dot(self.axis(j))
    }

    /// The torque that holds the arm still against gravity.
    fn gravity(&self) -> [f32; N] {
        std::array::from_fn(|j| {
            let b = self.w.get_body_pose(self.links[j + 1]);
            let p = b.pos + b.rot * self.frames[j].1;
            let load = (j..N).fold(Vec3::ZERO, |s, k| s + (self.w.get_body_pose(self.links[k + 1]).pos - p).cross(Vec3::new(0.0, 0.0, -G * self.a.links[k].m)));
            -load.dot(self.axis(j))
        })
    }

    fn step(&mut self, torque: &[f32; N]) {
        for j in 0..N {
            let t = self.axis(j) * torque[j] * DT;
            self.w.apply_torque(self.links[j + 1], t);
            if j > 0 { self.w.apply_torque(self.links[j], -t); }
        }
        self.w.step(DT);
        for j in 0..N {
            let r = self.w.get_joint_relative_rot(self.joints[j]).expect("joint");
            let now = 2.0 * (if r.w < 0.0 { -r.x } else { r.x }).atan2(r.w.abs());
            let turn = 2.0 * std::f32::consts::PI;
            self.q[j] = now + turn * ((self.q[j] - now) / turn).round();
        }
    }

    /// The widest gap between a joint's two halves (m).
    fn gap(&self) -> f32 {
        (0..N).map(|j| {
            let (p, c) = (self.w.get_body_pose(self.links[j]), self.w.get_body_pose(self.links[j + 1]));
            ((p.pos + p.rot * self.frames[j].0) - (c.pos + c.rot * self.frames[j].1)).length()
        }).fold(0.0, f32::max)
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    assert!(args.len() >= 3, "see the top of openarm.rs");
    let it: Vec<u32> = args.iter().position(|x| x == "--iters").map_or("96,6", |k| args[k + 1].as_str()).split(',').map(|x| x.parse().expect("--iters")).collect();
    let iters = (it[0], it[1], args.iter().any(|x| x == "--direct"));
    let read = |k: usize| std::fs::read_to_string(&args[k]).expect("cannot read the file");
    let a: ArmFile = serde_json::from_str(&read(0)).expect("bad arm");
    let c: Cases = serde_json::from_str(&read(1)).expect("bad cases");
    let accel = c.accel.iter().map(|k| {
        let mut arm = Arm::new(&a, k.q, iters, false);
        arm.step(&k.torque);
        std::array::from_fn(|j| arm.rate(j) / DT)
    }).collect();
    let blind = c.blind.iter().map(|k| {
        let mut arm = Arm::new(&a, k.q, iters, true);
        k.torque.iter().enumerate().filter_map(|(n, t)| { arm.step(t); [HZ / 2, HZ].contains(&(n + 1)).then_some(arm.q) }).collect()
    }).collect();
    let t0 = std::time::Instant::now();
    let (mut gap, mut steps) = (0.0f32, 0);
    let paths = c.r#loop.iter().map(|k| {
        let mut arm = Arm::new(&a, k.q, iters, true);
        k.r#ref.iter().zip(&k.refd).map(|(r, rd)| {
            let g = arm.gravity();
            let t = std::array::from_fn(|j| (a.kp[j] * (r[j] - arm.q[j]) + a.kd[j] * (rd[j] - arm.rate(j)) + g[j]).clamp(-a.limit[j], a.limit[j]));
            arm.step(&t);
            gap = gap.max(arm.gap());
            steps += 1;
            arm.w.get_body_pose(arm.links[N]).pos.to_array()
        }).collect()
    }).collect();
    println!("iterations and direct solve {iters:?}: {:.2} ms per simulated second under control", t0.elapsed().as_secs_f64() * 1e3 * HZ as f64 / steps as f64);
    std::fs::write(&args[2], serde_json::to_string(&Out { accel, blind, r#loop: paths, gap }).unwrap()).expect("cannot write");
}
