// SPDX-License-Identifier: Apache-2.0
// docs/JOINT_DIRECT_SPEC.md J2 to J4: the direct solve of jointed trees.
use riftphys_core::{Isometry, Quat, Vec3, Velocity};
use riftphys_geom::MassProps;
use riftphys_world::world::World;
use riftphys_core::BodyId;

const DT: f32 = 1.0 / 240.0;
fn iso(pos: Vec3) -> Isometry { Isometry { pos, rot: Quat::IDENTITY } }
fn link(half: Vec3, mass: f32) -> MassProps { MassProps::from_box_density(half, mass / (8.0 * half.x * half.y * half.z)) }

/// 20 hinged links of 1 kg held out level from a fixed point, axes turning between y and z, with
/// damping, friction and motor inertia on some, and 100 kg at the end. `closed` pins the end too.
fn chain(direct: bool, velocity: u32, closed: bool) -> (World, Vec<BodyId>) {
    let mut w = World::with_capacity(24, 24);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));
    w.set_solver_iterations(velocity, 6);
    w.set_joint_direct(direct);
    w.set_record_predicted(true);
    let mut all = vec![w.add_body(iso(Vec3::ZERO), Velocity::default(), MassProps::infinite(), false)];
    for k in 0..20 {
        let m = if k == 19 { 100.0 } else { 1.0 };
        let b = w.add_body(iso(Vec3::new(0.1 + 0.2 * k as f32, 0.0, 0.0)), Velocity::default(), link(Vec3::new(0.1, 0.03, 0.03), m), true);
        w.set_body_sleep_allowed(b, false);
        let from = if k == 0 { Vec3::ZERO } else { Vec3::new(0.1, 0.0, 0.0) };
        let axis = 1 + k % 2;
        let j = w.add_hinge_joint(all[k], b, iso(from), iso(Vec3::new(-0.1, 0.0, 0.0)), axis);
        if k % 3 == 0 { w.set_d6_damping(j, true, axis, 0.5, 0.2); }
        if k % 4 == 0 { w.set_d6_armature(j, axis, 0.05); }
        all.push(b);
    }
    if closed {
        let pin = w.add_body(iso(Vec3::new(4.0, 0.0, 0.0)), Velocity::default(), MassProps::infinite(), false);
        w.add_hinge_joint(all[20], pin, iso(Vec3::new(0.1, 0.0, 0.0)), iso(Vec3::ZERO), 2);
    }
    (w, all)
}

fn run(direct: bool, velocity: u32, closed: bool) -> (f32, Vec<u32>) {
    let (mut w, all) = chain(direct, velocity, closed);
    let mut worst = 0.0f32;
    for _ in 0..200 { w.step(DT); worst = worst.max(w.last_joint_error()); }
    let bits = all.iter().flat_map(|&b| {
        let (p, v) = (w.get_body_pose(b), w.get_body_vel(b));
        [p.pos.x, p.pos.y, p.pos.z, p.rot.x, p.rot.y, p.rot.z, p.rot.w, v.lin.x, v.lin.y, v.lin.z, v.ang.x, v.ang.y, v.ang.z].map(f32::to_bits)
    }).collect();
    (worst, bits)
}

#[test]
fn j2_long_chain_settles_in_one_pass() {
    let (on, off) = (run(true, 1, false).0, run(false, 1, false).0);
    println!("worst joint error, one pass: direct {on:e}, sweeps {off:e}; sweeps x 96 {:e}; direct x 4 {:e}", run(false, 96, false).0, run(true, 4, false).0);
    assert!(off > 1e-4);
    assert!(on <= 1e-4, "{on:e}");
}

#[test]
fn j3_closed_loop_keeps_the_sweeps() {
    assert_eq!(run(true, 16, true).1, run(false, 16, true).1);
    assert_ne!(run(true, 16, false).1, run(false, 16, false).1);
}

#[test]
fn j4_repeats_bit_for_bit() { assert_eq!(run(true, 4, false).1, run(true, 4, false).1); }
