// SPDX-License-Identifier: Apache-2.0
//! Drop a box on a floor, then print where it rests and the hash of the final state.
//!
//!     cargo run --release -p riftphys-world --example falling_box
use riftphys_core::{Isometry, Quat, Vec3, Velocity};
use riftphys_geom::{MassProps, Shape};
use riftphys_materials::materials::{material, MaterialId};
use riftphys_world::world::World;

fn main() {
    let at = |x, y, z| Isometry { pos: Vec3::new(x, y, z), rot: Quat::IDENTITY };
    let mut w = World::with_capacity(8, 8);
    w.set_gravity(Vec3::new(0.0, -9.81, 0.0));

    let floor = w.add_body(at(0.0, -0.5, 0.0), Velocity::default(), MassProps::infinite(), false);
    w.add_collider(floor, Shape::Box { hx: 10.0, hy: 0.5, hz: 10.0 }, material(MaterialId::Concrete));

    let half = Vec3::new(0.1, 0.1, 0.1);
    let cube = w.add_body(at(0.0, 1.0, 0.0), Velocity::default(), MassProps::from_box_density(half, 500.0), true);
    w.add_collider(cube, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(MaterialId::Wood));

    for _ in 0..480 {
        w.step(1.0 / 240.0);
    }
    let hash: String = w.step_hash().iter().map(|b| format!("{b:02x}")).collect();
    println!("cube centre y = {:.4} m (resting height is 0.1 m)\nstate hash {hash}", w.get_body_pose(cube).pos.y);
}
