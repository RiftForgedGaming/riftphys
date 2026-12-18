// SPDX-License-Identifier: Apache-2.0
// Read-only joint and body settings: what the setters left, read back unchanged, so a check can
// show that nothing hidden (a drive, a damper, a force model, a balance controller) holds a body up.
use riftphys_articulation::bodies::{D6Drive, JointKind};
use riftphys_core::{Isometry, Quat, Vec3, Velocity};
use riftphys_geom::MassProps;
use riftphys_world::world::World;

fn iso(pos: Vec3) -> Isometry { Isometry { pos, rot: Quat::IDENTITY } }

#[test]
fn joint_and_body_settings_read_back() {
    let mut w = World::with_capacity(4, 4);
    let pin = w.add_body(iso(Vec3::ZERO), Velocity::default(), MassProps::infinite(), false);
    let mp = MassProps::from_box_density(Vec3::new(0.5, 0.025, 0.025), 1000.0);
    let rod = w.add_body(iso(Vec3::new(0.5, 0.0, 0.0)), Velocity::default(), mp, true);
    let j = w.add_hinge_joint(pin, rod, iso(Vec3::ZERO), iso(Vec3::new(-0.5, 0.0, 0.0)), 2);

    // As built: no drive, no damping or friction on any axis, no force model, no controller.
    for angular in [false, true] {
        for axis in 0..3 {
            assert!(w.joint_drive(j, angular, axis).is_none());
            assert_eq!(w.joint_damping(j, angular, axis), Some((0.0, 0.0)));
        }
    }
    assert!(!w.body_has_extra_accel(rod));
    assert_eq!(w.balance_controllers_on(rod), 0);

    // Set, then read back exactly.
    let drive = D6Drive { target: 0.3, kp: 40.0, kd: 2.0, max_impulse: 5.0, vel_mode: false };
    w.set_d6_drive_r(j, 2, Some(drive));
    w.set_d6_damping(j, true, 2, 1.5, 0.25);
    w.set_d6_damping(j, false, 0, 0.5, 0.0);
    let d = w.joint_drive(j, true, 2).expect("drive set");
    assert_eq!((d.target, d.kp, d.kd, d.max_impulse, d.vel_mode), (0.3, 40.0, 2.0, 5.0, false));
    assert_eq!(w.joint_damping(j, true, 2), Some((1.5, 0.25)));
    assert_eq!(w.joint_damping(j, false, 0), Some((0.5, 0.0)));
    assert!(w.joint_drive(j, true, 0).is_none());
    assert!(matches!(w.joint_kind(j), Some(JointKind::D6(_))));

    // Out of range: None, never a panic.
    assert!(w.joint_drive(j, true, 3).is_none());
    assert!(w.joint_damping(j, true, 3).is_none());
    assert!(w.joint_kind(riftphys_core::JointId(99)).is_none());

    // Clearing the drive reads back as none.
    w.set_d6_drive_r(j, 2, None);
    assert!(w.joint_drive(j, true, 2).is_none());

    // A force model on the body shows.
    w.set_body_accel(rod, None, None, 0.1, 0.0, None);
    assert!(w.body_has_extra_accel(rod));
    assert!(!w.body_has_extra_accel(pin));
}

/// A box dropped onto a box resting on the floor: the bounce pass's support rows push the lower
/// box up through the floor contacts. With `support_impulse` counted, the two boxes' vertical
/// momentum change matches gravity plus the floor's reported impulses; without it, it doesn't.
#[test]
fn support_impulse_closes_the_momentum_account_on_a_bounce() {
    use riftphys_geom::Shape;
    use riftphys_materials::materials::{material, MaterialId};
    let (g, m, hz) = (9.81f32, 2.0f32, 60.0f32);
    let dt = 1.0 / hz;
    let mut w = World::with_capacity(8, 8);
    w.set_gravity(Vec3::new(0.0, -g, 0.0));
    let floor = w.add_body(iso(Vec3::new(0.0, -0.5, 0.0)), Velocity::default(), MassProps::infinite(), false);
    w.add_collider(floor, Shape::Box { hx: 50.0, hy: 0.5, hz: 50.0 }, material(MaterialId::Concrete));
    let half = Vec3::new(0.2, 0.1, 0.2);
    let add_box = |w: &mut World, y: f32| {
        let mp = MassProps::from_box_density(half, m / (8.0 * half.x * half.y * half.z));
        let b = w.add_body(iso(Vec3::new(0.0, y, 0.0)), Velocity::default(), mp, true);
        w.add_collider(b, Shape::Box { hx: half.x, hy: half.y, hz: half.z }, material(MaterialId::Aluminum));
        w.set_body_sleep_allowed(b, false);
        b
    };
    let low = add_box(&mut w, 0.1);
    for _ in 0..hz as usize { w.step(dt); }
    let top = add_box(&mut w, 1.3);

    let (mut support_steps, mut worst_with, mut worst_without) = (0usize, 0.0f32, 0.0f32);
    for _ in 0..(0.8 * hz) as usize {
        let p0 = m * (w.get_body_vel(low).lin.y + w.get_body_vel(top).lin.y);
        w.step(dt);
        let p1 = m * (w.get_body_vel(low).lin.y + w.get_body_vel(top).lin.y);
        let (mut floor_j, mut floor_sup, mut any_sup) = (0.0f32, 0.0f32, 0.0f32);
        for c in &w.last_frame_contacts {
            let (ba, bb) = (w.colliders[c.a_collider].body, w.colliders[c.b_collider].body);
            assert!(c.support_impulse >= 0.0 && c.support_impulse.is_finite());
            any_sup += c.support_impulse;
            // The impulse on the box side of a floor contact (reported impulses are on B)
            let s = if ba == floor { 1.0 } else if bb == floor { -1.0 } else { continue };
            floor_j += s * (c.normal * c.impulse + c.tangent_impulse).y;
            floor_sup += s * c.normal.y * c.support_impulse;
        }
        let st = w.last_bounce_stats();
        if st.support_rows == 0 { assert_eq!(any_sup, 0.0, "support impulse with no support rows"); }
        else if any_sup > 0.0 { support_steps += 1; }
        let gravity = -2.0 * m * g * dt;
        let without = (p1 - p0 - gravity - floor_j).abs();
        let with = (p1 - p0 - gravity - floor_j - floor_sup).abs();
        if st.support_rows > 0 {
            println!("support step: dp {:+.4}, floor impulse {:+.4}, support {:+.4}, residual without {:.4}, with {:.4}", p1 - p0, floor_j, floor_sup, without, with);
        }
        worst_with = worst_with.max(with);
        worst_without = worst_without.max(without);
    }
    println!("steps with support impulse: {support_steps}; worst residual without {worst_without:.4} N s, with {worst_with:.4} N s");
    assert!(support_steps > 0, "the drop never used a support row");
    assert!(worst_with < 1e-3 * (1.0 + worst_without), "momentum not accounted for: {worst_with} N s");
}
