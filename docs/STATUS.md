# Status

This is a working engine, released as it stands. No support is promised.

## Known problems

- **Debug and release builds can differ.** A 20-box pile at 240 steps per second gives different hashes in debug and release builds on the same machine. Compare release builds only.
- **Very uneven stacks can topple.** A three-box stack with about a 1100 to 1 weight ratio falls over at 60 steps per second. With 1000 kg resting on 1 kg, the reported contact force is about 1% low after a second, and further off before that. Three tests in `w1_contact_test` show these and are marked as known failures. Run them with `-- --ignored`.
- **Fast swings lose a little energy at 60 steps per second:** 2.5% in 10 s for a rod dropped from horizontal, so one of the 20 accuracy benchmarks misses its limit. At 240 steps per second all 20 pass.
- **Small weights on long arms converge slowly.** An example is a 0.1 m ball on a 2 m arm. Ordinary rods and limbs aren't affected. See section 5.4 of [JOINT_ENERGY_SPEC.md](JOINT_ENERGY_SPEC.md).
- **Long chains of joints, such as a seven-joint arm, drift with the default solver** when they run without feedback. `World::set_joint_direct(true)` fixes it and is off by default. It doesn't cover closed loops, costs more when the chain touches things, and hasn't been compared between Windows and Linux. See [ROBOT_ARM.md](ROBOT_ARM.md).
- **Parked on a slope, a body can creep.** A rover across a 15 degree slope crept 8 mm a second with 16 velocity passes and stopped with 64. See [ROVER.md](ROVER.md).
- **The rover's sense of position misses its limit** in 1 of 20 scored drives over hills (3.13% against 3%).
- **Far from the origin, precision drops.** Positions are 32-bit. Jointed bodies hundreds of metres out gain or lose energy at high step rates.
- **Weak gravity is untested.** The rules for bouncing, sleeping and friction assume Earth's gravity. Stacking also assumes one "up" direction for the whole world, so stacks around a small planet won't hold properly.
- **Some gravity fields have no tests in a running world:** point mass, layered planet and several masses together. The C interface can't set gravity fields.

## Not checked

- **ARM processors,** including Apple silicon and phones. Only x86-64 has been measured.
- **Other vector paths in the `glam` maths library.** Its scalar path is known to give different results.

## Ideas that were planned but not built

- Gravity thresholds that scale with the local gravity, and an "up" direction for each contact.
- A vehicle step in the C interface.
- Ragdoll support in the C interface.
