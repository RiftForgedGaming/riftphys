# A rover that drives itself

A four-wheel rover has to reach a goal 12 m away past 12 posts it hasn't seen before. Its driver reads only simulated sensors and is written by hand, not learned.
**Everything here is simulation. Nothing here says a real rover would do the same.** The code is `crates/riftphys-robotics`.

```
cargo test --release -p riftphys-robotics -- --nocapture                # the body tests and the practice courses
cargo test --release -p riftphys-robotics -- --ignored --nocapture      # the scored drives and unseen courses
```

The second command ends in a failure, and should: H2 below misses its limit by one drive. These courses were unseen when the driver was finished. Anyone who tunes
against them should score on new seeds.

## The rover

- **Body:** 20 kg box, four 1 kg rubber ball-tyres (0.15 m radius) on motor hinges, 12 N m a wheel, squashy tyres (about 1.2 mm), no springs, steered by driving the two sides at
  different speeds. 240 steps a second, (16, 6) iterations, driver at 60 Hz. Ball tyres touch at a point, so tyre width isn't modelled.
- **Sensors, all it is allowed to use:** wheel angle (2,048 marks a turn), turn rate (0.005 rad/s noise, up to 0.0005 rad/s constant error), and a 61-ray
  range scanner over 240 degrees, 6 m reach, 1 cm noise. The driver's code takes a `Senses` value and can't reach the world.

Limits fixed 2026-12-14, before the first run:

| # | Test | Pass limit |
|---|---|---|
| R1 | Body: parked 5 s; driven straight 5 s at 1 m/s; the same episode twice | moves less than 1 mm; speed within 2% of wheel speed, less than 5 cm off line; same world hash |
| R2 | Sensing: 20 random 60 s drives without obstacles | its own position estimate ends within 2% of the distance driven, and its heading within 3 degrees, in every drive |
| R3 | Autonomy: 100 held-out courses (seeds 9000 to 9099), 12 m to the goal, 12 random posts | the centre ends within 0.5 m of the goal, touching nothing, in at least 90 |
| R3 control | The same courses with the range scanner switched off | must do clearly worse (below 70), or the courses prove nothing |

Tuning uses seeds 1 to 99 only. The held-out seeds run once per finished driver, and every run is reported.

### Result, 2026-12-14 08:30: R1 to R3 pass

| # | Measured |
|---|---|
| R1 | parked 0.27 mm; 0.996 m/s against 1.000 m/s of wheel speed; 0.3 mm off line; replay identical |
| R2 | 20 fresh drives of about 38 m: position within 0.44%, heading within 1.0 degree |
| R3 | **100 of 100 held-out courses**, run once, mean 21.0 s. Scanner off: 1 of 100 |

**R2 failed four times first** (once on each of seeds 100 to 119, 300 to 319, 400 to 419 and 500 to 519; worst 3.24%, and 3.13 degrees). Each fix was
checked on used seeds and then run on fresh ones; no limit moved. The held-out courses were opened only after everything else passed. Causes found:
- **Rigid tyres:** with four rigid contacts the weight can settle on one diagonal pair and stay there, so the rover slid 3 to 4 times as far in turns as its
  table said. Tyres that squash about 1.2 mm fixed it. Any four-legged or four-wheeled body in RiftPhys with rigid feet can do this.
- **Sensor drift:** it is now measured while parked, and stops being measured when the rover sets off.

**Not shown here (slopes and rough ground are tested below):** moving obstacles, dead ends, real tyres, or a learned driver. The floor is flat and the posts stand still.

## The rover on slopes and rough ground

Same rover, same motors, joint solver as before (the direct solve stays off).
64 velocity passes instead of 16, changed after the first run (see the result).

- **Ground:** rolling hills 5 to 9 m long, steepest slope between 8 and 15 degrees by seed, with bumps up to 3 cm high every 25 cm on top. Level for 0.7 m round the
  start. Posts stand upright on it.
- **Sensors added:** turn rate about all three axes, a tilt sensor (which way is up, 0.005 rad noise; a real one is also disturbed by acceleration, and this one isn't),
  and two more scanner layers, 5 degrees down and 5 degrees up. On a hill the level scanner sees the ground ahead and can't tell it from a post. A post is at the
  same distance in two layers; a slope isn't.

Limits fixed 2026-12-14 before the first run:

| # | Test | Pass limit |
|---|---|---|
| H1 | On a plain 15 degree slope: hold still 5 s; climb, descend and cross at 0.6 m/s | rolls less than 5 cm and ends below 2 mm/s; speed within 5% of wheel speed; less than 10 cm sideways in 3 m; replays exactly |
| H2 | 20 random 60 s drives over hills, no posts | position within 3% of the distance driven, heading within 5 degrees, every drive |
| H3 | 100 held-out courses (seeds 9100 to 9199), 12 m, 12 posts, 60 s | centre ends within 0.5 m of the goal, touching no post and not tipping over, in at least 90 |
| H3 controls | same courses with the scanners off, and with the flat-ground driver | each below 70, or the hills prove nothing |
| H4 | Flat ground as before | R1, R2 and the 80 tuning courses give the same output, line for line |

Practice uses seeds 1 to 99 for courses and 100 to 199 for drives; H2 is scored on 700 to 719. Held-out courses run once per finished driver, and every run is reported.

### Result, 2026-12-14 11:20: H1, H3 and H4 pass, H2 fails by one drive

| # | Measured |
|---|---|
| H1 | holds still to 1.7 mm in 5 s, ends at 0.34 mm/s or less; drives at 99.4% of wheel speed; at most 4.1 mm sideways; replays exactly |
| H2 | **FAILS**: 19 of 20 drives within 3%; seed 703 is off by 3.13%. Median about 1.2%. Heading at worst 1.23 degrees |
| H3 | **94 of 100 unseen courses**, opened once, mean 26.2 s. Failures: 4 touched a post, 2 ran out of time (one of them 7 cm from the goal, where it never counted itself as arrived). None tipped |
| H3 controls | scanners off 5 of 100; the flat-ground driver 65 of 100 |
| H4 | same output line for line |

Changed while practising, all before the scored runs; no limit moved:
- **64 velocity passes, not 16.** Parked across a 15 degree slope, 16 passes let the rover creep 8.3 mm/s sideways, because wheels and ground hadn't settled. The
  direct joint solve doesn't help: contacts aren't part of it. Anything that must stand still on a slope in RiftPhys needs this many, or a solver that covers contacts.
- **Sliding in turns.** Scrubbing round uses up the tyres' grip, so the rover slides downhill as it turns, and its wheels can't feel it. It now works the slide out
  from its tilt and turn sensors (table measured on practice drives 100 to 119) and expects it before turning beside a post.
- **Landmarks.** Posts it has seen before correct its position. H2 has no posts, so it gets no help there; on the practice courses the error at the end is 10 cm (median).
- It backs out 30 cm when boxed in. A wider berth round posts was tried and was worse (47 of 60).

**Not shown:** steeper than 15 degrees, loose or wet ground, steps, moving obstacles, a tilt sensor disturbed by acceleration, real tyres, or a learned driver.
