//! Units that turn on the move: a kind set to [`Turning::Driving`] keeps the
//! speed it is asked for while it turns, so it drives an arc, and stands to
//! turn only while the turn it still has to make is more than its pivot.
//!
//! The ground here is open and so large that no unit comes near its edge. The
//! kinds are [`turning_kinds`] and the pivots [`pivots`].

use super::support::*;

/// The side of the ground, in millimetres.
const SIDE: i32 = 4_000 * M;

/// How many ticks of wishes a scripted unit is driven through.
const SCRIPT_TICKS: usize = 4_000;

/// A square of open ground as one polygon, its lower left corner at `corner`,
/// and the place in the middle of it.
fn ground(corner: Point) -> (NavMesh, Location) {
    let at = |x: i32, y: i32| p(corner.x + x, corner.y + y);
    let corners = [at(0, 0), at(SIDE, 0), at(SIDE, SIDE), at(0, SIDE)];
    let mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
    let middle = standing(&mesh, at(SIDE / 2, SIDE / 2));
    (mesh, middle)
}

/// The turn that is left from `heading` to `toward`, the short way round, in
/// angle units.
fn turn_left(heading: Angle, toward: Angle) -> u32 {
    let round = toward.0.wrapping_sub(heading.0);
    round.min(round.wrapping_neg())
}

/// The way a unit asked for `want` wants to go: the way of `want`, or the way
/// it faces if `want` is zero.
fn way_of(want: Velocity, heading: Angle) -> Angle {
    Angle::of(i64::from(want.x), i64::from(want.y)).unwrap_or(heading)
}

#[test]
fn a_driving_unit_stands_while_the_turn_left_is_more_than_its_pivot() {
    let (mesh, start) = ground(p(0, 0));
    let (mut cases, mut stood) = (0, 0);
    for (kind, limits) in turning_kinds() {
        for (name, pivot) in pivots() {
            let limits = limits.driving(pivot);
            for k in 0..64_u32 {
                // k 64ths of a turn: a 64th is 2^26.
                let want = Velocity::of(Angle(k << 26), limits.top_speed);
                let toward = way_of(want, Angle::ZERO);
                let mut mover = Mover::new(start, Angle::ZERO);
                let rest = mover.exact();
                // A half turn at most, and a tick to spare.
                let most = Angle::HALF.0 / limits.turn.0 + 2;
                let mut moved = false;
                for tick in 1..=most {
                    let why = format!("{kind}, {name}, direction {k}, tick {tick}");
                    let before = turn_left(mover.heading, toward);
                    let velocity = mover.step(&mesh, &limits, want);
                    let left = turn_left(mover.heading, toward);
                    assert_eq!(left, before.saturating_sub(limits.turn.0), "{why}");
                    if left > pivot.0 {
                        assert_eq!(
                            (mover.speed, velocity, mover.exact()),
                            (0, Velocity::ZERO, rest),
                            "{why}"
                        );
                        stood += 1;
                    } else {
                        assert!(mover.speed > 0, "{why}");
                        assert_ne!(mover.exact(), rest, "{why}");
                        moved = true;
                        break;
                    }
                }
                assert!(moved, "{kind}, {name}, direction {k} never moved");
                cases += 1;
            }
        }
    }
    assert_eq!(cases, 3 * 3 * 64);
    assert!(stood > 0);
}

#[test]
fn a_driving_unit_moves_when_the_turn_left_is_its_pivot_and_stands_at_one_unit_more() {
    let (mesh, start) = ground(p(0, 0));
    for (kind, limits) in turning_kinds() {
        // A quarter turn to either side is exact, and after one tick a quarter
        // turn less `turn` is left.
        let left = Angle::QUARTER.0 - limits.turn.0;
        for direction in [Angle::QUARTER, -Angle::QUARTER] {
            let want = Velocity::of(direction, limits.top_speed);
            let first_tick = |pivot: u32| {
                let mut mover = Mover::new(start, Angle::ZERO);
                mover.step(&mesh, &limits.driving(Angle(pivot)), want);
                assert_eq!(turn_left(mover.heading, direction), left);
                mover.speed
            };
            assert_eq!(first_tick(left), limits.accel, "{kind}, {direction:?}");
            assert_eq!(first_tick(left - 1), 0, "{kind}, {direction:?}");
        }
    }
}

#[test]
fn a_driving_unit_with_a_pivot_of_a_half_turn_never_stands() {
    let (mesh, start) = ground(p(0, 0));
    for (kind, limits) in turning_kinds() {
        let limits = limits.driving(Angle::HALF);
        for k in 0..64_u32 {
            let want = Velocity::of(Angle(k << 26), limits.top_speed);
            let mut mover = Mover::new(start, Angle::ZERO);
            let rest = mover.exact();
            mover.step(&mesh, &limits, want);
            assert_eq!(mover.speed, limits.accel, "{kind}, direction {k}");
            assert_ne!(mover.exact(), rest, "{kind}, direction {k}");
        }
    }
}

#[test]
fn a_driving_unit_drives_an_arc_of_its_speed_over_its_turn_rate() {
    let (mesh, start) = ground(p(0, 0));
    for (kind, limits) in turning_kinds() {
        let limits = limits.driving(Angle::HALF);
        let mut mover = Mover::new(start, Angle::ZERO);
        // Asked each tick for top speed a quarter turn to its left.
        let step = |mover: &mut Mover| {
            let want = Velocity::of(mover.heading + Angle::QUARTER, limits.top_speed);
            mover.step(&mesh, &limits, want);
        };
        for _ in 0..=limits.top_speed / limits.accel {
            step(&mut mover);
        }

        // One full turn at top speed. The wish is rounded to the micrometre
        // on each axis, so its speed can be 1 short of the top speed.
        let one_turn = (1_u64 << 32).div_ceil(u64::from(limits.turn.0));
        let (mut low, mut high) = (mover.exact(), mover.exact());
        for tick in 0..one_turn {
            let heading = mover.heading;
            step(&mut mover);
            assert!(mover.speed + 1 >= limits.top_speed, "{kind}, tick {tick}");
            assert_eq!(mover.heading, heading + limits.turn, "{kind}, tick {tick}");
            let (x, y) = mover.exact();
            low = (low.0.min(x), low.1.min(y));
            high = (high.0.max(x), high.1.max(y));
        }

        // The speed over the turn in radians a tick, in micrometres:
        // 683_565_276 is 2^32 / 2π.
        let radius = i64::from(limits.top_speed) * 683_565_276 / i64::from(limits.turn.0);
        for measured in [(high.0 - low.0) / 2, (high.1 - low.1) / 2] {
            assert!(
                (measured - radius).abs() * 50 <= radius,
                "{kind}: a radius of {measured} um, not {radius} um"
            );
        }
    }
}

/// A wish for each tick: a direction and a speed, held for up to 3 s at a
/// time. The speed is nothing, part of the top speed, the top speed, or twice
/// it.
fn wishes(seed: u64, top_speed: u32) -> Vec<Velocity> {
    let mut rng = Rng(seed);
    let mut wishes = Vec::new();
    while wishes.len() < SCRIPT_TICKS {
        let direction = Angle((rng.below(1 << 16) as u32) << 16);
        let speed = match rng.below(6) {
            0 => 0,
            1 => rng.below(top_speed as usize) as u32,
            2 => 2 * top_speed,
            _ => top_speed,
        };
        let held = 1 + rng.below(60);
        let want = Velocity::of(direction, speed);
        wishes.extend(std::iter::repeat_n(want, held));
    }
    wishes.truncate(SCRIPT_TICKS);
    wishes
}

/// Where a unit was, in micrometres, which way it faced and how fast it went
/// at the end of a tick.
type After = ((i64, i64), Angle, u32);

/// A unit driven through a script of wishes.
struct Driven {
    trace: Vec<After>,
    /// The ticks on which the unit had to stand for its pivot, and had more
    /// speed than it can lose in a tick.
    braked_to_stand: usize,
}

/// Drives a unit of `limits`, which drives through its turns, through `wishes`
/// from the middle of the ground whose corner is `corner`. Every tick it checks
/// what the suite's harness checks of a unit's speed, heading and step, and
/// that the speed is the one the rule gives.
fn drive(corner: Point, limits: &Kinematics, wishes: &[Velocity]) -> Driven {
    let Turning::Driving { pivot } = limits.turning else {
        panic!("the unit does not drive");
    };
    let (mesh, start) = ground(corner);
    let mut mover = Mover::new(start, Angle::ZERO);
    let mut driven = Driven {
        trace: Vec::new(),
        braked_to_stand: 0,
    };
    for (tick, &want) in wishes.iter().enumerate() {
        let (was, speed, heading) = (mover.exact(), mover.speed, mover.heading);
        let moved = mover.step(&mesh, limits, want);
        let exact = mover.exact();

        assert!(
            mesh.nearest(mover.at.point, 2).is_some(),
            "tick {tick}: left the ground at {:?}",
            mover.at.point
        );
        assert!(
            mover.speed <= limits.top_speed,
            "tick {tick}: speed {} is over the top speed",
            mover.speed
        );
        assert!(
            mover.speed <= speed.saturating_add(limits.accel)
                && mover.speed.saturating_add(limits.brake) >= speed,
            "tick {tick}: speed went from {speed} to {}",
            mover.speed
        );
        assert!(
            heading.between(mover.heading).unsigned_abs() <= u64::from(limits.turn.0),
            "tick {tick}: heading went from {heading:?} to {:?}",
            mover.heading
        );
        let (dx, dy) = (exact.0 - was.0, exact.1 - was.1);
        let reach = i128::from(mover.speed) + 2000;
        assert!(
            i128::from(dx) * i128::from(dx) + i128::from(dy) * i128::from(dy) <= reach * reach,
            "tick {tick}: moved ({dx}, {dy}) um at speed {}",
            mover.speed
        );
        assert_eq!(
            (i64::from(moved.x), i64::from(moved.y)),
            (dx, dy),
            "tick {tick}: the reported velocity is not the move"
        );

        // The speed it goes for: the one asked for, or none while the turn
        // left is more than the pivot.
        let stands = turn_left(mover.heading, way_of(want, heading)) > pivot.0;
        let aim = if stands {
            0
        } else {
            want.speed().min(limits.top_speed)
        };
        let expected = if speed < aim {
            aim.min(speed + limits.accel)
        } else {
            aim.max(speed.saturating_sub(limits.brake))
        };
        assert_eq!(mover.speed, expected, "tick {tick}: from speed {speed}");
        if stands && speed > limits.brake {
            assert_eq!(mover.speed, speed - limits.brake, "tick {tick}");
            driven.braked_to_stand += 1;
        }

        driven.trace.push((exact, mover.heading, mover.speed));
    }
    driven
}

#[test]
fn a_driving_unit_gains_and_loses_speed_by_no_more_than_accel_and_brake() {
    for (seed, (kind, limits)) in (1..).zip(turning_kinds()) {
        let wishes = wishes(seed, limits.top_speed);
        for (name, pivot) in pivots() {
            let driven = drive(p(0, 0), &limits.driving(pivot), &wishes);
            assert_eq!(driven.trace.len(), SCRIPT_TICKS);
            // A unit with a pivot of a half turn never has to stand.
            assert_eq!(
                driven.braked_to_stand > 0,
                pivot != Angle::HALF,
                "{kind}, {name}: {} ticks braked to stand",
                driven.braked_to_stand
            );
        }
    }
}

#[test]
fn a_driving_unit_goes_the_same_way_twice_and_when_the_ground_is_moved() {
    let offset = p(-123_457, 98_761);
    for (seed, (kind, limits)) in (1..).zip(turning_kinds()) {
        let wishes = wishes(seed, limits.top_speed);
        for (name, pivot) in pivots() {
            let limits = limits.driving(pivot);
            let first = drive(p(0, 0), &limits, &wishes).trace;
            let again = drive(p(0, 0), &limits, &wishes).trace;
            assert_eq!(first, again, "{kind}, {name}");

            let moved = drive(offset, &limits, &wishes).trace;
            let expected: Vec<After> = first
                .iter()
                .map(|&((x, y), heading, speed)| {
                    let x = x + i64::from(offset.x) * 1000;
                    let y = y + i64::from(offset.y) * 1000;
                    ((x, y), heading, speed)
                })
                .collect();
            assert_eq!(moved, expected, "{kind}, {name}");
        }
    }
}

#[test]
fn a_unit_slows_for_its_turns_unless_its_kind_is_set_to_drive() {
    assert_eq!(Turning::default(), Turning::Slowing);
    for (kind, limits) in turning_kinds() {
        assert_eq!(limits.turning, Turning::Slowing, "{kind}");
        for (name, pivot) in pivots() {
            let driving = limits.driving(pivot);
            assert_eq!(
                driving.turning,
                Turning::Driving { pivot },
                "{kind}, {name}"
            );
            let turned_back = Kinematics {
                turning: limits.turning,
                ..driving
            };
            assert_eq!(turned_back, limits, "{kind}, {name}");
        }
    }
}
