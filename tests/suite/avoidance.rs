//! Units meeting units: passing head on, squeezing through a gap, swapping
//! places, heavy against light, a unit standing in the way, separation, and
//! a wall laid in front of a unit.
//!
//! Every run is checked every tick (see `Scenario`): on the ground, within
//! the speed, acceleration, braking and turn limits, no step longer than the
//! speed allows, no push longer than the units near allow.

use super::support::*;

/// The first tick after which `east`, going right, is level with or past
/// `west`, going left.
fn crossing_tick(run: &Scenario, east: usize, west: usize) -> usize {
    (0..run.trace.len())
        .find(|&tick| run.trace[tick][east].exact.0 >= run.trace[tick][west].exact.0)
        .unwrap_or_else(|| run.fail("the two never passed"))
}

/// The place of the unit that goes right and of the one that goes left, of
/// two units that go opposite ways.
fn east_and_west(run: &Scenario) -> (usize, usize) {
    let goes_east = |unit: usize| run.units[unit].goal.unwrap().x > run.units[unit].start.x;
    if goes_east(0) { (0, 1) } else { (1, 0) }
}

// ----------------------------------------------------------- head on

/// Two units meet in ground two units wide, three rows of ground of which
/// the ground the units' centres can use is two metres across. Drawn four
/// ways: as the design pictures it (both go to the lower row), turned over,
/// turned round, and on a single row.
const HEAD_ON: [&[&str]; 4] = [
    &[
        "############",
        "............",
        "a..........b",
        "B..........A",
        "############",
    ],
    &[
        "############",
        "............",
        "B..........A",
        "a..........b",
        "############",
    ],
    &[
        "############",
        "............",
        "b..........a",
        "A..........B",
        "############",
    ],
    &[
        "############",
        "............",
        "aB........bA",
        "............",
        "############",
    ],
];

#[test]
fn two_units_pass_head_on_in_ground_two_units_wide() {
    for rows in HEAD_ON {
        let mut run = Scenario::drawn(rows);
        let (east, west) = east_and_west(&run);
        run.run_until(200, |run| {
            (0..2).all(|unit| run.arrival_tick(unit).is_some())
        });
        // They pass and both arrive, in about the time of the walk alone:
        // 11 m at 5 m/s is 44 ticks, and speeding up and braking take more.
        for unit in 0..2 {
            let arrived = run.arrival_tick(unit);
            run.require(arrived.is_some_and(|tick| tick <= 100), || {
                format!("unit {unit} arrived at {arrived:?}")
            });
        }
        // Never closer than the two radii less 2 mm.
        let closest = run.closest(east, west);
        run.require(closest >= run.radii(east, west) - 2000.0, || {
            format!("the units came within {closest} um of each other")
        });
        // On the right: a unit going right keeps to the lower side.
        let tick = crossing_tick(&run, east, west);
        let (low, high) = (run.trace[tick][east].exact.1, run.trace[tick][west].exact.1);
        run.require(low < high, || {
            format!("the unit going right was at y {low}, the one going left at {high}")
        });
    }
}

#[test]
fn the_same_side_is_kept_every_run() {
    // The same crowd run three times makes the same trace, so whichever
    // side the units pass on, they pass on it again.
    for rows in HEAD_ON {
        let first = {
            let mut run = Scenario::drawn(rows);
            run.run(100);
            run.trace
        };
        for _ in 0..2 {
            let mut run = Scenario::drawn(rows);
            run.run(100);
            assert_eq!(run.trace, first);
        }
    }
}

// --------------------------------------------------------------- gaps

#[test]
fn two_units_meeting_in_a_gap_one_unit_wide_never_overlap() {
    // A wall across the map with one gap, a metre wide. Units of radius
    // 300 mm are 600 mm across, so one fits in the gap and two do not. The
    // lattice is fine enough to leave the 400 mm strip of ground between
    // the radii.
    let rows = [
        "......#......",
        "......#......",
        "......#......",
        "......#......",
        "Ba.........bA",
        "......#......",
        "......#......",
        "......#......",
        "......#......",
    ];
    let config = Config {
        radius: 300,
        resolution: 50,
        ..Config::default()
    };
    let stall_ticks = config.settings.follow.stall_ticks;
    let mut run = Scenario::configured(&rows, config);
    run.run(250);
    let (a, b) = (0, 1);

    // They never overlap by more than 50 mm for more than 3 ticks.
    let overlapped = (0..run.trace.len())
        .filter(|&tick| run.radii(a, b) - run.gap(tick, a, b) > 50_000.0)
        .count();
    run.require(overlapped <= 3, || {
        format!("overlapped by more than 50 mm for {overlapped} ticks")
    });

    // One goes through first and the other waits, or they report `Stalled`
    // soon after meeting. A unit that does not stop dead creeps, so the
    // time to stall is up to twice `stall_ticks` from the tick they came
    // within 5 m.
    let met = (0..run.trace.len())
        .find(|&tick| run.gap(tick, a, b) < 5_000_000.0)
        .unwrap();
    let stalled = |unit: usize| {
        run.events
            .iter()
            .find(|&&(_, event)| event == Event::Stalled(run.units[unit].id))
            .map(|&(tick, _)| tick as usize)
    };
    let arrived = |unit: usize| run.arrival_tick(unit);
    let one_through = arrived(a).is_some() != arrived(b).is_some()
        || (arrived(a).is_some() && arrived(b).is_some());
    let soon = met + 2 * stall_ticks as usize + 10;
    let both_stalled =
        stalled(a).is_some_and(|tick| tick <= soon) && stalled(b).is_some_and(|tick| tick <= soon);
    run.require(one_through || both_stalled, || {
        format!(
            "met at {met}; arrived {:?} and {:?}; stalled {:?} and {:?}",
            arrived(a),
            arrived(b),
            stalled(a),
            stalled(b)
        )
    });
}

// -------------------------------------------------------------- circle

#[test]
fn eight_units_swap_places_across_a_circle() {
    // Eight units start 6.5 m from the centre of open ground, evenly, and
    // each goes to the place of the unit opposite.
    let centre = (8000, 8000);
    let ring: [(i32, i32); 8] = [
        (6500, 0),
        (4596, 4596),
        (0, 6500),
        (-4596, 4596),
        (-6500, 0),
        (-4596, -4596),
        (0, -6500),
        (4596, -4596),
    ];
    let at = |i: usize| p(centre.0 + ring[i % 8].0, centre.1 + ring[i % 8].1);
    let map = Map::open(16, 16);
    let mesh = map.navmesh();
    let plans: Vec<Plan> = (0..8)
        .map(|i| Plan {
            letter: (b'a' + i as u8) as char,
            start: at(i),
            goal: Some(at(i + 4)),
            weight: 1,
        })
        .collect();
    let mut run = Scenario::new(map, mesh, plans, Config::default());
    // Across is 13 m: 52 ticks at 5 m/s and about 5 more to speed up and to
    // brake. Twice that is room for going round each other.
    let limit = 2 * 57;
    run.run_until(limit, |run| {
        (0..8).all(|unit| run.arrival_tick(unit).is_some())
    });
    for unit in 0..8 {
        let arrived = run.arrival_tick(unit);
        run.require(arrived.is_some_and(|tick| tick < limit), || {
            format!("unit {unit} arrived at {arrived:?}")
        });
    }
    for a in 0..8 {
        for b in a + 1..8 {
            let overlap = run.worst_overlap(a, b, 0);
            run.require(overlap <= 50_000.0, || {
                format!("units {a} and {b} overlapped by {overlap} um")
            });
        }
    }
}

// --------------------------------------------------------- heavy, light

#[test]
fn a_heavy_unit_keeps_its_line_and_a_light_one_gives_way() {
    // A tank (weight 100) crosses open ground along y = 6.5 m. Infantry
    // (weight 1) is sent across its way, both five metres from where the
    // two lines cross, so they would meet there.
    let config = Config {
        weights: vec![('t', 100)],
        ..Config::default()
    };
    let mut run = Scenario::on_open_ground(
        24,
        12,
        &[('t', 6, 6), ('T', 21, 6), ('i', 11, 1), ('I', 11, 10)],
        config,
    );
    let (tank, infantry) = (run.unit('t'), run.unit('i'));
    run.run_until(150, |run| {
        (0..2).all(|unit| run.arrival_tick(unit).is_some())
    });
    for unit in [tank, infantry] {
        run.require(run.arrival_tick(unit).is_some(), || {
            format!("unit {unit} did not arrive")
        });
    }
    // The tank stays within 50 mm of its line, every tick.
    for tick in 0..run.trace.len() {
        let off = (run.trace[tick][tank].at.point.y - 6500).abs();
        run.require(off <= 50, || format!("the tank was {off} mm off its line"));
    }
    // The infantry gave way: it was slowed to let the tank by, so it took
    // longer than it does walking alone.
    let alone = {
        let mut run =
            Scenario::on_open_ground(24, 12, &[('i', 11, 1), ('I', 11, 10)], Config::default());
        run.run_until(150, |run| run.arrival_tick(0).is_some());
        run.arrival_tick(0).unwrap()
    };
    let late = run.arrival_tick(infantry).unwrap();
    run.require(late > alone + 5, || {
        format!("the infantry arrived at {late}, alone it takes {alone}")
    });
    // And they did not run each other over.
    let closest = run.closest(tank, infantry);
    run.require(closest >= run.radii(tank, infantry) - 50_000.0, || {
        format!("the units came within {closest} um of each other")
    });
}

// ------------------------------------------------------------ standing

/// A walker with a unit standing in its way on ground seven metres wide.
fn walker_and_stander(stander_weight: u16) -> (Scenario, usize, usize) {
    let config = Config {
        standing: vec!['s'],
        weights: vec![('s', stander_weight)],
        ..Config::default()
    };
    let mut run =
        Scenario::on_open_ground(16, 7, &[('w', 1, 3), ('W', 14, 3), ('s', 8, 3)], config);
    let (walker, stander) = (run.unit('w'), run.unit('s'));
    run.run_until(150, |run| run.arrival_tick(walker).is_some());
    run.require(run.arrival_tick(walker).is_some(), || {
        "the walker did not arrive".to_string()
    });
    (run, walker, stander)
}

#[test]
fn a_heavy_standing_unit_in_the_way_is_rounded_and_holds_its_place() {
    // A unit that weighs a hundred times as much takes none of the avoidance:
    // it is walked round, on the walker's right, and it is moved no more than
    // separation moves it.
    let (run, walker, stander) = walker_and_stander(100);
    let closest = run.closest(walker, stander);
    run.require(closest >= run.radii(walker, stander) - 2000.0, || {
        format!("the walker came within {closest} um of the standing unit")
    });
    let tick = crossing_tick(&run, walker, stander);
    run.require(
        run.trace[tick][walker].exact.1 < run.trace[tick][stander].exact.1,
        || "the walker did not pass on the right".to_string(),
    );
    let start = run.units[stander].start;
    for tick in 0..run.trace.len() {
        let at = run.trace[tick][stander].at.point;
        run.require(dist(at, start) <= 50, || {
            format!("the standing unit was moved to {at:?}")
        });
    }
}

#[test]
fn a_standing_unit_of_the_same_weight_gives_way_and_the_walker_gets_by() {
    // Each takes half of the avoidance, so the walker does not have to go as
    // far round, and the unit that stood moves aside a little: more than
    // separation would move it, and not far.
    let (run, walker, stander) = walker_and_stander(1);
    let closest = run.closest(walker, stander);
    run.require(closest >= run.radii(walker, stander) - 2000.0, || {
        format!("the walker came within {closest} um of the standing unit")
    });
    let start = run.units[stander].start;
    let moved = (0..run.trace.len())
        .map(|tick| dist(run.trace[tick][stander].at.point, start))
        .max()
        .unwrap_or(0);
    run.require(moved > 50, || {
        "the standing unit did not give way".to_string()
    });
    run.require(moved < 2500, || {
        format!("the standing unit gave way {moved} mm")
    });
    // And it stopped: it is at rest at the end.
    let last = run.trace.len() - 1;
    run.require(run.trace[last][stander].speed == 0, || {
        "the standing unit was still moving at the end".to_string()
    });
}

#[test]
fn a_unit_can_arrive_beside_a_unit_that_stands_with_no_room_between() {
    // The goal is one diameter from the standing unit, straight on from
    // where the walker comes along the wall, so that it cannot slip in from
    // the side: a velocity toward it would run on into the standing unit if
    // the walker did not stop there. Without counting that it stops, the
    // walker stays a little short of its goal and stalls.
    let config = Config {
        standing: vec!['a'],
        weights: vec![('a', 100)],
        ..Config::default()
    };
    let mut run = Scenario::on_open_ground(10, 5, &[('a', 7, 0), ('b', 1, 0), ('B', 6, 0)], config);
    let b = run.unit('b');
    run.run_until(200, |run| run.arrival_tick(b).is_some());
    run.require(run.arrival_tick(b).is_some(), || {
        "the walker did not arrive beside the standing unit".to_string()
    });
}

// ---------------------------------------------------------- separation

#[test]
fn units_placed_overlapping_are_apart_within_a_few_ticks() {
    let mut run = Scenario::on_open_ground(12, 7, &[('a', 3, 3), ('b', 8, 3)], Config::default());
    // Placed 400 mm apart, though they are 1 m across together.
    run.place(0, p(5000, 3500));
    run.place(1, p(5400, 3500));
    run.run(12);
    // Half of the overlap goes each tick, so 600 mm is 2.3 mm after 8.
    for tick in 8..12 {
        let overlap = run.radii(0, 1) - run.gap(tick, 0, 1);
        run.require(overlap <= 5000.0, || {
            format!("overlapped by {overlap} um after tick {tick}")
        });
    }
    // Equal weights give equal pushes, along the line between them.
    let (a, b) = (run.trace[11][0].exact, run.trace[11][1].exact);
    run.require(
        (a.1 - 3_500_000).abs() <= 2000 && (b.1 - 3_500_000).abs() <= 2000,
        || format!("pushed sideways to {a:?} and {b:?}"),
    );
    run.require(
        ((5_000_000 - a.0) - (b.0 - 5_400_000)).abs() <= 2000,
        || format!("pushed unevenly to {a:?} and {b:?}"),
    );
}

#[test]
fn three_coincident_units_separate_the_same_way_every_time() {
    let separate = || {
        let mut run = Scenario::on_open_ground(
            12,
            7,
            &[('a', 2, 3), ('b', 5, 3), ('c', 9, 3)],
            Config::default(),
        );
        for unit in 0..3 {
            run.place(unit, p(6000, 3500));
        }
        run.run(40);
        run
    };
    let run = separate();
    // The lowest id goes toward -x and the highest toward +x, along x.
    let at = |unit: usize| run.trace[39][unit].exact;
    run.require(at(0).0 < at(1).0 && at(1).0 < at(2).0, || {
        format!("ended at {:?}, {:?}, {:?}", at(0), at(1), at(2))
    });
    for (a, b) in [(0, 1), (0, 2), (1, 2)] {
        let overlap = run.radii(a, b) - run.gap(39, a, b);
        run.require(overlap <= 5000.0, || {
            format!("units {a} and {b} still overlap by {overlap} um")
        });
    }
    assert_eq!(run.trace, separate().trace);
}

// ----------------------------------------------------------- obstacles

#[test]
fn a_wall_laid_across_the_way_gets_a_unit_a_new_route_at_the_next_sight_check() {
    let mut run = Scenario::on_open_ground(20, 5, &[('u', 1, 2), ('U', 18, 2)], Config::default());
    run.run(20);
    assert!(
        run.at(0).x < 8000,
        "it has not reached the place of the wall"
    );
    // A wall right across the ground, 1 m thick.
    let laid = run.trace.len() as u64;
    run.lay(&rect(10, 0, 11, 5), ObstacleKind::Blocked);
    run.run(160);
    let id = run.units[0].id;
    // The unit says at once that it needs a new route, at the first sight
    // check since the wall was laid: a tick in `sight_every` (4), whatever the
    // unit's stagger. The point it steers for is no longer in sight from
    // where it saw it, and the leg is cut by the wall, so the unit does not go
    // up to the wall and stay there for the 100 ticks of a crowd's stall
    // window, as it did before a route that is cut was found out.
    let told: Vec<u64> = run
        .events
        .iter()
        .filter(|&&(_, event)| event == Event::NeedsRoute(id))
        .map(|&(tick, _)| tick)
        .collect();
    assert_eq!(told.len(), 1, "{told:?}");
    let sight_every = u64::from(FollowSettings::default().sight_every);
    assert!(
        told[0] >= laid && told[0] < laid + sight_every,
        "wall laid before tick {laid}, told in tick {}",
        told[0]
    );
    run.require(
        !run.events
            .iter()
            .any(|&(_, event)| event == Event::Stalled(id)),
        || "the unit stalled".into(),
    );
    run.require(run.status(0) == Some(Status::NeedsRoute), || {
        format!("status is {:?}", run.status(0))
    });
    // The unit is never in the wall, and it brakes to a stop well short of it.
    for tick in 20..run.trace.len() {
        let x = run.trace[tick][0].exact.0;
        run.require(x <= 10_000_000 + 2000, || {
            format!("went into the wall at x = {x} um")
        });
    }
    let x = run.at(0).x;
    run.require(x < 8000 && run.trace.last().unwrap()[0].speed == 0, || {
        format!("at x = {x} mm, not stopped short of the wall")
    });
}

// -------------------------------------------------------------- order

#[test]
fn routes_given_in_a_different_order_make_the_same_traces() {
    let marks = [
        ('a', 1, 2),
        ('A', 14, 2),
        ('b', 14, 3),
        ('B', 1, 3),
        ('c', 7, 0),
        ('C', 7, 6),
        ('d', 8, 6),
        ('D', 8, 0),
        ('e', 3, 5),
        ('E', 12, 1),
    ];
    let run_with = |order: &[char]| {
        let config = Config {
            route_order: order.to_vec(),
            ..Config::default()
        };
        let mut run = Scenario::on_open_ground(16, 7, &marks, config);
        run.run(150);
        run.trace
    };
    let forward = run_with(&['a', 'b', 'c', 'd', 'e']);
    assert_eq!(forward, run_with(&['e', 'd', 'c', 'b', 'a']));
    assert_eq!(forward, run_with(&['c', 'a', 'e', 'b', 'd']));
}
