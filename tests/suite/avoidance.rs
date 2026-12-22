//! Units meeting units: passing head on, squeezing through a gap, swapping
//! places, heavy against light, a unit standing in the way, separation, a
//! wall laid in front of a unit, and units that wait their turn
//! (`CrowdSettings::wait_ticks`); and, at the end, the settings that
//! `CrowdSettings::for_radius` makes for a size of unit.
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

// ------------------------------------------------------------- waiting
//
// `CrowdSettings::wait_ticks`: a unit held up by a unit ahead of it that is on
// its way and going its way does not count that tick toward a stall, for at
// most `wait_ticks` ticks since it last made progress. Off at 0.

/// The settings of a run with the wait `wait_ticks`, the rest as they are.
fn waiting(wait_ticks: u32) -> CrowdSettings {
    CrowdSettings {
        wait_ticks,
        ..CrowdSettings::default()
    }
}

/// The tick of the `Stalled` event of unit `unit` (by place), if it had one.
fn stall_tick(run: &Scenario, unit: usize) -> Option<u64> {
    let id = run.units[unit].id;
    run.events
        .iter()
        .find(|&&(_, event)| event == Event::Stalled(id))
        .map(|&(tick, _)| tick)
}

/// The letters of the units that reported `Stalled`, in alphabetical order.
fn stalled_letters(run: &Scenario) -> String {
    let mut letters: Vec<char> = (0..run.units.len())
        .filter(|&unit| stall_tick(run, unit).is_some())
        .map(|unit| run.units[unit].letter)
        .collect();
    letters.sort_unstable();
    letters.into_iter().collect()
}

/// How many of the units arrived.
fn arrived(run: &Scenario) -> usize {
    (0..run.units.len())
        .filter(|&unit| run.arrival_tick(unit).is_some())
        .count()
}

/// A block of 24 units, 3 rows by 8 columns (`a` is the unit at the front of
/// the bottom row), 1 m apart, on the left of a wall across the map with a gap
/// one unit wide in the middle row. Units are 600 mm across (the 1 m gap leaves
/// 400 mm of ground for their centres). Each goes to the same place on the
/// right, mirrored: `A` for `a`.
const BLOCK_AT_A_GAP: [&str; 9] = [
    "..............#...............",
    "..............#...............",
    "..............#...............",
    ".....xurolifc.#.......XUROLIFC",
    ".....wtqnkheb.........WTQNKHEB",
    ".....vspmjgda.#.......VSPMJGDA",
    "..............#...............",
    "..............#...............",
    "..............#...............",
];

fn block_at_a_gap(wait_ticks: u32) -> Scenario {
    let config = Config {
        radius: 300,
        resolution: 50,
        settings: waiting(wait_ticks),
        ..Config::default()
    };
    let mut run = Scenario::configured(&BLOCK_AT_A_GAP, config);
    run.run(900);
    run
}

#[test]
fn a_block_waiting_at_a_gap_one_unit_wide_reports_stalled_and_arrives_with_the_wait_on() {
    // The gap lets one unit through at a time, so the units of the outer rows
    // wait their turn with no progress: the gap is a queue, not a jam. With no
    // wait, three of them, `i`, `j` and `p`, wait 100 ticks and report
    // `Stalled` (at ticks 373, 141 and 152), and the other 21 arrive. With a wait
    // of 300 the three are held up by units that are on their way and going the
    // same way, by the units that go through the gap, and none reports: all 24
    // arrive.
    let off = block_at_a_gap(0);
    assert_eq!(stalled_letters(&off), "ijp");
    assert_eq!(arrived(&off), 21);
    let on = block_at_a_gap(300);
    assert_eq!(stalled_letters(&on), "");
    assert_eq!(arrived(&on), 24);
    // The last of them arrives by tick 299.
    for unit in 0..24 {
        assert!(on.arrival_tick(unit).is_some_and(|tick| tick < 300));
    }
}

// ---------------------------------------------------------------- lanes

/// Ground one unit wide, 26 m long, with units of radius 300 mm.
const LANE: [&str; 3] = [
    "##########################",
    "..........................",
    "##########################",
];

/// A scenario on `rows` with units of radius 300 mm, put at the places of
/// `plans` in that order, so their ids go in that order.
fn on_ground(rows: &[&str], settings: CrowdSettings, plans: Vec<Plan>) -> Scenario {
    let config = Config {
        radius: 300,
        resolution: 50,
        settings,
        ..Config::default()
    };
    let map = Map::drawn(rows);
    let mesh = map
        .terrain()
        .generate(&Layer::new(config.radius, config.resolution))
        .unwrap();
    Scenario::new(map, mesh, plans, config)
}

/// A plan for a unit of weight 1.
fn plan(letter: char, start: Point, goal: Option<Point>) -> Plan {
    Plan {
        letter,
        start,
        goal,
        weight: 1,
    }
}

/// Three units that go east from the west end of `LANE` and three that go west
/// from the east end, 700 mm apart (touching is 600): `a`, `b`, `c` east, with
/// `c` at the front, and `x`, `y`, `z` west, with `z` at the front. The lane is
/// one unit wide, so the two fronts cannot pass. Run for 600 ticks.
fn two_columns_head_on(wait_ticks: u32) -> Scenario {
    let mut plans = Vec::new();
    for k in 0..3 {
        let along = 700 * k;
        plans.push(plan(
            (b'a' + k as u8) as char,
            p(1000 + along, 1500),
            Some(p(24_000, 1500)),
        ));
        plans.push(plan(
            (b'x' + k as u8) as char,
            p(25_000 - along, 1500),
            Some(p(2000, 1500)),
        ));
    }
    let mut run = on_ground(&LANE, waiting(wait_ticks), plans);
    run.run(600);
    run
}

/// The tick at which unit `unit` (by place) last made progress along a route
/// that is one straight leg to `goal`: the last tick at which it was at least
/// `stall_progress` nearer to `goal` than it had been at any tick.
fn last_progress(run: &Scenario, unit: usize, goal: Point) -> u64 {
    let progress = i64::from(run.settings.follow.stall_progress);
    let (mut best, mut last) = (i64::MAX, 0);
    for (tick, seen) in run.trace.iter().enumerate() {
        let left = dist(seen[unit].at.point, goal);
        if left + progress < best {
            (best, last) = (left, tick as u64);
        }
    }
    last
}

#[test]
fn two_columns_head_on_in_a_lane_one_unit_wide_still_report_and_the_fronts_report_when_they_did() {
    let (off, on) = (two_columns_head_on(0), two_columns_head_on(300));
    let (stall, wait) = (
        u64::from(off.settings.follow.stall_ticks),
        u64::from(on.settings.wait_ticks),
    );
    assert_eq!((stall, wait), (100, 300));
    let goal = |run: &Scenario, unit: usize| {
        if run.units[unit].letter < 'x' {
            p(24_000, 1500)
        } else {
            p(2000, 1500)
        }
    };
    // All six report, with the wait and without it: two units that meet head
    // on do not wait for each other, and the units behind each front are not
    // held up by the front of the other column, which goes the other way.
    assert_eq!(stalled_letters(&off), "abcxyz");
    assert_eq!(stalled_letters(&on), "abcxyz");
    assert_eq!(arrived(&off) + arrived(&on), 0);
    for unit in 0..6 {
        let letter = off.units[unit].letter;
        // With no wait every unit reports `stall_ticks` after its last
        // progress, to the tick: this is the test of "last progress" itself.
        let at = stall_tick(&off, unit).unwrap();
        assert_eq!(
            at,
            last_progress(&off, unit, goal(&off, unit)) + stall,
            "{letter}"
        );
        // With the wait it reports no later than `wait_ticks + stall_ticks` after.
        let at = stall_tick(&on, unit).unwrap();
        let last = last_progress(&on, unit, goal(&on, unit));
        assert!(at >= last + stall, "{letter}: {at}, last progress {last}");
        assert!(
            at <= last + wait + stall,
            "{letter}: {at}, last progress {last}"
        );
    }
    // The two at the front, `c` and `z`, meet each other head on and report at
    // the same tick as with no wait: 157.
    let (c, z) = (off.unit('c'), off.unit('z'));
    for (front, name) in [(c, 'c'), (z, 'z')] {
        assert_eq!(stall_tick(&off, front), Some(157), "{name}");
        assert_eq!(stall_tick(&on, front), Some(157), "{name}");
    }
    // The units behind them, `b` and `y`, are within twice the two radii of
    // the unit ahead, which is on its way and goes their way, until it
    // reports, and so report later than they did: 242, not 174. The last in
    // each column, `a` and `x`, hang back (they are more than 1.5 m, and
    // twice the two radii is 1.2 m, from the unit ahead for all of the ticks
    // that matter), are held up by nobody, and report as they did, on tick
    // 198.
    let at = |run: &Scenario, letter| stall_tick(run, run.unit(letter)).unwrap();
    assert_eq!([at(&off, 'b'), at(&off, 'y')], [174, 174]);
    assert_eq!([at(&on, 'b'), at(&on, 'y')], [242, 242]);
    assert_eq!([at(&off, 'a'), at(&off, 'x')], [198, 198]);
    assert_eq!([at(&on, 'a'), at(&on, 'x')], [198, 198]);
}

#[test]
fn a_unit_behind_a_unit_at_rest_reports_when_it_did_with_the_wait_on() {
    // A unit that stands in a lane one unit wide, a hundred times heavier than
    // the walker, which comes up behind it and cannot get by. The unit at rest
    // is not on its way, so the walker is held up by nothing, and its ticks
    // count as they did: the whole run is the same, tick for tick, and the
    // walker reports `Stalled` at the same tick.
    let rows = [
        "##########################",
        "..w........s..........W...",
        "##########################",
    ];
    let run_with = |wait_ticks: u32| {
        let config = Config {
            radius: 300,
            resolution: 50,
            standing: vec!['s'],
            weights: vec![('s', 100)],
            settings: waiting(wait_ticks),
            ..Config::default()
        };
        let mut run = Scenario::configured(&rows, config);
        run.run(400);
        run
    };
    let (off, on) = (run_with(0), run_with(300));
    let walker = off.unit('w');
    assert!(stall_tick(&off, walker).is_some());
    assert_eq!(stall_tick(&on, walker), stall_tick(&off, walker));
    assert_eq!(on.trace, off.trace);
    assert_eq!(on.events, off.events);
}

#[test]
fn a_unit_waits_at_most_the_wait_behind_a_unit_that_is_on_its_way() {
    // A dead end of ground one unit wide, 14 m long. Four units, 600 mm
    // across, stand in a row with no space between them at its end (the
    // front one at x = 13700, as far as the ground goes), and each is sent to
    // a point far past the end: they are on their way, and not one of them
    // can move. A stall takes `stall_ticks` = 8 ticks and the wait is 10.
    //
    // Every unit makes its progress on the first tick, when the best it has
    // done so far is nothing, and none after: the last progress is tick 0.
    // With no wait each reports when its count of idle ticks reaches 8, on
    // tick 8, all four together. With a wait of 10:
    //   unit 0 (the front) has nothing ahead of it but the wall, is held up
    //     by no unit, and reports on tick 8;
    //   unit 1 is held up by unit 0, which is on its way, on ticks 1 to 8, which
    //     is 8 of its 10: and from tick 9, when unit 0 has reported and is not
    //     on its way, its ticks count. Its eighth is on tick 16, which is
    //     within the wait and the stall (10 + 8 = 18): 16;
    //   unit 2 is held up by unit 1 on ticks 1 to 16, but only 10 of them are
    //     its to use: the ticks after the tenth count, 11 to 18, and it reports
    //     on tick 18 = 10 + 8: the wait used up, to the tick;
    //   unit 3 is held up by unit 2 (and unit 1) up to tick 18, the same: 18.
    // So the answer is 8, 16, 18, 18, and none waits more than the wait.
    let rows = ["###############", "..............#", "###############"];
    let run_with = |wait_ticks: u32| {
        let mut settings = waiting(wait_ticks);
        settings.follow.stall_ticks = 8;
        let plans = (0..4)
            .map(|k| plan((b'a' + k as u8) as char, p(13_700 - 600 * k, 1500), None))
            .collect();
        let mut run = on_ground(&rows, settings, plans);
        for unit in 0..4 {
            let start = run.units[unit].start;
            let far = Path {
                points: vec![start, p(40_000, 1500)],
                corridor: Vec::new(),
                heights: Vec::new(),
            };
            assert!(run.give(unit, far));
        }
        run.run(60);
        run
    };
    let ticks =
        |run: &Scenario| -> Vec<Option<u64>> { (0..4).map(|unit| stall_tick(run, unit)).collect() };
    let off = run_with(0);
    assert_eq!(ticks(&off), [Some(8); 4]);
    let on = run_with(10);
    assert_eq!(ticks(&on), [Some(8), Some(16), Some(18), Some(18)]);
    // Units 2 and 3 waited the whole 10, and no more.
    for unit in [2, 3] {
        assert_eq!(stall_tick(&on, unit), Some(10 + 8));
    }
    // With a wait that is more than the longest queue needs, the last unit
    // reports on tick 32, 4 stalls from the first, and not later.
    let long = run_with(100);
    assert_eq!(ticks(&long), [Some(8), Some(16), Some(24), Some(32)]);
}

/// 22 units at places that were drawn at random, no two nearer than 750 mm,
/// in a block of ground on the left of a wall with a gap one unit wide,
/// each sent to a place at random on the right of it.
fn jostling_plans() -> Vec<Plan> {
    let mut rng = Rng(0x9e37_79b9_7f4a_7c15);
    let mut places = |x: usize| {
        let mut places: Vec<Point> = Vec::new();
        while places.len() < 22 {
            let at = p(
                x as i32 + rng.below(9500) as i32,
                1500 + rng.below(6000) as i32,
            );
            if places.iter().all(|&other| dist(at, other) >= 750) {
                places.push(at);
            }
        }
        places
    };
    let (starts, goals) = (places(2000), places(17_000));
    (0..22)
        .map(|k| plan((b'a' + k as u8) as char, starts[k], Some(goals[k])))
        .collect()
}

/// A wall across the map with a gap one unit wide, as `BLOCK_AT_A_GAP`.
const WALL_WITH_A_GAP: [&str; 9] = [
    "..............#...............",
    "..............#...............",
    "..............#...............",
    "..............#...............",
    "..............................",
    "..............#...............",
    "..............#...............",
    "..............#...............",
    "..............#...............",
];

#[test]
fn units_added_in_another_order_make_the_same_run_with_the_wait_on() {
    // The crowd staggers the sight checks and the wall fetches of a unit by
    // its id; with both made on every tick, and with no two units at the same
    // distance from another, the places of the units each tick do not depend on
    // the ids. So the same 22 units, added in other orders, are in the same
    // places in every tick, by their place in the scene and not by id: with the
    // wait on and with it off.
    let run_with = |wait_ticks: u32, shuffle: fn(&mut Vec<Plan>)| {
        let mut settings = waiting(wait_ticks);
        settings.follow.sight_every = 1;
        settings.wall_refresh = 1;
        let mut plans = jostling_plans();
        shuffle(&mut plans);
        let mut run = on_ground(&WALL_WITH_A_GAP, settings, plans);
        run.run(700);
        run
    };
    // By letter: the places of each unit in every tick, and its events.
    let by_letter = |run: &Scenario| {
        let mut places: Vec<(char, Vec<Seen>)> = (0..run.units.len())
            .map(|unit| {
                let seen = run.trace.iter().map(|tick| tick[unit]).collect();
                (run.units[unit].letter, seen)
            })
            .collect();
        places.sort_by_key(|&(letter, _)| letter);
        let mut events: Vec<(u64, char, String)> = run
            .events
            .iter()
            .filter_map(|&(tick, event)| {
                let id = match event {
                    Event::Corner { agent, .. } => agent,
                    Event::Arrived(id) | Event::Stalled(id) | Event::NeedsRoute(id) => id,
                    Event::GroupArrived(_) => return None,
                };
                let unit = run.units.iter().find(|unit| unit.id == id).unwrap();
                let kind = format!("{:?}", event)
                    .split('(')
                    .next()
                    .unwrap()
                    .to_string();
                Some((tick, unit.letter, kind))
            })
            .collect();
        events.sort();
        (places, events)
    };
    let orders: [fn(&mut Vec<Plan>); 3] = [
        |_| {},
        |plans| plans.reverse(),
        |plans| {
            plans.rotate_left(7);
            plans.swap(1, 11);
        },
    ];
    for wait_ticks in [0, 300] {
        let first = by_letter(&run_with(wait_ticks, orders[0]));
        for shuffle in &orders[1..] {
            assert_eq!(first, by_letter(&run_with(wait_ticks, *shuffle)));
        }
    }
    // And the wait does change this run: it is not a scene that it leaves be.
    let (off, on) = (run_with(0, orders[0]), run_with(300, orders[0]));
    assert_ne!(off.trace, on.trace);
    assert!(stalled_letters(&off).len() > stalled_letters(&on).len());
}

#[test]
fn a_wait_of_none_is_the_default_and_makes_the_run_of_the_default_settings() {
    assert_eq!(CrowdSettings::default().wait_ticks, 0);
    // The block at a gap, and two columns head on: runs with the wait set to 0
    // by hand are the runs of the default settings, tick for tick.
    let default = {
        let mut run = Scenario::configured(
            &BLOCK_AT_A_GAP,
            Config {
                radius: 300,
                resolution: 50,
                settings: CrowdSettings::default(),
                ..Config::default()
            },
        );
        run.run(900);
        run
    };
    let off = block_at_a_gap(0);
    assert_eq!(off.trace, default.trace);
    assert_eq!(off.events, default.events);
    let (default, off) = (
        {
            let mut plans = Vec::new();
            for k in 0..3 {
                let along = 700 * k;
                plans.push(plan(
                    (b'a' + k as u8) as char,
                    p(1000 + along, 1500),
                    Some(p(24_000, 1500)),
                ));
                plans.push(plan(
                    (b'x' + k as u8) as char,
                    p(25_000 - along, 1500),
                    Some(p(2000, 1500)),
                ));
            }
            let mut run = on_ground(&LANE, CrowdSettings::default(), plans);
            run.run(600);
            run
        },
        two_columns_head_on(0),
    );
    assert_eq!(off.trace, default.trace);
    assert_eq!(off.events, default.events);
}

// ----------------------------------------- settings for a size of unit

/// The default settings with the four distances of `for_radius` replaced, in
/// this order: `follow.corner_reach`, `follow.lost_reach`, `follow.arrive_reach`
/// and `home_reach`. Everything else is the default's, the four distances that
/// `for_radius` leaves alone (`reach`, `wall_reach`, `home_quiet_reach` and
/// `follow.stall_progress`) and `avoid.comfort` (0) among it, so a test that
/// compares a whole `CrowdSettings` with one made here checks every field.
fn with_scaled(distances: [Coord; 4]) -> CrowdSettings {
    let default = CrowdSettings::default();
    CrowdSettings {
        follow: FollowSettings {
            corner_reach: distances[0],
            lost_reach: distances[1],
            arrive_reach: distances[2],
            ..default.follow
        },
        home_reach: distances[3],
        ..default
    }
}

/// The four distances that `for_radius` scales, in the order of `with_scaled`.
fn scaled(settings: CrowdSettings) -> [Coord; 4] {
    [
        settings.follow.corner_reach,
        settings.follow.lost_reach,
        settings.follow.arrive_reach,
        settings.home_reach,
    ]
}

/// The four distances that `for_radius` leaves alone: `reach`, `wall_reach`,
/// `home_quiet_reach` and `follow.stall_progress`.
fn not_scaled(settings: CrowdSettings) -> [Coord; 4] {
    [
        settings.reach,
        settings.wall_reach,
        settings.home_quiet_reach,
        settings.follow.stall_progress,
    ]
}

#[test]
fn the_default_distances_are_those_that_the_tests_below_work_from() {
    let default = CrowdSettings::default();
    // The four that `for_radius` scales: corner_reach 500 mm, lost_reach 6 m,
    // arrive_reach 100 mm, home_reach 300 mm.
    assert_eq!(scaled(default), [500, 6000, 100, 300]);
    assert_eq!(default, with_scaled([500, 6000, 100, 300]));
    // The four that it does not: reach 8 m, wall_reach 6 m, home_quiet_reach
    // 4 m, stall_progress 500 mm; and `avoid.comfort`, a distance whose default
    // is 0.
    assert_eq!(not_scaled(default), [8000, 6000, 4000, 500]);
    assert_eq!(default.avoid.comfort, 0);
}

#[test]
fn for_radius_500_is_the_default() {
    // `CrowdSettings`, `FollowSettings` and `AvoidSettings` compare field by
    // field, so this is every field of each.
    let made = CrowdSettings::for_radius(500);
    let default = CrowdSettings::default();
    assert_eq!(made.follow, default.follow);
    assert_eq!(made.avoid, default.avoid);
    assert_eq!(made, default);
}

#[test]
fn for_radius_2000_and_3500_scale_each_of_the_four_by_the_radius_over_500() {
    // 2000 mm is four times 500 mm, and 3500 mm seven times.
    assert_eq!(
        CrowdSettings::for_radius(2000),
        with_scaled([2000, 24_000, 400, 1200])
    );
    let made = CrowdSettings::for_radius(3500);
    assert_eq!(made, with_scaled([3500, 42_000, 700, 2100]));
    // Seven times the default, each: corner_reach 500 mm to 3500 mm,
    // lost_reach 6 m to 42 m, arrive_reach 100 mm to 700 mm and home_reach
    // 300 mm to 2100 mm.
    let default = CrowdSettings::default();
    for (k, (&then, &now)) in scaled(default).iter().zip(&scaled(made)).enumerate() {
        assert_eq!(now, 7 * then, "distance {k}");
    }
    // And the numbers the doc of `for_radius` gives.
    assert_eq!(made.follow.corner_reach, 3500);
    assert_eq!(made.follow.arrive_reach, 700);
    assert_eq!(made.follow.lost_reach, 42_000);
    assert_eq!(made.home_reach, 2100);
}

#[test]
fn the_other_four_distances_and_everything_else_are_not_scaled() {
    let default = CrowdSettings::default();
    for radius in [500, 2000, 3500, 100_000, Coord::MAX] {
        let made = CrowdSettings::for_radius(radius);
        // The four distances a unit looks over, and the progress that stops a
        // stall: reach 8 m, wall_reach 6 m, home_quiet_reach 4 m and
        // stall_progress 500 mm, whatever the radius.
        assert_eq!(not_scaled(made), [8000, 6000, 4000, 500], "radius {radius}");
        assert_eq!(not_scaled(made), not_scaled(default), "radius {radius}");
        // What is not a distance, and `avoid.comfort`, a distance whose
        // default is 0: the counts, the ticks, the stiffness, the whole of
        // `avoid`.
        assert_eq!(made.avoid, default.avoid, "radius {radius}");
        assert_eq!(made.avoid.comfort, 0, "radius {radius}");
        assert_eq!(made.max_neighbours, default.max_neighbours);
        assert_eq!(made.max_walls, default.max_walls);
        assert_eq!(made.wall_refresh, default.wall_refresh);
        assert_eq!(made.stiffness, default.stiffness);
        assert_eq!(made.wait_ticks, default.wait_ticks);
        assert_eq!(made.spot_swap_after, default.spot_swap_after);
        assert_eq!(made.home_quiet, default.home_quiet);
        assert_eq!(made.home_patience, default.home_patience);
        assert_eq!(made.home_swap_after, default.home_swap_after);
        assert_eq!(made.home_swaps, default.home_swaps);
        assert_eq!(made.follow.sight_every, default.follow.sight_every);
        assert_eq!(made.follow.stall_ticks, default.follow.stall_ticks);
    }
}

#[test]
fn a_radius_below_500_gives_the_default() {
    for radius in [499, 250, 1, 0, -5, -500, Coord::MIN] {
        assert_eq!(
            CrowdSettings::for_radius(radius),
            CrowdSettings::default(),
            "radius {radius}"
        );
    }
}

#[test]
fn a_radius_that_is_not_a_multiple_of_500_rounds_down() {
    // 753 mm, by hand: `corner_reach` 500 * 753 / 500 = 753, `lost_reach`
    // 6000 * 753 / 500 = 9036; and two that do not come out whole:
    // `arrive_reach` 100 * 753 / 500 = 150.6, which is 150 and not 151, and
    // `home_reach` 300 * 753 / 500 = 451.8, which is 451 and not 452.
    assert_eq!(
        CrowdSettings::for_radius(753),
        with_scaled([753, 9036, 150, 451])
    );
    // 999 mm, just below twice 500: `corner_reach` 999, `lost_reach` 11 988,
    // `arrive_reach` 199.8, which is 199, and `home_reach` 599.4, which is 599.
    assert_eq!(
        CrowdSettings::for_radius(999),
        with_scaled([999, 11_988, 199, 599])
    );
    // 501 mm: the two that do not come out whole fall below the default, 100
    // * 501 / 500 = 100.2 and 300 * 501 / 500 = 300.6, so they stay at it.
    assert_eq!(
        CrowdSettings::for_radius(501),
        with_scaled([501, 6012, 100, 300])
    );
    // 750 mm is one and a half times: every distance comes out whole.
    assert_eq!(
        CrowdSettings::for_radius(750),
        with_scaled([750, 9000, 150, 450])
    );
}

#[test]
fn the_biggest_radius_does_not_overflow_and_no_distance_wraps() {
    // The tests run in debug, where an overflow panics. At `Coord::MAX`
    // (2 147 483 647) each of the four is the default times that over 500,
    // worked out in 64 bits: `corner_reach` comes out at `Coord::MAX` itself,
    // `lost_reach` is twelve times as much and is held at it, `arrive_reach`
    // comes out at 429 496 729 (a fifth) and `home_reach` at 1 288 490 188
    // (three fifths).
    let max = Coord::MAX;
    let made = CrowdSettings::for_radius(max);
    assert_eq!(made, with_scaled([max, max, 429_496_729, 1_288_490_188]));
    // One below it, by hand: `corner_reach` is that radius itself,
    // `lost_reach` is still held at `Coord::MAX`, `arrive_reach` is 429 496
    // 729.2, which is 429 496 729, and `home_reach` is 1 288 490 187.6, which
    // is 1 288 490 187 and not 188.
    assert_eq!(
        CrowdSettings::for_radius(max - 1),
        with_scaled([max - 1, max, 429_496_729, 1_288_490_187])
    );
}

#[test]
fn a_crowd_with_the_biggest_radius_runs_without_overflow() {
    // These distances are absurd (`arrive_reach` is 429 km), so both units
    // are within reach of their goals as they start and arrive at once. The
    // test is that the crowd, the follower and the walls search, which turn
    // these distances into micrometres, do not overflow on the way: the tests
    // run in debug.
    let mesh = Terrain::new(p(0, 0), 1000, 40, 20)
        .unwrap()
        .generate(&Layer::new(500, 250))
        .unwrap();
    let spec = AgentSpec {
        layer: 0,
        limits: Kinematics::per_second(500, 5_000, 5_000, 10_000, 6_000, 20),
        weight: 1,
    };
    let mut crowd = Crowd::new(CrowdSettings::for_radius(Coord::MAX));
    let (left, right) = (p(3000, 10_000), p(37_000, 10_000));
    let a = crowd.add(spec, mesh.nearest(left, 0).unwrap(), Angle::ZERO);
    let b = crowd.add(spec, mesh.nearest(right, 0).unwrap(), Angle::HALF);
    crowd.set_route(a, Follow::new(mesh.find_path(left, right, 500).unwrap()));
    crowd.set_route(b, Follow::new(mesh.find_path(right, left, 500).unwrap()));
    let (mut events, mut all) = (Vec::new(), Vec::new());
    for _ in 0..400 {
        crowd.tick(&[&mesh], &mut events);
        all.extend_from_slice(&events);
    }
    assert!(all.contains(&Event::Arrived(a)), "{all:?}");
    assert!(all.contains(&Event::Arrived(b)), "{all:?}");
}

#[test]
fn the_distances_keep_their_order_and_none_falls_as_the_radius_grows() {
    // The sweep starts from the default, so a distance that fell below it, or
    // wrapped round at `Coord::MAX`, would fall.
    let radii = [
        -5,
        0,
        1,
        499,
        500,
        501,
        750,
        753,
        999,
        1000,
        2000,
        3500,
        100_000,
        10_000_000,
        Coord::MAX - 1,
        Coord::MAX,
    ];
    let mut before = scaled(CrowdSettings::default());
    for radius in radii {
        let settings = CrowdSettings::for_radius(radius);
        let now = scaled(settings);
        for (k, (&then, &now)) in before.iter().zip(&now).enumerate() {
            assert!(
                then <= now,
                "radius {radius}, distance {k}: {then} to {now}"
            );
        }
        // The order of the defaults is kept: `lost_reach` is at least
        // `corner_reach`, as its field says, and `home_reach` at least
        // `arrive_reach`.
        assert!(
            settings.follow.lost_reach >= settings.follow.corner_reach,
            "radius {radius}"
        );
        assert!(
            settings.home_reach >= settings.follow.arrive_reach,
            "radius {radius}"
        );
        // And the four that are not scaled do not move with it.
        assert_eq!(
            not_scaled(settings),
            not_scaled(CrowdSettings::default()),
            "radius {radius}"
        );
        before = now;
    }
}
