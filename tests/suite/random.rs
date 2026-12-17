//! Path queries on random maps, checked against independent searches.

use super::support::*;

#[test]
fn an_open_map_gives_straight_paths() {
    let map = Map::open(20, 14);
    let (mesh, _) = map.mesh();
    assert_eq!(mesh.polygon_count(), 14);
    let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
    for _ in 0..200 {
        let (start, goal) = (map.centre(rng.below(280)), map.centre(rng.below(280)));
        let path = mesh.find_path(start, goal, 0).unwrap();
        if start != goal {
            assert_eq!(path.points, [start, goal]);
        }
        check_path(&mesh, &path, start, goal);
    }
}

#[test]
fn random_maps_give_valid_paths() {
    let (mut reachable, mut unreachable) = (0, 0);
    for seed in 1..=12_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, 20 + 2 * seed as usize);
        let (mesh, cell_poly) = map.mesh();
        let regions = map.regions();
        let free: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .collect();
        for _ in 0..80 {
            let (from, to) = (free[rng.below(free.len())], free[rng.below(free.len())]);
            let (start, goal) = (map.centre(from), map.centre(to));
            assert_eq!(mesh.locate(start), cell_poly[from]);
            let found = mesh.find_path(start, goal, 0);
            if regions[from] != regions[to] {
                assert_eq!(found, Err(PathError::Unreachable));
                unreachable += 1;
                continue;
            }
            let path = found.unwrap();
            assert_eq!(path.corridor.first().copied(), cell_poly[from]);
            assert_eq!(path.corridor.last().copied(), cell_poly[to]);
            check_path(&mesh, &path, start, goal);
            // A route free to cut across polygons must not lose to one tied
            // to the cell grid.
            let octile = map.octile(from, to);
            assert!(
                path.length() <= octile,
                "seed {seed}: {start:?} to {goal:?} is {} mm, the grid route {octile} mm",
                path.length()
            );
            // The same question gets the same answer.
            assert_eq!(mesh.find_path(start, goal, 0).unwrap(), path);
            reachable += 1;
        }
    }
    // The maps must exercise both outcomes for the test to mean anything.
    assert!(
        reachable > 200 && unreachable > 50,
        "{reachable} reachable, {unreachable} not"
    );
}

#[test]
fn given_links_route_the_same_as_derived_ones() {
    for seed in 1..=4_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, 25);
        let (vertices, polygons, _) = map.polygons();
        let derived = NavMesh::from_polygons(&vertices, &polygons).unwrap();
        let given: Vec<Vec<Option<u32>>> = (0..derived.polygon_count())
            .map(|poly| {
                derived
                    .neighbors(PolyId(poly as u32))
                    .map(|n| n.map(|id| id.0))
                    .collect()
            })
            .collect();
        let linked = NavMesh::from_linked_polygons(&vertices, &polygons, &given).unwrap();
        for _ in 0..50 {
            let (start, goal) = (
                map.centre(rng.below(20 * 14)),
                map.centre(rng.below(20 * 14)),
            );
            assert_eq!(
                linked.find_path(start, goal, 1500),
                derived.find_path(start, goal, 1500)
            );
        }
    }
}

#[test]
fn units_follow_routes_across_random_maps_and_arrive() {
    let limits = typical_limits();
    let (mut units, mut ticks_run) = (0, 0);
    let mut failures = Vec::new();
    for seed in 1..=12_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, 20 + 2 * seed as usize);
        let mesh = map.navmesh();
        let regions = map.regions();
        let free: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .collect();
        for unit in 0..30_u32 {
            // Two cells of the same region, apart from each other.
            let (from, to) = loop {
                let (from, to) = (free[rng.below(free.len())], free[rng.below(free.len())]);
                if from != to && regions[from] == regions[to] {
                    break (from, to);
                }
            };
            let (start, goal) = (map.centre(from), map.centre(to));
            let path = mesh.find_path(start, goal, 0).unwrap();
            let length = path.length();
            // A tick of the top speed is 250 mm: the time it takes, and 200
            // ticks for turning, braking and rounding corners.
            let most = (length / 250 + 200) as u32;
            let heading = Angle(rng.below(1 << 32) as u32);
            let points = path.points.clone();
            let follow = Follow::new(path).with_stagger(unit);
            let mut run = Drive::new(&mesh, standing(&mesh, start), heading, follow, limits);
            run.run(most);
            units += 1;
            ticks_run += run.tick;
            let end = run.mover.at.point;
            if run.follow.status() != Status::Arrived
                || run.mover.speed != 0
                || dist(end, goal) > 120
            {
                failures.push(format!(
                    "seed {seed}, unit {unit}: {start:?} to {goal:?}, {length} mm, {:?} after {} ticks at {end:?}, route {points:?}",
                    run.follow.status(),
                    run.tick,
                ));
            }
        }
    }
    assert!(
        failures.is_empty(),
        "{} of {units}:\n{}",
        failures.len(),
        failures.join("\n")
    );
    // The routes are long enough to mean something.
    assert!(ticks_run > units * 30, "{ticks_run} ticks in all");
}

/// What came of 12 crowds of 40 units crossing 12 random maps.
#[derive(Debug, Default)]
struct Crossing {
    /// Units that got a route and arrived.
    arrived: usize,
    /// Units that got a route and did not arrive, with how they ended.
    lost: Vec<String>,
    /// Units that never got a route: their start and goal are on ground that
    /// is not joined.
    no_route: usize,
    /// Routes given again after `Stalled` or `NeedsRoute`.
    replanned: usize,
    /// Units still on their way when the time was up, out of those in `lost`.
    unfinished: usize,
    /// Of the units in `lost` that stopped, how it was with them at the end:
    /// another unit stood on their goal, another unit at rest was within one
    /// and a half diameters of them, or neither.
    why: [usize; 3],
    /// A unit that stopped without being told how it ended.
    faults: Vec<String>,
    /// The most, in millimetres, that any two units stayed overlapped for 11
    /// ticks running.
    sustained: f64,
}

/// 12 crowds of 40 units of `radius` mm, each on a random 20 by 14 m map with
/// `blocked(seed)` per cent of its cells blocked, and each unit sent from one
/// place to another. The starts are 40 different cells and so are the goals,
/// cells being 1 m across, so with a radius of 500 mm the units start, and
/// are sent, with their edges touching. Each crowd runs for `ticks` ticks. A
/// unit that reports `Stalled` or `NeedsRoute` is sent again, as a game does,
/// up to `replans` times.
fn cross_random_maps(
    radius: Coord,
    blocked: impl Fn(u64) -> usize,
    replans: u32,
    ticks: u32,
) -> Crossing {
    let mut crossing = Crossing::default();
    for seed in 1..=12_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, blocked(seed));
        // Units are `2 * radius` across, so the ground they can stand on is
        // the map shrunk by their radius.
        let mesh = map
            .terrain()
            .generate(&Layer::new(radius, 250))
            .expect("the map makes a mesh");
        let mut spots: Vec<Point> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .map(|cell| map.centre(cell))
            .filter(|&centre| mesh.nearest(centre, 0).is_some_and(|at| at.point == centre))
            .collect();
        let mut take = |spots: &mut Vec<Point>| spots.swap_remove(rng.below(spots.len()));
        let (mut starts, mut goals) = (Vec::new(), Vec::new());
        for _ in 0..40 {
            starts.push(take(&mut spots));
        }
        let mut spots_again: Vec<Point> = starts.clone();
        spots_again.extend(spots);
        for _ in 0..40 {
            goals.push(take(&mut spots_again));
        }
        let plans: Vec<Plan> = (0..40)
            .map(|k| Plan {
                letter: char::from_u32(0x100 + k as u32).unwrap(),
                start: starts[k],
                goal: Some(goals[k]),
                weight: 1,
            })
            .collect();
        let config = Config {
            radius,
            ..Config::default()
        };
        let mut run = Scenario::new(map, mesh, plans, config);
        let mut sent = [0; 40];
        let mut read = 0;
        for _ in 0..ticks {
            run.step();
            let fresh: Vec<Event> = run.events[read..].iter().map(|&(_, event)| event).collect();
            read = run.events.len();
            for event in fresh {
                if let Event::Stalled(id) | Event::NeedsRoute(id) = event {
                    let k = run.units.iter().position(|unit| unit.id == id).unwrap();
                    if sent[k] < replans && run.send(k) {
                        sent[k] += 1;
                        crossing.replanned += 1;
                    }
                }
            }
        }

        for (k, unit) in run.units.iter().enumerate() {
            let at = run.at(k);
            let told = run.events.iter().any(|&(_, event)| {
                matches!(event, Event::Arrived(id) | Event::Stalled(id) | Event::NeedsRoute(id) if id == unit.id)
            });
            match run.status(k) {
                None => crossing.no_route += 1,
                Some(Status::Arrived) => crossing.arrived += 1,
                Some(status) => {
                    if status == Status::Moving {
                        crossing.unfinished += 1;
                    } else {
                        let others = || (0..40).filter(|&j| j != k);
                        let apart = |from: Point, j: usize| dist(from, run.at(j));
                        let d = i64::from(radius);
                        let case = if others().any(|j| apart(goals[k], j) < 2 * d) {
                            0
                        } else if others()
                            .any(|j| apart(at, j) < 3 * d && run.status(j) != Some(Status::Moving))
                        {
                            1
                        } else {
                            2
                        };
                        crossing.why[case] += 1;
                        if !told {
                            crossing
                                .faults
                                .push(format!("seed {seed}: unit {k} was never told so"));
                        }
                    }
                    crossing.lost.push(format!(
                        "seed {seed}: unit {k} {status:?} at {at:?}, goal {:?}, {} mm off, sent {} times",
                        goals[k],
                        dist(at, goals[k]),
                        sent[k],
                    ));
                }
            }
        }

        // How far into each other two units stayed for 11 ticks running, at
        // the worst: for every pair, the least overlap over any 11 ticks in
        // a row, and the most of those.
        for a in 0..40 {
            for b in a + 1..40 {
                let overlap: Vec<f64> = (0..run.trace.len())
                    .map(|tick| run.radii(a, b) - run.gap(tick, a, b))
                    .collect();
                let held = overlap
                    .windows(11)
                    .map(|window| window.iter().copied().fold(f64::INFINITY, f64::min))
                    .fold(0.0, f64::max);
                crossing.sustained = crossing.sustained.max(held / 1000.0);
            }
        }
    }
    crossing
}

#[test]
fn crowds_cross_open_ground_and_nearly_every_unit_arrives() {
    // 480 units on open ground, with no route given again. Measured: 454
    // arrive, 94.6 per cent, a little short of 95. The 26 that do not are
    // stalled for good: a unit that gets no 500 mm nearer in 100 ticks is
    // `Stalled`, and stops, and most of those are held up round a knot of
    // units at rest that a straight route has no way round. In 21 of the 26
    // another unit is on their goal, and in 13 of those 21 it is a unit
    // 1.5 to 5 m from its own goal: 11 that arrived and were pushed aside by
    // units passing (a unit at rest gives way and does not go back), 2 that
    // were stalled. Waiting longer before a unit is called stalled gains
    // little (160 ticks: 458 arrive, 240 ticks: 460), and sending those units
    // again is what gets them in: the mazes below do.
    let crossing = cross_random_maps(500, |_| 0, 0, 600);
    assert!(crossing.faults.is_empty(), "{:#?}", crossing.faults);
    assert_eq!(crossing.unfinished, 0);
    assert_eq!(crossing.no_route, 0);
    assert!(
        crossing.arrived * 100 >= 480 * 94,
        "{} arrived of 480: {:#?}",
        crossing.arrived,
        crossing.lost
    );
    // And they did not run each other over: nothing like an overlap of 100
    // mm for as much as half a second.
    assert!(crossing.sustained < 20.0, "{} mm", crossing.sustained);
}

#[test]
fn crowds_cross_random_mazes_and_every_unit_arrives_or_says_why() {
    // Mazes with 9 to 20 per cent of the ground blocked, and the units the
    // width of one cell, so that every gap is one unit wide and units that
    // meet head on in one cannot pass: they stall, and the crowd says so.
    // 100 of the 480 units start and end on ground that is not joined, so
    // they have no route; of the other 380, 121 arrive.
    let crossing = cross_random_maps(500, |seed| 8 + seed as usize, 0, 600);
    assert!(crossing.faults.is_empty(), "{:#?}", crossing.faults);
    assert_eq!(crossing.unfinished, 0);
    assert!(
        crossing.arrived > 100 && crossing.lost.len() > 100,
        "{crossing:#?}"
    );
    assert!(crossing.sustained < 50.0, "{} mm", crossing.sustained);
}

#[test]
fn crowds_of_units_one_gap_wide_sent_again_when_stalled_get_through_random_mazes() {
    // The same mazes, with a unit that reports `Stalled` or `NeedsRoute` sent
    // again, as a game does, up to 5 times, for 30 s. Of the 380 units that
    // have a route (the others start and end on ground that is not joined,
    // and stand where they start), 245 arrive. Of the other 135, 49 are still
    // on their way when the time is up and 86 have stopped: 27 with another
    // unit on their goal (a unit with no route stands on its start for good,
    // and that may be another's goal), 26 at rest beside units at rest, in
    // a gap one unit wide that they shut, and 33 on their own, having used up
    // their 5 routes, which a unit that others push off its route in a gap one
    // wide does quickly. Given 60 s, 253 arrive; given 60 s and 20 routes, 303
    // arrive and 76 are still trying, so most of the others are slow, not
    // lost. A gap one wide has room for one unit, so two that meet head on in
    // one never pass, whatever route they are given.
    let crossing = cross_random_maps(500, |seed| 8 + seed as usize, 5, 600);
    assert!(crossing.faults.is_empty(), "{:#?}", crossing.faults);
    assert!(
        crossing.arrived >= 240,
        "{} arrived: {:#?}",
        crossing.arrived,
        crossing.lost
    );
    // Two units head on in a gap one wide push into each other. The most that
    // any two stayed overlapped for half a second was 112 mm of 1000.
    assert!(crossing.sustained < 150.0, "{} mm", crossing.sustained);
}

#[test]
fn crowds_of_units_half_a_gap_wide_sent_again_when_stalled_get_through_random_mazes() {
    // The same, with units half as wide, which two can pass in a gap one cell
    // wide: 372 of the 380 arrive in 30 s. Of the 8 that do not, 5 are still
    // on their way, 1 has another unit on its goal, and 2 are on their own
    // having used up their 5 routes.
    let crossing = cross_random_maps(250, |seed| 8 + seed as usize, 5, 600);
    assert!(crossing.faults.is_empty(), "{:#?}", crossing.faults);
    assert!(
        crossing.arrived >= 365,
        "{} arrived: {:#?}",
        crossing.arrived,
        crossing.lost
    );
    assert!(crossing.sustained < 50.0, "{} mm", crossing.sustained);
}
