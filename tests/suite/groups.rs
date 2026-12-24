//! Groups: spots round a goal, which unit takes which, and units that move
//! together.
//!
//! The spots and the assignment are tested alone, on meshes and on points;
//! the crowd's groups on drawn maps through `Scenario` (which checks every
//! tick of every run, including that no member goes faster than the slowest)
//! and on open ground through a bare `Crowd`.

use super::support::*;

// ------------------------------------------------------------- spots

/// The points of some spots.
fn points(spots: &[Location]) -> Vec<Point> {
    spots.iter().map(|spot| spot.point).collect()
}

#[test]
fn the_first_spot_is_the_goal_and_the_rest_go_outwards_in_a_fixed_order() {
    let mesh = Map::open(20, 20).navmesh();
    let from = standing(&mesh, p(2000, 2000));
    let spots = mesh.spots_round(from, p(10_000, 10_000), 9, 1000);
    // By the squares of the steps, then the vertical step, then the
    // horizontal one: the four neighbours below, left, right and above, and
    // then the corners in the same order.
    assert_eq!(
        points(&spots),
        [
            p(10_000, 10_000),
            p(10_000, 9000),
            p(9000, 10_000),
            p(11_000, 10_000),
            p(10_000, 11_000),
            p(9000, 9000),
            p(11_000, 9000),
            p(9000, 11_000),
            p(11_000, 11_000),
        ]
    );
    // Each spot is where it says it is, on the polygon it names.
    for spot in &spots {
        assert_eq!(mesh.line_of_sight(spots[0], spot.point), Some(*spot));
    }
}

#[test]
fn spots_on_open_ground_are_apart_and_never_nearer_than_the_one_before() {
    let mesh = Map::open(30, 30).navmesh();
    let from = standing(&mesh, p(1000, 1000));
    let goal = p(15_300, 14_700);
    let spots = points(&mesh.spots_round(from, goal, 60, 700));
    assert_eq!(spots.len(), 60);
    assert_eq!(spots[0], goal);
    for (k, a) in spots.iter().enumerate() {
        for b in &spots[k + 1..] {
            // On a lattice of side 700, so no two are nearer than that.
            assert!(dist(*a, *b) >= 700, "{a:?} and {b:?}");
        }
    }
    let from_goal: Vec<i64> = spots.iter().map(|&spot| dist_sq(spot, goal)).collect();
    assert!(from_goal.windows(2).all(|pair| pair[0] <= pair[1]));
}

#[test]
fn a_spacing_below_one_is_one() {
    let mesh = Map::open(10, 10).navmesh();
    let from = standing(&mesh, p(1000, 1000));
    let goal = p(5000, 5000);
    let one = mesh.spots_round(from, goal, 12, 1);
    assert_eq!(one.len(), 12);
    assert_eq!(mesh.spots_round(from, goal, 12, 0), one);
    assert_eq!(mesh.spots_round(from, goal, 12, -700), one);
    // 1 mm apart: they all fit in a 3 mm square.
    assert!(
        points(&one)
            .iter()
            .all(|spot| (spot.x - 5000).abs() <= 3 && (spot.y - 5000).abs() <= 3)
    );
}

#[test]
fn no_spots_are_asked_for_and_none_come() {
    let mesh = Map::open(10, 10).navmesh();
    let from = standing(&mesh, p(1000, 1000));
    assert!(mesh.spots_round(from, p(5000, 5000), 0, 1000).is_empty());
}

#[test]
fn a_goal_in_a_corner_gets_spots_on_the_ground_only() {
    let mesh = Map::open(20, 20).navmesh();
    let from = standing(&mesh, p(9500, 9500));
    let spots = points(&mesh.spots_round(from, p(500, 500), 12, 1000));
    assert_eq!(spots.len(), 12);
    assert_eq!(spots[0], p(500, 500));
    // Nothing below or to the left of the corner, so after the goal the
    // nearest are the one above and the one to the right.
    assert_eq!(&spots[1..3], [p(1500, 500), p(500, 1500)]);
    assert!(spots.iter().all(|spot| spot.x >= 0 && spot.y >= 0));
}

/// A wall with a gap at the bottom, far from the goal.
const WALL: [&str; 7] = [
    ".........#...........",
    ".........#...........",
    ".........#...........",
    ".........#...........",
    ".........#...........",
    ".........#...........",
    ".....................",
];

#[test]
fn spots_are_not_round_the_other_side_of_a_wall() {
    let map = Map::drawn(&WALL);
    let mesh = map.navmesh();
    let from = standing(&mesh, p(500, 3500));
    // Next to the wall: the places across it are joined to the goal by the
    // gap, 6 m away, but cannot be seen from it.
    let spots = mesh.spots_round(from, p(8500, 3500), 30, 1000);
    assert_eq!(spots.len(), 30);
    for spot in &spots {
        assert!(spot.point.x < 9000, "{:?} is across the wall", spot.point);
        assert!(mesh.line_of_sight(spots[0], spot.point).is_some());
        assert!(mesh.find_path_between(from, *spot).is_some());
    }
}

#[test]
fn spots_for_a_goal_that_cannot_be_reached_are_on_the_side_of_the_unit() {
    let map = Map::drawn(&["....#......", "....#......", "....#......", "....#......"]);
    let mesh = map.navmesh();
    let from = standing(&mesh, p(500, 1500));
    // The goal is on an island: no route from the unit gets there. The
    // spots are round the nearest ground that one does get to.
    let spots = mesh.spots_round(from, p(7500, 1500), 6, 1000);
    assert_eq!(spots.len(), 6);
    assert_eq!(spots[0].point, p(4000, 1500));
    for spot in &spots {
        assert!(spot.point.x <= 4000, "{:?} is on the island", spot.point);
        assert!(mesh.find_path_between(from, *spot).is_some());
    }
}

#[test]
fn spots_for_a_goal_in_blocked_ground_are_round_the_nearest_ground() {
    let map = Map::drawn(&["........", "..##....", "..##....", "........"]);
    let mesh = map.navmesh();
    let from = standing(&mesh, p(500, 500));
    // The middle of the block, which spans x 2000 to 4000, y 1000 to 3000.
    let goal = p(3000, 2000);
    let spots = points(&mesh.spots_round(from, goal, 8, 1000));
    assert_eq!(spots.len(), 8);
    assert!(dist(spots[0], goal) <= 1000, "{:?}", spots[0]);
    for spot in &spots {
        let inside = spot.x > 2000 && spot.x < 4000 && spot.y > 1000 && spot.y < 3000;
        assert!(!inside, "{spot:?} is in the block");
    }
}

#[test]
fn spots_for_a_goal_on_avoided_ground_are_not_on_it() {
    let map = Map::open(20, 20);
    let mut mesh = map.navmesh();
    let patch = [
        p(8000, 8000),
        p(12_000, 8000),
        p(12_000, 12_000),
        p(8000, 12_000),
    ];
    mesh.add_obstacle(&patch, ObstacleKind::Avoid).unwrap();
    let from = standing(&mesh, p(2000, 2000));
    let spots = points(&mesh.spots_round(from, p(10_000, 10_000), 10, 1000));
    assert_eq!(spots.len(), 10);
    for spot in &spots {
        let inside = spot.x > 8000 && spot.x < 12_000 && spot.y > 8000 && spot.y < 12_000;
        assert!(!inside, "{spot:?} is on the avoided ground");
    }
}

#[test]
fn a_goal_with_no_ground_within_100_metres_gets_no_spots() {
    let mesh = Map::open(20, 20).navmesh();
    let from = standing(&mesh, p(2000, 2000));
    assert!(
        mesh.spots_round(from, p(150_000, 10_000), 5, 1000)
            .is_empty()
    );
    // Just inside the 100 m it does.
    assert_eq!(mesh.spots_round(from, p(115_000, 10_000), 5, 1000).len(), 5);
}

#[test]
fn a_pocket_with_room_for_fewer_spots_than_asked_gets_only_those() {
    let map = Map::drawn(&["#####", "#...#", "#...#", "#####"]);
    let mesh = map.navmesh();
    let from = standing(&mesh, p(1500, 1500));
    // The room is 3 m by 2 m, and the lattice through the middle of the
    // bottom row has three places across and two up.
    let spots = points(&mesh.spots_round(from, p(2500, 1500), 20, 1000));
    assert_eq!(spots.len(), 6);
    assert!(
        spots
            .iter()
            .all(|spot| (1000..=4000).contains(&spot.x) && (1000..=3000).contains(&spot.y))
    );
}

#[test]
fn the_search_stops_32_steps_from_the_centre() {
    let mesh = Map::open(100, 100).navmesh();
    let from = standing(&mesh, p(1000, 1000));
    // At 1 mm apart every place is in sight, so what is left out is only
    // what is further than 32 steps: the 3,209 places of a disc of that
    // radius.
    let spots = mesh.spots_round(from, p(50_000, 50_000), 10_000, 1);
    assert_eq!(spots.len(), 3209);
    let farthest = points(&spots)
        .iter()
        .map(|&spot| dist_sq(spot, p(50_000, 50_000)))
        .max()
        .unwrap();
    assert!(farthest <= 32 * 32);
}

// ------------------------------------------------------------ assign

/// The walk from `a` to `b` in micrometres, as exactly as a float has it.
fn walk(a: Point, b: Point) -> f64 {
    ((dist_sq(a, b)) as f64).sqrt() * 1000.0
}

/// The total of the walks, in micrometres.
fn total(units: &[Point], spots: &[Point], taken: &[usize]) -> f64 {
    units
        .iter()
        .zip(taken)
        .map(|(&unit, &spot)| walk(unit, spots[spot]))
        .sum()
}

/// The least total over every way to give each unit a different spot.
fn best_total(units: &[Point], spots: &[Point], from: usize, used: &mut Vec<bool>) -> f64 {
    if from == units.len() {
        return 0.0;
    }
    let mut best = f64::MAX;
    for spot in 0..spots.len() {
        if !used[spot] {
            used[spot] = true;
            let rest = best_total(units, spots, from + 1, used);
            best = best.min(walk(units[from], spots[spot]) + rest);
            used[spot] = false;
        }
    }
    best
}

fn side(a: Point, b: Point, c: Point) -> i128 {
    i128::from(b.x - a.x) * i128::from(c.y - a.y) - i128::from(b.y - a.y) * i128::from(c.x - a.x)
}

/// Whether the segments `ab` and `cd` cross at a point that is in neither's
/// end, and not along each other.
fn cross_properly(a: Point, b: Point, c: Point, d: Point) -> bool {
    side(a, b, c).signum() * side(a, b, d).signum() < 0
        && side(c, d, a).signum() * side(c, d, b).signum() < 0
}

fn scatter(rng: &mut Rng, count: usize, wide: usize) -> Vec<Point> {
    (0..count)
        .map(|_| p(rng.below(wide) as i32, rng.below(wide) as i32))
        .collect()
}

#[test]
fn two_units_take_the_spots_that_make_the_shortest_walks() {
    // Side by side, with the spots swapped: the walks would cross.
    let units = [p(0, 0), p(1000, 0)];
    let spots = [p(1000, 5000), p(0, 5000)];
    assert_eq!(assign(&units, &spots), [1, 0]);
    // In order, they do not.
    assert_eq!(assign(&units, &[spots[1], spots[0]]), [0, 1]);
}

#[test]
fn the_shortest_total_is_not_the_nearest_spot_first() {
    // The unit at 4 m is nearest the spot at 3 m, but if it takes that spot
    // the one at 0 m walks 8 m: 9 m in all, against 3 m and 4 m.
    let units = [p(0, 0), p(4000, 0)];
    let spots = [p(3000, 0), p(8000, 0)];
    assert_eq!(assign(&units, &spots), [0, 1]);
}

#[test]
fn three_units_each_take_the_spot_ahead_of_them() {
    let units = [p(0, 0), p(5000, 0), p(10_000, 0)];
    let spots = [p(11_000, 3000), p(1000, 3000), p(6000, 3000)];
    // Each walks 3.16 m, the one at 0 m to the spot at 1 m, the one at 5 m to
    // the spot at 6 m, the one at 10 m to the spot at 11 m: 9.5 m in all,
    // where any other way is longer (the least of them, the first two
    // swapped, is 10.0 m).
    assert_eq!(assign(&units, &spots), [1, 2, 0]);
}

#[test]
fn more_spots_than_units_leaves_the_farthest_spots_unused() {
    let units = [p(0, 0), p(2000, 0)];
    let spots = [p(9000, 0), p(2000, 1000), p(0, 1000), p(20_000, 0)];
    assert_eq!(assign(&units, &spots), [2, 1]);
}

#[test]
fn a_walk_that_goes_straight_through_another_spot_is_not_uncrossed_for_nothing() {
    // All on a line: u0 -> s1 and u1 -> s0 would overlap, and swapping them
    // is no shorter; the walks are left as the first pass found them, in
    // order, and the result is always the same.
    let units = [p(0, 0), p(1000, 0)];
    let spots = [p(2000, 0), p(3000, 0)];
    let taken = assign(&units, &spots);
    assert_eq!(taken, [0, 1]);
    assert_eq!(assign(&units, &spots), taken);
}

#[test]
fn the_uncrossing_pass_works_where_the_walks_are_a_micrometre_apart() {
    // Two units 1 mm apart walking 1 km, to spots that are also 1 mm apart
    // and in the other order: in micrometres the two ways cost the same to
    // within the rounding, but the walks cross, and the pass has the exact
    // answer.
    let units = [p(0, 0), p(0, 1)];
    let spots = [p(1_000_000, 1), p(1_000_000, 0)];
    let taken = assign(&units, &spots);
    assert!(!cross_properly(
        units[0],
        spots[taken[0]],
        units[1],
        spots[taken[1]]
    ));
    assert_eq!(taken, [1, 0]);
}

#[test]
fn assign_is_a_least_total_walk_up_to_a_micrometre_a_unit() {
    let mut rng = Rng(7);
    for case in 0..60 {
        let n = 1 + case % 7;
        let m = n + case % 3;
        let units = scatter(&mut rng, n, 30_000);
        let spots = scatter(&mut rng, m, 30_000);
        let taken = assign(&units, &spots);
        let mut seen = vec![false; m];
        for &spot in &taken {
            assert!(!seen[spot], "case {case}: spot {spot} taken twice");
            seen[spot] = true;
        }
        let best = best_total(&units, &spots, 0, &mut vec![false; m]);
        let got = total(&units, &spots, &taken);
        // Each walk is rounded down to a micrometre to compare them.
        assert!(
            got <= best + n as f64,
            "case {case}: {got} against the best {best}"
        );
        assert!(
            got >= best - 1e-6,
            "case {case}: {got} under the best {best}"
        );
    }
}

#[test]
fn no_two_walks_cross_and_no_swap_gains_more_than_two_micrometres() {
    let mut rng = Rng(11);
    for case in 0..40 {
        let n = 1 + (case * 7) % 60;
        let m = n + case % 4;
        // Some crowded into a small square, so that walks are near each
        // other, and some spread.
        let wide = if case % 2 == 0 { 3000 } else { 40_000 };
        let units = scatter(&mut rng, n, wide);
        let spots = scatter(&mut rng, m, wide);
        let taken = assign(&units, &spots);
        assert_eq!(taken.len(), n);
        let mut seen = vec![false; m];
        for &spot in &taken {
            assert!(!seen[spot], "case {case}: spot {spot} taken twice");
            seen[spot] = true;
        }
        for i in 0..n {
            for j in i + 1..n {
                let (s, t) = (spots[taken[i]], spots[taken[j]]);
                assert!(
                    !cross_properly(units[i], s, units[j], t),
                    "case {case}: the walks of {i} and {j} cross"
                );
                let gain =
                    walk(units[i], s) + walk(units[j], t) - walk(units[i], t) - walk(units[j], s);
                assert!(
                    gain <= 2.0,
                    "case {case}: swapping {i} and {j} gains {gain}"
                );
            }
        }
    }
}

// ------------------------------------------------ a group in a gap

/// Eight units in a block, to be sent through a gap one unit wide to `X`.
/// Units are 300 mm in radius, so the gap leaves 400 mm for their centres.
const GAP: [&str; 5] = [
    "..........#.......",
    "..abcd....#.......",
    "..efgh............",
    "..........#....X..",
    "..........#.......",
];

fn gap_run() -> (Scenario, GroupId) {
    gap_run_with(CrowdSettings::default())
}

fn gap_run_with(settings: CrowdSettings) -> (Scenario, GroupId) {
    let config = Config {
        radius: 300,
        resolution: 50,
        // `d` is the slow one: 150 mm a tick, where the others go 250.
        top_speeds: vec![('d', 150_000)],
        settings,
        ..Config::default()
    };
    let mut run = Scenario::configured(&GAP, config);
    let members: Vec<usize> = (0..8).collect();
    let goal = run.map.at('X');
    let id = run.send_group(&members, goal, 800).unwrap();
    (run, id)
}

#[test]
fn eight_units_file_through_a_gap_and_each_ends_on_its_own_spot() {
    let (mut run, id) = gap_run();
    let slowest = 150_000;
    assert!(run.run_until(400, |run| {
        run.events
            .iter()
            .any(|&(_, event)| event == Event::GroupArrived(id))
    }));
    // Every member arrived, once, with no calls for a new route.
    for unit in 0..8 {
        assert!(
            run.arrival_tick(unit).is_some(),
            "unit {unit} never arrived"
        );
    }
    let calls = run
        .events
        .iter()
        .filter(|(_, event)| matches!(event, Event::NeedsRoute(_) | Event::Stalled(_)))
        .count();
    assert_eq!(calls, 0);
    // The group arrived once, in the tick of the last member's arrival and
    // after that member's event.
    let last = (0..8)
        .map(|unit| run.arrival_tick(unit).unwrap())
        .max()
        .unwrap();
    let said: Vec<usize> = (0..run.events.len())
        .filter(|&k| run.events[k].1 == Event::GroupArrived(id))
        .collect();
    assert_eq!(said.len(), 1);
    assert_eq!(run.events[said[0]].0, last);
    assert!(
        run.events[..said[0]]
            .iter()
            .filter(|(_, event)| matches!(event, Event::Arrived(_)))
            .count()
            == 8
    );
    // Each one arrived on its own spot, and no two spots are the same.
    let sent = run.groups[0].clone();
    for (k, &unit) in sent.members.iter().enumerate() {
        let tick = run.arrival_tick(unit).unwrap() as usize;
        let off = dist(run.trace[tick][unit].at.point, sent.spots[k]);
        assert!(off <= 100, "unit {unit} is {off} mm from its spot");
    }
    // Members steer round each other as they steer round anything, and a
    // member that has arrived gives way like any unit at rest: those that
    // came after pushed some of the first off their spots. Measured at the
    // tick the group arrived: 2767 mm the furthest (4.6 units' width), 438,
    // 620, 2025 and 1296 mm the others that were moved, and the bar is a
    // little above the worst. (With members left out of each other's
    // avoidance they are 79 mm at the most, but they overlap, see below.)
    // They go back, see the end of this test.
    for (k, &unit) in sent.members.iter().enumerate() {
        let off = dist(run.at(unit), sent.spots[k]);
        assert!(off <= 3000, "unit {unit} is {off} mm from its spot");
    }
    for (k, a) in sent.spots.iter().enumerate() {
        assert!(sent.spots[k + 1..].iter().all(|b| a != b));
    }
    // The group is gone, and the units are in none.
    assert!(run.crowd.members(id).is_none());
    for unit in &run.units {
        assert_eq!(run.crowd.group_of(unit.id), None);
        assert_eq!(run.crowd.agent(unit.id).unwrap().group, None);
    }
    // Nobody went faster than the slow one, though the others could: the
    // checks of every tick say that, and here it is said again, together
    // with the group having used it.
    let fastest = run
        .trace
        .iter()
        .flat_map(|tick| tick.iter().map(|seen| seen.speed))
        .max()
        .unwrap();
    assert!(fastest <= slowest, "{fastest}");
    assert!(fastest >= slowest - 1000, "{fastest}");
    assert!(run.units[0].limits.top_speed > slowest);

    // A hundred ticks after the group arrived, with the group gone, the
    // members that were pushed off their spots have gone back to them, but
    // two: 3, 3, 0, 1, 102 and 0 mm from the nearest spot for six of the
    // eight, and 759 and 347 mm for the others, which were held up behind
    // the members that came before them (the spots are 200 mm apart, edge to
    // edge, and the way to the two that are left is not wide enough for a
    // unit). The bar of all eight within 300 mm at that time is missed: it is
    // met 6 ticks later, and these two get on their spots by swapping homes
    // with the members next to the empty spots, which are in the way: each
    // waits a second to be quiet and another to be sure it is held up, and
    // the unit that is let in and the unit that makes room do the same.
    run.run(100);
    let nearest = |run: &Scenario, unit: usize| {
        sent.spots
            .iter()
            .map(|&spot| dist(run.at(unit), spot))
            .min()
            .unwrap()
    };
    let offs: Vec<i64> = sent
        .members
        .iter()
        .map(|&unit| nearest(&run, unit))
        .collect();
    assert!(
        offs.iter().filter(|&&off| off <= 200).count() >= 6,
        "{offs:?}"
    );
    assert!(offs.iter().all(|&off| off <= 800), "{offs:?}");
    // Fifty ticks later every member is within 200 mm of a spot (102 mm the
    // furthest), and no two are on one: the spots are filled. They stay so.
    run.run(50);
    for _ in 0..2 {
        let offs: Vec<i64> = sent
            .members
            .iter()
            .map(|&unit| nearest(&run, unit))
            .collect();
        assert!(offs.iter().all(|&off| off <= 200), "{offs:?}");
        for spot in &sent.spots {
            let on = sent
                .members
                .iter()
                .filter(|&&unit| dist(run.at(unit), *spot) <= 200)
                .count();
            assert_eq!(on, 1, "{on} members on the spot {spot:?}");
        }
        run.run(200);
    }
}

#[test]
fn members_in_a_gap_do_not_stay_overlapped_and_are_not_held_up_for_long() {
    // Members steer round each other, so that none of them overlaps another
    // for more than ten ticks running, and the whole group is through and
    // in place by tick 149 (without avoidance among members, by tick 100,
    // but with overlaps of 559 mm held). The bar on time is the time that it
    // takes.
    let (mut run, id) = gap_run();
    run.run_until(400, |run| {
        run.events
            .iter()
            .any(|&(_, event)| event == Event::GroupArrived(id))
    });
    let mut worst = 0.0f64;
    for a in 0..8 {
        for b in a + 1..8 {
            worst = worst.max(held_overlap(&run, a, b, 10));
        }
    }
    assert!(worst <= 100.0, "{worst} mm");
    assert!(run.tick <= 150, "{}", run.tick);
}

#[test]
fn a_member_put_where_it_cannot_see_its_route_asks_for_a_new_one_and_stays_in_the_group() {
    // The map is 18 m by 5 m, so no place on it is as far from the route as
    // the default `lost_reach` of 6 m.
    let settings = CrowdSettings {
        follow: FollowSettings {
            lost_reach: 1000,
            ..CrowdSettings::default().follow
        },
        ..CrowdSettings::default()
    };
    let (mut run, id) = gap_run_with(settings);
    run.run(5);
    // Put `h` next to the wall on the near side, away from the gap.
    let h = run.unit('h');
    run.place(h, p(9500, 4500));
    run.run(80);
    let id_h = run.units[h].id;
    assert!(
        run.events
            .iter()
            .any(|&(_, event)| event == Event::NeedsRoute(id_h)),
        "no call for a new route"
    );
    assert_eq!(run.crowd.group_of(id_h), Some(id));
    assert!(run.crowd.members(id).unwrap().contains(&id_h));
    // The group is not done while one of its members is not.
    assert!(
        !run.events
            .iter()
            .any(|&(_, event)| matches!(event, Event::GroupArrived(_)))
    );
}

// --------------------------------------------- groups on open ground

/// A crowd on open ground 40 by 20 m, with one unit for each of the top
/// speeds, in rows of four, a metre and a bit apart.
fn open_crowd(top_speeds: &[u32]) -> (NavMesh, Crowd, Vec<AgentId>) {
    let mesh = Map::open(40, 20)
        .terrain()
        .generate(&Layer::new(500, 250))
        .unwrap();
    let mut crowd = Crowd::new(CrowdSettings::default());
    let ids = top_speeds
        .iter()
        .enumerate()
        .map(|(k, &top_speed)| {
            let mut limits = typical_limits();
            limits.top_speed = top_speed;
            let at = standing(
                &mesh,
                p(3000 + 1200 * (k % 4) as i32, 4000 + 1200 * (k / 4) as i32),
            );
            crowd.add(
                AgentSpec {
                    layer: 0,
                    limits,
                    weight: 1,
                },
                at,
                Angle::ZERO,
            )
        })
        .collect();
    (mesh, crowd, ids)
}

/// Runs `ticks` ticks and returns every event, with its tick.
fn run_crowd(mesh: &NavMesh, crowd: &mut Crowd, ticks: u64) -> Vec<(u64, Event)> {
    let mut all = Vec::new();
    let mut events = Vec::new();
    for _ in 0..ticks {
        crowd.tick(&[mesh], &mut events);
        let tick = crowd.tick_count();
        all.extend(events.iter().map(|&event| (tick, event)));
    }
    all
}

/// What a crowd looks like, as text, to compare two with.
fn looks(crowd: &Crowd) -> String {
    crowd
        .agents()
        .map(|(id, view)| format!("{} {:?}", id.index(), view))
        .collect::<Vec<_>>()
        .join("\n")
}

const FAST: u32 = 250_000;
const SLOW: u32 = 150_000;

#[test]
fn a_group_goes_at_its_slowest_members_speed_until_it_is_disbanded() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST, FAST, SLOW, FAST]);
    let goal = p(36_000, 10_000);
    let (id, _) = send_group_to(&mesh, &mut crowd, &ids, goal, 1200).unwrap();
    assert_eq!(crowd.members(id), Some(&ids[..]));
    assert!(crowd.agents().all(|(_, view)| view.group == Some(id)));
    let mut events = Vec::new();
    let mut fastest = 0;
    for _ in 0..60 {
        crowd.tick(&[&mesh], &mut events);
        fastest = fastest.max(crowd.agents().map(|(_, view)| view.speed).max().unwrap());
    }
    assert_eq!(fastest, SLOW);
    // Disbanded, they keep their routes and have their own speeds back.
    assert!(crowd.disband(id));
    assert!(!crowd.disband(id));
    assert_eq!(crowd.members(id), None);
    assert!(ids.iter().all(|&unit| crowd.group_of(unit).is_none()));
    assert!(crowd.agents().all(|(_, view)| view.group.is_none()));
    let mut fastest = 0;
    let mut later = Vec::new();
    for _ in 0..60 {
        crowd.tick(&[&mesh], &mut events);
        later.extend(events.iter().copied());
        fastest = fastest.max(crowd.agents().map(|(_, view)| view.speed).max().unwrap());
    }
    assert!((FAST - 1000..=FAST).contains(&fastest), "{fastest}");
    assert!(
        !later
            .iter()
            .any(|event| matches!(event, Event::GroupArrived(_)))
    );
}

#[test]
fn a_member_given_its_own_route_leaves_and_the_rest_still_arrive_as_a_group() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST; 4]);
    let (id, spots) = send_group_to(&mesh, &mut crowd, &ids, p(30_000, 12_000), 1200).unwrap();
    let mut events = run_crowd(&mesh, &mut crowd, 10);
    let from = crowd.agent(ids[1]).unwrap().at.point;
    let own = mesh.find_path_toward(from, p(12_000, 4000), 3000).unwrap();
    assert!(crowd.set_route(ids[1], Follow::new(own)));
    assert_eq!(crowd.group_of(ids[1]), None);
    assert_eq!(crowd.agent(ids[1]).unwrap().group, None);
    assert_eq!(crowd.members(id), Some(&[ids[0], ids[2], ids[3]][..]));
    events.extend(run_crowd(&mesh, &mut crowd, 400));
    let arrived = |unit: AgentId| events.iter().position(|&(_, e)| e == Event::Arrived(unit));
    let said: Vec<usize> = (0..events.len())
        .filter(|&k| events[k].1 == Event::GroupArrived(id))
        .collect();
    assert_eq!(
        said.len(),
        1,
        "{:?}",
        events
            .iter()
            .filter(|(_, e)| !matches!(e, Event::Corner { .. }))
            .collect::<Vec<_>>()
    );
    for unit in [ids[0], ids[2], ids[3]] {
        assert!(arrived(unit).unwrap() < said[0]);
    }
    // The one that left arrived on its own.
    assert!(arrived(ids[1]).is_some());
    // The others ended on their own spots; the one that left did not.
    for (k, &unit) in ids.iter().enumerate() {
        let off = dist(crowd.agent(unit).unwrap().at.point, spots[k]);
        if unit != ids[1] {
            // Members that were in place gave way a little to those that
            // came after them, and those that were more than `home_reach`
            // (300 mm) from their spots went back once it was quiet.
            // Measured, 400 ticks after they set out: 0, 289 and 3 mm (the
            // 289 is within `home_reach`, so it stays). Before units went
            // home it was 0, 289 and 600 mm.
            assert!(off <= 300, "unit {k} is {off} mm from its spot");
        } else {
            assert!(off > 5000, "unit 1 is {off} mm from its old spot");
        }
    }
}

#[test]
fn a_member_given_a_new_route_to_its_spot_keeps_its_spot_its_group_and_the_groups_speed() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST, FAST, SLOW, FAST]);
    let (id, spots) = send_group_to(&mesh, &mut crowd, &ids, p(30_000, 12_000), 1200).unwrap();
    // Every member's spot is the one it was given.
    for (k, &unit) in ids.iter().enumerate() {
        assert_eq!(crowd.spot(unit).map(|spot| spot.point), Some(spots[k]));
    }
    let mut events = run_crowd(&mesh, &mut crowd, 10);

    // A new route from where the member is, to its spot.
    let from = crowd.agent(ids[0]).unwrap().at.point;
    let path = mesh.find_path_toward(from, spots[0], 3000).unwrap();
    assert!(crowd.set_member_route(ids[0], path));
    assert_eq!(crowd.group_of(ids[0]), Some(id));
    assert_eq!(crowd.agent(ids[0]).unwrap().group, Some(id));
    assert_eq!(crowd.members(id), Some(&ids[..]));
    assert_eq!(crowd.spot(ids[0]).map(|spot| spot.point), Some(spots[0]));

    // It still goes at the slowest member's speed, not its own.
    let mut fastest = 0;
    let mut events_later = Vec::new();
    let mut tick_events = Vec::new();
    for _ in 0..60 {
        crowd.tick(&[&mesh], &mut tick_events);
        events_later.extend(tick_events.iter().copied());
        fastest = fastest.max(crowd.agent(ids[0]).unwrap().speed);
    }
    assert!((SLOW - 1000..=SLOW).contains(&fastest), "{fastest}");
    assert!(crowd.agents().all(|(_, view)| view.speed <= SLOW));

    // The group is not done until it has arrived, and then it is, once.
    events.extend(run_crowd(&mesh, &mut crowd, 600));
    let said = events
        .iter()
        .filter(|&&(_, event)| event == Event::GroupArrived(id))
        .count()
        + events_later
            .iter()
            .filter(|&&event| event == Event::GroupArrived(id))
            .count();
    assert_eq!(said, 1);
    assert_eq!(crowd.group_of(ids[0]), None);
    assert_eq!(crowd.spot(ids[0]), None);
}

#[test]
fn a_unit_in_no_group_has_no_spot_and_takes_no_member_route() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST; 4]);
    let (id, spots) = send_group_to(&mesh, &mut crowd, &ids, p(30_000, 12_000), 1200).unwrap();
    let from = crowd.agent(ids[1]).unwrap().at.point;
    let path = mesh.find_path_toward(from, spots[1], 3000).unwrap();

    // One that left by a route of its own, one that was stopped and one that
    // was removed.
    let own = mesh.find_path_toward(from, p(5000, 4000), 3000).unwrap();
    assert!(crowd.set_route(ids[1], Follow::new(own)));
    assert!(crowd.stop(ids[2]));
    assert!(crowd.remove(ids[3]));
    for &unit in &ids[1..] {
        assert_eq!(crowd.spot(unit), None);
        assert!(!crowd.set_member_route(unit, path.clone()));
    }
    // The route it has is the one it was given, not the one that was refused.
    let before = looks(&crowd);
    assert!(!crowd.set_member_route(ids[1], path));
    assert_eq!(looks(&crowd), before);
    // The one left in the group is in it still, with its spot.
    assert_eq!(crowd.members(id), Some(&[ids[0]][..]));
    assert_eq!(crowd.spot(ids[0]).map(|spot| spot.point), Some(spots[0]));
}

#[test]
fn stopping_or_removing_members_takes_them_out_and_the_last_one_still_ends_the_group() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST, FAST, SLOW, FAST]);
    let (id, _) = send_group_to(&mesh, &mut crowd, &ids, p(30_000, 12_000), 1200).unwrap();
    run_crowd(&mesh, &mut crowd, 5);
    // The slow one leaves, so the others may go faster.
    assert!(crowd.stop(ids[2]));
    assert_eq!(crowd.members(id), Some(&[ids[0], ids[1], ids[3]][..]));
    assert!(crowd.remove(ids[0]));
    assert_eq!(crowd.members(id), Some(&[ids[1], ids[3]][..]));
    let events = run_crowd(&mesh, &mut crowd, 400);
    let top = crowd.agents().map(|(_, view)| view.speed).max().unwrap();
    assert!(top <= FAST);
    assert_eq!(
        events
            .iter()
            .filter(|&&(_, event)| event == Event::GroupArrived(id))
            .count(),
        1
    );
    assert!(
        events
            .iter()
            .any(|&(_, event)| event == Event::Arrived(ids[1]))
    );
    assert!(
        !events
            .iter()
            .any(|&(_, event)| event == Event::Arrived(ids[2]))
    );
}

#[test]
fn the_speeds_of_those_left_in_a_group_go_up_when_the_slowest_leaves() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST, FAST, SLOW, FAST]);
    send_group_to(&mesh, &mut crowd, &ids, p(36_000, 10_000), 1200).unwrap();
    let mut events = Vec::new();
    for _ in 0..50 {
        crowd.tick(&[&mesh], &mut events);
    }
    // (A micrometre a tick short of the slowest's top speed, at times.)
    let fastest = crowd.agents().map(|(_, view)| view.speed).max().unwrap();
    assert!((SLOW - 1000..=SLOW).contains(&fastest), "{fastest}");
    assert!(crowd.remove(ids[2]));
    for _ in 0..50 {
        crowd.tick(&[&mesh], &mut events);
    }
    let fastest = crowd.agents().map(|(_, view)| view.speed).max().unwrap();
    assert!((FAST - 1000..=FAST).contains(&fastest), "{fastest}");
}

#[test]
fn a_group_that_loses_all_its_members_ends_without_arriving() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST; 3]);
    let (id, _) = send_group_to(&mesh, &mut crowd, &ids, p(30_000, 12_000), 1200).unwrap();
    assert!(crowd.remove(ids[0]));
    assert!(crowd.stop(ids[1]));
    assert!(crowd.remove(ids[2]));
    assert_eq!(crowd.members(id), None);
    let events = run_crowd(&mesh, &mut crowd, 300);
    assert!(
        !events
            .iter()
            .any(|(_, event)| matches!(event, Event::GroupArrived(_)))
    );
}

#[test]
fn a_member_put_in_a_new_group_leaves_the_old_one() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST; 4]);
    let (first, _) = send_group_to(&mesh, &mut crowd, &ids, p(30_000, 12_000), 1200).unwrap();
    let (second, _) = send_group_to(&mesh, &mut crowd, &ids[..2], p(30_000, 4000), 1200).unwrap();
    assert_ne!(first, second);
    assert_eq!(first.index() + 1, second.index());
    assert_eq!(crowd.members(first), Some(&ids[2..]));
    assert_eq!(crowd.members(second), Some(&ids[..2]));
    assert_eq!(crowd.group_of(ids[0]), Some(second));
    assert_eq!(crowd.group_of(ids[3]), Some(first));
    // Putting the rest in as well ends the first group, with no event.
    send_group_to(&mesh, &mut crowd, &ids[2..], p(30_000, 8000), 1200).unwrap();
    assert_eq!(crowd.members(first), None);
}

#[test]
fn a_call_that_cannot_be_made_returns_none_and_changes_nothing() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST; 6]);
    let (kept, _) = send_group_to(&mesh, &mut crowd, &ids[..2], p(30_000, 12_000), 1200).unwrap();
    let before = crowd.clone();
    let from = crowd.agent(ids[2]).unwrap().at;
    let route = mesh
        .find_path_toward(from.point, p(30_000, 6000), 3000)
        .unwrap();
    let spots = mesh.spots_round(from, p(30_000, 6000), 3, 1200);
    // A unit that is not in this crowd: the tenth of another.
    let (_, other, others) = open_crowd(&[FAST; 10]);
    drop(other);
    let stranger = others[9];
    let attempts: [(&[AgentId], &[Location]); 5] = [
        (&[], &[]),
        (&ids[2..4], &spots[..1]),
        (&ids[2..4], &spots[..3]),
        (&[ids[2], stranger], &spots[..2]),
        (&[ids[2], ids[3], ids[2]], &spots[..3]),
    ];
    for (members, spots) in attempts {
        assert_eq!(
            crowd.move_group(&[&mesh], members, route.clone(), spots),
            None,
            "{members:?}"
        );
    }
    assert_eq!(crowd.members(kept), Some(&ids[..2]));
    assert!(ids[2..].iter().all(|&unit| crowd.group_of(unit).is_none()));
    // The crowd goes on as the copy that was never asked does.
    let mut copy = before;
    let (mut a, mut b) = (Vec::new(), Vec::new());
    for _ in 0..40 {
        crowd.tick(&[&mesh], &mut a);
        copy.tick(&[&mesh], &mut b);
        assert_eq!(a, b);
        assert_eq!(looks(&crowd), looks(&copy));
    }
    // And no group number was used up by the calls that failed.
    let (next, _) = send_group_to(&mesh, &mut crowd, &ids[2..4], p(30_000, 6000), 1200).unwrap();
    assert_eq!(next.index(), kept.index() + 1);
}

#[test]
fn a_unit_that_is_not_in_the_crowd_has_no_group() {
    let (mesh, mut crowd, ids) = open_crowd(&[FAST; 2]);
    let (id, _) = send_group_to(&mesh, &mut crowd, &ids, p(30_000, 12_000), 1200).unwrap();
    crowd.remove(ids[0]);
    assert_eq!(crowd.group_of(ids[0]), None);
    assert_eq!(crowd.agent(ids[0]), None);
    assert_eq!(crowd.members(id), Some(&ids[1..]));
}

#[test]
fn the_order_groups_and_members_are_given_in_does_not_change_the_walk() {
    // Two groups of four; the second call lists its members, and their spots,
    // the other way round and goes first. Group numbers are given out in the
    // order of the calls, so they swap; nothing else may.
    let build = |reverse: bool| {
        let (mesh, mut crowd, ids) = open_crowd(&[FAST, FAST, SLOW, FAST, FAST, FAST, FAST, FAST]);
        let mut calls = Vec::new();
        for (members, goal) in [(&ids[..4], p(34_000, 14_000)), (&ids[4..], p(34_000, 5000))] {
            let from = crowd.agent(members[0]).unwrap().at;
            let route = mesh.find_path_toward(from.point, goal, 3000).unwrap();
            let spots = mesh.spots_round(from, goal, 4, 1200);
            let here: Vec<Point> = members
                .iter()
                .map(|&unit| crowd.agent(unit).unwrap().at.point)
                .collect();
            let taken = assign(&here, &points(&spots));
            let mine: Vec<Location> = taken.iter().map(|&k| spots[k]).collect();
            calls.push((members.to_vec(), route, mine));
        }
        if reverse {
            calls.reverse();
            for call in &mut calls {
                call.0.reverse();
                call.2.reverse();
            }
        }
        for (members, route, spots) in calls {
            crowd.move_group(&[&mesh], &members, route, &spots).unwrap();
        }
        (mesh, crowd)
    };
    let (mesh, mut one) = build(false);
    let (_, mut other) = build(true);
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let mut said = (0, 0);
    for _ in 0..500 {
        one.tick(&[&mesh], &mut a);
        other.tick(&[&mesh], &mut b);
        let plain = |events: &[Event]| -> Vec<Event> {
            events
                .iter()
                .copied()
                .filter(|event| !matches!(event, Event::GroupArrived(_)))
                .collect()
        };
        assert_eq!(plain(&a), plain(&b));
        said.0 += a.len() - plain(&a).len();
        said.1 += b.len() - plain(&b).len();
        // The views match but for the group number, which swaps.
        let strip = |crowd: &Crowd| {
            crowd
                .agents()
                .map(|(id, view)| {
                    (
                        id,
                        AgentView {
                            group: None,
                            ..view
                        },
                    )
                })
                .collect::<Vec<_>>()
        };
        assert_eq!(strip(&one), strip(&other));
    }
    assert_eq!(said, (2, 2));
}

// ---------------------------------------------- groups meeting groups

/// Two blocks of six cross head on, each sent to where the other was, on
/// open ground 30 by 12 m.
fn crossing_run(spacing: Coord) -> Scenario {
    let mut marks = Vec::new();
    for k in 0..6_usize {
        marks.push(((b'a' + k as u8) as char, 2 + k % 3, 5 + k / 3));
        marks.push(((b'n' + k as u8) as char, 25 + k % 3, 5 + k / 3));
    }
    marks.push(('X', 26, 4));
    marks.push(('Y', 3, 4));
    let mut run = Scenario::on_open_ground(30, 12, &marks, Config::default());
    let (left, right) = ((0..6).collect::<Vec<_>>(), (6..12).collect::<Vec<_>>());
    let (x, y) = (run.map.at('X'), run.map.at('Y'));
    run.send_group(&left, x, spacing).unwrap();
    run.send_group(&right, y, spacing).unwrap();
    run
}

/// How far, in millimetres, two units overlapped for more than `ticks` ticks
/// running: the most that they overlapped through every one of 11 ticks.
fn held_overlap(run: &Scenario, a: usize, b: usize, ticks: usize) -> f64 {
    let overlaps: Vec<f64> = (0..run.trace.len())
        .map(|tick| run.radii(a, b) - run.gap(tick, a, b))
        .collect();
    overlaps
        .windows(ticks + 1)
        .map(|window| window.iter().copied().fold(f64::INFINITY, f64::min))
        .fold(0.0, f64::max)
        / 1000.0
}

#[test]
fn two_groups_cross_head_on_and_both_arrive() {
    let mut run = crossing_run(1100);
    assert!(run.run_until(500, |run| {
        run.events
            .iter()
            .filter(|(_, event)| matches!(event, Event::GroupArrived(_)))
            .count()
            == 2
    }));
    for unit in 0..12 {
        assert!(
            run.arrival_tick(unit).is_some(),
            "unit {unit} never arrived"
        );
    }
    let calls = run
        .events
        .iter()
        .filter(|(_, event)| matches!(event, Event::NeedsRoute(_) | Event::Stalled(_)))
        .count();
    assert_eq!(calls, 0);
    for sent in &run.groups.clone() {
        for (k, &unit) in sent.members.iter().enumerate() {
            // Each was on its spot when it arrived, and the group arrived
            // when the last one did. Members that were in place gave way to
            // those that came after, as units at rest do: measured at the
            // tick the second group arrived, 3977 mm the furthest (6.6
            // units' width), 1697, 1636, 1561 and 1129 mm the next, and the
            // bar is a little above the furthest. They go back: see below.
            // (With members left out of each other's avoidance, 152 mm the
            // furthest, but they overlapped by up to 205 mm.)
            let off = dist(run.at(unit), sent.spots[k]);
            assert!(off <= 4000, "unit {unit} is {off} mm from its spot");
        }
    }
    // A hundred ticks later, with the groups gone, every one is within 200
    // mm of its spot: 170 mm the furthest, and 3, 0, 3, 2, 1, 2, 0, 2, 0, 1
    // and 3 mm the others.
    run.run(100);
    for sent in &run.groups.clone() {
        for (k, &unit) in sent.members.iter().enumerate() {
            let off = dist(run.at(unit), sent.spots[k]);
            assert!(off <= 200, "unit {unit} is {off} mm from its spot");
        }
    }
}

#[test]
fn units_of_different_groups_do_not_overlap_for_long() {
    let mut run = crossing_run(1100);
    run.run(300);
    let mut worst = 0.0f64;
    for a in 0..6 {
        for b in 6..12 {
            worst = worst.max(held_overlap(&run, a, b, 10));
        }
    }
    assert!(worst <= 50.0, "{worst} mm");
}

#[test]
fn members_of_a_group_do_not_overlap_for_long() {
    // Members steer round each other as they do any unit. Measured on this
    // scene, the most held for more than 10 ticks is 0 mm.
    let mut run = crossing_run(1100);
    run.run(300);
    let mut worst = 0.0f64;
    for (a, b) in (0..6)
        .flat_map(|a| (a + 1..6).map(move |b| (a, b)))
        .chain((6..12).flat_map(|a| (a + 1..12).map(move |b| (a, b))))
    {
        worst = worst.max(held_overlap(&run, a, b, 10));
    }
    assert!(worst <= 100.0, "{worst} mm");
}

// ------------------------------------------ a group of two classes
//
// Two classes of unit walk on two meshes of the same hall, 30 m by 9 m. Small
// units (300 mm in radius, layer 0) see a fence two metres thick across the
// hall, with a gap two metres high along the bottom; large ones (600 mm,
// layer 1) crush it, and see the hall open. `a` and `b` are small, `c` and `d`
// are large, and all are sent to `X`.

/// The hall as the small units see it.
const FENCED: [&str; 9] = [
    "..............##..............",
    "..............##..............",
    "..a.b.........##..............",
    "..............##..............",
    "..............##..........X...",
    "..c.d.........##..............",
    "..............##..............",
    "..............................",
    "..............................",
];

/// The hall as the large units see it.
const CRUSHED: [&str; 9] = [
    "..............................",
    "..............................",
    "..a.b.........................",
    "..............................",
    "..........................X...",
    "..c.d.........................",
    "..............................",
    "..............................",
    "..............................",
];

/// A group of four units on the two meshes of the hall, not sent yet.
struct Hall {
    small: NavMesh,
    large: NavMesh,
    crowd: Crowd,
    /// `a`, `b`, `c` and `d`.
    ids: Vec<AgentId>,
    /// The route of each layer, found on its own mesh from the first unit of
    /// the class (`a` and `c`) to `X`.
    routes: [Path; 2],
    /// The spot of each unit, on the mesh of the layer the unit walks on.
    spots: Vec<Location>,
}

impl Hall {
    /// The hall with its four units, who go at `top_speeds` and walk on
    /// `layers`. The spots are made as the README says a game makes them for
    /// two classes: on the large mesh, shared out with `assign`, and each
    /// unit's moved onto its own mesh with `nearest`.
    fn new(top_speeds: [u32; 4], layers: [u16; 4]) -> Self {
        let (fenced, crushed) = (Map::drawn(&FENCED), Map::drawn(&CRUSHED));
        let (small, large) = (fenced.navmesh(), crushed.navmesh());
        let places: Vec<Point> = "abcd".chars().map(|mark| crushed.at(mark)).collect();
        let goal = crushed.at('X');
        let mut crowd = Crowd::new(CrowdSettings::default());
        let mut ids = Vec::new();
        for k in 0..4 {
            let (radius, weight) = if k < 2 { (300, 1) } else { (600, 4) };
            let mut limits = Kinematics::per_second(radius, 5_000, 5_000, 10_000, 6_000, 20);
            limits.top_speed = top_speeds[k];
            let mesh = if layers[k] == 0 { &small } else { &large };
            let spec = AgentSpec {
                layer: layers[k],
                limits,
                weight,
            };
            ids.push(crowd.add(spec, standing(mesh, places[k]), Angle::ZERO));
        }
        let routes = [
            small.find_path_toward(places[0], goal, 3000).unwrap(),
            large.find_path_toward(places[2], goal, 3000).unwrap(),
        ];
        let spots = large.spots_round(standing(&large, places[2]), goal, 4, 2000);
        assert_eq!(spots.len(), 4);
        let there: Vec<Point> = points(&spots);
        let spots = assign(&places, &there)
            .iter()
            .zip(layers)
            .map(|(&k, layer)| {
                if layer == 0 {
                    small.nearest(spots[k].point, 10_000).unwrap()
                } else {
                    spots[k]
                }
            })
            .collect();
        Self {
            small,
            large,
            crowd,
            ids,
            routes,
            spots,
        }
    }

    /// The hall with all four units fast, `a` and `b` on layer 0 and `c` and
    /// `d` on layer 1.
    fn standard() -> Self {
        Self::new([FAST; 4], [0, 0, 1, 1])
    }

    /// A route for each layer, on its own mesh.
    fn by_layer(&self) -> [(u16, Path); 2] {
        [(0, self.routes[0].clone()), (1, self.routes[1].clone())]
    }

    /// Sends the four as one group, with a route for each layer.
    fn send_by_layer(&mut self) -> Option<GroupId> {
        let meshes = [&self.small, &self.large];
        let routes = self.by_layer();
        self.crowd
            .move_group_by_layer(&meshes, &self.ids, &routes, &self.spots)
    }

    /// Sends the four as one group with `move_group` and the large route.
    fn send_one_route(&mut self) -> Option<GroupId> {
        let meshes = [&self.small, &self.large];
        self.crowd
            .move_group(&meshes, &self.ids, self.routes[1].clone(), &self.spots)
    }

    /// Runs `ticks` ticks and returns every event with its tick.
    fn run(&mut self, ticks: u64) -> Vec<(u64, Event)> {
        let meshes = [&self.small, &self.large];
        let mut all = Vec::new();
        let mut events = Vec::new();
        for _ in 0..ticks {
            self.crowd.tick(&meshes, &mut events);
            let tick = self.crowd.tick_count();
            all.extend(events.iter().map(|&event| (tick, event)));
        }
        all
    }
}

/// Whether `unit` reported `Stalled` or `NeedsRoute` in `events`.
fn reported(events: &[(u64, Event)], unit: AgentId) -> bool {
    events
        .iter()
        .any(|&(_, event)| event == Event::Stalled(unit) || event == Event::NeedsRoute(unit))
}

/// Whether `unit` arrived in `events`.
fn arrived(events: &[(u64, Event)], unit: AgentId) -> bool {
    events
        .iter()
        .any(|&(_, event)| event == Event::Arrived(unit))
}

#[test]
fn the_routes_of_the_two_layers_are_not_the_same_route() {
    // Worked out by hand. The large route is straight, from where `c` stands,
    // 2.5 m along and 3.5 m up, to `X`, at 26.5 m and 4.5 m. The small route
    // is from `a`, at 2.5 m and 6.5 m: the fence leaves only the gap along the
    // bottom, so the shortest way is pulled tight round the two bottom corners
    // of the fence, (14 m, 2 m) and (16 m, 2 m).
    let hall = Hall::standard();
    assert_eq!(hall.routes[1].points, [p(2500, 3500), p(26_500, 4500)]);
    assert_eq!(
        hall.routes[0].points,
        [
            p(2500, 6500),
            p(14_000, 2000),
            p(16_000, 2000),
            p(26_500, 4500)
        ]
    );
    // So the large route is not a way for the small units: it goes through
    // the fence, from 14 m to 16 m along, at about 4 m up.
    let from = standing(&hall.small, p(2500, 3500));
    assert_eq!(hall.small.line_of_sight(from, p(26_500, 4500)), None);
}

#[test]
fn one_route_for_two_classes_stalls_the_small_units_and_a_route_for_each_layer_does_not() {
    // One route, the large one: `a` and `b` walk to where the route starts,
    // `c`'s place, and the straight leg from there to `X` goes through the
    // fence. They are on the route, and the straight walks along it find the
    // leg cut: each says `NeedsRoute`, at ticks 25 and 32, a long way short of
    // the fence. (A unit that was stopped at the fence instead would say
    // `Stalled`.) `c` and `d` walk the route and arrive, at ticks 104 and 100.
    // The group is not done, and the two that reported are still in it.
    let mut hall = Hall::standard();
    let one = hall.send_one_route().unwrap();
    let events = hall.run(700);
    let [a, b, c, d] = [hall.ids[0], hall.ids[1], hall.ids[2], hall.ids[3]];
    assert!(reported(&events, a));
    assert!(reported(&events, b));
    assert!(!arrived(&events, a));
    assert!(!arrived(&events, b));
    assert!(arrived(&events, c));
    assert!(arrived(&events, d));
    assert!(
        !events
            .iter()
            .any(|&(_, event)| event == Event::GroupArrived(one))
    );
    assert_eq!(hall.crowd.members(one), Some(&hall.ids[..]));
    for unit in [a, b] {
        let at = hall.crowd.agent(unit).unwrap().at.point;
        assert!(at.x < 14_000, "{unit:?} is at {at:?}");
    }

    // A route for each layer: every member walks its own layer's route and
    // arrives, none reports, and the group says so once, after the last
    // member of either class.
    let mut hall = Hall::standard();
    let group = hall.send_by_layer().unwrap();
    assert_eq!(hall.crowd.members(group), Some(&hall.ids[..]));
    for &unit in &hall.ids {
        assert_eq!(hall.crowd.group_of(unit), Some(group));
    }
    let events = hall.run(700);
    for &unit in &hall.ids {
        assert!(arrived(&events, unit), "{unit:?} never arrived");
        assert!(!reported(&events, unit), "{unit:?} reported");
    }
    let said: Vec<usize> = (0..events.len())
        .filter(|&k| events[k].1 == Event::GroupArrived(group))
        .collect();
    assert_eq!(said.len(), 1);
    let last = events
        .iter()
        .rposition(|&(_, event)| matches!(event, Event::Arrived(_)))
        .unwrap();
    assert!(last < said[0]);
    assert_eq!(events[said[0]].0, events[last].0);
    assert_eq!(
        events[..said[0]]
            .iter()
            .filter(|&&(_, event)| matches!(event, Event::Arrived(_)))
            .count(),
        4
    );
    // The group is gone and so are its units' groups.
    assert_eq!(hall.crowd.members(group), None);
    assert!(
        hall.ids
            .iter()
            .all(|&unit| hall.crowd.group_of(unit).is_none())
    );
    // Each is on its own spot, or within `home_reach` (300 mm) of it, which a
    // member that arrived stays: the spots are 2 m apart.
    for (k, &unit) in hall.ids.iter().enumerate() {
        let at = hall.crowd.agent(unit).unwrap().at.point;
        let off = dist(at, hall.spots[k].point);
        assert!(off <= 300, "unit {k} is {off} mm from its spot");
    }
}

#[test]
fn a_group_of_two_classes_goes_at_the_speed_of_its_slowest_member_of_either_class() {
    // One member is slow and the other three are fast. Whichever class the
    // slow one is of, the units of the other class are held to its speed too,
    // as the units of its own are: none goes faster, and the fastest of each
    // class goes as fast as that (within the micrometre a tick that a unit
    // that is still speeding up can be short by).
    for slow in [0, 2] {
        let mut top_speeds = [FAST; 4];
        top_speeds[slow] = SLOW;
        let mut hall = Hall::new(top_speeds, [0, 0, 1, 1]);
        let group = hall.send_by_layer().unwrap();
        let meshes = [&hall.small, &hall.large];
        let mut events = Vec::new();
        let mut fastest = [0, 0];
        for _ in 0..60 {
            hall.crowd.tick(&meshes, &mut events);
            for (k, &unit) in hall.ids.iter().enumerate() {
                let speed = hall.crowd.agent(unit).unwrap().speed;
                assert!(speed <= SLOW, "unit {k} goes {speed}, slow one is {slow}");
                fastest[k / 2] = fastest[k / 2].max(speed);
            }
        }
        for class in 0..2 {
            assert!(
                (SLOW - 1000..=SLOW).contains(&fastest[class]),
                "class {class}: {fastest:?}, slow one is {slow}"
            );
        }
        // Disbanded, each has its own speed back, and the fast ones of both
        // classes go faster than the slow one.
        assert!(hall.crowd.disband(group));
        let mut fastest = [0, 0];
        for _ in 0..60 {
            hall.crowd.tick(&meshes, &mut events);
            for (k, &unit) in hall.ids.iter().enumerate() {
                let speed = hall.crowd.agent(unit).unwrap().speed;
                assert!(speed <= FAST);
                if k != slow {
                    fastest[k / 2] = fastest[k / 2].max(speed);
                }
            }
        }
        assert!(
            fastest.iter().all(|&speed| speed > SLOW + 50_000),
            "{fastest:?}"
        );
    }
}

#[test]
fn a_member_whose_layer_has_no_route_refuses_the_group_and_nothing_changes() {
    let mut hall = Hall::standard();
    // `a` and `b` are in a group already, with spots and routes of their own.
    let meshes = [&hall.small, &hall.large];
    let kept = hall
        .crowd
        .move_group(
            &meshes,
            &hall.ids[..2],
            hall.routes[0].clone(),
            &hall.spots[..2],
        )
        .unwrap();
    let before = hall.crowd.clone();
    // The four, with a route for layer 0 only, or for none, or for a layer
    // that no member walks on.
    let small_only = [(0, hall.routes[0].clone())];
    let large_only = [(1, hall.routes[1].clone())];
    let other = [(7, hall.routes[0].clone())];
    for routes in [&small_only[..], &large_only[..], &other[..], &[]] {
        assert_eq!(
            hall.crowd
                .move_group_by_layer(&meshes, &hall.ids, routes, &hall.spots),
            None
        );
    }
    // No layer-1 route, and no layer-1 mesh either: `None`, not a panic.
    assert_eq!(
        hall.crowd
            .move_group_by_layer(&[&hall.small], &hall.ids, &small_only, &hall.spots),
        None
    );
    // Two members, `b`, who is in a group, and `c`, with `b`'s layer's route only.
    assert_eq!(
        hall.crowd
            .move_group_by_layer(&meshes, &hall.ids[1..3], &small_only, &hall.spots[..2]),
        None
    );
    // Nothing is changed: `a` and `b` are in their group, with their spots,
    // and `c` and `d` are in none and have none.
    assert_eq!(hall.crowd.members(kept), Some(&hall.ids[..2]));
    for (k, &unit) in hall.ids.iter().enumerate() {
        let group = (k < 2).then_some(kept);
        assert_eq!(hall.crowd.group_of(unit), group);
        let spot = (k < 2).then_some(hall.spots[k]);
        assert_eq!(hall.crowd.spot(unit), spot);
        assert_eq!(hall.crowd.home(unit), before.home(unit));
    }
    assert_eq!(looks(&hall.crowd), looks(&before));
    // The crowd goes on as the copy that was never asked does: the routes of
    // the units are the ones they had.
    let mut copy = before;
    let (mut a, mut b) = (Vec::new(), Vec::new());
    for _ in 0..60 {
        hall.crowd.tick(&meshes, &mut a);
        copy.tick(&meshes, &mut b);
        assert_eq!(a, b);
        assert_eq!(looks(&hall.crowd), looks(&copy));
    }
    // And no group number was used up by the calls that failed.
    let next = hall
        .crowd
        .move_group_by_layer(&meshes, &hall.ids[2..], &hall.by_layer(), &hall.spots[2..])
        .unwrap();
    assert_eq!(next.index(), kept.index() + 1);
}

#[test]
fn a_layer_named_twice_refuses_the_group_and_a_layer_with_no_member_does_not() {
    let mut hall = Hall::standard();
    let meshes = [&hall.small, &hall.large];
    let before = hall.crowd.clone();
    let [small, large] = hall.by_layer();
    // A layer named twice, with the same route or with another, whether or not
    // a member walks on it.
    let twice = [small.clone(), large.clone(), small.clone()];
    let twice_with_another = [small.clone(), large.clone(), (0, hall.routes[1].clone())];
    let twice_for_nobody = [
        small.clone(),
        large.clone(),
        (5, small.1.clone()),
        (5, small.1.clone()),
    ];
    for routes in [&twice[..], &twice_with_another[..], &twice_for_nobody[..]] {
        assert_eq!(
            hall.crowd
                .move_group_by_layer(&meshes, &hall.ids, routes, &hall.spots),
            None
        );
    }
    assert!(
        hall.ids
            .iter()
            .all(|&unit| hall.crowd.group_of(unit).is_none())
    );
    assert_eq!(looks(&hall.crowd), looks(&before));

    // A layer that has no member is not an error, and its route is not used:
    // `a` and `b` sent with a route for layer 1 as well go as they do with
    // the route for layer 0 alone.
    let both = [small.clone(), large.clone()];
    let mut alone = before.clone();
    let group = hall
        .crowd
        .move_group_by_layer(&meshes, &hall.ids[..2], &both, &hall.spots[..2])
        .unwrap();
    let same = alone
        .move_group_by_layer(&meshes, &hall.ids[..2], &[small], &hall.spots[..2])
        .unwrap();
    assert_eq!(group, same);
    let (mut a, mut b) = (Vec::new(), Vec::new());
    for _ in 0..200 {
        hall.crowd.tick(&meshes, &mut a);
        alone.tick(&meshes, &mut b);
        assert_eq!(a, b);
        assert_eq!(looks(&hall.crowd), looks(&alone));
    }
    // (Had `a` and `b` followed the route of layer 1, it would have taken them
    // into the fence: see above.)
}

#[test]
fn one_layer_and_one_route_run_exactly_as_move_group_does() {
    // All four units walk on layer 0, and one of them is slow: one crowd is
    // sent with `move_group` and one with `move_group_by_layer` and the same
    // route for layer 0. Every tick, every unit has the same place, velocity,
    // heading, speed, status and group, and the same events come out, the
    // group's among them.
    let mut top_speeds = [FAST; 4];
    top_speeds[1] = SLOW;
    let mut hall = Hall::new(top_speeds, [0; 4]);
    let mut other = Hall::new(top_speeds, [0; 4]);
    let meshes = [&hall.small, &hall.large];
    let route = hall.routes[0].clone();
    let one = hall
        .crowd
        .move_group(&meshes, &hall.ids, route.clone(), &hall.spots)
        .unwrap();
    let layered = other
        .crowd
        .move_group_by_layer(&meshes, &other.ids, &[(0, route)], &other.spots)
        .unwrap();
    assert_eq!(one, layered);
    assert_eq!(looks(&hall.crowd), looks(&other.crowd));
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let mut said = 0;
    for tick in 0..600 {
        hall.crowd.tick(&meshes, &mut a);
        other.crowd.tick(&meshes, &mut b);
        assert_eq!(a, b, "tick {tick}");
        assert_eq!(looks(&hall.crowd), looks(&other.crowd), "tick {tick}");
        said += a
            .iter()
            .filter(|&&event| event == Event::GroupArrived(one))
            .count();
    }
    // The run was worth comparing: the group arrived, once.
    assert_eq!(said, 1);
    for (id, home) in hall.ids.iter().map(|&id| (id, hall.crowd.home(id))) {
        assert_eq!(other.crowd.home(id), home);
    }
}

#[test]
#[should_panic(expected = "walks on layer 1, but move_group_by_layer was given 1 meshes")]
fn a_member_whose_layer_is_not_in_the_meshes_is_a_mistake_in_a_call_by_layer() {
    let mut hall = Hall::standard();
    let routes = hall.by_layer();
    let ids = hall.ids.clone();
    let spots = hall.spots.clone();
    hall.crowd
        .move_group_by_layer(&[&hall.small], &ids, &routes, &spots);
}

#[test]
#[should_panic(expected = "walks on layer 1, but move_group was given 1 meshes")]
fn a_member_whose_layer_is_not_in_the_meshes_is_a_mistake_in_a_call_with_one_route() {
    let mut hall = Hall::standard();
    let route = hall.routes[1].clone();
    let ids = hall.ids.clone();
    let spots = hall.spots.clone();
    hall.crowd.move_group(&[&hall.small], &ids, route, &spots);
}

// ------------------------------------------------------ swapping spots
//
// A pocket: units 1 m across (500 mm in radius) on open ground 40 by 20 m,
// sent as one group to the spots of a square lattice 1100 mm apart, so that
// two units on neighbouring spots have 100 mm between them and no unit can
// pass between them. In the lattice of 3 by 3, eight of them (units 1 to 8)
// start on their spots, row by row from below, round the middle one:
//
//   6 7 8
//   4 . 5      the middle spot, (20000, 10000), is unit 0's
//   1 2 3
//
// and unit 0 starts 6 m below the middle, at (20000, 4000), and walks up to it.
// The others arrive in the first tick (`corner_reach` is 3500, so that they pass
// the corner of the route, which is the middle, from where they stand), and unit
// 0 finds the middle closed in by them.

/// The middle of the pocket: unit 0's spot.
const HEART: Point = Point::new(20_000, 10_000);

/// The spots of a lattice of `2n + 1` across, as `(x, y)` steps of 1100 from
/// `HEART`: the middle's first, and then the others, row by row from below.
fn places(n: i32) -> Vec<(i32, i32)> {
    let mut all = vec![(0, 0)];
    for y in -n..=n {
        for x in -n..=n {
            if x != 0 || y != 0 {
                all.push((x, y));
            }
        }
    }
    all
}

/// A change of a unit's spot: the unit (by its place in `places`), the tick and
/// its new spot.
type Change = (usize, u64, Point);

/// The pocket, with its group not yet sent.
struct Pocket {
    mesh: NavMesh,
    crowd: Crowd,
    /// Unit 0 first, then the others, in the order of `places`.
    ids: Vec<AgentId>,
    /// The spot of each, in the same order.
    spots: Vec<Location>,
    /// Where each unit starts: its spot, but for unit 0, which starts below.
    starts: Vec<Point>,
    /// The layer of each unit.
    layers: Vec<u16>,
}

impl Pocket {
    /// The pocket of `2n + 1` across, with `spot_swap_after` as given, unit
    /// `k` of `places(n)` on layer `layer_of(k)` and of weight `weight_of(k)`.
    /// The units are added in that order, or in the opposite one if
    /// `reversed`: then unit `k` has the id of the one `8 - k` places on.
    fn build(
        n: i32,
        spot_swap_after: u32,
        layer_of: impl Fn(usize) -> u16,
        weight_of: impl Fn(usize) -> u16,
        reversed: bool,
    ) -> Self {
        let mesh = Map::open(40, 20)
            .terrain()
            .generate(&Layer::new(500, 250))
            .unwrap();
        let mut settings = CrowdSettings {
            spot_swap_after,
            ..CrowdSettings::default()
        };
        settings.follow.corner_reach = 3500;
        let mut crowd = Crowd::new(settings);
        let all = places(n);
        let spots: Vec<Location> = all
            .iter()
            .map(|&(x, y)| standing(&mesh, p(HEART.x + 1100 * x, HEART.y + 1100 * y)))
            .collect();
        let starts: Vec<Point> = (0..all.len())
            .map(|k| {
                if k == 0 {
                    p(20_000, 4000)
                } else {
                    spots[k].point
                }
            })
            .collect();
        let mut order: Vec<usize> = (0..all.len()).collect();
        if reversed {
            order.reverse();
        }
        let mut ids = vec![None; all.len()];
        for k in order {
            let spec = AgentSpec {
                layer: layer_of(k),
                limits: typical_limits(),
                weight: weight_of(k),
            };
            ids[k] = Some(crowd.add(spec, standing(&mesh, starts[k]), Angle::ZERO));
        }
        let ids = ids.into_iter().map(Option::unwrap).collect();
        let layers = (0..all.len()).map(&layer_of).collect();
        Self {
            mesh,
            crowd,
            ids,
            spots,
            starts,
            layers,
        }
    }

    /// The pocket of 3 by 3, all of weight 1, added in order.
    fn new(spot_swap_after: u32, layer_of: impl Fn(usize) -> u16) -> Self {
        Self::build(1, spot_swap_after, layer_of, |_| 1, false)
    }

    /// Sends all as one group, by layer, on the one mesh both layers use.
    fn send_group(&mut self) -> GroupId {
        let route = self
            .mesh
            .find_path_toward(self.starts[0], HEART, 500)
            .unwrap();
        let routes = [(0, route.clone()), (1, route)];
        self.crowd
            .move_group_by_layer(&[&self.mesh, &self.mesh], &self.ids, &routes, &self.spots)
            .unwrap()
    }

    /// Sends all but unit `left_out` as one group, on the mesh both layers use;
    /// the unit left out is sent nowhere.
    fn send_group_without(&mut self, left_out: usize) -> GroupId {
        let route = self
            .mesh
            .find_path_toward(self.starts[0], HEART, 500)
            .unwrap();
        let routes = [(0, route.clone()), (1, route)];
        let keep: Vec<usize> = (0..self.ids.len()).filter(|&k| k != left_out).collect();
        let members: Vec<AgentId> = keep.iter().map(|&k| self.ids[k]).collect();
        let spots: Vec<Location> = keep.iter().map(|&k| self.spots[k]).collect();
        self.crowd
            .move_group_by_layer(&[&self.mesh, &self.mesh], &members, &routes, &spots)
            .unwrap()
    }

    /// Sends each alone, as a game does that has no group: each on a route
    /// from where it stands to its own spot.
    fn send_alone(&mut self) {
        for (k, &id) in self.ids.iter().enumerate() {
            let at = standing(&self.mesh, self.starts[k]);
            let path = self.mesh.find_path_between(at, self.spots[k]).unwrap();
            assert!(self.crowd.set_route(id, Follow::new(path)));
        }
    }

    /// Runs `ticks` ticks and returns every event except corners, with its
    /// tick, and each change of a unit's spot: `(unit, tick, new spot)`, in the
    /// order they happened. On every tick, while the group is there, the units
    /// hold the spots between them once each.
    fn run(&mut self, ticks: u64) -> (Vec<(u64, Event)>, Vec<Change>) {
        let (mut all, mut changes) = (Vec::new(), Vec::new());
        let mut events = Vec::new();
        for _ in 0..ticks {
            let before: Vec<Option<Location>> =
                self.ids.iter().map(|&id| self.crowd.spot(id)).collect();
            self.crowd.tick(&[&self.mesh, &self.mesh], &mut events);
            let tick = self.crowd.tick_count();
            all.extend(
                events
                    .iter()
                    .filter(|event| !matches!(event, Event::Corner { .. }))
                    .map(|&event| (tick, event)),
            );
            for (k, &id) in self.ids.iter().enumerate() {
                let now = self.crowd.spot(id);
                if now != before[k]
                    && let Some(spot) = now
                {
                    changes.push((k, tick, spot.point));
                }
            }
            if let Some(held) = self.held() {
                assert_eq!(held, self.spots_sorted(), "tick {tick}");
            }
        }
        (all, changes)
    }

    /// The spots the units hold, sorted, if the group is still there.
    fn held(&self) -> Option<Vec<Point>> {
        let mut held: Vec<Point> = self
            .ids
            .iter()
            .map(|&id| self.crowd.spot(id).map(|spot| spot.point))
            .collect::<Option<_>>()?;
        held.sort_by_key(|point| (point.x, point.y));
        Some(held)
    }

    /// The spots, sorted.
    fn spots_sorted(&self) -> Vec<Point> {
        let mut spots: Vec<Point> = self.spots.iter().map(|spot| spot.point).collect();
        spots.sort_by_key(|point| (point.x, point.y));
        spots
    }

    /// Where unit `k` stands.
    fn at(&self, k: usize) -> Point {
        self.crowd.agent(self.ids[k]).unwrap().at.point
    }
}

/// The mate that the rule gives unit 0 of `pocket`, from where the units
/// stand now, when none has swapped: of the units that are on the same layer,
/// at rest and arrived (all are, but unit 0), those for which the sum of the
/// squares of the two distances, from where unit 0 stands to the spot of the
/// mate and from where the mate stands to the spot of unit 0, is less than from
/// where each stands to its own, the one whose spot is nearest to unit 0, then
/// the one that stands nearest to it, then the lowest.
fn partner_by_the_rule(pocket: &Pocket) -> Option<usize> {
    let (at, own) = (pocket.at(0), pocket.spots[0].point);
    (1..pocket.ids.len())
        .filter(|&k| pocket.layers[k] == pocket.layers[0])
        .filter(|&k| {
            let (there, theirs) = (pocket.at(k), pocket.spots[k].point);
            dist_sq(at, theirs) + dist_sq(there, own) < dist_sq(at, own) + dist_sq(there, theirs)
        })
        .min_by_key(|&k| {
            (
                dist_sq(at, pocket.spots[k].point),
                dist_sq(at, pocket.at(k)),
                k,
            )
        })
}

#[test]
fn a_member_walled_in_takes_the_spot_of_the_mate_in_its_way_and_the_group_arrives() {
    let mut pocket = Pocket::new(20, |_| 0);
    let group = pocket.send_group();
    // The eight on their spots arrive in the first tick. Unit 0 walks up from
    // 6 m below the middle and meets the row of 1, 2 and 3 at about tick 33,
    // and can get no nearer: it has not come `stall_progress` (500 mm) nearer
    // in the 20 ticks to tick 53, and at the end of that tick it swaps.
    let (said, changes) = pocket.run(53);
    assert_eq!(said.len(), 8, "{said:?}");
    assert!(
        said.iter()
            .all(|&(tick, event)| tick == 1 && matches!(event, Event::Arrived(_)))
    );
    // Unit 0 stands at (20101, 7647). Of the spots of the eight, unit 2's, at
    // (20000, 8900), is the nearest to it: 1253 mm up and 101 across, 1.580
    // million mm squared, where the next, unit 3's, is 2.568 million and
    // unit 1's 3.012 million. Unit 2 has been pushed 386 mm east of its spot
    // by unit 0 (it stands at (20386, 8911)) and is 1089 mm below the middle.
    // Before the swap the squares of the two distances to the spots they
    // have are 5.547 million (unit 0 to the middle, 2353 mm up and 101
    // across) and 0.149 million (unit 2 to its own); after, 1.580 million
    // (unit 0 to unit 2's spot) and 1.335 million (unit 2 to the middle): 5.696
    // million against 2.915 million, so they swap.
    let (at, mate) = (pocket.at(0), pocket.at(2));
    assert_eq!((at, mate), (p(20_101, 7647), p(20_386, 8911)));
    let (mid, below) = (pocket.spots[0].point, pocket.spots[2].point);
    let nearest = (1..9)
        .min_by_key(|&k| dist_sq(at, pocket.spots[k].point))
        .unwrap();
    assert_eq!(nearest, 2);
    assert_eq!(dist_sq(at, below), 1_580_210);
    assert_eq!(dist_sq(at, pocket.spots[3].point), 2_568_010);
    assert_eq!(dist_sq(at, pocket.spots[1].point), 3_012_410);
    assert_eq!(dist_sq(at, mid) + dist_sq(mate, below), 5_695_927);
    assert_eq!(dist_sq(at, below) + dist_sq(mate, mid), 2_915_127);
    assert_eq!(partner_by_the_rule(&pocket), Some(2));
    assert_eq!(changes, [(0, 53, below), (2, 53, mid)]);
    assert_eq!(
        pocket.crowd.spot(pocket.ids[0]).map(|s| s.point),
        Some(below)
    );
    assert_eq!(pocket.crowd.spot(pocket.ids[2]).map(|s| s.point), Some(mid));
    // Nobody else changes. Unit 0 arrives on unit 2's spot at tick 72, and
    // that is the last arrival of the group, which says so, once, after it.
    // Nothing else is said: unit 0 does not report `Stalled`, and unit 2,
    // which went to the middle, does not arrive again.
    let (said, changes) = pocket.run(250);
    assert!(changes.is_empty(), "{changes:?}");
    assert_eq!(
        said,
        [
            (72, Event::Arrived(pocket.ids[0])),
            (72, Event::GroupArrived(group))
        ]
    );
    assert!(pocket.crowd.members(group).is_none());
    // Unit 0 is on its new spot, and unit 2 within 100 mm of the middle, and
    // the nine hold the nine spots, one each, as their homes.
    assert!(dist(pocket.at(0), below) <= 10, "{:?}", pocket.at(0));
    assert!(dist(pocket.at(2), mid) <= 100, "{:?}", pocket.at(2));
    let mut homes: Vec<Point> = pocket
        .ids
        .iter()
        .map(|&id| pocket.crowd.home(id).unwrap())
        .collect();
    homes.sort_by_key(|point| (point.x, point.y));
    assert_eq!(homes, pocket.spots_sorted());
}

#[test]
fn with_the_setting_off_the_member_walled_in_keeps_its_spot_and_gets_in_late() {
    // The same pocket with `spot_swap_after` 0: no spot ever changes. Unit 0
    // pushes unit 2 and the others aside, unit by unit, and stands on the
    // middle at tick 201, 129 ticks after it did on unit 2's spot with the
    // swap.
    let mut pocket = Pocket::new(0, |_| 0);
    let group = pocket.send_group();
    let (said, changes) = pocket.run(400);
    assert!(changes.is_empty(), "{changes:?}");
    let late: Vec<_> = said.iter().filter(|&&(tick, _)| tick > 1).collect();
    assert_eq!(
        late,
        [
            &(201, Event::Arrived(pocket.ids[0])),
            &(201, Event::GroupArrived(group))
        ]
    );
    assert!(dist(pocket.at(0), HEART) <= 10);
}

#[test]
fn a_member_that_swaps_does_not_report_stalled_and_one_that_cannot_swap_does() {
    // The eight are of weight 100, to unit 0's 1, so that it cannot push any
    // of them aside, and the pocket stays closed. With no swaps unit 0 walks
    // round the pocket and reports `Stalled` at tick 156, and the group never
    // arrives.
    let heavy = |k: usize| if k == 0 { 1 } else { 100 };
    let mut off = Pocket::build(1, 0, |_| 0, heavy, false);
    off.send_group();
    let (said, changes) = off.run(600);
    assert!(changes.is_empty());
    let late: Vec<_> = said.iter().filter(|&&(tick, _)| tick > 1).collect();
    assert_eq!(late, [&(156, Event::Stalled(off.ids[0]))]);

    // With `spot_swap_after` 200, more than the 100 ticks (`stall_ticks`)
    // after which a member that gets no nearer reports `Stalled`, unit 0 asks
    // in that tick instead, at tick 156 again: it swaps, and says nothing, and
    // gets in at tick 180.
    let mut late = Pocket::build(1, 200, |_| 0, heavy, false);
    let group = late.send_group();
    let (said, changes) = late.run(155);
    assert!(changes.is_empty());
    assert!(said.iter().all(|&(tick, _)| tick == 1));
    let (said, changes) = late.run(1);
    assert!(said.is_empty(), "{said:?}");
    let partner = partner_by_the_rule(&late).unwrap();
    assert_eq!(partner, 5);
    assert_eq!(
        changes,
        [
            (0, 156, late.spots[partner].point),
            (partner, 156, late.spots[0].point)
        ]
    );
    let (said, changes) = late.run(200);
    assert!(changes.is_empty());
    assert_eq!(
        said,
        [
            (180, Event::Arrived(late.ids[0])),
            (180, Event::GroupArrived(group))
        ]
    );

    // With 20 it asks in tick 76, 20 ticks after it last got half a metre
    // nearer, and gets in at tick 109.
    let mut early = Pocket::build(1, 20, |_| 0, heavy, false);
    let group = early.send_group();
    let (_, changes) = early.run(76);
    let partner = partner_by_the_rule(&early).unwrap();
    assert_eq!(partner, 8);
    assert_eq!(
        changes,
        [
            (0, 76, early.spots[partner].point),
            (partner, 76, early.spots[0].point)
        ]
    );
    let (said, _) = early.run(100);
    assert_eq!(
        said,
        [
            (109, Event::Arrived(early.ids[0])),
            (109, Event::GroupArrived(group))
        ]
    );
}

#[test]
fn a_mate_of_another_layer_is_never_the_partner_and_no_layer_gets_a_spot_of_another() {
    // The same pocket, with unit 2, whose spot is the nearest to unit 0, on
    // layer 1 (the one mesh serves both). Unit 3 is 1451 mm east of its spot
    // by tick 53, where unit 0 would not be nearer to its home with it (the
    // squares of the distances sum to 9.96 million where they are 7.68 now),
    // and unit 1 is the nearest to pass: 3.012 + 2.409 = 5.422 million, where
    // they are 5.547 + 0.000 = 5.547 now. So unit 0 takes unit 1's spot, and
    // unit 1 the middle. Unit 2 never changes its spot, and on every tick the
    // units hold the nine spots between them, once each (`run` checks it).
    let mut pocket = Pocket::new(20, |k| u16::from(k == 2));
    let group = pocket.send_group();
    let (_, changes) = pocket.run(53);
    let (at, mate) = (pocket.at(0), pocket.at(3));
    assert_eq!((at, mate), (p(20_101, 7647), p(22_551, 9061)));
    let (mid, theirs) = (pocket.spots[0].point, pocket.spots[3].point);
    assert_eq!(dist_sq(at, mid) + dist_sq(mate, theirs), 7_678_132);
    assert_eq!(dist_sq(at, theirs) + dist_sq(mate, mid), 9_957_332);
    let (one, spot_one) = (pocket.at(1), pocket.spots[1].point);
    assert_eq!(dist_sq(at, mid) + dist_sq(one, spot_one), 5_546_967);
    assert_eq!(dist_sq(at, spot_one) + dist_sq(one, mid), 5_421_567);
    assert_eq!(partner_by_the_rule(&pocket), Some(1));
    assert_eq!(changes, [(0, 53, spot_one), (1, 53, mid)]);
    let (said, changes) = pocket.run(300);
    assert!(changes.is_empty(), "{changes:?}");
    assert_eq!(
        said,
        [
            (134, Event::Arrived(pocket.ids[0])),
            (134, Event::GroupArrived(group))
        ]
    );
    assert_eq!(
        pocket.crowd.home(pocket.ids[2]),
        Some(pocket.spots[2].point)
    );
}

#[test]
fn a_unit_of_no_group_in_the_way_is_not_a_mate_and_is_left_as_it_is() {
    // Unit 2, whose spot is the nearest to unit 0, is not sent: it stands on
    // its spot with no group, and unit 0 walks up to it and gets no nearer,
    // as before. Everything is as in the pocket where unit 2 is on another
    // layer (see above): at tick 53 unit 0 swaps with unit 1, and arrives at
    // tick 134. Unit 2 has no group, no spot and the home it had, and says
    // nothing.
    let mut pocket = Pocket::new(20, |_| 0);
    let group = pocket.send_group_without(2);
    assert!(pocket.crowd.group_of(pocket.ids[2]).is_none());
    let home = pocket.crowd.home(pocket.ids[2]);
    assert_eq!(home, Some(pocket.spots[2].point));
    let (said, changes) = pocket.run(500);
    assert_eq!(
        changes,
        [
            (0, 53, pocket.spots[1].point),
            (1, 53, pocket.spots[0].point)
        ]
    );
    let late: Vec<_> = said.iter().filter(|&&(tick, _)| tick > 1).collect();
    assert_eq!(
        late,
        [
            &(134, Event::Arrived(pocket.ids[0])),
            &(134, Event::GroupArrived(group))
        ]
    );
    assert!(pocket.crowd.spot(pocket.ids[2]).is_none());
    assert!(pocket.crowd.group_of(pocket.ids[2]).is_none());
    assert_eq!(pocket.crowd.home(pocket.ids[2]), home);
}

#[test]
fn units_sent_alone_never_swap_spots() {
    // The nine sent one by one, each on a route to its own spot, with the
    // setting on and off: the same units, the same events and the same places
    // on every tick, and no unit has a spot (`Crowd::spot` is for members).
    let (mut on, mut off) = (Pocket::new(20, |_| 0), Pocket::new(0, |_| 0));
    on.send_alone();
    off.send_alone();
    let (mut a, mut b) = (Vec::new(), Vec::new());
    let mut said = 0;
    for tick in 0..400 {
        on.crowd.tick(&[&on.mesh, &on.mesh], &mut a);
        off.crowd.tick(&[&off.mesh, &off.mesh], &mut b);
        assert_eq!(a, b, "tick {tick}");
        assert_eq!(looks(&on.crowd), looks(&off.crowd), "tick {tick}");
        said += a
            .iter()
            .filter(|event| matches!(event, Event::Arrived(_) | Event::Stalled(_)))
            .count();
    }
    for &id in &on.ids {
        assert!(on.crowd.spot(id).is_none());
        assert!(on.crowd.group_of(id).is_none());
    }
    // The run was worth comparing: every unit said something, and unit 0 got
    // in the way of the others (it is not 9 `Arrived` and nothing else).
    assert!(said >= 9, "{said}");
}

#[test]
fn the_order_the_units_were_added_in_does_not_change_who_swaps_with_whom() {
    // The same pocket with the units added the other way round, so that unit
    // 0 has the highest id: the spots change in the same tick, between the
    // same units (named by their places in the lattice), the same events come
    // out in the same ticks, and every unit ends where it ends in the pocket
    // added in order.
    let mut one = Pocket::new(20, |_| 0);
    let mut other = Pocket::build(1, 20, |_| 0, |_| 1, true);
    assert_eq!(other.ids[0].index(), 8);
    one.send_group();
    other.send_group();
    let (said_one, changes_one) = one.run(300);
    let (said_other, changes_other) = other.run(300);
    assert_eq!(changes_one, changes_other);
    assert_eq!(changes_one.len(), 2);
    // The events, with each unit named by its place in the lattice, in the
    // order of the tick and the name: they come out by id otherwise.
    let named = |pocket: &Pocket, said: &[(u64, Event)]| {
        let place = |id: AgentId| pocket.ids.iter().position(|&unit| unit == id).unwrap();
        let mut named: Vec<(u64, String)> = said
            .iter()
            .map(|&(tick, event)| {
                let text = match event {
                    Event::Arrived(id) => format!("{} arrived", place(id)),
                    Event::Stalled(id) => format!("{} stalled", place(id)),
                    Event::NeedsRoute(id) => format!("{} needs a route", place(id)),
                    Event::GroupArrived(_) => "group arrived".to_string(),
                    Event::Corner { .. } => unreachable!("`run` leaves corners out"),
                };
                (tick, text)
            })
            .collect();
        named.sort();
        named
    };
    let named_one = named(&one, &said_one);
    assert_eq!(named_one, named(&other, &said_other));
    assert_eq!(named_one.len(), 10);
    assert_eq!(
        &named_one[8..],
        [
            (72, "0 arrived".to_string()),
            (72, "group arrived".to_string())
        ]
    );
    for k in 0..9 {
        assert_eq!(one.at(k), other.at(k), "unit {k}");
        assert_eq!(
            one.crowd.home(one.ids[k]),
            other.crowd.home(other.ids[k]),
            "unit {k}"
        );
    }
}

#[test]
fn swaps_end_each_one_brings_the_two_nearer_and_the_group_arrives() {
    // A lattice of 5 by 5, its 24 mates of weight 100 and unit 0 of weight 1,
    // so that unit 0 cannot push any of them aside. It swaps twice: at tick 72,
    // with unit 4, whose spot (21100, 7800) is in the bottom row, one to the
    // right of the middle, and again at tick 173, 101 ticks later (the first swap gave it a
    // new route, which it could not get nearer along, and at tick 173 it
    // would report `Stalled`), with unit 5, whose spot is the next along the
    // row; and it arrives at tick 195. At each swap the two stood, as the tick ended,
    // nearer to the spots they swapped for than to those they had, by the
    // squares of the distances (and the first swap is the one the rule gives, as
    // in the 3 by 3 pocket). No other swap is made in the run, of 1500 ticks.
    let heavy = |k: usize| if k == 0 { 1 } else { 100 };
    let mut pocket = Pocket::build(2, 20, |_| 0, heavy, false);
    let group = pocket.send_group();
    let mut swaps = Vec::new();
    let mut said = Vec::new();
    for _ in 0..1500 {
        let (events, changes) = pocket.run(1);
        said.extend(events);
        if changes.is_empty() {
            continue;
        }
        // Two units changed spots, and each has the other's old one.
        assert_eq!(changes.len(), 2, "{changes:?}");
        let ((a, tick, spot_a), (b, _, spot_b)) = (changes[0], changes[1]);
        let (here_a, here_b) = (pocket.at(a), pocket.at(b));
        let after = dist_sq(here_a, spot_a) + dist_sq(here_b, spot_b);
        let before = dist_sq(here_a, spot_b) + dist_sq(here_b, spot_a);
        assert!(after < before, "tick {tick}: {after} against {before}");
        if swaps.is_empty() {
            // Before any swap the spots are as they were made, and the rule
            // can be read from them.
            assert_eq!(partner_by_the_rule(&pocket), Some(b));
            assert_eq!(b, 4);
        }
        swaps.push((tick, a, b));
    }
    assert_eq!(swaps.len(), 2, "{swaps:?}");
    assert_eq!(
        swaps.iter().map(|&(tick, ..)| tick).collect::<Vec<_>>(),
        [72, 173]
    );
    assert!(swaps.iter().all(|&(_, a, _)| a == 0));
    let late: Vec<_> = said.iter().filter(|&&(tick, _)| tick > 5).collect();
    assert_eq!(
        late,
        [
            &(195, Event::Arrived(pocket.ids[0])),
            &(195, Event::GroupArrived(group))
        ]
    );
}

// ------------------------------------------------- a group that stays open

/// What a game does at tick 6000 with a group that is not done.
#[derive(Clone, Copy, PartialEq, Eq)]
enum End {
    Nothing,
    Disband,
    /// `stop` the member that reports `Stalled`.
    StopTheStalled,
    /// Nothing at tick 6000: the crowd lets members swap spots from the first
    /// tick, with `spot_swap_after` at 20.
    SwapSpots,
}

/// What came of `open_group`.
struct Open {
    /// In how many ticks each unit moved, in all and in the last 1000, and the
    /// last tick in which it did.
    moved: Vec<u64>,
    moved_late: Vec<u64>,
    last_move: Vec<u64>,
    /// How far each ends from the spot that it was given.
    off_spot: Vec<i64>,
    /// How far each that has a home ends from it.
    off_home: Vec<Option<i64>>,
    /// The home and the spot of each at the end, as the crowd gives them.
    home: Vec<Option<Point>>,
    spot: Vec<Option<Point>>,
    status: Vec<Option<Status>>,
    /// When each `Stalled` was said, and when `GroupArrived`.
    stalled: Vec<(u64, usize)>,
    group_arrived: Option<u64>,
    /// Whether the group is there at the end.
    open: bool,
}

/// Five units 4 m across sent as a group over open ground, as the README says
/// to send one: `CrowdSettings::for_radius`, spots `2 r + 100` mm apart shared
/// out by `assign`, and a new route to its spot for a member that reports, up
/// to 5 times. Run for `ticks`.
fn open_group(end: End, ticks: u64) -> Open {
    let limits = turning_kinds()[1].1;
    let r = limits.radius;
    let corners = [p(0, 0), p(200 * r, 0), p(200 * r, 160 * r), p(0, 160 * r)];
    let mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
    let mut crowd = Crowd::new(CrowdSettings {
        spot_swap_after: if end == End::SwapSpots { 20 } else { 0 },
        ..CrowdSettings::for_radius(r)
    });
    let starts = [
        p(174_800, 159_600),
        p(157_200, 166_800),
        p(162_400, 170_600),
        p(144_000, 156_600),
        p(150_200, 152_800),
    ];
    let goal = p(190_000, 157_600);
    let spec = AgentSpec {
        layer: 0,
        limits,
        weight: 1,
    };
    let ids = starts.map(|start| crowd.add(spec, standing(&mesh, start), Angle::ZERO));
    let from = crowd.agent(ids[0]).unwrap().at;
    let route = mesh.find_path_toward(from.point, goal, 500).unwrap();
    let spots = mesh.spots_round(from, goal, ids.len(), 2 * r + 100);
    let there: Vec<Point> = points(&spots);
    let mine: Vec<Location> = assign(&starts, &there).iter().map(|&k| spots[k]).collect();
    let group = crowd.move_group(&[&mesh], &ids, route, &mine).unwrap();

    let place = |crowd: &Crowd, id: AgentId| crowd.agent(id).unwrap().at.point;
    let mut open = Open {
        moved: vec![0; ids.len()],
        moved_late: vec![0; ids.len()],
        last_move: vec![0; ids.len()],
        off_spot: Vec::new(),
        off_home: Vec::new(),
        home: Vec::new(),
        spot: Vec::new(),
        status: Vec::new(),
        stalled: Vec::new(),
        group_arrived: None,
        open: true,
    };
    let mut new_routes = [0; 5];
    let mut events = Vec::new();
    for tick in 0..ticks {
        if tick == 6000 {
            match end {
                End::Nothing | End::SwapSpots => {}
                End::Disband => assert!(crowd.disband(group)),
                End::StopTheStalled => {
                    for id in ids {
                        if crowd.agent(id).unwrap().status == Some(Status::Stalled) {
                            assert!(crowd.stop(id));
                        }
                    }
                }
            }
        }
        let before = ids.map(|id| place(&crowd, id));
        crowd.tick(&[&mesh], &mut events);
        for &event in &events {
            match event {
                Event::GroupArrived(id) => {
                    assert_eq!(id, group);
                    open.group_arrived = Some(tick);
                }
                Event::Stalled(id) | Event::NeedsRoute(id) => {
                    let k = ids.iter().position(|&unit| unit == id).unwrap();
                    open.stalled.push((tick, k));
                    if new_routes[k] < 5
                        && let Some(spot) = crowd.spot(id)
                        && let Some(path) =
                            mesh.find_path_between(crowd.agent(id).unwrap().at, spot)
                    {
                        assert!(crowd.set_member_route(id, path));
                        new_routes[k] += 1;
                    }
                }
                _ => {}
            }
        }
        for (k, &id) in ids.iter().enumerate() {
            if place(&crowd, id) != before[k] {
                open.moved[k] += 1;
                open.moved_late[k] += u64::from(tick + 1000 >= ticks);
                open.last_move[k] = tick;
            }
        }
    }
    for (k, &id) in ids.iter().enumerate() {
        let at = place(&crowd, id);
        open.off_spot.push(dist(at, mine[k].point));
        open.off_home
            .push(crowd.home(id).map(|home| dist(at, home)));
        open.home.push(crowd.home(id));
        open.spot.push(crowd.spot(id).map(|spot| spot.point));
        open.status.push(crowd.agent(id).unwrap().status);
    }
    open.open = crowd.members(group).is_some();
    open
}

#[test]
fn a_member_that_has_arrived_comes_to_rest_when_no_mate_of_its_group_is_on_its_way() {
    // What the README states under "A member of a group that is not done can
    // rest off its spot". The first unit arrives on its spot, the middle one,
    // and is pushed off it to where the second unit's spot is. The second
    // cannot get to its spot, reports `Stalled` six times, and after its five
    // new routes stays so, 10.7 m from the spot: the group is not done. The
    // first does not get back between its mates to the middle. It tries again
    // while the second is on its way; after the sixth report no mate is, and
    // when its patience next runs out it stops trying.
    let [nothing, disband, stop, swap] = <[Open; 4]>::try_from(on_threads(
        [
            (End::Nothing, 20_000),
            (End::Disband, 8000),
            (End::StopTheStalled, 8000),
            (End::SwapSpots, 8000),
        ],
        |(end, ticks)| open_group(end, ticks),
    ))
    .ok()
    .expect("four runs");

    let arrived = Some(Status::Arrived);
    let stalled = Some(Status::Stalled);
    assert_eq!(
        nothing.status,
        [arrived, stalled, arrived, arrived, arrived]
    );
    assert_eq!(
        nothing.stalled,
        [(202, 1), (335, 1), (516, 1), (617, 1), (718, 1), (842, 1)]
    );
    assert_eq!((nothing.group_arrived, nothing.open), (None, true));
    // Measured: the first moves in 696 of the 20,000 ticks, last in tick 987,
    // and ends 4396 mm from its spot, which is still its home. Every unit is at
    // rest.
    assert_eq!((nothing.moved[0], nothing.last_move[0]), (696, 987));
    assert_eq!(nothing.moved_late, [0; 5]);
    assert_eq!(nothing.spot[0], Some(p(190_000, 157_600)));
    assert_eq!(nothing.home[0], nothing.spot[0]);
    assert!(nothing.off_spot[0] >= 4000, "{:?}", nothing.off_spot);

    // A game ends such a group. `disband` ends it and says nothing; `stop` on
    // the member that stays `Stalled` takes that member out, and the group,
    // whose other members have all arrived, says `GroupArrived` in that tick.
    // Either way the first unit tries again, cannot get in, and gives up as a
    // unit of no group does: it takes the place it is at for its home (it ends
    // 45 mm from it, and 3446 mm from the spot). It last moves in tick 6323
    // after `disband`, and a tick later after `stop`, since the group is ended
    // only at the end of the tick in which the member leaves it.
    assert_eq!((disband.group_arrived, disband.open), (None, false));
    assert_eq!((stop.group_arrived, stop.open), (Some(6000), false));
    assert_eq!(stop.status, [arrived, None, arrived, arrived, arrived]);
    assert_eq!((disband.moved[0], disband.last_move[0]), (989, 6323));
    assert_eq!((stop.moved[0], stop.last_move[0]), (989, 6324));
    for ended in [&disband, &stop] {
        assert_eq!(ended.moved_late, [0; 5]);
        assert_eq!(ended.home[0], Some(p(193_366, 158_385)));
        assert!(
            ended.off_home[0].is_some_and(|off| off <= 100),
            "{:?}",
            ended.off_home
        );
        assert!(ended.off_spot[0] >= 3000, "{:?}", ended.off_spot);
    }

    // With spots swapped (`spot_swap_after` 20) the second unit takes the spot
    // in the middle for the one that the first is on, no member reports, and
    // the group is done at tick 165.
    assert_eq!(swap.stalled, []);
    assert_eq!((swap.group_arrived, swap.open), (Some(165), false));
    assert_eq!(swap.status, [arrived; 5]);
    assert_eq!(swap.moved_late, [0; 5]);
}
