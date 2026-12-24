//! A town of blocks and streets, made from a seed, and one order across it:
//! 60 units of two classes (small ones 2 m in radius, large ones 3.5 m), sent
//! as one group, with a route for each class's mesh (`move_group_by_layer`),
//! in a crowd with the settings for the larger radius
//! (`CrowdSettings::for_radius(3500)`), from a start near one corner to a goal
//! near the opposite one, for 5000 ticks (250 s at 20 ticks a second).
//!
//! This is the measure of Milestone 7, big groups. Each town runs twice: with
//! no new routes, where the events are only counted, and with new routes,
//! where a unit that reports `Stalled` or `NeedsRoute` is given a route from
//! its own place to its spot, as the README tells a game to do. The counts are
//! asserted as they are, not as they should be: they are the baseline that
//! later stages of the milestone change on purpose, and each change says which
//! of them it moved. The order has waiting on (`wait_ticks` 300, see
//! `town_map`); with it off, as before stage 4, the units that arrived with no
//! new routes were 18, 20 and 23 and the units that reported in the first 300
//! ticks 32, 31 and 33, and with new routes 52, 53 and 52 arrived, with 185,
//! 207 and 199 new routes and 8, 7 and 8 still moving. It has swapping spots
//! on too (`spot_swap_after` 20, stage 6); with it off the units that arrived
//! with no new routes were 30, 27 and 35, with 11, 9 and 1 reporting in the
//! first 300 ticks, and with new routes 52, 53 and 55 arrived, with 149, 146
//! and 117 new routes and 8, 7 and 5 still moving. The crowd has the settings
//! of `CrowdSettings::for_radius(3500)` too (stage 3: four distances seven
//! times as long, the radius of the large units over 500); with the default
//! settings, and the waiting and swapping above, the units that arrived with
//! no new routes were 33, 27 and 36, with 11, 9 and 1 reporting in the first
//! 300 ticks, and with new routes 56, 55 and 60 arrived, with 146, 128 and 57
//! new routes and 4, 5 and 0 still moving.

use super::support::*;
use super::town_map::{Order, Town, UNITS, way_across};

/// The ticks of a run.
const TICKS: u32 = 5000;

/// What a run counted.
pub(super) struct Counts {
    /// Units that were given an `Event::Arrived` at some tick.
    pub(super) arrived: usize,
    /// Units whose first `Stalled` or `NeedsRoute` came in the first 300 ticks.
    pub(super) early: usize,
    /// New routes given: with `set_member_route` to a unit that reported.
    pub(super) new_routes: usize,
    /// Units whose route is still `Moving` at the end of the run. With no new
    /// routes that means they neither arrived nor reported; with new routes,
    /// they are on the last route they were given.
    pub(super) unfinished: usize,
    /// Whether the group said `GroupArrived`.
    pub(super) done: bool,
    /// Units whose `Arrived` came further than `follow.arrive_reach` from
    /// their spot: those that arrived beside it.
    pub(super) beside: usize,
    /// How far from its spot the furthest of those was then, in millimetres.
    pub(super) furthest: i64,
    /// Members that arrived, and in the same tick were taken by a later member
    /// to swap spots with, so that their home was another when they said so.
    pub(super) swapped_as_they_arrived: usize,
    /// Whether the run ended with the town at rest: only a run with
    /// `beside_reach` above 0 looks.
    at_rest: bool,
}

/// Ticks in a row in which no unit changes place and nothing is said, after
/// which nothing more can happen: every wait of a unit that stands still is
/// shorter (`wait_ticks` and `stall_ticks`, 400 ticks, and `home_patience`,
/// 200).
const AT_REST: u32 = 500;

/// Runs the order across the town that `seed` makes, with or without new
/// routes, and checks every 20 ticks that no unit has left its mesh.
fn run(seed: u64, new_routes: bool) -> Counts {
    run_turning(seed, new_routes, Turning::Slowing, &mut |_| {})
}

/// [`run`] with every unit turning as `turning` says. `each` is given, after
/// every tick, where each unit is, in the order of the units in the grid.
pub(super) fn run_turning(
    seed: u64,
    new_routes: bool,
    turning: Turning,
    each: &mut dyn FnMut(&[Point]),
) -> Counts {
    run_order(seed, new_routes, turning, 0, each).2
}

/// Where each unit of `order` is, in the order of the units in the grid.
fn places(order: &Order) -> Vec<Point> {
    order
        .units
        .iter()
        .map(|&id| order.crowd.agent(id).unwrap().at.point)
        .collect()
}

/// [`run_turning`], with the crowd's `beside_reach` at `beside_reach` mm, which
/// also gives back the town and the order as the run left them, for a test that
/// carries it on. With the reach above 0 it checks at each `Arrived` that the
/// unit is no further from its home than that, or `follow.arrive_reach`. A
/// member that arrives may, later in the same tick, be taken by a mate to swap
/// spots with, and its home is then the mate's old spot: for such a member the
/// check is against the spot it arrived at.
///
/// With the reach above 0 the run also ends once the town is at rest, and may
/// go on up to 4,000 ticks past its time to get there, with no new route given
/// in them.
fn run_order(
    seed: u64,
    new_routes: bool,
    turning: Turning,
    beside_reach: Coord,
    each: &mut dyn FnMut(&[Point]),
) -> (Town, Order, Counts) {
    let town = Town::new(seed);
    let meshes = [&town.small, &town.large];
    let mut order = Order::with_beside_reach(&town, turning, beside_reach);
    let arrive_reach = i64::from(CrowdSettings::for_radius(3500).follow.arrive_reach);
    let (mut done, mut beside, mut furthest, mut swapped) = (false, 0, 0, 0);

    let mut arrived = [false; UNITS];
    let mut first_report: [Option<u32>; UNITS] = [None; UNITS];
    let mut given = 0;
    let mut events = Vec::new();
    let (mut was, mut still) = (places(&order), 0);
    let carry = if beside_reach > 0 { 4000 } else { 0 };
    for tick in 1..=TICKS + carry {
        // The spots before the tick, for the check of an arrival beside.
        let spots: Vec<Option<Location>> = if beside_reach > 0 {
            order.units.iter().map(|&id| order.crowd.spot(id)).collect()
        } else {
            Vec::new()
        };
        order.crowd.tick(&meshes, &mut events);
        for &event in &events {
            match event {
                Event::Arrived(id) => {
                    arrived[id.index() as usize] = true;
                    if beside_reach > 0 {
                        let spot = spots[id.index() as usize].expect("a member").point;
                        let mut home = order.crowd.home(id).expect("a unit that arrived");
                        if home != spot {
                            swapped += 1;
                            home = spot;
                        }
                        let apart = dist(order.crowd.agent(id).unwrap().at.point, home);
                        assert!(
                            apart <= i64::from(beside_reach).max(arrive_reach),
                            "seed {seed}: {id:?} arrived {apart} mm off at tick {tick}"
                        );
                        if apart > arrive_reach {
                            beside += 1;
                            furthest = furthest.max(apart);
                        }
                    }
                }
                Event::Stalled(id) | Event::NeedsRoute(id) => {
                    first_report[id.index() as usize].get_or_insert(tick);
                }
                Event::GroupArrived(_) => done = true,
                Event::Corner { .. } => {}
            }
        }
        if new_routes && tick <= TICKS {
            given += order.reroute(&town, &events);
        }
        let now = places(&order);
        each(&now);
        if tick % 20 == 0 {
            for (k, &id) in order.units.iter().enumerate() {
                let at = order.crowd.agent(id).unwrap().at;
                assert!(
                    meshes[k % 2].contains(at.poly, at.point),
                    "seed {seed}: unit {k} is off its mesh at tick {tick}: {at:?}"
                );
            }
        }
        if beside_reach > 0 {
            still = if now == was && events.is_empty() {
                still + 1
            } else {
                0
            };
            was = now;
            if still == AT_REST {
                break;
            }
        }
    }
    let counts = Counts {
        arrived: arrived.iter().filter(|&&yes| yes).count(),
        early: first_report.iter().flatten().filter(|&&t| t <= 300).count(),
        new_routes: given,
        unfinished: order
            .units
            .iter()
            .filter(|&&id| order.crowd.agent(id).unwrap().status == Some(Status::Moving))
            .count(),
        done,
        beside,
        furthest,
        swapped_as_they_arrived: swapped,
        at_rest: still == AT_REST,
    };
    (town, order, counts)
}

// ------------------------------------------------------ the generator

#[test]
fn a_seed_makes_the_same_town_twice() {
    for seed in 1..=3 {
        let (a, b) = (Town::new(seed), Town::new(seed));
        assert_eq!(a.terrain, b.terrain, "seed {seed}");
        assert_eq!(a.stats, b.stats, "seed {seed}");
        assert_eq!((a.start, a.goal), (b.start, b.goal), "seed {seed}");
        for (x, y) in [(&a.small, &b.small), (&a.large, &b.large)] {
            assert_eq!(x.polygon_count(), y.polygon_count(), "seed {seed}");
            assert_eq!(x.obstacle_count(), y.obstacle_count(), "seed {seed}");
            assert_eq!(
                way_across(x, a.start, a.goal),
                way_across(y, b.start, b.goal),
                "seed {seed}"
            );
        }
    }
}

#[test]
fn different_seeds_make_different_towns() {
    let towns: Vec<Town> = (1..=3).map(Town::new).collect();
    for (i, a) in towns.iter().enumerate() {
        for (j, b) in towns.iter().enumerate().skip(i + 1) {
            assert_ne!(a.terrain, b.terrain, "seeds {} and {}", i + 1, j + 1);
            assert_ne!(a.stats, b.stats, "seeds {} and {}", i + 1, j + 1);
        }
    }
}

#[test]
fn every_town_has_a_way_across_for_both_classes() {
    for seed in 1..=3 {
        let town = Town::new(seed);
        for (mesh, class) in [(&town.small, "small"), (&town.large, "large")] {
            let path = way_across(mesh, town.start, town.goal)
                .unwrap_or_else(|| panic!("seed {seed}: no way across for {class} units"));
            // The way bends: the town is not an open field.
            assert!(path.points.len() > 8, "seed {seed}: {class}: {path:?}");
        }
    }
}

#[test]
fn the_towns_are_as_the_generator_makes_them() {
    // For each of seeds 1 to 3, in the order of `Stats`: the lots of the grid,
    // how many are open squares, the pairs of lots joined across their street,
    // the streets that a building fills halfway so that they end there, the
    // joins given up because they left no way across (none), the props laid on
    // the small mesh and the props skipped because they cut the way across
    // (none); then the polygons of the small and of the large mesh.
    let made: Vec<_> = (1..=3)
        .map(|seed| {
            let town = Town::new(seed);
            let s = &town.stats;
            (
                [
                    s.lots,
                    s.open_lots,
                    s.joined,
                    s.dead_ends,
                    s.dropped,
                    s.props_laid,
                    s.props_skipped,
                ],
                [town.small.polygon_count(), town.large.polygon_count()],
            )
        })
        .collect();
    assert_eq!(
        made,
        [
            ([72, 7, 10, 4, 0, 40, 0], [226, 226]),
            ([63, 6, 6, 3, 0, 40, 0], [199, 199]),
            ([63, 6, 8, 1, 0, 40, 0], [201, 201]),
        ]
    );
}

// ----------------------------------------------------------- the order
//
// The numbers asserted below are what the library does today. They are exact
// integer arithmetic, so they must be the same on every machine (they are the
// same in debug and in release here; CI checks Linux and Windows after a
// push). Where nothing gives a unit that reports a new route, no more than 48
// of the 60 units arrive, and up to 10 report in the first 300 ticks; that is
// the fault the milestone is about, and the numbers move with it.

/// Asserts the counts of a run with no new routes.
fn no_new_routes(seed: u64, arrived: usize, early: usize, unfinished: usize) {
    let got = run(seed, false);
    // Units that were given an `Event::Arrived`.
    assert_eq!(got.arrived, arrived, "units that arrived, seed {seed}");
    // Units whose first `Stalled` or `NeedsRoute` came in the first 300 ticks.
    assert_eq!(got.early, early, "reports in 300 ticks, seed {seed}");
    // Units still `Moving` at tick 5000: they neither arrived nor reported.
    assert_eq!(got.unfinished, unfinished, "unfinished, seed {seed}");
    // No new routes are given in this handling.
    assert_eq!(got.new_routes, 0);
}

/// Asserts the counts of a run with new routes.
fn with_new_routes(seed: u64, arrived: usize, new_routes: usize, unfinished: usize) {
    let got = run(seed, true);
    // Units that were given an `Event::Arrived`.
    assert_eq!(got.arrived, arrived, "units that arrived, seed {seed}");
    // New routes given: one for each `Stalled` or `NeedsRoute` of a unit that
    // had a spot and a way to it.
    assert_eq!(got.new_routes, new_routes, "new routes, seed {seed}");
    // Units still `Moving` at tick 5000, on the last route they were given.
    assert_eq!(got.unfinished, unfinished, "unfinished, seed {seed}");
}

#[test]
fn town_1_with_no_new_routes() {
    no_new_routes(1, 38, 10, 0);
}

#[test]
fn town_1_with_new_routes() {
    with_new_routes(1, 57, 78, 3);
}

#[test]
fn town_2_with_no_new_routes() {
    no_new_routes(2, 33, 8, 0);
}

#[test]
fn town_2_with_new_routes() {
    with_new_routes(2, 58, 74, 2);
}

#[test]
fn town_3_with_no_new_routes() {
    no_new_routes(3, 48, 0, 0);
}

#[test]
fn town_3_with_new_routes() {
    with_new_routes(3, 57, 65, 3);
}

/// Carries the run of `order` on for 4,000 ticks with no new route, and says
/// which units changed place in the last 500, by their place in the grid.
fn moving_after(town: &Town, order: &mut Order) -> Vec<usize> {
    let meshes = [&town.small, &town.large];
    let mut watch = Watch::new(places(order));
    let mut events = Vec::new();
    for _ in 0..4000 {
        order.crowd.tick(&meshes, &mut events);
        watch.tick(places(order));
    }
    watch.moving(500)
}

#[test]
fn the_town_runs_come_to_rest_once_no_more_routes_are_given() {
    // The six runs above, each carried on for 4,000 ticks with no new route:
    // no unit changes place in the last 500. With 0.10.0 a unit still did in
    // 5 of the 6, 23 units in all.
    let runs = (1..=3_u64).flat_map(|seed| [false, true].map(|new_routes| (seed, new_routes)));
    let moving = on_threads(runs, |(seed, new_routes)| {
        let (town, mut order, _) = run_order(seed, new_routes, Turning::Slowing, 0, &mut |_| {});
        (seed, new_routes, moving_after(&town, &mut order))
    });
    let moving: Vec<_> = moving.iter().filter(|run| !run.2.is_empty()).collect();
    assert!(moving.is_empty(), "{moving:?}");
}

#[test]
fn units_that_arrive_beside_their_spots_bring_the_town_orders_in() {
    // The three runs with new routes, with `beside_reach` at 56 m, 16 times
    // the radius that the settings are made for. Without the reach, 57, 58 and
    // 57 units arrive, no group is done, and 217 new routes are given.
    //
    // Each run ends once the town is at rest, and must do so: nothing can
    // happen after that. Carrying every run on for 4,000 more ticks, as the
    // test above does, would add about 2 thousand million instructions to the
    // suite.
    let runs = on_threads(1..=3_u64, |seed| {
        let (_, _, got) = run_order(seed, true, Turning::Slowing, 56_000, &mut |_| {});
        assert!(got.at_rest, "seed {seed}: not at rest");
        (
            got.arrived,
            got.done,
            got.new_routes,
            got.beside,
            got.furthest,
            got.swapped_as_they_arrived,
        )
    });
    // For each: units arrived, whether the group did, new routes, units that
    // arrived beside their spot, the furthest such, in millimetres, and units
    // taken to swap spots with as they arrived.
    assert_eq!(
        runs,
        [
            (60, true, 26, 11, 22_289, 0),
            (60, true, 27, 8, 22_207, 2),
            (60, true, 6, 8, 19_834, 0)
        ]
    );
    // No more than 80 new routes over the three.
    let new_routes: usize = runs.iter().map(|run| run.2).sum();
    assert!(new_routes <= 80, "{new_routes} new routes");
}

#[test]
fn a_town_order_gets_in_with_no_new_route_from_the_game() {
    // The first town, with the settings of the test above and `retries` at 5:
    // the crowd gives the routes. Every member arrives, the group is done, and
    // none reports. The run ends when the group is done. The other two towns
    // do the same, measured once (the README has it): they are left out for
    // what they cost.
    let town = Town::new(1);
    let meshes = [&town.small, &town.large];
    let mut order = Order::with_retries(&town, Turning::Slowing, 56_000, 5);
    let (mut arrived, mut events) = (0, Vec::new());
    for tick in 1..=TICKS {
        order.crowd.tick(&meshes, &mut events);
        for &event in &events {
            match event {
                Event::Arrived(_) => arrived += 1,
                Event::GroupArrived(_) => {
                    assert_eq!(arrived, UNITS);
                    // The tick at which the group is done.
                    assert_eq!(tick, 3801);
                    return;
                }
                Event::Stalled(id) | Event::NeedsRoute(id) => {
                    panic!("{id:?} reports at tick {tick}")
                }
                Event::Corner { .. } => {}
            }
        }
    }
    panic!("{arrived} arrived, and the group is not done");
}

#[test]
fn the_members_first_head_for_the_start_of_their_routes() {
    // Right after the order is given, the units that cannot see the second
    // point of their layer's route from where they stand first head for its
    // start, and the others for the second point. Of the 60 units, for each of
    // seeds 1 to 3: those that head for the start, then those that head for
    // the second point. (The first leg of a route is 50 to 70 m.) These are the
    // heads as the order is given, before the first tick, and `corner_reach` is
    // read only when a tick updates a route, so the longer one of
    // `for_radius(3500)` does not move them: they are what they were with the
    // default settings.
    let mut heads = Vec::new();
    for seed in 1..=3 {
        let town = Town::new(seed);
        let order = Order::new(&town);
        let (mut start, mut second) = (0, 0);
        for (k, &id) in order.units.iter().enumerate() {
            let route = &order.routes[k % 2];
            let corner = order.crowd.agent(id).unwrap().next_corner;
            start += usize::from(corner == Some(route.points[0]));
            second += usize::from(corner == Some(route.points[1]));
        }
        heads.push((start, second));
    }
    assert_eq!(heads, [(44, 16), (44, 16), (48, 12)]);
}
