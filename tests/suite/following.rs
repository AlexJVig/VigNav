//! One unit following a route: speeding up and braking to a stop on the goal,
//! rounding corners, skipping corners it can already see past, and noticing
//! when it has gone astray or got stuck.
//!
//! `Drive` checks every tick of every run: on the ground, within the speed,
//! acceleration, braking and turn limits, no further than the speed allows,
//! and never back to a corner.

use super::support::*;

fn limits(top: u32, accel: u32, brake: u32, turn: Angle) -> Kinematics {
    Kinematics {
        radius: 500,
        top_speed: top,
        accel,
        brake,
        turn,
        turning: Turning::Slowing,
    }
}

fn on(poly: PolyId, point: Point) -> Location {
    Location { poly, point }
}

#[test]
fn a_straight_run_works_out_as_it_does_by_hand() {
    // Open ground, along +x, so that every step is exact. A 10 m run from
    // x = 2 m to x = 12 m, in micrometres (um): 10 000 000 of them.
    //
    // Top speed 100 000 um a tick, 10 000 gained a tick, 20 000 lost a tick.
    // The route's goal is within `arrive_reach`, 100 mm, or 100 000 um.
    //
    // Speeding up. After step k the speed is 10 000 k, until step 10, where
    // it is 100 000: top speed. That is 10 000 (1 + 2 + ... + 10) = 550 000 um
    // along, so x = 2 550 000 um = 2550 mm.
    //
    // Cruising. The route asks for top speed while the unit can still stop
    // in the distance left, D um: the speed v it may have satisfies
    // v (v + 20 000) <= 2 x 20 000 x D. At v = 100 000 that is
    // 12 x 10^9 <= 40 000 D, so D >= 300 000. Steps 11 to 102 go at 100 000;
    // 550 000 + 92 x 100 000 = 9 750 000 um along after step 102, which
    // leaves D = 250 000 for step 103, and D was 350 000 before step 102.
    //
    // Braking, step 103: D = 250 000, so v is the floor of
    // (-20 000 + sqrt(20 000^2 + 8 x 20 000 x 250 000)) / 2
    //   = (-20 000 + sqrt(40 400 000 000)) / 2, and the integer root is
    // 200 997, so v = floor(180 997 / 2) = 90 498. The speed was 100 000, and
    // a unit may lose 20 000, down to 80 000, so 90 498 it is. This is the
    // first step that is slower than top speed. Along: 9 840 498; D = 159 502.
    // Step 104: sqrt(400 000 000 + 160 000 x 159 502) has integer root
    // 160 997, so v = floor(140 997 / 2) = 70 498, which is 20 000 under
    // 90 498. Along: 9 910 996; D = 89 004.
    //
    // Arriving. After step 103, D = 159 502 um, more than 100 000. After step
    // 104, D = 89 004: within reach, so the route reports Arrived at step 104.
    // From then on it wants nothing, and the unit brakes by 20 000 a step
    // from 70 498: 50 498, 30 498, 10 498, 0 (steps 105 to 108).
    //
    // Stopping. 50 498 + 30 498 + 10 498 = 91 494 um further, which is 2 490
    // um beyond the goal: braking by whole steps from a speed that is not a
    // multiple of the braking rate covers a little more than the formula,
    // which is exact only for a continuous slowing down. It stops at
    // 9 910 996 + 91 494 = 10 002 490 um along: x = 12 002 490 um, that is
    // 12 002 mm and 490 um over, 2.49 mm past the goal.
    let mesh = field();
    let (start, goal) = (p(2 * M, 10 * M), p(12 * M, 10 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, goal]);
    let k = limits(100_000, 10_000, 20_000, Angle::HALF);
    let mut run = Drive::along(&mesh, path, Angle::ZERO, k);
    run.run(300);

    // Step k is `trace[k - 1]`.
    let step = |k: usize| run.trace[k - 1];
    let speeds: Vec<u32> = (1..=108).map(|k| step(k).speed).collect();
    assert_eq!(run.trace.len(), 108, "it comes to rest at step 108");
    for k in 1..=10 {
        assert_eq!(speeds[k - 1], 10_000 * k as u32, "step {k}");
    }
    assert_eq!(step(10).exact, (2_550_000, 10_000_000));
    assert!(speeds[10..102].iter().all(|&speed| speed == 100_000));
    assert_eq!(step(102).exact, (2_000_000 + 9_750_000, 10_000_000));
    assert_eq!(speeds[102..], [90_498, 70_498, 50_498, 30_498, 10_498, 0]);
    assert_eq!(step(103).exact, (2_000_000 + 9_840_498, 10_000_000));
    assert_eq!(step(104).exact, (2_000_000 + 9_910_996, 10_000_000));

    // The status is Moving until step 104, and Arrived from it.
    assert!(run.trace[..103].iter().all(|s| s.status == Status::Moving));
    assert!(run.trace[103..].iter().all(|s| s.status == Status::Arrived));
    // The route is on its last point throughout.
    assert!(run.trace.iter().all(|s| s.next == 1));

    // Where it stops.
    let end = step(108);
    assert_eq!(end.exact, (12_002_490, 10_000_000));
    assert_eq!(end.at.point, p(12_002, 10 * M));
    assert_eq!(end.speed, 0);
    assert_eq!(run.mover.velocity, Velocity::ZERO);
    assert_eq!(run.follow.next_corner(), None);
}

#[test]
fn a_unit_goes_round_a_block_through_its_corners() {
    let map = Map::drawn(&["..........", "a...##....", "....##...A", ".........."]);
    let mesh = map.navmesh();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    // Over the top or under the bottom of the block: the two are as long.
    assert_eq!(path.points.len(), 4);
    let corners = [p(4000, 3000), p(6000, 3000), p(4000, 1000), p(6000, 1000)];
    assert!(corners.contains(&path.points[1]) && corners.contains(&path.points[2]));
    let (first, second) = (path.points[1], path.points[2]);

    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    run.run(400);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert_eq!(run.mover.speed, 0);
    assert!(dist(run.mover.at.point, goal) <= 100);

    // It steers for each point in turn.
    let mut order: Vec<usize> = run.trace.iter().map(|s| s.next).collect();
    order.dedup();
    assert_eq!(order, [1, 2, 3]);
    // And passes near each corner, to within what the reach lets it cut.
    let nearest = |corner: Point| {
        run.trace
            .iter()
            .map(|s| dist(s.at.point, corner))
            .min()
            .unwrap()
    };
    assert!(nearest(first) <= 500 && nearest(second) <= 500);
}

#[test]
fn a_corner_in_sight_of_the_unit_is_skipped() {
    // A detour that nothing needs: the goal is in plain sight from the start.
    let mesh = field();
    let (start, detour, goal) = (p(2 * M, 10 * M), p(8 * M, 14 * M), p(18 * M, 10 * M));
    let follow = Follow::through(vec![start, detour, goal]);
    assert_eq!(
        (follow.next_index(), follow.next_corner()),
        (1, Some(detour))
    );
    let mut run = Drive::new(
        &mesh,
        standing(&mesh, start),
        Angle::ZERO,
        follow,
        typical_limits(),
    );

    // The first tick is a sight tick.
    assert_eq!(run.tick(), None);
    assert_eq!(run.follow.next_index(), 2);
    assert_eq!(run.follow.next_corner(), Some(goal));
    run.run(400);
    assert_eq!(run.follow.status(), Status::Arrived);
    // It never went near the detour: the straight line is 4 m from it.
    let closest = run
        .trace
        .iter()
        .map(|s| dist(s.at.point, detour))
        .min()
        .unwrap();
    assert!(closest >= 3900, "{closest}");

    // With the checks off, it goes through the detour.
    let follow = Follow::through(vec![start, detour, goal]).with_stagger(1);
    let mut run = Drive::new(
        &mesh,
        standing(&mesh, start),
        Angle::ZERO,
        follow,
        typical_limits(),
    );
    run.settings.sight_every = u32::MAX;
    run.run(600);
    assert_eq!(run.follow.status(), Status::Arrived);
    let closest = run
        .trace
        .iter()
        .map(|s| dist(s.at.point, detour))
        .min()
        .unwrap();
    assert!(closest <= 500, "{closest}");
}

/// A route straight along the middle of the map, and a wall above it that
/// hides the goal from the ground on its far side.
fn side_wall() -> (Map, NavMesh) {
    let map = Map::drawn(&[
        "...#......",
        "...#......",
        "a........A",
        "..........",
        "..........",
    ]);
    let mesh = map.navmesh();
    (map, mesh)
}

#[test]
fn a_unit_put_behind_a_wall_needs_a_new_route_at_the_next_sight_check() {
    let (map, mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, goal]);
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    // The map is 5 m wide, so no place on it is as far from the route as the
    // default `lost_reach` of 6 m: a unit 1.5 m from its route is lost here.
    run.settings.lost_reach = 1000;

    for _ in 0..10 {
        assert_eq!(run.tick(), None);
    }
    // The game moves the unit above the wall's west side. The goal is behind
    // the wall from there: the line to it runs through the wall.
    run.mover.place(standing(&mesh, p(1500, 4000)));
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    assert_eq!(run.follow.status(), Status::Moving);

    // Sight is checked on ticks 0, 4, 8, 12, ...: the next is tick 12.
    assert_eq!(run.tick, 10);
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), Some(Status::NeedsRoute));
    assert_eq!(run.tick - 1, 12);
    assert_eq!(run.follow.status(), Status::NeedsRoute);
    assert_eq!(run.follow.next_corner(), None);
    // It reports that once, and the unit comes to a stop.
    run.run(100);
    assert_eq!(run.mover.speed, 0);
    assert_eq!(run.follow.status(), Status::NeedsRoute);
}

#[test]
fn a_unit_off_its_route_but_within_lost_reach_goes_on_and_is_stalled_not_lost() {
    let (map, mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        assert_eq!(run.tick(), None);
    }
    // The same place as above, 1.5 m off the route with the goal behind the
    // wall. The default `lost_reach` is 6 m, so this is a unit that was
    // pushed aside, not one that was put somewhere else: it is not lost, and
    // sight checks after the first do not make it so. It saw the goal at the
    // check on tick 8, so it has an anchor, and a straight walk leads to it
    // from here, and from the anchor the goal is in sight: the route is not
    // cut either.
    run.mover.place(standing(&mesh, p(1500, 4000)));
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    for _ in 0..40 {
        assert_ne!(run.tick(), Some(Status::NeedsRoute));
    }
    assert_eq!(run.follow.status(), Status::Moving);
    // It slides along the wall and round it, to the goal. (A unit that got
    // nowhere by that would be stalled, which the game answers as it answers
    // being lost.) It arrives at tick 56 and is at rest at tick 60, at
    // (9502, 2500), which is where it was before a route that is cut was
    // found out.
    let mut arrived = None;
    for _ in 0..400 {
        if run.tick().is_some() {
            arrived = Some(run.tick - 1);
            break;
        }
    }
    assert_eq!(arrived, Some(56));
    run.run(100);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert_eq!((run.tick, run.mover.at.point), (60, p(9502, 2500)));
}

#[test]
fn a_unit_that_has_not_seen_its_point_is_judged_by_the_route() {
    // The same, with a unit put out of sight before it has seen the goal: it
    // has no anchor, and a straight walk leads to the start of the route, and
    // the leg from there to the goal is open: the route leads.
    let (map, mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    // Sight is checked on ticks 3, 7, 11, ...
    let follow = Follow::new(path).with_stagger(1);
    let mut run = Drive::new(
        &mesh,
        standing(&mesh, start),
        Angle::ZERO,
        follow,
        typical_limits(),
    );
    run.mover.place(standing(&mesh, p(1500, 4000)));
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    let mut arrived = None;
    for _ in 0..400 {
        if run.tick().is_some() {
            arrived = Some(run.tick - 1);
            break;
        }
    }
    // As before a route that is cut was found out: at tick 53, and at rest at
    // tick 57, at (9502, 2500).
    assert_eq!(arrived, Some(53));
    run.run(100);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert_eq!((run.tick, run.mover.at.point), (57, p(9502, 2500)));
}

#[test]
fn an_obstacle_laid_elsewhere_while_a_unit_is_out_of_sight_does_not_stop_it() {
    let (map, mut mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        run.tick();
    }
    run.mover.place(standing(&mesh, p(1500, 4000)));
    for _ in 0..4 {
        assert_eq!(run.tick(), None);
    }
    // A block a metre across, off the route, laid at tick 14. The next check
    // is on tick 16: the anchor still leads, and the unit goes on.
    let parts = run.into_parts();
    mesh.add_obstacle(&rect(7, 0, 8, 1), ObstacleKind::Blocked)
        .unwrap();
    let mut run = Drive::from_parts(&mesh, parts);
    let mut arrived = None;
    for _ in 0..400 {
        if run.tick().is_some() {
            arrived = Some(run.tick - 1);
            break;
        }
    }
    assert_eq!(arrived, Some(56));
    run.run(100);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert_eq!((run.tick, run.mover.at.point), (60, p(9502, 2500)));
}

#[test]
fn a_wall_laid_across_the_leg_while_a_unit_is_out_of_sight_is_found_at_the_next_check() {
    let (map, mut mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        run.tick();
    }
    run.mover.place(standing(&mesh, p(1500, 4000)));
    // The check on tick 12 finds the route open, by the anchor.
    for _ in 0..4 {
        assert_eq!(run.tick(), None);
    }
    // A wall across the whole ground, laid at tick 14. The unit is not told
    // before the next check, on tick 16, and then it is: the goal is no longer
    // in sight from the anchor. (The unit has passed no corner of its route,
    // so the leg shows nothing, and the anchor is what tells it.)
    let parts = run.into_parts();
    mesh.add_obstacle(&rect(7, 0, 8, 5), ObstacleKind::Blocked)
        .unwrap();
    let mut run = Drive::from_parts(&mesh, parts);
    assert_eq!(run.tick, 14);
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), Some(Status::NeedsRoute));
    assert_eq!(run.tick - 1, 16);
}

#[test]
fn a_unit_on_a_surface_is_judged_on_that_surface() {
    // A road, one square 10 m by 6 m, and a deck over it that is two squares
    // with a gap of 2 m between them. None joins to another. A route from one
    // side of the deck to the other cannot be walked, though the road under
    // the gap is open.
    let (left, right) = (rect(0, 0, 4, 6), rect(6, 0, 10, 6));
    let vertices: Vec<Point> = rect(0, 0, 10, 6)
        .iter()
        .chain(&left)
        .chain(&right)
        .copied()
        .collect();
    let none = [None; 4];
    let mesh = NavMesh::from_linked_polygons(
        &vertices,
        &[[0, 1, 2, 3], [4, 5, 6, 7], [8, 9, 10, 11]],
        &[none, none, none],
    )
    .unwrap();
    let (road, deck) = (PolyId(0), PolyId(1));
    let (start, goal) = (p(M, 3 * M), p(9 * M, 3 * M));
    let follow = || Follow::through(vec![start, goal]);
    // On the road the goal is in sight, and nothing is wrong.
    let mut run = Drive::new(
        &mesh,
        on(road, start),
        Angle::ZERO,
        follow(),
        typical_limits(),
    );
    for _ in 0..8 {
        assert_eq!(run.tick(), None);
    }
    // On the deck it is out of sight at once, and the road under the gap is
    // not the unit's surface. It has not passed a corner of its route and has
    // never seen its point, so nothing shows that the route was ever open:
    // it goes on, check after check, to the edge of the gap, and is stalled
    // there, as it was before a route that is cut was found out.
    let mut run = Drive::new(
        &mesh,
        on(deck, start),
        Angle::ZERO,
        follow(),
        typical_limits(),
    );
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    let mut told = None;
    while told.is_none() && run.tick < 400 {
        told = run.tick();
    }
    assert_eq!(told, Some(Status::Stalled));
    assert!(run.mover.at.point.x <= 4 * M);
}

/// The side wall of [`side_wall`] with its corner at `origin`, a unit put
/// behind the wall at the tick it is put, and then every tick: where the unit
/// is, in micrometres, and its status.
fn behind_the_side_wall(origin: Point) -> Vec<((i64, i64), Status)> {
    let map = Map::drawn(&[
        "...#......",
        "...#......",
        "a........A",
        "..........",
        "..........",
    ])
    .moved_to(origin);
    let mesh = map.navmesh();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        run.tick();
    }
    run.mover
        .place(standing(&mesh, p(origin.x + 1500, origin.y + 4000)));
    let mut seen = Vec::new();
    for _ in 0..80 {
        run.tick();
        seen.push((run.mover.exact(), run.follow.status()));
    }
    seen
}

#[test]
fn moving_the_map_moves_a_unit_put_behind_a_wall_by_as_much() {
    let offset = p(-123_457, 98_761);
    let here = behind_the_side_wall(p(0, 0));
    let there = behind_the_side_wall(offset);
    assert_eq!(here.len(), there.len());
    // The unit arrives, after being out of sight for 40 ticks.
    assert!(here.iter().any(|seen| seen.1 == Status::Arrived));
    for (tick, (a, b)) in here.iter().zip(&there).enumerate() {
        assert_eq!(
            (
                a.0.0 + i64::from(offset.x) * 1000,
                a.0.1 + i64::from(offset.y) * 1000
            ),
            b.0,
            "tick {tick}"
        );
        assert_eq!(a.1, b.1, "tick {tick}");
    }
    // The same map twice gives the same.
    assert_eq!(here, behind_the_side_wall(p(0, 0)));
}

#[test]
fn a_copy_of_a_unit_with_an_anchor_carries_on_as_the_original_does() {
    let (map, mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        run.tick();
    }
    run.mover.place(standing(&mesh, p(1500, 4000)));
    // The copy is made after the check on tick 12 has noted the anchor, and
    // the original and the copy are the same, down to the route.
    for _ in 0..4 {
        run.tick();
    }
    let mut copy = Drive::from_parts(
        &mesh,
        DriveParts {
            mover: run.mover.clone(),
            follow: run.follow.clone(),
            limits: run.limits,
            settings: run.settings,
            tick: run.tick,
            trace: run.trace.clone(),
        },
    );
    assert_eq!(run.follow, copy.follow);
    for tick in 0..60 {
        let (a, b) = (run.tick(), copy.tick());
        assert_eq!(a, b, "tick {tick}");
        assert_eq!(run.mover.exact(), copy.mover.exact(), "tick {tick}");
        assert_eq!(run.mover.heading, copy.mover.heading, "tick {tick}");
        assert_eq!(run.follow, copy.follow, "tick {tick}");
    }
    assert_eq!(run.follow.status(), Status::Arrived);
}

#[test]
fn a_unit_put_where_its_corner_is_still_in_sight_goes_on() {
    let (map, mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        run.tick();
    }
    // East of the wall: the goal is in plain sight.
    run.mover.place(standing(&mesh, p(4500, 4000)));
    assert!(mesh.line_of_sight(run.mover.at, goal).is_some());
    // The checks on ticks 12 and 16 find nothing wrong.
    for _ in 0..8 {
        assert_eq!(run.tick(), None);
    }
    assert_eq!(run.follow.status(), Status::Moving);
    // It carries on to the goal.
    run.run(400);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert!(dist(run.mover.at.point, goal) <= 100);
}

// ------------------------------------------------- a route that is cut

#[test]
fn a_unit_put_behind_a_wall_with_no_straight_walk_back_goes_on_as_it_did() {
    // The route runs along the top, over a wall that closes the ground below
    // it but for the far end. The unit is put under the wall, 1.5 m from
    // where it began: within `lost_reach` of its route, and out of sight of
    // the goal. A straight line from it to where it last saw the goal, and to
    // where the route began, runs through the wall. It cannot tell that its
    // route is cut, and it is not: the ground is as it was. So it goes on,
    // slides along the wall to the gap at its far end, and arrives.
    let map = Map::drawn(&["a........A", "########..", ".........."]);
    let mesh = map.navmesh();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        assert_eq!(run.tick(), None);
    }
    run.mover.place(standing(&mesh, p(1500, 500)));
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    assert!(dist(run.mover.at.point, start) < i64::from(FollowSettings::default().lost_reach));
    // No sight check, on ticks 12, 16 and so on, calls for a new route.
    for _ in 0..30 {
        assert_ne!(run.tick(), Some(Status::NeedsRoute));
    }
    assert_eq!(run.follow.status(), Status::Moving);
    // It arrives at tick 51 and is at rest at tick 55, at (9502, 2502), as it
    // did before a route that is cut was found out.
    let mut arrived = None;
    for _ in 0..400 {
        if run.tick().is_some() {
            arrived = Some(run.tick - 1);
            break;
        }
    }
    assert_eq!(arrived, Some(51));
    run.run(100);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert_eq!((run.tick, run.mover.at.point), (55, p(9502, 2502)));
}

#[test]
fn a_first_leg_that_cannot_be_walked_is_not_called_cut_and_the_unit_goes_on_as_it_did() {
    // A route made up from where the unit stands, behind the side wall, to the
    // goal: its first leg runs through the wall. The unit is on its first
    // point and has never seen its second, so nothing shows that the leg was
    // ever open, and it is not told `NeedsRoute`, at any of its sight checks.
    // It goes on to the wall and is stalled there at tick 52, at the same
    // place as it was before a route that is cut was found out.
    let (map, mesh) = side_wall();
    let goal = map.at('A');
    let start = p(1500, 4000);
    let mut run = Drive::new(
        &mesh,
        standing(&mesh, start),
        Angle::ZERO,
        Follow::through(vec![start, goal]),
        typical_limits(),
    );
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    let mut told = None;
    for _ in 0..400 {
        if let Some(status) = run.tick() {
            told = Some((status, run.tick - 1));
            break;
        }
    }
    assert_eq!(told, Some((Status::Stalled, 52)));
    assert_eq!(run.mover.at.point, p(3000, 3528));
}

#[test]
fn a_wall_laid_across_the_leg_in_front_of_a_unit_gets_it_a_new_route_at_the_next_sight_check() {
    let mut mesh = field();
    let (start, goal) = (p(2 * M, 10 * M), p(18 * M, 10 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..13 {
        assert_eq!(run.tick(), None);
    }
    // A wall 1 m thick and 8 m long across the leg, with ground round it.
    let parts = run.into_parts();
    mesh.add_obstacle(&rect(10, 6, 11, 14), ObstacleKind::Blocked)
        .unwrap();
    let mut run = Drive::from_parts(&mesh, parts);
    // Sight was checked on tick 12. The next check is on tick 16, and the
    // goal is out of sight then, from the unit and from where it saw the goal
    // on tick 12: the anchor shows the way cut. (The unit is on the first
    // stretch of its route, where a leg that cannot be walked shows nothing,
    // so it is the anchor that speaks.) It says so at once, and does not go on
    // up to the wall to stall there, which is what it did before a route that
    // is cut was found out: it went on to the wall, at x = 10 m, and was
    // stalled there at tick 79.
    assert_eq!(run.tick, 13);
    for _ in 13..16 {
        assert_eq!(run.tick(), None);
    }
    assert_eq!(run.tick(), Some(Status::NeedsRoute));
    assert_eq!(run.tick - 1, 16);
    run.run(200);
    assert_eq!(run.follow.status(), Status::NeedsRoute);
    assert_eq!(run.mover.speed, 0);
    assert_eq!(run.mover.at.point, p(4713, 10 * M));
}

#[test]
fn a_wall_laid_across_a_later_leg_is_found_at_the_first_sight_check_after_the_corner_before_it() {
    // A wall that hangs from the top, with the way round at its foot: the route
    // is the corners (4000, 1000) and (5000, 1000), and then the last leg
    // to the goal.
    let map = Map::drawn(&[
        "....#.....",
        "....#.....",
        "a...#....A",
        "....#.....",
        "..........",
    ]);
    let mut mesh = map.navmesh();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points.len(), 4);
    let corner = path.points[2];
    // Sight is checked on ticks 3, 7, 11, ...
    let follow = Follow::new(path).with_stagger(1);
    let mut run = Drive::new(
        &mesh,
        standing(&mesh, start),
        Angle::ZERO,
        follow,
        typical_limits(),
    );
    for _ in 0..5 {
        assert_eq!(run.tick(), None);
    }
    // A wall across the whole map beyond the last leg's start: the unit is on
    // the first leg, and nothing it sees is changed.
    let parts = run.into_parts();
    mesh.add_obstacle(&rect(7, 0, 8, 5), ObstacleKind::Blocked)
        .unwrap();
    let mut run = Drive::from_parts(&mesh, parts);
    let mut passed = None;
    let told = loop {
        let (tick, before) = (run.tick, run.follow.next_index());
        let status = run.tick();
        if run.follow.next_index() == 3 && before == 2 {
            passed = Some(tick);
        }
        if status.is_some() {
            break (tick, status);
        }
        assert!(tick < 100, "never told");
    };
    // It goes on to the corner, which it sees all the way, and passes it at
    // tick 28 (and the one before it at tick 24). Its next sight check is on
    // tick 31: the goal is out of sight from the corner, behind the wall that
    // the last leg crosses, and no leg of the route from the corner leads to
    // it.
    assert_eq!(passed, Some(28));
    assert_eq!(told, (31, Some(Status::NeedsRoute)));
    assert!(dist(run.trace[28].at.point, corner) <= 500);
    // Before a route that is cut was found out it went on to the wall and was
    // stalled there, at tick 75. Now it brakes to a stop short of it.
    run.run(100);
    assert_eq!(run.mover.speed, 0);
    // It is told at x = 5.8 m, braking over 1 m: the wall is at x = 7 m.
    assert_eq!(run.mover.at.point.x, 6828);
}

#[test]
fn a_wall_laid_between_the_anchor_and_the_goal_cuts_a_route_the_unit_has_no_walk_back_along() {
    // The route runs along the top, over a wall that closes the ground below
    // it but for the far end. The unit has seen the goal from the route. A
    // block is laid across the route beyond it, and the unit is put under the
    // wall, where no straight walk leads back to where it saw the goal or to
    // where the route began. By the route it cannot tell. By the anchor, the
    // goal is no longer in sight from where it saw it: the way is cut, and
    // there is no way that leads, so the unit is told at its next sight check,
    // though the ground has a way to the goal through the gap at the far end.
    let map = Map::drawn(&["a........A", "########..", ".........."]);
    let mut mesh = map.navmesh();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        assert_eq!(run.tick(), None);
    }
    let seen_from = run.trace[8].at;
    assert!(mesh.line_of_sight(seen_from, goal).is_some());
    let parts = run.into_parts();
    mesh.add_obstacle(&rect(7, 2, 8, 3), ObstacleKind::Blocked)
        .unwrap();
    let mut run = Drive::from_parts(&mesh, parts);
    run.mover.place(standing(&mesh, p(1500, 500)));
    assert!(mesh.line_of_sight(seen_from, goal).is_none());
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    assert!(mesh.line_of_sight(run.mover.at, seen_from.point).is_none());
    // Ticks 10 and 11 are not sight checks, and 12 is.
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), Some(Status::NeedsRoute));
    assert_eq!(run.tick - 1, 12);
    run.run(100);
    assert_eq!(run.mover.speed, 0);
    assert_eq!(run.follow.status(), Status::NeedsRoute);
}

#[test]
fn a_wall_that_cuts_the_line_from_the_anchor_but_not_the_leg_does_not_cut_the_route() {
    // A unit pushed 4 m above its route sees the goal from there, and then a
    // block is laid between it and the goal, above the route. It is put where
    // the block hides the goal, with a straight walk back to the start of the
    // route and then along the leg, which the block does not cross. The line
    // from the anchor is cut, and the leg leads: the route is not cut, and
    // the unit is not told, check after check.
    let mut mesh = field();
    let (start, goal) = (p(2 * M, 10 * M), p(18 * M, 10 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        assert_eq!(run.tick(), None);
    }
    run.mover.place(standing(&mesh, p(8 * M, 14 * M)));
    // The check on tick 12 notes where it is: the goal is in sight.
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), None);
    let seen_from = run.mover.at;
    assert!(mesh.line_of_sight(seen_from, goal).is_some());
    let parts = run.into_parts();
    mesh.add_obstacle(&rect(12, 11, 14, 13), ObstacleKind::Blocked)
        .unwrap();
    let mut run = Drive::from_parts(&mesh, parts);
    run.mover.place(standing(&mesh, p(11 * M, 13 * M)));
    assert!(mesh.line_of_sight(seen_from, goal).is_none());
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    let (here, back) = (run.mover.at, standing(&mesh, start));
    assert!(mesh.line_of_sight(here, back.point).is_some());
    assert!(mesh.line_of_sight(back, goal).is_some());
    for _ in 0..16 {
        assert_ne!(run.tick(), Some(Status::NeedsRoute));
    }
}

#[test]
fn a_wall_laid_across_the_leg_behind_a_unit_does_not_cut_its_route_while_it_can_walk_back_to_the_anchor()
 {
    // The unit runs on from the start and sees the goal. A block is laid
    // across the route behind it, between it and the start. Nothing happens
    // while the goal is in sight. The unit is then put out of sight of the goal
    // behind the side wall, with a straight walk back to where it last saw
    // the goal: that leads, and the unit is not told, though a walk along the
    // route from its start is cut. (A unit with no anchor in the same place is
    // told: see `src/follow.rs`.)
    let (map, mut mesh) = side_wall();
    let (start, goal) = (map.at('a'), map.at('A'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    for _ in 0..10 {
        assert_eq!(run.tick(), None);
    }
    let seen_from = run.trace[8].at;
    assert!(seen_from.point.x > 900, "{:?}", seen_from.point);
    let parts = run.into_parts();
    let block = [p(700, 2000), p(900, 2000), p(900, 3000), p(700, 3000)];
    mesh.add_obstacle(&block, ObstacleKind::Blocked).unwrap();
    let mut run = Drive::from_parts(&mesh, parts);
    // The goal is in sight at the check on tick 12, and nothing is said.
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), None);
    assert_eq!(run.tick(), None);
    assert!(mesh.line_of_sight(run.mover.at, goal).is_some());
    let seen_from = run.mover.at;
    // Put behind the wall, where the goal is hidden, the unit has a straight
    // walk back to where it saw it, and none along the route.
    run.mover.place(standing(&mesh, p(1500, 4000)));
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    assert!(mesh.line_of_sight(run.mover.at, seen_from.point).is_some());
    assert!(mesh.line_of_sight(standing(&mesh, start), goal).is_none());
    for _ in 0..16 {
        assert_ne!(run.tick(), Some(Status::NeedsRoute));
    }
}

#[test]
fn a_unit_too_slow_to_get_anywhere_stalls() {
    let mesh = field();
    let (start, goal) = (p(2 * M, 10 * M), p(18 * M, 10 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    // 5 mm a tick: 200 mm in 40 ticks, and it needs to gain 500.
    let k = limits(5_000, 5_000, 5_000, Angle::HALF);
    let mut run = Drive::along(&mesh, path, Angle::ZERO, k);
    let mut stalled = None;
    for _ in 0..200 {
        if let Some(status) = run.tick() {
            assert_eq!(status, Status::Stalled);
            stalled = Some(run.tick - 1);
            break;
        }
    }
    // The first look sets the mark; each of the 40 after it is a tick
    // without progress.
    assert_eq!(stalled, Some(40));
    assert_eq!(run.follow.status(), Status::Stalled);
    run.run(50);
    assert_eq!(run.mover.speed, 0);
    assert!(run.trace.last().unwrap().at.point.x < 2 * M + 400);

    // A unit that gets on is not stalled, whatever 40 ticks it spends waiting
    // for the speed to build: 12.5 mm a tick, in the first 40.
    let path = mesh.find_path(start, goal, 0).unwrap();
    let mut run = Drive::along(&mesh, path, Angle::ZERO, typical_limits());
    run.run(400);
    assert_eq!(run.follow.status(), Status::Arrived);
}

#[test]
fn a_heavy_unit_facing_away_turns_first_within_its_limit() {
    let mesh = field();
    let (start, goal) = (p(2 * M, 10 * M), p(12 * M, 10 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    // 1/200 of a turn a tick, and slow to speed up.
    let turn = Angle(((1_u64 << 32) / 200) as u32);
    let k = limits(100_000, 2_000, 20_000, turn);
    let mut run = Drive::along(&mesh, path, Angle::HALF, k);
    // Turning for 100 ticks is not a stall.
    run.settings.stall_ticks = 500;
    run.run(2000);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert!(dist(run.mover.at.point, goal) <= 100);

    // The goal is straight behind it, so it turns clockwise, and its heading
    // is 2^31 - k turns after k ticks. It does not move until the turn left
    // is less than a quarter: that is so from tick 51.
    let turn = u64::from(turn.0);
    for (k, sample) in run.trace.iter().enumerate().take(51) {
        let tick = k as u64 + 1;
        assert_eq!(
            u64::from(sample.heading.0),
            (1 << 31) - tick * turn,
            "tick {tick}"
        );
        if tick <= 50 {
            assert_eq!(sample.exact, (2_000_000, 10_000_000), "tick {tick}");
            assert_eq!(sample.speed, 0);
        }
    }
    assert_eq!(run.trace[50].speed, 2_000);
    // Facing the goal, to within a few degrees, by tick 110 and from then on.
    let quarter = i64::from(Angle::QUARTER.0);
    let toward = |at: Point| Angle::of(i64::from(goal.x - at.x), i64::from(goal.y - at.y));
    for sample in &run.trace[110..run.trace.len() - 30] {
        let wanted = toward(sample.at.point).unwrap();
        assert!(
            sample.heading.between(wanted).abs() < quarter / 6,
            "{sample:?}"
        );
    }
}

/// Two squares over the same ground that join to nothing: a road, and a deck
/// that passes over it.
fn road_and_deck() -> (NavMesh, PolyId, PolyId) {
    let square = rect(0, 0, 10, 10);
    let vertices: Vec<Point> = square.iter().chain(&square).copied().collect();
    let none = [None; 4];
    let mesh =
        NavMesh::from_linked_polygons(&vertices, &[[0, 1, 2, 3], [4, 5, 6, 7]], &[none, none])
            .unwrap();
    (mesh, PolyId(0), PolyId(1))
}

#[test]
fn a_unit_on_a_surface_stays_on_it() {
    let (mesh, road, deck) = road_and_deck();
    let (here, there) = (p(2 * M, 5 * M), p(8 * M, 5 * M));
    for surface in [road, deck] {
        let path = mesh
            .find_path_between(on(surface, here), on(surface, there))
            .unwrap();
        let follow = Follow::new(path);
        let mut run = Drive::new(
            &mesh,
            on(surface, here),
            Angle::ZERO,
            follow,
            typical_limits(),
        );
        run.run(300);
        assert_eq!(run.follow.status(), Status::Arrived);
        assert!(dist(run.mover.at.point, there) <= 100);
        assert!(
            run.trace.iter().all(|s| s.at.poly == surface),
            "left the {surface:?}"
        );
    }

    // Pressing into the edge of the deck does not tip the unit onto the road.
    let mut mover = Mover::new(on(deck, p(9 * M, 5 * M)), Angle::ZERO);
    let k = limits(100_000, 100_000, 100_000, Angle::HALF);
    for _ in 0..30 {
        mover.step(
            &mesh,
            &k,
            Velocity {
                x: 100_000,
                y: 20_000,
            },
        );
        assert_eq!(mover.at.poly, deck);
    }
    assert_eq!(mover.at.point.x, 10 * M);
}

#[test]
fn a_route_with_no_distance_to_go_has_arrived_at_once() {
    let mesh = field();
    let at = p(5 * M, 5 * M);
    for points in [vec![at], vec![]] {
        let mut follow = Follow::through(points.clone());
        let mover = Mover::new(standing(&mesh, at), Angle::ZERO);
        assert_eq!(follow.want(&mover, &typical_limits()), Velocity::ZERO);
        assert_eq!(follow.status(), Status::Moving);
        let status = follow.update(&mesh, &mover, &FollowSettings::default(), 0);
        assert_eq!(status, Some(Status::Arrived));
        assert_eq!(follow.next_corner(), None);
        assert_eq!(follow.points(), points);
        // Nothing more to report.
        assert_eq!(
            follow.update(&mesh, &mover, &FollowSettings::default(), 1),
            None
        );
    }
}

#[test]
fn a_unit_that_overshoots_a_corner_at_speed_moves_on_to_the_next() {
    // A right-angle turn on open ground, with no reach round the corner and
    // no sight checks, so that only the plane through the corner can pass it.
    let mesh = field();
    let (start, corner, goal) = (p(2050, 2 * M), p(10 * M, 2 * M), p(10 * M, 10 * M));
    let follow = Follow::through(vec![start, corner, goal]).with_stagger(1);
    let k = limits(100_000, 100_000, 100_000, Angle(1 << 28));
    let mut run = Drive::new(&mesh, standing(&mesh, start), Angle::ZERO, follow, k);
    run.settings.corner_reach = 0;
    run.settings.sight_every = u32::MAX;
    run.run(400);
    assert_eq!(run.follow.status(), Status::Arrived);

    // The unit is 50 mm over a multiple of its 100 mm step from the corner, so
    // it never lands within reach of it. The corner is passed on the first
    // tick that it is at or past the plane through it that cuts the turn in
    // half: x >= 10 m, as it comes along y = 2 m.
    let first = run.trace.iter().position(|s| s.next == 2).unwrap();
    assert!(run.trace[first].exact.0 >= 10_000_000);
    assert!(run.trace[first - 1].exact.0 < 10_000_000);
    assert!(first >= 2);
}

#[test]
fn a_turn_back_on_itself_is_not_passed_by_its_plane() {
    // A unit 0.5 m beyond a corner has crossed the plane that cuts the turn
    // there in half. Where the route turns back on itself there is no such
    // plane, so only getting within reach passes the corner.
    let mesh = field();
    let (start, corner) = (p(2 * M, 10 * M), p(10 * M, 10 * M));
    let beyond = Mover::new(standing(&mesh, p(10 * M + 500, 10 * M)), Angle::ZERO);
    let settings = |reach| FollowSettings {
        corner_reach: reach,
        sight_every: u32::MAX,
        ..FollowSettings::default()
    };

    // A right angle: the plane is crossed.
    let mut follow = Follow::through(vec![start, corner, p(10 * M, 18 * M)]);
    assert_eq!(follow.update(&mesh, &beyond, &settings(0), 1), None);
    assert_eq!(follow.next_index(), 2);
    // A turn back: it is not.
    let mut follow = Follow::through(vec![start, corner, start]);
    assert_eq!(follow.update(&mesh, &beyond, &settings(0), 1), None);
    assert_eq!(follow.next_index(), 1);
    // Unless the unit is within reach of the corner.
    let mut follow = Follow::through(vec![start, corner, start]);
    assert_eq!(follow.update(&mesh, &beyond, &settings(500), 1), None);
    assert_eq!(follow.next_index(), 2);

    // The unit slows to turn right round on the corner, so it is within
    // reach of it, and then comes back to where it began. (With no sight
    // checks: from the start, the way back is in sight all along.)
    let follow = Follow::through(vec![start, corner, start]).with_stagger(1);
    let mut run = Drive::new(
        &mesh,
        standing(&mesh, start),
        Angle::ZERO,
        follow,
        typical_limits(),
    );
    run.settings = settings(500);
    run.run(600);
    assert_eq!(run.follow.status(), Status::Arrived);
    assert!(run.trace.iter().any(|s| s.next == 2));
    assert!(dist(run.mover.at.point, start) <= 100);
    let furthest = run.trace.iter().map(|s| s.at.point.x).max().unwrap();
    assert!(
        furthest >= corner.x - 500 && furthest <= corner.x + 500,
        "{furthest}"
    );
}

#[test]
fn a_unit_a_little_off_a_route_that_grazes_a_wall_comes_back_to_it() {
    // The route runs along the underside of the block, which is above it:
    // the way a route runs past the corner of a wall. A unit a few
    // millimetres above the line would meet the face of the block, and slide
    // down it too slowly to get anywhere, if it steered straight for the
    // end.
    let map = Map::drawn(&["....#.....", "..........", "..........", ".........."]);
    let mesh = map.navmesh();
    let (start, goal) = (p(1000, 3000), p(9000, 3000));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, goal]);
    for off in [0, 1, 3, 12, 40, 150] {
        let at = standing(&mesh, p(1000, 3000 + off));
        let mut run = Drive::new(
            &mesh,
            at,
            Angle::ZERO,
            Follow::new(path.clone()),
            typical_limits(),
        );
        run.run(200);
        assert_eq!(run.follow.status(), Status::Arrived, "{off} mm off");
        assert!(run.tick < 80, "{off} mm off: {} ticks", run.tick);
        assert!(dist(run.mover.at.point, goal) <= 100, "{off} mm off");
    }
}

#[test]
fn a_unit_slows_for_a_sharp_corner_and_not_for_a_straight_one() {
    let mesh = field();
    let (start, corner, goal) = (p(2 * M, 10 * M), p(10 * M, 10 * M), p(18 * M, 10 * M));
    let speed_passing = |points: Vec<Point>| {
        let follow = Follow::through(points).with_stagger(1);
        let mut run = Drive::new(
            &mesh,
            standing(&mesh, start),
            Angle::ZERO,
            follow,
            typical_limits(),
        );
        run.settings.sight_every = u32::MAX;
        run.run(400);
        assert_eq!(run.follow.status(), Status::Arrived);
        let at = run.trace.iter().position(|s| s.next == 2).unwrap();
        run.trace[at].speed
    };
    // 250 000 um a tick is top speed.
    assert_eq!(speed_passing(vec![start, corner, goal]), 250_000);
    // A right angle is passed at the reach, 500 mm, from which a unit that
    // brakes by 25 000 um a tick and means to stop on the corner has speed
    // for 500 000 um: v (v + 25 000) = 2 x 25 000 x 500 000.
    let right_angle = speed_passing(vec![start, corner, p(10 * M, 18 * M)]);
    assert!((150_000..=165_000).contains(&right_angle), "{right_angle}");
    // Half way between: cosine of 45 degrees is 0.7071, so 176 777 um a tick
    // at the corner, and a little more at the reach.
    let diagonal = speed_passing(vec![start, corner, p(16 * M, 16 * M)]);
    assert!(right_angle < diagonal && diagonal < 250_000, "{diagonal}");
}

#[test]
fn a_unit_that_skipped_a_corner_is_still_on_the_route_it_skipped() {
    let (_, mesh) = side_wall();
    let (a, b, c) = (p(500, 2500), p(3500, 2500), p(9500, 4500));
    // The map is too small for the default `lost_reach` of 6 m.
    let settings = FollowSettings {
        lost_reach: 1000,
        ..FollowSettings::default()
    };
    let unit = |at: Point| Mover::new(standing(&mesh, at), Angle::ZERO);

    // Under the wall, the goal is in sight past the corner: the corner is
    // skipped.
    let mut follow = Follow::through(vec![a, b, c]);
    assert_eq!(
        follow.update(&mesh, &unit(p(2800, 2500)), &settings, 0),
        None
    );
    assert_eq!(follow.next_index(), 2);
    // Back along the leg it skipped, the goal is behind the wall. The unit is
    // on the route, so the route goes on.
    assert!(mesh.line_of_sight(unit(p(1000, 2500)).at, c).is_none());
    assert_eq!(
        follow.update(&mesh, &unit(p(1000, 2500)), &settings, 4),
        None
    );
    assert_eq!(follow.status(), Status::Moving);
    // Off the legs of the route, it is not.
    let off = unit(p(1500, 4000));
    assert!(mesh.line_of_sight(off.at, c).is_none());
    assert_eq!(
        follow.update(&mesh, &off, &settings, 8),
        Some(Status::NeedsRoute)
    );
}

// ---------------------------------- a corner where two walls meet

/// Ground round two walls that meet at the corner (1 m, 1 m), each wall one
/// cell of 1 m:
///
/// ```text
/// ...    polygon 3: the top row
/// .#.    polygon 1: the cell left of the wall; polygon 2: the cell right of it
/// #.G    polygon 0: the two cells of the bottom row that are not wall
/// ```
///
/// Polygons 0 and 1 are on either side of the corner and touch only there.
/// The way from one to the other is up, along the top row and down again.
/// Returns the mesh, the corner as the place of a unit that stands on polygon
/// 1, the higher of the two, and the goal, on polygon 0.
fn corner_of_two_walls() -> (NavMesh, Location, Location) {
    let map = Map::drawn(&["...", ".#.", "#.G"]);
    let mesh = map.navmesh();
    let unit = on(PolyId(1), map.corner(1, 1));
    let goal = on(PolyId(0), map.at('G'));
    (mesh, unit, goal)
}

#[test]
fn a_route_planned_by_the_point_at_a_corner_where_two_walls_meet_starts_on_the_lower_polygon() {
    let (mesh, unit, goal) = corner_of_two_walls();
    let (lower, higher) = (PolyId(0), PolyId(1));
    assert_eq!((unit.point, goal.point), (p(M, M), p(2500, 500)));

    // The two polygons are on either side of the corner and touch only there.
    assert!(mesh.neighbors(lower).all(|other| other != Some(higher)));
    assert_eq!(mesh.locate_all(unit.point), [lower, higher]);
    assert_eq!(mesh.locate(unit.point), Some(lower));

    // So a route from the point starts on the lower one, and goes straight to
    // a goal on it.
    let by_point = mesh.find_path(unit.point, goal.point, 0).unwrap();
    assert_eq!(by_point.points, [unit.point, goal.point]);
    assert_eq!(by_point.corridor, [lower]);
    // `find_path_toward` looks the start up in the same way.
    assert_eq!(
        mesh.find_path_toward(unit.point, goal.point, 500).unwrap(),
        by_point
    );

    // A unit on the lower polygon can walk its first leg. The unit on the
    // higher one cannot: nothing joins the two but the corner.
    let below = on(lower, unit.point);
    assert_eq!(mesh.line_of_sight(below, goal.point), Some(goal));
    assert_eq!(mesh.line_of_sight(unit, goal.point), None);
}

#[test]
fn a_unit_on_the_higher_polygon_does_not_move_on_a_route_planned_by_its_point_and_is_stalled() {
    let (mesh, unit, goal) = corner_of_two_walls();
    let by_point = mesh.find_path(unit.point, goal.point, 0).unwrap();
    assert_eq!(by_point.corridor, [PolyId(0)]);

    // Facing the goal, so that it does not first have to turn. The first leg
    // is one it cannot walk, and it has not seen its point, so it is not told
    // the route is cut: it is stalled, 40 ticks after the first look.
    let heading = Angle::of(
        i64::from(goal.point.x - unit.point.x),
        i64::from(goal.point.y - unit.point.y),
    )
    .unwrap();
    let mut run = Drive::new(
        &mesh,
        unit,
        heading,
        Follow::new(by_point),
        typical_limits(),
    );
    let mut told = None;
    for _ in 0..400 {
        if let Some(status) = run.tick() {
            told = Some((status, run.tick - 1));
            break;
        }
    }
    assert_eq!(told, Some((Status::Stalled, 40)));
    // It never moved: the walls are in the way of every step it tries.
    assert_eq!(run.mover.at, unit);
    assert!(
        run.trace
            .iter()
            .all(|sample| sample.at == unit && sample.exact == (1_000_000, 1_000_000)),
        "{:?}",
        run.trace.iter().find(|sample| sample.at != unit)
    );
    assert_eq!(run.follow.status(), Status::Stalled);
}

#[test]
fn a_route_planned_from_the_place_of_a_unit_at_that_corner_goes_round_and_the_unit_arrives() {
    let (mesh, unit, goal) = corner_of_two_walls();
    let top = [p(M, 2 * M), p(2 * M, 2 * M)];

    let own = mesh.find_path_between(unit, goal).unwrap();
    assert_eq!(own.points, [unit.point, top[0], top[1], goal.point]);
    assert_eq!(own.corridor, [PolyId(1), PolyId(3), PolyId(2), PolyId(0)]);
    check_route(&mesh, &own, unit.point, goal.point);
    // Its first leg can be walked from where the unit stands.
    assert_eq!(
        mesh.line_of_sight(unit, top[0]),
        Some(on(PolyId(1), top[0]))
    );

    // The same route comes of `nearest_reachable` and then `find_path_between`,
    // how a unit is sent toward a goal it may not reach: here the nearest
    // place it can get to is the goal itself. (`find_path_toward` by the point
    // gives the route that stalls, above.)
    assert_eq!(mesh.nearest_reachable(unit, goal.point, 500), Some(goal));
    assert_eq!(
        mesh.nearest_reachable(unit, goal.point, 500)
            .and_then(|near| mesh.find_path_between(unit, near)),
        Some(own.clone())
    );

    let mut run = Drive::new(&mesh, unit, Angle::ZERO, Follow::new(own), typical_limits());
    let mut told = None;
    for _ in 0..400 {
        if let Some(status) = run.tick() {
            told = Some((status, run.tick - 1));
            break;
        }
    }
    // Within 100 mm of the goal at tick 38, and at rest 3 mm from it.
    assert_eq!(told, Some((Status::Arrived, 38)));
    run.run(100);
    assert_eq!(run.mover.speed, 0);
    assert_eq!(run.mover.at, on(PolyId(0), p(2501, 497)));
}
