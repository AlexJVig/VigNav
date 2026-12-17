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
    // sight checks after the first do not make it so.
    run.mover.place(standing(&mesh, p(1500, 4000)));
    assert!(mesh.line_of_sight(run.mover.at, goal).is_none());
    for _ in 0..40 {
        assert_ne!(run.tick(), Some(Status::NeedsRoute));
    }
    assert_eq!(run.follow.status(), Status::Moving);
    // It slides along the wall and round it, to the goal. (A unit that got
    // nowhere by that would be stalled, which the game answers as it answers
    // being lost.)
    run.run(400);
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
