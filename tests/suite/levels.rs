//! Routes that record the height of each point, and followers that keep their
//! level: where one surface passes over another, a unit counts a point of its
//! route as seen, passed or arrived at only on that point's level.
//!
//! The scenes are the platform (a plaza with a platform over part of it, and a
//! ramp up to it whose foot is on the west of the plaza), the flyover, and
//! block maps of two storeys joined by ramps.

use super::heights::hand_made;
use super::support::*;
use vignav::mesh::CONVEX_SLACK;

fn on(poly: u32, point: Point) -> Location {
    Location {
        poly: PolyId(poly),
        point,
    }
}

/// The unit of every run here: a metre across, 5 m/s, at 20 ticks a second.
fn limits() -> Kinematics {
    Kinematics::per_second(1000, 5_000, 5_000, 10_000, 6_000, 20)
}

/// What one run of a unit along a route came to.
struct Ride {
    /// What `update` said on each tick.
    said: Vec<Option<Status>>,
    /// Where the unit was at the end of each tick.
    trace: Vec<Location>,
    /// The tick on which the status first left `Moving`, if it did.
    ended: Option<usize>,
    status: Status,
    mover: Mover,
    /// The least distance, in millimetres, from the point it was told to watch.
    closest: i64,
}

/// Drives a unit from `start` along `follow` until the route is not moving and
/// the unit is at rest, or `most` ticks have passed: `want`, `step`, `update`,
/// as a game does.
fn ride(
    mesh: &NavMesh,
    start: Location,
    follow: Follow,
    settings: &FollowSettings,
    most: u64,
    watch: Point,
) -> Ride {
    ride_with(limits(), mesh, start, follow, settings, most, watch)
}

/// [`ride`] by a unit with the given limits.
fn ride_with(
    limits: Kinematics,
    mesh: &NavMesh,
    start: Location,
    mut follow: Follow,
    settings: &FollowSettings,
    most: u64,
    watch: Point,
) -> Ride {
    let mut mover = Mover::new(start, Angle::ZERO);
    let (mut said, mut trace) = (Vec::new(), Vec::new());
    let mut closest = i64::MAX;
    for tick in 0..most {
        let want = follow.want(&mover, &limits);
        mover.step(mesh, &limits, want);
        said.push(follow.update(mesh, &mover, settings, tick));
        trace.push(mover.at);
        closest = closest.min(dist(mover.at.point, watch));
        if follow.status() != Status::Moving && mover.speed == 0 {
            break;
        }
    }
    Ride {
        ended: said.iter().position(Option::is_some),
        said,
        trace,
        status: follow.status(),
        mover,
        closest,
    }
}

// The platform

/// The unit of the platform scene: on the plaza, east of the ramp, sent to the
/// middle of the platform over the plaza.
fn the_platform_route() -> (NavMesh, Location, Location, Path) {
    let mesh = platform();
    let start = on(1, p(35 * M, 2 * M));
    let goal = on(5, p(30 * M, 10 * M));
    let path = mesh.find_path_between(start, goal).unwrap();
    (mesh, start, goal, path)
}

/// The corner of the route of [`the_platform_route`] at the foot of the ramp,
/// where the route turns on to the ramp. It is a corner of polygons 0 (the
/// plaza west of the ramp) and 4 (the ramp), and not of polygon 1: the wall at
/// the south side of the ramp is a metre thick.
const FOOT_OF_THE_RAMP: Point = Point::new(10_000, 9_000);

/// The corner where the same route passes the end of that wall, a metre south
/// of the foot of the ramp.
const END_OF_THE_WALL: Point = Point::new(10_000, 8_000);

#[test]
fn a_route_to_the_platform_records_its_heights() {
    let (_, _, _, path) = the_platform_route();
    // The route goes round the end of the wall and to the foot of the ramp,
    // and up the ramp to the platform.
    assert_eq!(
        path.points,
        [
            p(35 * M, 2 * M),
            END_OF_THE_WALL,
            FOOT_OF_THE_RAMP,
            p(30 * M, 10 * M)
        ]
    );
    assert_eq!(path.corridor, [PolyId(1), PolyId(0), PolyId(4), PolyId(5)]);
    assert_eq!(path.heights, [0, 0, 0, PLATFORM_TOP]);
}

/// The unit of the platform route, driven by `Follow::new`, climbs the ramp and
/// arrives on the platform. The unit has to come within a metre of the foot of
/// the ramp to do it.
#[test]
fn the_platform_route_arrives_on_the_platform() {
    let (mesh, start, goal, path) = the_platform_route();
    let settings = FollowSettings::default();
    let run = ride(
        &mesh,
        start,
        Follow::new(path),
        &settings,
        2_000,
        FOOT_OF_THE_RAMP,
    );
    assert_eq!(run.status, Status::Arrived);
    assert_eq!(run.mover.at.poly, PolyId(5));
    assert_eq!(mesh.height_at(run.mover.at), PLATFORM_TOP);
    assert!(dist(run.mover.at.point, goal.point) <= i64::from(settings.arrive_reach));
    assert!(run.closest <= i64::from(M), "{} mm", run.closest);
    // The unit is told `Arrived` once, and only on the platform.
    assert_eq!(run.said.iter().flatten().count(), 1);
    assert_eq!(run.said[run.ended.unwrap()], Some(Status::Arrived));
}

/// With a level gap of 0, or less, the surface a unit ends on is the same: the
/// ramp is walked up to its top, and the platform is the only surface at the
/// goal's height.
#[test]
fn the_platform_route_arrives_on_the_platform_with_no_gap_at_all() {
    let (mesh, start, goal, path) = the_platform_route();
    for level_gap in [0, -1] {
        let settings = FollowSettings {
            level_gap,
            ..FollowSettings::default()
        };
        let run = ride(
            &mesh,
            start,
            Follow::new(path.clone()),
            &settings,
            2_000,
            goal.point,
        );
        assert_eq!(run.status, Status::Arrived, "gap {level_gap}");
        assert_eq!(run.mover.at.poly, PolyId(5), "gap {level_gap}");
    }
}

/// A route that is judged by the plan alone goes the same way here. Its last
/// point is not in sight of the start: the wall at the side of the ramp is a
/// metre thick, and a line from the start to the goal is stopped by it. So the
/// corners at the end of the wall and at the foot of the ramp are kept, and
/// the unit climbs. The plan alone does not arrive under the goal on this mesh,
/// as it does on a ramp flush against the ground (see below).
#[test]
fn the_same_points_followed_without_heights_also_arrive_on_the_platform() {
    let (mesh, start, goal, path) = the_platform_route();
    let settings = FollowSettings::default();
    let run = ride(
        &mesh,
        start,
        Follow::through(path.points.clone()),
        &settings,
        2_000,
        FOOT_OF_THE_RAMP,
    );
    assert_eq!(run.status, Status::Arrived);
    assert_eq!(run.mover.at.poly, PolyId(5));
    assert_eq!(mesh.height_at(run.mover.at), PLATFORM_TOP);
    assert!(dist(run.mover.at.point, goal.point) <= i64::from(settings.arrive_reach));
    assert!(run.closest <= i64::from(M), "{} mm", run.closest);
}

// A ramp flush against the ground

/// The unit of the platform scene sent over [`platform_with_a_flush_ramp`]: the
/// same start and goal, and a route that turns round the foot of the ramp in one
/// point.
fn the_flush_platform_route() -> (NavMesh, Location, Location, Path) {
    let mesh = platform_with_a_flush_ramp();
    let start = on(1, p(35 * M, 2 * M));
    let goal = on(5, p(30 * M, 10 * M));
    let path = mesh.find_path_between(start, goal).unwrap();
    (mesh, start, goal, path)
}

/// The limit of the follower on a ramp that lies flush against the ground
/// beside it, which is a wall of no thickness between two surfaces that do not
/// join (see "One point, two polygons" under Limits in the README). The route
/// turns round the tip of the wall, the corner (10 m, 8 m), which is a corner
/// of polygons 0, 1 and 4. The unit reaches it on polygon 1, which does not
/// join the ramp, and a mover moves only over the links of the polygon it is on,
/// so it cannot go on to the ramp. It goes on east along the wall that polygon 1
/// has with polygon 3, under the platform, and ends `Stalled` there, under the
/// goal and a platform's height from it. The follower does not say `Arrived`
/// under the goal: that is as far as it can go for a unit it does not move.
///
/// A follower that judges by the plan alone says `Arrived` on the plaza under
/// the platform on tick 50 (the ticks are counted from 0), having skipped the
/// corner, 20 m away at the closest; that is why this does not happen with
/// heights.
///
/// A game that looks the unit up by its height at that corner puts it on
/// polygon 0, and then it climbs. A mesh shrunk by the radius of its unit has
/// no such wall: see [`the_platform_route_arrives_on_the_platform`].
#[test]
fn on_a_ramp_flush_against_the_ground_a_follower_with_heights_does_not_report_arrival_under_the_goal()
 {
    let (mesh, start, goal, path) = the_flush_platform_route();
    assert_eq!(path.points, [start.point, END_OF_THE_WALL, goal.point]);
    assert_eq!(path.corridor, [PolyId(1), PolyId(0), PolyId(4), PolyId(5)]);
    assert_eq!(path.heights, [0, 0, PLATFORM_TOP]);
    let settings = FollowSettings::default();
    let run = ride(
        &mesh,
        start,
        Follow::new(path.clone()),
        &settings,
        2_000,
        END_OF_THE_WALL,
    );
    // It went by the end of the wall, as the route says, and not across the
    // plaza.
    assert!(run.closest <= i64::from(M), "{} mm", run.closest);
    // It ends under the goal, within reach of it on the plan, and says
    // `Stalled`.
    assert_eq!(run.status, Status::Stalled);
    assert_eq!(run.mover.at.poly, PolyId(3));
    assert_eq!(mesh.height_at(run.mover.at), 0);
    assert!(dist(run.mover.at.point, goal.point) <= i64::from(settings.arrive_reach));
    assert!(!run.said.contains(&Some(Status::Arrived)));

    // Judged by the plan alone, the unit is told `Arrived` there.
    let plan = ride(
        &mesh,
        start,
        Follow::through(path.points.clone()),
        &settings,
        2_000,
        END_OF_THE_WALL,
    );
    assert_eq!(plan.status, Status::Arrived);
    assert_eq!(plan.mover.at.poly, PolyId(3));
    assert_eq!(plan.ended, Some(50));
    assert!(plan.closest > 15_000, "{} mm", plan.closest);

    // The cause is the polygon the unit is on at the corner: put on polygon 0
    // there, it climbs and arrives on the platform.
    let limits = limits();
    let mut follow = Follow::new(path);
    let mut mover = Mover::new(start, Angle::ZERO);
    let (mut placed, mut told) = (false, None);
    for tick in 0..2_000 {
        let want = follow.want(&mover, &limits);
        mover.step(&mesh, &limits, want);
        if !placed && follow.next_index() == 2 {
            assert_eq!(mover.at.poly, PolyId(1));
            let poly = mesh.locate_at(mover.at.point, 0).unwrap();
            assert_eq!(poly, PolyId(0));
            mover.place(Location {
                poly,
                point: mover.at.point,
            });
            placed = true;
        }
        if let Some(status) = follow.update(&mesh, &mover, &settings, tick) {
            told = Some(status);
            break;
        }
    }
    assert!(placed);
    assert_eq!(told, Some(Status::Arrived));
    assert_eq!(mover.at.poly, PolyId(5));
    assert_eq!(mesh.height_at(mover.at), PLATFORM_TOP);
}

// Block maps

/// A place on a block map: the centre of a random cell, on the ground or on the
/// deck of it, if it has either.
fn block_place(map: &BlockMap, rng: &mut Rng) -> Option<Location> {
    let (col, row) = (rng.below(BlockMap::COLS), rng.below(BlockMap::ROWS));
    let polys: Vec<PolyId> = [map.ground(col, row), map.deck(col, row)]
        .into_iter()
        .flatten()
        .collect();
    if polys.is_empty() {
        return None;
    }
    Some(Location {
        poly: polys[rng.below(polys.len())],
        point: map.centre(col, row),
    })
}

/// The routes between random places on the ground and the decks of a block map,
/// `count` of them, as `(start, goal, route)`. Pairs with no route, or on one
/// spot, are left out.
fn block_routes(map: &BlockMap, rng: &mut Rng, count: usize) -> Vec<(Location, Location, Path)> {
    let mut routes = Vec::new();
    for _ in 0..50 * count {
        if routes.len() == count {
            break;
        }
        let (Some(start), Some(goal)) = (block_place(map, rng), block_place(map, rng)) else {
            continue;
        };
        if start.point == goal.point {
            continue;
        }
        if let Some(path) = map.mesh.find_path_between(start, goal) {
            routes.push((start, goal, path));
        }
    }
    routes
}

/// How the runs of a set of routes ended.
#[derive(Debug, Default, PartialEq, Eq)]
struct Tally {
    /// Arrived on the goal's level.
    right: u32,
    /// Arrived on another level.
    wrong: u32,
    stalled: u32,
    needs_route: u32,
    moving: u32,
}

impl Tally {
    /// Adds a run that ended as `run` did, to a unit sent to `goal`.
    fn count(&mut self, mesh: &NavMesh, run: &Ride, goal: Location) {
        match run.status {
            Status::Arrived => {
                let gap = (mesh.height_at(run.mover.at) - mesh.height_at(goal)).abs();
                if run.mover.at.poly == goal.poly || gap <= 2_000 {
                    self.right += 1;
                } else {
                    self.wrong += 1;
                }
            }
            Status::Stalled => self.stalled += 1,
            Status::NeedsRoute => self.needs_route += 1,
            Status::Moving => self.moving += 1,
        }
    }
}

/// Every route of block maps 1 to 20 (30 for each), driven once by a follower
/// with heights and once by a follower of the same points with none.
struct BlockRuns {
    total: u32,
    with_heights: Tally,
    by_the_plan: Tally,
}

fn block_runs() -> BlockRuns {
    let settings = FollowSettings::default();
    let mut runs = BlockRuns {
        total: 0,
        with_heights: Tally::default(),
        by_the_plan: Tally::default(),
    };
    for seed in 1..=20_u64 {
        let map = BlockMap::new(seed);
        let mesh = &map.mesh;
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let routes = block_routes(&map, &mut rng, 30);
        assert!(routes.len() >= 30, "seed {seed}: {} routes", routes.len());
        for (start, goal, path) in routes {
            let run =
                |mesh: &NavMesh, follow| ride(mesh, start, follow, &settings, 3_000, goal.point);
            let by_level = run(mesh, Follow::new(path.clone()));
            let by_plan = run(mesh, Follow::through(path.points.clone()));
            runs.total += 1;
            runs.with_heights.count(mesh, &by_level, goal);
            runs.by_the_plan.count(mesh, &by_plan, goal);
        }
    }
    runs
}

/// On every block map every route arrives, on the level of its goal, driven by
/// `Follow::new`.
#[test]
fn on_block_maps_every_route_arrives() {
    let runs = block_runs();
    assert_eq!(runs.total, 600);
    assert_eq!(
        runs.with_heights,
        Tally {
            right: runs.total,
            ..Tally::default()
        }
    );
}

/// Followed by the plan alone (`Follow::through`), the same routes all arrive
/// but one of the 600, which arrives on the storey under its goal. It is the
/// route of seed 15 from the ground at (18 m, 2 m) to the deck at (6 m, 22 m),
/// and the unit ends on the ground under that point: a follower of the plan
/// alone cannot tell the two surfaces apart.
#[test]
fn on_block_maps_a_follower_of_the_plan_alone_arrives_on_another_level_once() {
    let runs = block_runs();
    assert_eq!(
        runs.by_the_plan,
        Tally {
            right: runs.total - 1,
            wrong: 1,
            ..Tally::default()
        }
    );
}

// The heights of routes

/// The polygon of `mesh` that `q` is on, to within [`CONVEX_SLACK`] of it.
fn near_polygon(mesh: &NavMesh, poly: PolyId, q: Point) -> bool {
    if mesh.contains(poly, q) {
        return true;
    }
    let corners: Vec<Point> = mesh.corners(poly).collect();
    (0..corners.len()).all(|i| {
        let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
        cross(a, b, q) as f64 >= -(CONVEX_SLACK as f64) * (dist_sq(a, b) as f64).sqrt()
    })
}

/// Whether each point of the route can be put on a polygon of its corridor, in
/// order, that has the point on it and whose ground there is within 1 mm of the
/// point's recorded height.
fn heights_belong_to_the_corridor(mesh: &NavMesh, path: &Path) -> bool {
    let mut from = 0;
    for (&point, &height) in path.points.iter().zip(&path.heights) {
        let at_a_height = |poly: PolyId| {
            near_polygon(mesh, poly, point)
                && (mesh.height_at(Location { poly, point }) - height).abs() <= 1
        };
        match (from..path.corridor.len()).find(|&k| at_a_height(path.corridor[k])) {
            Some(k) => from = k,
            None => return false,
        }
    }
    true
}

/// A random place on a mesh: a point inside one of its polygons.
fn some_location(mesh: &NavMesh, rng: &mut Rng) -> Location {
    let poly = PolyId(rng.below(mesh.polygon_count()) as u32);
    let corners: Vec<Point> = mesh.corners(poly).collect();
    for _ in 0..20 {
        let weights: Vec<i64> = corners.iter().map(|_| 1 + rng.below(6) as i64).collect();
        let total: i64 = weights.iter().sum();
        let along = |c: fn(&Point) -> i32| {
            let sum: i64 = corners
                .iter()
                .zip(&weights)
                .map(|(q, w)| i64::from(c(q)) * w)
                .sum();
            (sum / total) as i32
        };
        let point = p(along(|q| q.x), along(|q| q.y));
        if mesh.contains(poly, point) {
            return Location { poly, point };
        }
    }
    Location {
        poly,
        point: corners[0],
    }
}

/// Lays `count` rectangles of 0.3 m to 7 m a side, in the three kinds in turn
/// (a wall, ground to avoid, a cost area), at random inside the box of metres
/// `(x0, y0, x1, y1)`. Returns the ground to avoid.
fn lay(
    mesh: &mut NavMesh,
    rng: &mut Rng,
    count: usize,
    within: (i32, i32, i32, i32),
) -> Vec<[Point; 4]> {
    let (x0, y0, x1, y1) = within;
    let mut avoided = Vec::new();
    let mut edit = mesh.edit_obstacles();
    for k in 0..count {
        let (x, y) = (
            x0 * M + rng.below(((x1 - x0) * M) as usize) as i32,
            y0 * M + rng.below(((y1 - y0) * M) as usize) as i32,
        );
        let (width, height) = (300 + rng.below(6_700) as i32, 300 + rng.below(6_700) as i32);
        let shape = [
            p(x, y),
            p(x + width, y),
            p(x + width, y + height),
            p(x, y + height),
        ];
        let kind = match k % 3 {
            0 => ObstacleKind::Blocked,
            1 => ObstacleKind::Avoid,
            _ => ObstacleKind::Costly(2500),
        };
        if kind == ObstacleKind::Avoid {
            avoided.push(shape);
        }
        edit.add(&shape, kind).unwrap();
    }
    drop(edit);
    avoided
}

/// What every route on `mesh` between `pairs` random places must satisfy, and
/// how many routes were found. With `obstacles` laid the route may turn at their
/// corners, so only what holds whatever is on the mesh is checked.
fn check_the_routes_of(
    mesh: &NavMesh,
    rng: &mut Rng,
    pairs: usize,
    obstacles: bool,
    what: &str,
) -> usize {
    let mut found = 0;
    for _ in 0..pairs {
        let (start, goal) = (some_location(mesh, rng), some_location(mesh, rng));
        let Some(path) = mesh.find_path_between(start, goal) else {
            continue;
        };
        found += 1;
        let (first, last) = (path.points[0], path.points[path.points.len() - 1]);
        if mesh.has_heights() {
            assert_eq!(path.heights.len(), path.points.len(), "{what}");
            let at = |poly: PolyId, point| mesh.height_at(Location { poly, point });
            assert_eq!(path.heights[0], at(start.poly, start.point), "{what}");
            assert_eq!(path.corridor[0], start.poly, "{what}");
            // The goal may have been moved off ground to avoid: the last point
            // is read on the last polygon of the corridor.
            let end = path.corridor[path.corridor.len() - 1];
            assert_eq!(
                path.heights[path.heights.len() - 1],
                at(end, last),
                "{what}"
            );
            if last == goal.point {
                assert_eq!(path.heights[path.heights.len() - 1], at(goal.poly, last));
            }
            assert!(
                heights_belong_to_the_corridor(mesh, &path),
                "{what}: {path:?}"
            );
        } else {
            assert!(path.heights.is_empty(), "{what}");
        }
        if obstacles {
            check_route(mesh, &path, first, last);
        } else {
            check_path(mesh, &path, first, last);
        }
    }
    found
}

#[test]
fn every_route_records_a_height_for_each_point_that_belongs_to_its_corridor() {
    let mut found = 0;
    for (name, make, within) in [
        ("flyover", flyover as fn() -> NavMesh, (0, -30, 60, 36)),
        ("platform", platform, (0, 0, 40, 20)),
        ("hand made", hand_made, (0, 0, 32, 24)),
    ] {
        for obstacles in [false, true] {
            let mut rng = Rng(0x5EED_0001 + u64::from(obstacles));
            let mut mesh = make();
            if obstacles {
                lay(&mut mesh, &mut rng, 10, within);
            }
            let what = format!("{name}, obstacles {obstacles}");
            let routes = check_the_routes_of(&mesh, &mut rng, 150, obstacles, &what);
            assert!(routes > 60, "{what}: {routes} routes");
            found += routes;
        }
    }
    for seed in 1..=20_u64 {
        for obstacles in [false, true] {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
            let mut map = BlockMap::new(seed);
            if obstacles {
                lay(&mut map.mesh, &mut rng, 15, (0, 0, 48, 40));
            }
            let what = format!("block map {seed}, obstacles {obstacles}");
            let routes = check_the_routes_of(&map.mesh, &mut rng, 60, obstacles, &what);
            assert!(routes > 20, "{what}: {routes} routes");
            found += routes;
        }
    }
    assert!(found > 2_000, "{found} routes");
}

#[test]
fn a_route_on_a_mesh_with_no_heights_has_none() {
    let mut found = 0;
    for seed in 1..=20_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let map = Map::random(&mut rng, 20, 14, 22);
        let mut mesh = map.navmesh();
        assert!(!mesh.has_heights());
        for obstacles in [false, true] {
            if obstacles {
                lay(&mut mesh, &mut rng, 12, (0, 0, 20, 14));
            }
            let what = format!("random map {seed}, obstacles {obstacles}");
            found += check_the_routes_of(&mesh, &mut rng, 40, obstacles, &what);
        }
    }
    assert!(found > 400, "{found} routes");
}

// Routes do not move

/// The polygons of a mesh with their own vertices, with the links it has: the
/// vertices, their heights, the polygons as lists of vertices, and the polygon
/// across each edge.
#[allow(clippy::type_complexity)]
fn as_built(mesh: &NavMesh) -> (Vec<Point>, Vec<Coord>, Vec<Vec<u32>>, Vec<Vec<Option<u32>>>) {
    let (mut vertices, mut heights, mut polygons, mut links) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new());
    for k in 0..mesh.polygon_count() as u32 {
        let first = vertices.len() as u32;
        vertices.extend(mesh.corners(PolyId(k)));
        heights.extend(mesh.corner_heights(PolyId(k)));
        polygons.push((first..vertices.len() as u32).collect());
        links.push(
            mesh.neighbors(PolyId(k))
                .map(|across| across.map(|poly| poly.0))
                .collect(),
        );
    }
    (vertices, heights, polygons, links)
}

/// The mesh again, built with the links it has, and its heights.
fn linked_with_heights(mesh: &NavMesh) -> NavMesh {
    let (vertices, heights, polygons, links) = as_built(mesh);
    NavMesh::from_linked_polygons_with_heights(&vertices, &heights, &polygons, &links).unwrap()
}

/// The mesh again, built with the links it has and no heights.
fn linked_without_heights(mesh: &NavMesh) -> NavMesh {
    let (vertices, _, polygons, links) = as_built(mesh);
    NavMesh::from_linked_polygons(&vertices, &polygons, &links).unwrap()
}

#[test]
fn heights_change_no_route_but_the_heights() {
    let mut compared = 0;
    for seed in 1..=20_u64 {
        let map = BlockMap::new(seed);
        let (mut with, mut without) = (
            linked_with_heights(&map.mesh),
            linked_without_heights(&map.mesh),
        );
        assert!(with.has_heights() && !without.has_heights());
        // The same obstacles on both.
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let avoided = lay(&mut with, &mut rng, 15, (0, 0, 48, 40));
        let mut again = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        assert_eq!(lay(&mut without, &mut again, 15, (0, 0, 48, 40)), avoided);
        let on_avoided_ground = |q: Point| {
            avoided
                .iter()
                .any(|r| (r[0].x..=r[2].x).contains(&q.x) && (r[0].y..=r[2].y).contains(&q.y))
        };
        for _ in 0..80 {
            let (start, goal) = (
                some_location(&with, &mut rng),
                some_location(&with, &mut rng),
            );
            // A goal on ground to avoid is moved to the nearest ordinary ground,
            // and on a mesh with heights that is by the height as well.
            if on_avoided_ground(goal.point) {
                continue;
            }
            let (a, b) = (
                with.find_path_between(start, goal),
                without.find_path_between(start, goal),
            );
            assert_eq!(a.is_some(), b.is_some(), "seed {seed}: {start:?} {goal:?}");
            let (Some(a), Some(b)) = (a, b) else { continue };
            assert_eq!(a.points, b.points, "seed {seed}: {start:?} {goal:?}");
            assert_eq!(a.corridor, b.corridor, "seed {seed}: {start:?} {goal:?}");
            assert_eq!(a.heights.len(), a.points.len());
            assert!(b.heights.is_empty());
            compared += 1;
        }
    }
    assert!(compared > 600, "{compared} routes");
}

// A goal on ground to avoid

#[test]
fn a_goal_on_avoided_ground_on_the_deck_ends_on_the_deck() {
    // A square of ground to avoid lies over the road and over the deck above
    // it. The goal is in the square, on the deck. The route stops on the nearest
    // ordinary ground, which is the deck's. A search for it by the plan alone
    // takes the road's, at (30 m, 1 m) at height 0, and the route to that goes
    // the whole way round and down the ramp.
    let mut mesh = flyover();
    mesh.add_obstacle(&rect(28, 1, 32, 5), ObstacleKind::Avoid)
        .unwrap();
    let start = on(8, p(30 * M, -20 * M));
    let goal = on(8, p(30 * M, 3 * M));
    let path = mesh.find_path_between(start, goal).unwrap();
    assert_eq!(path.corridor.last(), Some(&PolyId(8)), "{path:?}");
    assert_eq!(path.heights.last(), Some(&FLYOVER_DECK));
    assert_eq!(path.heights.len(), path.points.len());
    // It did not leave the deck for the road, and is on the edge of the square.
    assert!(path.corridor.iter().all(|&poly| poly == PolyId(8)));
    let end = *path.points.last().unwrap();
    assert!(dist(end, goal.point) <= 2 * i64::from(M), "{end:?}");

    // From the road, the goal on the road is moved to the road.
    let road_goal = on(1, p(30 * M, 3 * M));
    let path = mesh
        .find_path_between(on(0, p(5 * M, 3 * M)), road_goal)
        .unwrap();
    assert_eq!(path.corridor.last(), Some(&PolyId(1)));
    assert_eq!(path.heights.last(), Some(&0));
}

// `through_at`

#[test]
fn through_at_with_the_heights_of_a_route_follows_it_as_new_does() {
    let (mesh, start, _, path) = the_platform_route();
    let settings = FollowSettings::default();
    let by_new = ride(
        &mesh,
        start,
        Follow::new(path.clone()),
        &settings,
        2_000,
        FOOT_OF_THE_RAMP,
    );
    let by_through_at = ride(
        &mesh,
        start,
        Follow::through_at(path.points.clone(), path.heights.clone()),
        &settings,
        2_000,
        FOOT_OF_THE_RAMP,
    );
    assert_eq!(by_new.said, by_through_at.said);
    assert_eq!(by_new.trace, by_through_at.trace);
    assert_eq!(by_new.status, by_through_at.status);
    // The run is not trivial: it says something, once.
    assert_eq!(by_new.said.iter().flatten().count(), 1);
    // They keep what they were given.
    let follow = Follow::through_at(path.points.clone(), path.heights.clone());
    assert_eq!(follow.heights(), path.heights);
    assert_eq!(follow.points(), path.points);
    assert_eq!(Follow::new(path.clone()), follow);
    assert!(Follow::through(path.points).heights().is_empty());
}

#[test]
#[should_panic(expected = "a height for each point or for none")]
fn through_at_refuses_too_few_heights() {
    Follow::through_at(vec![p(0, 0), p(M, 0), p(2 * M, 0)], vec![0, 0]);
}

#[test]
#[should_panic(expected = "a height for each point or for none")]
fn through_at_refuses_too_many_heights() {
    Follow::through_at(vec![p(0, 0), p(M, 0)], vec![0, 0, 0]);
}

#[test]
#[should_panic(expected = "a height for each point or for none")]
fn new_refuses_a_path_with_the_wrong_number_of_heights() {
    Follow::new(Path {
        points: vec![p(0, 0), p(M, 0), p(2 * M, 0)],
        corridor: vec![PolyId(0)],
        heights: vec![0, 0],
    });
}

#[test]
fn a_route_of_no_points_has_no_heights_and_one_of_none_is_taken() {
    let none = Follow::through_at(Vec::new(), Vec::new());
    assert!(none.heights().is_empty() && none.points().is_empty());
    let one = Follow::through_at(vec![p(0, 0)], vec![5_000]);
    assert_eq!(one.heights(), [5_000]);
}

// The gap

#[test]
fn the_gap_decides_which_points_are_on_the_units_level() {
    let (mesh, start, _, path) = the_platform_route();
    let run = |gap: Coord, follow: Follow| {
        let settings = FollowSettings {
            level_gap: gap,
            ..FollowSettings::default()
        };
        ride(&mesh, start, follow, &settings, 2_000, FOOT_OF_THE_RAMP)
    };
    let by_plan = run(2_000, Follow::through(path.points.clone()));
    assert_eq!(by_plan.mover.at.poly, PolyId(5));

    // The platform is 6 m up: a gap of 10 m takes the plaza for its level, and
    // the run is the plan-only run, tick for tick.
    let wide = run(10_000, Follow::new(path.clone()));
    assert_eq!(wide.status, Status::Arrived);
    assert_eq!(wide.said, by_plan.said);
    assert_eq!(wide.trace, by_plan.trace);

    // With a gap under the height of the platform, the default 2 m among them,
    // the unit climbs and arrives on the platform.
    for gap in [2_000, 5_000, 1, 0] {
        let run = run(gap, Follow::new(path.clone()));
        assert_eq!(run.status, Status::Arrived, "gap {gap}");
        assert_eq!(run.mover.at.poly, PolyId(5), "gap {gap}");
    }

    // A gap that is negative is a gap of 0, whatever it is.
    let none = run(0, Follow::new(path.clone()));
    for gap in [-1, -2_000, Coord::MIN] {
        let negative = run(gap, Follow::new(path.clone()));
        assert_eq!(negative.said, none.said, "gap {gap}");
        assert_eq!(negative.trace, none.trace, "gap {gap}");
    }

    // Where the unit is held under the goal (see
    // `on_a_ramp_flush_against_the_ground_a_follower_with_heights_does_not_report_arrival_under_the_goal`),
    // the gap decides whether it is told `Arrived` there, 6 m under the goal: a
    // gap of 10 m says it is on the goal's level, and a gap of 5 m does not.
    let (mesh, start, _, path) = the_flush_platform_route();
    let flush = |gap: Coord| {
        let settings = FollowSettings {
            level_gap: gap,
            ..FollowSettings::default()
        };
        ride(
            &mesh,
            start,
            Follow::new(path.clone()),
            &settings,
            2_000,
            END_OF_THE_WALL,
        )
    };
    let (wide, narrow) = (flush(10_000), flush(5_000));
    assert_eq!(wide.status, Status::Arrived);
    assert_eq!(wide.mover.at.poly, PolyId(3));
    assert!(!narrow.said.contains(&Some(Status::Arrived)));
}

#[test]
fn the_default_gap_is_two_metres() {
    assert_eq!(FollowSettings::default().level_gap, 2_000);
    // `for_radius` scales four distances and leaves the gap.
    for radius in [500, 3_500, Coord::MAX] {
        let follow = CrowdSettings::for_radius(radius).follow;
        assert_eq!(follow.level_gap, 2_000);
    }
    assert_eq!(CrowdSettings::default().follow.level_gap, 2_000);
}

// Heights on a mesh without them

#[test]
fn heights_on_a_mesh_with_none_are_ignored() {
    // A map with a wall and a route that bends round it.
    let map = Map::drawn(&["...#....", "S..#..G.", "...#....", "........"]);
    let mesh = map.navmesh();
    assert!(!mesh.has_heights());
    let (start, goal) = (map.at('S'), map.at('G'));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert!(path.points.len() > 2 && path.heights.is_empty());
    let from = mesh.nearest(start, 0).unwrap();
    let settings = FollowSettings::default();
    let plain = ride(
        &mesh,
        from,
        Follow::through(path.points.clone()),
        &settings,
        2_000,
        goal,
    );
    assert_eq!(plain.status, Status::Arrived);
    for heights in [
        (0..path.points.len() as i32)
            .map(|k| 1_000 * k)
            .collect::<Vec<_>>(),
        vec![50_000; path.points.len()],
        (0..path.points.len() as i32).map(|k| -7_000 * k).collect(),
    ] {
        let run = ride(
            &mesh,
            from,
            Follow::through_at(path.points.clone(), heights.clone()),
            &settings,
            2_000,
            goal,
        );
        assert_eq!(run.said, plain.said, "{heights:?}");
        assert_eq!(run.trace, plain.trace, "{heights:?}");
    }
}

// A cut route on a deck

/// A unit follows a route along the deck of `mesh`, a flyover, from (30 m, -24 m)
/// to (30 m, 25 m). Once it has passed y = -10 m a wall is laid across the deck
/// from (26 m, 8 m) to (34 m, 10 m). Returns what the follower says and on which
/// tick, and whether the wall was laid.
fn walled_deck(mut mesh: NavMesh) -> (Option<(Status, u64)>, bool) {
    let (start, goal) = (on(8, p(30 * M, -24 * M)), on(8, p(30 * M, 25 * M)));
    let path = mesh.find_path_between(start, goal).unwrap();
    assert_eq!(path.points, [start.point, goal.point]);
    let mut follow = Follow::new(path);
    let settings = FollowSettings::default();
    let limits = limits();
    let mut mover = Mover::new(start, Angle::ZERO);
    let mut laid = false;
    for tick in 0..1_500 {
        if !laid && mover.at.point.y > -10 * M {
            mesh.add_obstacle(&rect(26, 8, 34, 10), ObstacleKind::Blocked)
                .unwrap();
            laid = true;
        }
        let want = follow.want(&mover, &limits);
        mover.step(&mesh, &limits, want);
        if let Some(status) = follow.update(&mesh, &mover, &settings, tick) {
            return (Some((status, tick)), laid);
        }
    }
    (None, laid)
}

#[test]
fn a_route_cut_on_a_deck_is_found_as_it_is_on_one_surface() {
    let with_heights = flyover();
    let without_heights = linked_without_heights(&with_heights);
    assert!(with_heights.has_heights() && !without_heights.has_heights());

    let (alone, laid) = walled_deck(without_heights);
    assert!(laid);
    let (said, _) = walled_deck(with_heights);
    // The same verdict, on the same tick.
    assert_eq!(said, alone);
    let (status, _) = alone.expect("the unit is told");
    assert!(
        matches!(status, Status::NeedsRoute | Status::Stalled),
        "{status:?}"
    );
}
