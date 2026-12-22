//! The walls at the corners of a route: worked out by hand on small meshes,
//! then checked on random maps against what `walls_near` says and against the
//! way each route turns.

use super::support::*;
use vignav::geom::dot;
use vignav::{Side, WallCorner};

fn on(poly: PolyId, point: Point) -> Location {
    Location { poly, point }
}

/// The corners of a route that has been put through the checks of a route:
/// `check_path` where the mesh has no obstacles, and `check_route`, which does
/// not ask that every turn is a corner of a polygon, where it has some.
fn corners_of(mesh: &NavMesh, path: &Path) -> Vec<Option<WallCorner>> {
    let (start, goal) = (path.points[0], *path.points.last().unwrap());
    if mesh.obstacle_count() == 0 {
        check_path(mesh, path, start, goal);
    } else {
        check_route(mesh, path, start, goal);
    }
    mesh.wall_corners(path)
}

/// A corner of wall written out.
fn wall_corner(
    side: Side,
    before: (Point, Point),
    after: (Point, Point),
    avoided: bool,
) -> WallCorner {
    WallCorner {
        side,
        walls: [before, after],
        avoided,
    }
}

// ------------------------------------------------------------ by hand

#[test]
fn the_notch_of_the_l_is_the_corner_of_wall_where_a_route_bends() {
    let mesh = l_shape();
    // From below the notch, up past its corner, into the top square.
    let (start, goal) = (p(500, 900), p(1100, 1900));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, p(M, M), goal]);
    // The wall that ends at the corner is the left side of the top square,
    // going down: the top square, with the ground in it, is on its left. The
    // wall that starts there is the top of the square below, going left.
    let notch = wall_corner(
        Side::Left,
        (p(M, 2 * M), p(M, M)),
        (p(M, M), p(0, M)),
        false,
    );
    assert_eq!(corners_of(&mesh, &path), [Some(notch)]);

    // The same route backwards turns the other way and meets the same walls.
    let back = mesh.find_path(goal, start, 0).unwrap();
    assert_eq!(back.points, [goal, p(M, M), start]);
    let mirrored = WallCorner {
        side: Side::Right,
        ..notch
    };
    assert_eq!(corners_of(&mesh, &back), [Some(mirrored)]);
}

#[test]
fn a_building_is_passed_on_either_hand() {
    // A 4 m building with half a metre of clearance on every side: an octagon
    // whose corners, counter-clockwise from the leftmost and lowest, are
    // (7500, 7792) (7792, 7500) (12208, 7500) (12500, 7792) (12500, 12208)
    // (12208, 12500) (7792, 12500) (7500, 12208).
    let mut mesh = field();
    let octagon = grow_convex(&rect(8, 8, 12, 12), 500);
    assert_eq!(octagon.len(), 8);
    mesh.add_obstacle(&octagon, ObstacleKind::Blocked).unwrap();
    // The wall that ends at a corner of the octagon is the side after the
    // corner as the octagon winds, reversed, and the one that starts there is
    // the side before it, reversed: the ground is outside, on their left.
    let walls_at = |k: usize| {
        let n = octagon.len();
        (
            (octagon[(k + 1) % n], octagon[k]),
            (octagon[k], octagon[(k + n - 1) % n]),
        )
    };

    // Over the top, with the building on the right.
    let (start, goal) = (p(6 * M, 12 * M), p(14 * M, 12 * M));
    let over = mesh.find_path(start, goal, 0).unwrap();
    let (north_west, north_east) = (p(7792, 12_500), p(12_208, 12_500));
    assert_eq!(over.points, [start, north_west, north_east, goal]);
    let expected = [6, 5].map(|k| {
        let (before, after) = walls_at(k);
        Some(wall_corner(Side::Right, before, after, false))
    });
    assert_eq!(corners_of(&mesh, &over), expected);
    // Spelled out for the first corner: the wall up to it climbs a diagonal
    // side and the wall from it runs east along the north side.
    assert_eq!(
        expected[0].unwrap().walls,
        [(p(7500, 12_208), north_west), (north_west, north_east)]
    );

    // Underneath, with the building on the left.
    let (start, goal) = (p(6 * M, 8 * M), p(14 * M, 8 * M));
    let under = mesh.find_path(start, goal, 0).unwrap();
    let (south_west, south_east) = (p(7792, 7500), p(12_208, 7500));
    assert_eq!(under.points, [start, south_west, south_east, goal]);
    let expected = [1, 2].map(|k| {
        let (before, after) = walls_at(k);
        Some(wall_corner(Side::Left, before, after, false))
    });
    assert_eq!(corners_of(&mesh, &under), expected);
    // Spelled out for the first corner: the wall up to it runs west along the
    // south side, and the wall from it climbs a diagonal side. The route runs
    // along the south side from the corner, so a leg lies along a wall.
    assert_eq!(
        expected[0].unwrap().walls,
        [(south_east, south_west), (south_west, p(7500, 7792))]
    );
}

#[test]
fn a_route_that_bends_round_ground_to_be_avoided_says_so() {
    // The 2 m square of avoided ground in the middle of a 10 m map, passed on
    // its north side.
    let mut mesh = Map::open(10, 10).navmesh();
    mesh.add_obstacle(&rect(4, 4, 6, 6), ObstacleKind::Avoid)
        .unwrap();
    let (start, goal) = (p(500, 5200), p(9500, 5200));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, p(4 * M, 6 * M), p(6 * M, 6 * M), goal]);
    // At the north-west corner of the avoided ground, its west side ends and
    // its north side starts; at the north-east corner the north side ends and
    // the east side starts. They run with the ground to be walked on, outside
    // the square, on their left. Both turns are to the right.
    let west = (p(4 * M, 5 * M), p(4 * M, 6 * M));
    let north = (p(4 * M, 6 * M), p(6 * M, 6 * M));
    let east = (p(6 * M, 6 * M), p(6 * M, 5 * M));
    assert_eq!(
        corners_of(&mesh, &path),
        [
            Some(wall_corner(Side::Right, west, north, true)),
            Some(wall_corner(Side::Right, north, east, true)),
        ]
    );

    // The same ground as a building has the same turns, and its walls are
    // not marked. They are the same edges, a piece of ground at a time.
    let mut blocked = Map::open(10, 10).navmesh();
    blocked
        .add_obstacle(&rect(4, 4, 6, 6), ObstacleKind::Blocked)
        .unwrap();
    let path = blocked.find_path(start, goal, 0).unwrap();
    let ends = corners_of(&blocked, &path);
    assert_eq!(ends.len(), 2);
    for end in &ends {
        let end = end.expect("a building has corners");
        assert_eq!(end.side, Side::Right);
        assert!(!end.avoided);
    }
    assert_eq!(ends[0].unwrap().walls[0], west);
    assert_eq!(ends[1].unwrap().walls[1], east);
}

#[test]
fn a_winding_corridor_has_a_wall_at_each_of_its_turns() {
    let map = Map::drawn(&[
        "S....", //
        "####.", //
        ".....", //
        ".####", //
        "....G", //
    ]);
    let mesh = map.navmesh();
    let path = mesh.find_path(map.at('S'), map.at('G'), 0).unwrap();
    assert_eq!(path.points.len(), 6);
    let found = corners_of(&mesh, &path);
    // The first turn goes round the top right corner of the wall below the
    // start. The wall that ends there is one cell of the underside of the
    // top row, going east, and the wall that starts there is the side of the
    // gap, going down.
    assert_eq!(
        found[0],
        Some(wall_corner(
            Side::Right,
            (map.corner(3, 4), map.corner(4, 4)),
            (map.corner(4, 4), map.corner(4, 3)),
            false
        ))
    );
    let sides: Vec<Side> = found.iter().map(|end| end.unwrap().side).collect();
    assert_eq!(sides, [Side::Right, Side::Right, Side::Left, Side::Left]);

    // A wall laid across the third leg, after the route was found: the first
    // two corners are as they were, and from the blocked leg on there are none.
    let mut stale = map.navmesh();
    stale
        .add_obstacle(&rect(2, 2, 3, 3), ObstacleKind::Blocked)
        .unwrap();
    let after = stale.wall_corners(&path);
    assert_eq!(after, [found[0], found[1], None, None]);
    // Across the first leg: there are no corners.
    let mut early = map.navmesh();
    early
        .add_obstacle(&rect(1, 4, 2, 5), ObstacleKind::Blocked)
        .unwrap();
    assert_eq!(early.wall_corners(&path), [None; 4]);
    // Laid and lifted again, they are as they were.
    let mut lifted = map.navmesh();
    let id = lifted
        .add_obstacle(&rect(2, 2, 3, 3), ObstacleKind::Blocked)
        .unwrap();
    assert!(lifted.remove_obstacle(id));
    assert_eq!(lifted.wall_corners(&path), found);
}

#[test]
fn a_straight_route_and_a_route_of_one_point_have_no_corners() {
    let mesh = field();
    let (start, goal) = (p(2 * M, 3 * M), p(18 * M, 9 * M));
    let straight = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(straight.points.len(), 2);
    assert_eq!(mesh.wall_corners(&straight), []);
    let here = mesh.find_path(start, start, 0).unwrap();
    assert_eq!(here.points, [start]);
    assert_eq!(mesh.wall_corners(&here), []);
}

#[test]
fn a_point_with_ground_all_round_it_or_inside_the_ground_has_no_wall() {
    // Two rows of two squares meeting at (1 m, 1 m): the ground goes all the
    // way round.
    let map = Map::open(2, 2);
    let mesh = map.navmesh();
    let bent = Path {
        points: vec![map.corner(0, 0), map.corner(1, 1), map.corner(2, 0)],
        corridor: vec![PolyId(0), PolyId(1)],
        heights: Vec::new(),
    };
    assert_eq!(mesh.wall_corners(&bent), [None]);

    // The middle of a polygon.
    let mesh = field();
    let inside = Path {
        points: vec![p(M, M), p(10 * M, 10 * M), p(19 * M, M)],
        corridor: vec![PolyId(0)],
        heights: Vec::new(),
    };
    assert_eq!(mesh.wall_corners(&inside), [None]);

    // A point on a straight wall has a wall on each side of it, in line. A
    // route that goes straight on past it has the ground, which is on the left
    // of the wall, on its left, and so the wall on its right.
    let along = Path {
        points: vec![p(M, 0), p(10 * M, 0), p(19 * M, 0)],
        corridor: vec![PolyId(0)],
        heights: Vec::new(),
    };
    let wall = wall_corner(
        Side::Right,
        (p(0, 0), p(10 * M, 0)),
        (p(10 * M, 0), p(20 * M, 0)),
        false,
    );
    assert_eq!(mesh.wall_corners(&along), [Some(wall)]);
    // Gone the other way, along the same wall, it is on the left.
    let back = Path {
        points: along.points.iter().rev().copied().collect(),
        corridor: vec![PolyId(0)],
        heights: Vec::new(),
    };
    assert_eq!(
        mesh.wall_corners(&back),
        [Some(WallCorner {
            side: Side::Left,
            ..wall
        })]
    );
}

#[test]
fn ground_that_overlaps_gives_the_walls_of_the_surface_the_route_is_on() {
    // A big square, the lowest polygon, over the whole of an L of three
    // squares. The L is a surface of its own: nothing opens from one to the
    // other. At the notch the big square has ground all round, so what
    // `locate` finds there has no wall.
    let big = rect(0, 0, 2, 2);
    let vertices: Vec<Point> = big.iter().chain(&L_VERTICES).copied().collect();
    let polygons = [
        vec![0, 1, 2, 3],
        vec![4, 5, 8, 7],
        vec![5, 6, 9, 8],
        vec![8, 9, 11, 10],
    ];
    let mesh = NavMesh::from_polygons(&vertices, &polygons).unwrap();
    let (a, b, c) = (PolyId(1), PolyId(2), PolyId(3));
    let notch = p(M, M);
    assert_eq!(mesh.locate(notch), Some(PolyId(0)));
    assert_eq!(mesh.locate_all(notch), [PolyId(0), a, b, c]);

    let (start, goal) = (p(500, 900), p(1100, 1900));
    let path = mesh.find_path_between(on(a, start), on(c, goal)).unwrap();
    assert_eq!(path.points, [start, notch, goal]);
    assert_eq!(path.corridor, [a, b, c]);
    let at_the_notch = wall_corner(Side::Left, (p(M, 2 * M), notch), (notch, p(0, M)), false);
    assert_eq!(mesh.wall_corners(&path), [Some(at_the_notch)]);

    // The same bend made on the big square is a point inside its ground.
    let through_the_square = Path {
        points: path.points.clone(),
        corridor: vec![PolyId(0)],
        heights: Vec::new(),
    };
    assert_eq!(mesh.wall_corners(&through_the_square), [None]);
}

#[test]
fn a_path_that_is_nonsense_gets_an_answer_and_no_panic() {
    let l = l_shape();
    let (start, notch, goal) = (p(500, 900), p(M, M), p(1100, 1900));
    let route = |points: &[Point], corridor: &[PolyId]| Path {
        points: points.to_vec(),
        corridor: corridor.to_vec(),
        heights: Vec::new(),
    };
    let far = p(i32::MAX, i32::MIN);
    let nonsense = [
        // Empty, one point, two points.
        route(&[], &[]),
        route(&[start], &[A]),
        route(&[start, goal], &[A, C]),
        // No corridor, ids that are not polygons, the wrong polygons, a
        // corridor in the wrong order.
        route(&[start, notch, goal], &[]),
        route(&[start, notch, goal], &[PolyId(9), PolyId(u32::MAX)]),
        route(&[start, notch, goal], &[C, B, A]),
        route(&[start, notch, goal], &[B]),
        // Points off the mesh, in the notch, and beyond the range of a point.
        route(&[start, p(500, 1500), goal], &[A, B, C]),
        route(&[start, notch, far], &[A, B, C]),
        route(&[p(i32::MIN, i32::MAX), notch, goal], &[A]),
        route(&[start, p(i32::MAX, i32::MAX), goal, start], &[A]),
        route(&[far, far, far, far], &[A]),
        // The same point over and over, and doubling back.
        route(&[notch; 5], &[A]),
        route(&[start, notch, start, notch, start], &[A, B, C]),
        route(&[start, notch, start], &[A]),
    ];
    for path in &nonsense {
        let found = l.wall_corners(path);
        assert_eq!(found.len(), path.points.len().saturating_sub(2), "{path:?}");
    }
    // Some of it is a route all the same: doubling back along one leg is a
    // corner whose two legs are one, and it turns to neither hand.
    assert_eq!(l.wall_corners(&nonsense[14]).len(), 1);
    assert!(l.wall_corners(&nonsense[5]).iter().all(Option::is_none));

    // A mesh with no polygons, and a mesh with nothing left of it.
    let empty = NavMesh::from_polygons(&[], &[[0_u32; 3]; 0]).unwrap();
    let mut covered = l_shape();
    for rect in [rect(0, 0, 1, 1), rect(1, 0, 2, 1), rect(1, 1, 2, 2)] {
        covered.add_obstacle(&rect, ObstacleKind::Blocked).unwrap();
    }
    for mesh in [&empty, &covered] {
        for path in &nonsense {
            let found = mesh.wall_corners(path);
            assert_eq!(found.len(), path.points.len().saturating_sub(2));
            assert!(found.iter().all(Option::is_none), "{path:?}");
        }
    }

    // A route from another mesh: polygon ids that mean something, on ground
    // that is not the same.
    let mut other = field();
    other
        .add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Blocked)
        .unwrap();
    let from_field = other
        .find_path(p(2 * M, 10_500), p(18 * M, 10_500), 0)
        .unwrap();
    assert_eq!(from_field.points.len(), 4);
    assert_eq!(l.wall_corners(&from_field), [None, None]);
}

// -------------------------------------------------------- random maps

/// What the checks of many routes found.
#[derive(Debug, Default)]
struct Tally {
    routes: usize,
    /// Points of a route between its first and its last.
    points: usize,
    /// Points that have no wall.
    none: usize,
    /// Points that have a wall of ground to be avoided.
    avoided: usize,
    /// Points where the route goes straight on, to the millimetre.
    straight: usize,
    /// Points that have a wall on the left, and on the right.
    left: usize,
    right: usize,
    /// Points where a leg of the route runs along a wall to within the slack
    /// that links are joined across, and is on the wrong side of it by less.
    rounded: usize,
    /// Points on ground to be avoided where a leg of the route is not in the
    /// ground between the walls: the route starts on ground to be avoided and
    /// crosses its edge.
    crossing: usize,
    /// Points where the route turns back on itself.
    doubled: usize,
    /// Points where the hand of the wall was checked, from the wedge of wall
    /// and the two legs of the route.
    checked: usize,
    /// Points where the side is not the way the route turns.
    against: usize,
}

/// Whether `q` is in the ground that runs counter-clockwise round `p` from
/// the direction to `first` to the direction to `last`, edges included.
fn in_ground(p: Point, first: Point, last: Point, q: Point) -> bool {
    let wide = cross(p, first, last);
    if wide > 0 {
        // Less than half a turn: left of the first edge and right of the last.
        cross(p, first, q) >= 0 && cross(p, q, last) >= 0
    } else if wide < 0 {
        // More than half a turn: anywhere but in the wedge from the last to
        // the first.
        !(cross(p, last, q) > 0 && cross(p, q, first) > 0)
    } else {
        // Exactly half a turn: the ground is on the left. (The two directions
        // are never the same.)
        assert!(dot(p, first, last) < 0, "walls with no ground between them");
        cross(p, first, q) >= 0
    }
}

/// Whether `q` is on the line from `p` through `wall_end`, ahead of `p`, to
/// within the slack that links are joined across.
fn along_the_line(p: Point, wall_end: Point, q: Point) -> bool {
    let side = i128::from(cross(p, wall_end, q));
    dot(p, wall_end, q) > 0 && side * side <= 4 * i128::from(dot(p, wall_end, wall_end))
}

/// Whether `stretch` lies along `wall`, going the same way, to the slack that
/// links are joined across.
fn lies_along(wall: (Point, Point), stretch: (Point, Point)) -> bool {
    let (c, d) = wall;
    let length_squared = dot(c, d, d);
    let on = |q: Point| {
        let side = i128::from(cross(c, d, q));
        side * side <= 4 * i128::from(length_squared)
    };
    let (from, to) = (dot(c, d, stretch.0), dot(c, d, stretch.1));
    on(stretch.0) && on(stretch.1) && 0 <= from && from < to && to <= length_squared
}

/// Whether `q` is within the slack that links are joined across of `wall`.
fn touches(wall: (Point, Point), q: Point) -> bool {
    let (c, d) = wall;
    let length_squared = dot(c, d, d);
    let along = dot(c, d, q);
    if 0 < along && along < length_squared {
        let side = i128::from(cross(c, d, q));
        side * side <= 4 * i128::from(length_squared)
    } else {
        let end = if along <= 0 { c } else { d };
        let (dx, dy) = (i64::from(q.x - end.x), i64::from(q.y - end.y));
        dx * dx + dy * dy <= 4
    }
}

/// The walls within a centimetre of `at`, on every surface it is on.
fn walls_at(mesh: &NavMesh, at: Point) -> Vec<(Point, Point)> {
    let mut walls = Vec::new();
    for poly in mesh.locate_all(at) {
        walls.extend(mesh.walls_near(on(poly, at), 10));
    }
    walls
}

/// The hand of a route that a corner of wall is on, worked out afresh: the
/// two legs of the route, which are in the ground at `at`, cut the ground
/// round it in two, and the wedge of wall is wholly in one of the halves. That
/// half is on the left of the route if it is the one counter-clockwise from the
/// way on to the way back. `None` for a route that turns back on itself.
fn hand_of_wedge(walls: [(Point, Point); 2], prev: Point, next: Point) -> Option<Side> {
    let at = walls[0].1;
    let vector = |q: Point| (i64::from(q.x - at.x), i64::from(q.y - at.y));
    let turn = |a: (i64, i64), b: (i64, i64)| a.0 * b.1 - a.1 * b.0;
    let (to_a, to_b) = (vector(walls[0].0), vector(walls[1].1));
    let sum = (to_a.0 + to_b.0, to_a.1 + to_b.1);
    // A direction strictly inside the wedge that runs counter-clockwise from
    // the first wall to the second.
    let inside = match turn(to_a, to_b) {
        wide if wide > 0 => sum,
        wide if wide < 0 => (-sum.0, -sum.1),
        _ => (-to_a.1, to_a.0),
    };
    let (on, back) = (vector(next), vector(prev));
    let left = match turn(on, back) {
        round if round > 0 => turn(on, inside) > 0 && turn(inside, back) > 0,
        round if round < 0 => !(turn(back, inside) >= 0 && turn(inside, on) >= 0),
        _ if on.0 * back.0 + on.1 * back.1 < 0 => turn(on, inside) > 0,
        _ => return None,
    };
    Some(if left { Side::Left } else { Side::Right })
}

/// Checks a route's corners of wall against everything that must hold of
/// them, whatever the ground, and adds what they were to `tally`.
fn check_corners(mesh: &NavMesh, path: &Path, tally: &mut Tally) {
    let found = mesh.wall_corners(path);
    assert_eq!(found, mesh.wall_corners(path), "asking twice");
    assert_eq!(found.len(), path.points.len().saturating_sub(2));
    tally.routes += 1;
    for (k, end) in found.iter().enumerate() {
        let (prev, at, next) = (path.points[k], path.points[k + 1], path.points[k + 2]);
        tally.points += 1;
        let Some(end) = end else {
            // No wall touches a point that has none.
            tally.none += 1;
            let touching: Vec<_> = walls_at(mesh, at)
                .into_iter()
                .filter(|&wall| touches(wall, at))
                .collect();
            assert!(
                touching.is_empty(),
                "no corner at {at:?} of {:?}, but there are walls {touching:?}",
                path.points
            );
            continue;
        };
        let [(before, ends), (starts, after)] = end.walls;
        assert_eq!((ends, starts), (at, at), "the walls meet at the point");
        assert!(before != at && after != at, "a wall has a length");

        // Both legs of the route are in the ground between the walls, or on
        // its edge to within rounding.
        let legs = [prev, next];
        let in_between = legs.map(|leg| in_ground(at, after, before, leg));
        if in_between != [true; 2] {
            let rounded = legs.iter().zip(in_between).all(|(&leg, inside)| {
                inside || along_the_line(at, before, leg) || along_the_line(at, after, leg)
            });
            if rounded {
                tally.rounded += 1;
            } else {
                assert!(
                    end.avoided,
                    "{legs:?} of {:?} leave the ground at {at:?} between {:?}",
                    path.points, end.walls
                );
                tally.crossing += 1;
            }
        } else if let Some(hand) = hand_of_wedge(end.walls, prev, next) {
            assert_eq!(
                end.side, hand,
                "wall on the wrong hand at {at:?} of {:?}: {end:?}",
                path.points
            );
            tally.checked += 1;
        } else {
            tally.doubled += 1;
        }

        // A wall that is not ground to be avoided is one `walls_near` gives.
        if end.avoided {
            tally.avoided += 1;
        } else {
            let listed = walls_at(mesh, at);
            for stretch in end.walls {
                assert!(
                    listed.iter().any(|&wall| lies_along(wall, stretch)),
                    "{stretch:?} at {at:?} is on none of {listed:?}"
                );
            }
        }
        match end.side {
            Side::Left => tally.left += 1,
            Side::Right => tally.right += 1,
        }
        match cross(prev, at, next) {
            0 => tally.straight += 1,
            turn if (turn > 0) != (end.side == Side::Left) => tally.against += 1,
            _ => {}
        }
    }
}

/// Routes between random cells of a random map with a quarter of its cells
/// blocked, once as polygons that leave the blocked cells out and once as
/// open ground with an obstacle laid on each blocked cell.
fn drawn_maps(seeds: std::ops::RangeInclusive<u64>, laid: bool) -> Tally {
    let mut tally = Tally::default();
    for seed in seeds {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 24, 16, 25);
        let mesh = if laid {
            map.mesh_with_obstacles()
        } else {
            map.navmesh()
        };
        for _ in 0..60 {
            let (start, goal) = (
                map.centre(rng.below(24 * 16)),
                map.centre(rng.below(24 * 16)),
            );
            if let Ok(path) = mesh.find_path(start, goal, 1500) {
                check_route(&mesh, &path, path.points[0], *path.points.last().unwrap());
                check_corners(&mesh, &path, &mut tally);
            }
        }
    }
    tally
}

/// Routes between random places of a random map with obstacles scattered over
/// it, some of them ground to be avoided if `avoided`.
fn scattered_maps(seeds: std::ops::RangeInclusive<u64>, avoided: bool) -> Tally {
    let mut tally = Tally::default();
    for seed in seeds {
        let mut world = scattered(seed, p(0, 0), avoided);
        for _ in 0..60 {
            let (start, goal) = (world.spot(), world.spot());
            if let Ok(path) = world.mesh.find_path_toward(start.point, goal.point, 2000) {
                check_route(
                    &world.mesh,
                    &path,
                    path.points[0],
                    *path.points.last().unwrap(),
                );
                check_corners(&world.mesh, &path, &mut tally);
            }
        }
    }
    tally
}

#[test]
fn routes_on_random_maps_have_the_walls_the_ground_has() {
    let maps = [
        ("polygons", drawn_maps(1..=12, false), false),
        ("laid", drawn_maps(1..=12, true), false),
        ("scattered", scattered_maps(1..=12, false), false),
        ("avoided", scattered_maps(1..=12, true), true),
    ];
    for (what, tally, avoided) in &maps {
        let with_walls = tally.points - tally.none;
        // The maps make the checks worth making.
        assert!(tally.routes > 500, "{what}: {tally:?}");
        assert!(tally.left > 500 && tally.right > 500, "{what}: {tally:?}");
        assert!(tally.checked > with_walls * 9 / 10, "{what}: {tally:?}");
        assert_eq!(tally.avoided > 0, *avoided, "{what}: {tally:?}");
        // Where the ground is open all round a point of a route there is no
        // wall, and a map of obstacles has such points. A map of cells has
        // none: a route there turns only at the corner of a wall.
        if what.starts_with("polygons") || what.starts_with("laid") {
            assert_eq!(tally.none, 0, "{what}: {tally:?}");
        } else {
            assert!(tally.none > 100, "{what}: {tally:?}");
        }
        // A route is good and not provably the shortest: it may touch a
        // corner of wall and turn away from it, and then the wall is on the
        // hand the route turns from. Few do.
        assert!(tally.against * 100 <= with_walls, "{what}: {tally:?}");
        // A route crosses the edge of ground to be avoided only where it
        // started on it.
        assert!(tally.crossing == 0 || *avoided, "{what}: {tally:?}");
    }
}

/// Routes found on the maps of a few seeds, with their corners of wall, on
/// maps whose corner is at `origin`.
fn corner_answers(origin: Point) -> Vec<(Vec<Point>, Vec<Option<WallCorner>>)> {
    let mut answers = Vec::new();
    for seed in 1..=6_u64 {
        let mut world = scattered(seed, origin, true);
        for _ in 0..40 {
            let (start, goal) = (world.spot(), world.spot());
            let Ok(path) = world.mesh.find_path_toward(start.point, goal.point, 2000) else {
                continue;
            };
            let corners = world.mesh.wall_corners(&path);
            answers.push((path.points, corners));
        }
    }
    answers
}

#[test]
fn the_same_map_built_twice_gives_the_same_corners() {
    let (first, second) = (corner_answers(p(0, 0)), corner_answers(p(0, 0)));
    assert_eq!(first, second);
    let found = first.iter().flat_map(|(_, corners)| corners).flatten();
    assert!(found.count() > 100);
}

#[test]
fn moving_the_map_by_whole_millimetres_moves_every_wall_by_as_much() {
    let offset = p(-123_457, 98_761);
    let (here, there) = (corner_answers(p(0, 0)), corner_answers(offset));
    assert_eq!(here.len(), there.len());
    let moved = |q: Point| p(q.x + offset.x, q.y + offset.y);
    let mut seen = 0;
    for ((points, corners), (moved_points, moved_corners)) in here.iter().zip(&there) {
        assert_eq!(
            points.iter().map(|&q| moved(q)).collect::<Vec<_>>(),
            *moved_points
        );
        let expected: Vec<Option<WallCorner>> = corners
            .iter()
            .map(|end| {
                end.map(|end| WallCorner {
                    walls: end.walls.map(|(a, b)| (moved(a), moved(b))),
                    ..end
                })
            })
            .collect();
        seen += expected.iter().flatten().count();
        assert_eq!(expected, *moved_corners);
    }
    assert!(seen > 100, "{seen}");
}
