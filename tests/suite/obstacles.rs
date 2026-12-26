//! Obstacles: ground cut out of a mesh after it is built, and put back.

use super::support::*;

/// A 6 m square standing on one corner in the middle of the field.
const DIAMOND: [Point; 4] = [
    Point::new(13 * M, 10 * M),
    Point::new(10 * M, 13 * M),
    Point::new(7 * M, 10 * M),
    Point::new(10 * M, 7 * M),
];
const CENTRE: Point = Point::new(10 * M, 10 * M);

#[test]
fn a_route_bends_round_an_obstacle_and_straightens_when_it_goes() {
    let mut mesh = field();
    // Half a metre above the middle, so over the top is the shorter way.
    let (start, goal) = (p(2 * M, 10_500), p(18 * M, 10_500));
    assert_eq!(
        mesh.find_path(start, goal, 0).unwrap().points,
        [start, goal]
    );

    let id = mesh.add_obstacle(&DIAMOND, ObstacleKind::Blocked).unwrap();
    assert_eq!(mesh.obstacle_count(), 1);
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, p(10 * M, 13 * M), goal]);
    check_route(&mesh, &path, start, goal);

    assert!(mesh.remove_obstacle(id));
    assert!(!mesh.remove_obstacle(id));
    assert_eq!(mesh.obstacle_count(), 0);
    assert_eq!(
        mesh.find_path(start, goal, 0).unwrap().points,
        [start, goal]
    );
}

#[test]
fn ground_under_an_obstacle_is_off_the_mesh() {
    let mut mesh = field();
    mesh.add_obstacle(&DIAMOND, ObstacleKind::Blocked).unwrap();
    assert_eq!(mesh.locate(CENTRE), None);
    assert_eq!(mesh.locate_all(CENTRE), []);
    // Its boundary is still ground.
    assert_eq!(mesh.locate(p(10 * M, 13 * M)), Some(PolyId(0)));
    assert_eq!(mesh.locate(p(8500, 11_500)), Some(PolyId(0)));
    // The polygon itself is unchanged.
    assert!(mesh.contains(PolyId(0), CENTRE));
    assert_eq!(mesh.polygon_count(), 1);

    // The nearest ground is the middle of a side, 1.5 m off on each axis.
    let edge = mesh.nearest(CENTRE, 3 * M).unwrap();
    assert_eq!(dist_sq(CENTRE, edge.point), 2 * 1500 * 1500);
    assert_eq!(mesh.nearest(CENTRE, 2 * M), None);

    let start = p(2 * M, 10 * M);
    assert_eq!(
        mesh.find_path(start, CENTRE, 0),
        Err(PathError::GoalOffMesh)
    );
    assert_eq!(
        mesh.find_path(CENTRE, start, 0),
        Err(PathError::StartOffMesh)
    );
}

#[test]
fn a_wedge_too_thin_for_whole_millimetres_does_not_run_into_an_obstacle() {
    // Two walls with a wedge of ground between them, 2 mm wide at the west
    // edge of the field and closing to nothing at the east one, and then a
    // block across its thin end. Where the block's side crosses the wedge it
    // is less than half a millimetre wide, so the two crossings round to one
    // point, and nothing with an area is left of the part under the block.
    let north = [p(0, 5002), p(20 * M, 5000), p(20 * M, 9 * M), p(0, 9 * M)];
    let south = rect(0, 1, 20, 5);
    // The wedge ends inside the block, or passes through it.
    for east in [21, 18] {
        let block = rect(16, 3, east, 7);
        let mut mesh = field();
        for shape in [&north, &south, &block] {
            mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
        }
        // No point more than 2 mm inside an obstacle is ground.
        for x in 0..=20 * M {
            for y in 4999..=5003 {
                let inside = [&north, &south, &block]
                    .iter()
                    .any(|shape| deep_inside(*shape, p(x, y)));
                assert!(
                    !inside || mesh.locate(p(x, y)).is_none(),
                    "({x}, {y}), east {east}"
                );
            }
        }
        // The wide end is still ground, and a move along the south wall from
        // there stops at the block.
        assert_eq!(mesh.locate(p(M, 5001)), Some(PolyId(0)));
        let from = mesh.nearest(p(M, 5000), 0).unwrap();
        assert_eq!(
            mesh.move_along(from, p(19 * M, 5000)).point,
            p(16 * M, 5000)
        );
    }
}

#[test]
fn a_side_in_line_with_an_edge_of_the_mesh_puts_no_wall_along_it() {
    // Two squares side by side, and a block over the top of the eastern one.
    // Its west side leans 1 mm in 18 m, so its line runs along the edge the
    // squares share, a quarter of a millimetre off, and the eastern square is
    // cut along it all the way down.
    let corners = [
        p(0, 0),
        p(10 * M, 0),
        p(20 * M, 0),
        p(20 * M, 10 * M),
        p(10 * M, 10 * M),
        p(0, 10 * M),
    ];
    let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 4, 5], [1, 2, 3, 4]]).unwrap();
    let block = [
        p(9999, 24 * M),
        p(10 * M, 6 * M),
        p(12 * M, 6 * M),
        p(12 * M, 24 * M),
    ];
    mesh.add_obstacle(&block, ObstacleKind::Blocked).unwrap();
    // South of the block the two squares are still one stretch of ground.
    for y in (M..=5 * M).step_by(500) {
        for (from, to) in [(9500, 10_500), (10_500, 9500)] {
            let from = mesh.nearest(p(from, y), 0).unwrap();
            assert_eq!(mesh.move_along(from, p(to, y)).point, p(to, y));
        }
    }
}

#[test]
fn two_obstacles_with_sides_all_but_in_line_put_no_wall_between_them() {
    // The west sides of two blocks stand in one line to within a millimetre,
    // one in the north of the field and one in the south. The ground is cut
    // along the first side's line from end to end, and the second's runs
    // along it.
    // Each begins with its west side, which is the side it is cut along first.
    let north = [
        p(10 * M, 9 * M),
        p(10 * M, 8 * M),
        p(12 * M, 8 * M),
        p(12 * M, 9 * M),
    ];
    let south = [
        p(10 * M, M),
        p(9999, -20 * M),
        p(12 * M, -20 * M),
        p(12 * M, M),
    ];
    let corners = [p(0, 0), p(20 * M, 0), p(20 * M, 10 * M), p(0, 10 * M)];
    let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
    mesh.add_obstacle(&north, ObstacleKind::Blocked).unwrap();
    mesh.add_obstacle(&south, ObstacleKind::Blocked).unwrap();
    // Between the two blocks, nothing stands across that line.
    for y in (2 * M..=7 * M).step_by(500) {
        for (from, to) in [(9500, 10_500), (10_500, 9500)] {
            let from = mesh.nearest(p(from, y), 0).unwrap();
            assert_eq!(mesh.move_along(from, p(to, y)).point, p(to, y));
        }
    }
}

#[test]
fn two_blocks_with_sides_within_millimetres_take_no_ground_from_open_places() {
    // Two triangles, each corner of one a millimetre or two from a corner of
    // the other: cutting the second along the sides of the first rounds some
    // corners past their neighbours.
    let first = [p(14_999, 4999), p(10 * M, 15 * M), p(5 * M, 10 * M)];
    let second = [p(15_001, 4998), p(9998, 14_998), p(4998, 10 * M)];
    let mut mesh = field();
    for shape in [&first, &second] {
        mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
    }
    // Every place half a metre or more clear of both triangles.
    let clear = |q: Point| {
        [&first, &second].iter().all(|shape| {
            (0..3).any(|side| {
                let (a, b) = (shape[side], shape[(side + 1) % 3]);
                let length = f64::from(b.x - a.x).hypot(f64::from(b.y - a.y));
                (cross(a, b, q) as f64) / length < -500.0
            })
        })
    };
    let start = mesh.locate(p(M, M)).map(|_| p(M, M)).unwrap();
    for x in 1..20 {
        for y in 1..20 {
            let q = p(x * M - 130, y * M - 270);
            if clear(q) {
                assert!(mesh.locate(q).is_some(), "no ground at {q:?}");
                assert!(mesh.find_path(start, q, 0).is_ok(), "no route to {q:?}");
            }
        }
    }
}

#[test]
fn blocks_in_a_row_put_no_wall_along_the_line_of_their_sides() {
    // The lower sides of two blocks are all but in one line. Cut on past the
    // second block, the two lines come within a millimetre of each other, and
    // the corners rounded along them end up to two apart.
    let west = [
        p(4437, 16_356),
        p(9851, 16_357),
        p(9851, 20_439),
        p(4437, 20_439),
    ];
    let east = [
        p(11_604, 16_356),
        p(20_246, 16_358),
        p(20_246, 23_584),
        p(11_604, 23_585),
    ];
    let v = [p(0, 0), p(60 * M, 0), p(60 * M, 60 * M), p(0, 60 * M)];
    let mut mesh = NavMesh::from_polygons(&v, &[[0, 1, 2, 3]]).unwrap();
    for shape in [&west, &east] {
        mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
    }
    // Across that line in open ground, east of both blocks.
    for x in (21 * M..35 * M).step_by(500) {
        for (from, to) in [(16_100, 16_600), (16_600, 16_100)] {
            let at = mesh.nearest(p(x, from), 0).unwrap();
            assert!(mesh.cast(at, p(x, to)).is_ok(), "shut at x = {x}");
        }
    }
    let at = mesh.nearest(p(31_528, 19_337), 0).unwrap();
    assert!(mesh.cast(at, p(34_717, 14_401)).is_ok());
}

#[test]
fn a_dropped_corner_leaves_no_wall_where_two_cuts_run_together() {
    // Three blocks in a row. Cutting the third drops a folded corner from a
    // long thin piece, and with it the name of a short edge: the pieces on
    // its two sides are then joined only for running together.
    let row = [
        [
            p(3338, 20_176),
            p(9020, 20_173),
            p(9020, 26_683),
            p(3336, 26_684),
        ],
        [
            p(17_604, 20_173),
            p(21_488, 20_176),
            p(21_489, 26_470),
            p(17_602, 26_470),
        ],
        [
            p(26_722, 20_174),
            p(29_950, 20_175),
            p(29_950, 25_294),
            p(26_720, 25_294),
        ],
    ];
    let v = [p(0, 0), p(60 * M, 0), p(60 * M, 60 * M), p(0, 60 * M)];
    let mut mesh = NavMesh::from_polygons(&v, &[[0, 1, 2, 3]]).unwrap();
    for shape in &row {
        mesh.add_obstacle(shape, ObstacleKind::Blocked).unwrap();
    }
    let at = mesh.nearest(p(16_958, 16_564), 0).unwrap();
    assert!(mesh.cast(at, p(191, 38_847)).is_ok());
    for x in (14_120..14_310).step_by(10) {
        let at = mesh.nearest(p(x, 20_140), 0).unwrap();
        assert!(mesh.cast(at, p(x, 20_200)).is_ok(), "shut at x = {x}");
    }
}

#[test]
fn a_thin_block_puts_no_wall_past_its_point() {
    // A block 2 mm wide. The cuts along its two long sides run all but
    // together past its point, and part by more further back, inside it.
    let thin = [p(44_956, 35_820), p(50_199, 31_033), p(43_254, 37_378)];
    let v = [p(0, 0), p(60 * M, 0), p(60 * M, 60 * M), p(0, 60 * M)];
    let mut mesh = NavMesh::from_polygons(&v, &[[0, 1, 2, 3]]).unwrap();
    mesh.add_obstacle(&thin, ObstacleKind::Blocked).unwrap();
    let at = mesh.nearest(p(50_990, 51_482), 0).unwrap();
    assert!(mesh.cast(at, p(40_227, 31_947)).is_ok());
    // Across the line of its sides, from its point outwards.
    for out in (20..300).step_by(20) {
        let (x, y) = (43_254 - out * 738 / 1_000, 37_378 + out * 674 / 1_000);
        let at = mesh.nearest(p(x - 100, y - 110), 0).unwrap();
        assert!(
            mesh.cast(at, p(x + 100, y + 110)).is_ok(),
            "shut {out} mm out"
        );
    }
}

#[test]
fn a_bad_obstacle_is_refused_and_changes_nothing() {
    let mut mesh = field();
    let clockwise = [DIAMOND[3], DIAMOND[2], DIAMOND[1], DIAMOND[0]];
    assert_eq!(
        mesh.add_obstacle(&clockwise, ObstacleKind::Blocked),
        Err(MeshError::NotCounterClockwise { polygon: 0 })
    );
    assert_eq!(
        mesh.add_obstacle(&DIAMOND[..2], ObstacleKind::Blocked),
        Err(MeshError::TooFewCorners { polygon: 0 })
    );
    let far = [p(0, 0), p(i32::MAX, 0), p(0, M)];
    assert_eq!(
        mesh.add_obstacle(&far, ObstacleKind::Blocked),
        Err(MeshError::CoordinateOutOfRange { vertex: 1 })
    );
    assert_eq!(mesh.obstacle_count(), 0);
    assert_eq!(mesh.locate(CENTRE), Some(PolyId(0)));
}

#[test]
fn obstacles_route_as_blocked_cells_do() {
    let wall = ["S.#..", "..#..", "....G"];
    let either_way = [".......", "S..#..G", "...#...", "...#...", "......."];
    let winding = ["S....", "####.", ".....", ".####", "....G"];
    for rows in [&wall[..], &either_way[..], &winding[..]] {
        let map = Map::drawn(rows);
        let (drawn, laid) = (map.navmesh(), map.mesh_with_obstacles());
        let (start, goal) = (map.at('S'), map.at('G'));
        let path = laid.find_path(start, goal, 0).unwrap();
        assert_eq!(path.points, drawn.find_path(start, goal, 0).unwrap().points);
        check_route(&laid, &path, start, goal);
    }
    let sealed = Map::drawn(&["S.#G", "..##"]);
    let laid = sealed.mesh_with_obstacles();
    assert_eq!(
        laid.find_path(sealed.at('S'), sealed.at('G'), 0),
        Err(PathError::Unreachable)
    );
}

#[test]
fn random_maps_laid_as_obstacles_give_valid_paths() {
    let (mut reachable, mut unreachable) = (0, 0);
    for seed in 1..=8_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, 20 + 2 * seed as usize);
        let mesh = map.mesh_with_obstacles();
        let regions = map.regions();
        let free: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .collect();
        for _ in 0..60 {
            let (from, to) = (free[rng.below(free.len())], free[rng.below(free.len())]);
            let (start, goal) = (map.centre(from), map.centre(to));
            let found = mesh.find_path(start, goal, 0);
            if regions[from] != regions[to] {
                assert_eq!(found, Err(PathError::Unreachable));
                unreachable += 1;
                continue;
            }
            let path = found.unwrap();
            check_route(&mesh, &path, start, goal);
            let octile = map.octile(from, to);
            assert!(
                path.length() <= octile,
                "seed {seed}: {start:?} to {goal:?} is {} mm, the grid route {octile} mm",
                path.length()
            );
            reachable += 1;
        }
    }
    assert!(
        reachable > 150 && unreachable > 30,
        "{reachable} reachable, {unreachable} not"
    );
}

#[test]
fn removing_every_obstacle_restores_the_ground() {
    for seed in 1..=4_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, 30);
        let pristine = Map::open(20, 14).navmesh();
        let mut mesh = Map::open(20, 14).navmesh();
        let blocked: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| map.blocked[cell])
            .collect();

        // All at once, then one by one, must leave the same ground.
        let mut one_by_one = Map::open(20, 14).navmesh();
        let mut edit = mesh.edit_obstacles();
        let ids: Vec<ObstacleId> = blocked
            .iter()
            .map(|&cell| {
                edit.add(&map.cell_corners(cell), ObstacleKind::Blocked)
                    .unwrap()
            })
            .collect();
        drop(edit);
        for &cell in &blocked {
            one_by_one
                .add_obstacle(&map.cell_corners(cell), ObstacleKind::Blocked)
                .unwrap();
        }
        let ask = |rng: &mut Rng| {
            (
                map.centre(rng.below(20 * 14)),
                map.centre(rng.below(20 * 14)),
            )
        };
        for _ in 0..40 {
            let (start, goal) = ask(&mut rng);
            assert_eq!(
                mesh.find_path(start, goal, 1500),
                one_by_one.find_path(start, goal, 1500)
            );
        }

        // Lift half and the rest must match a mesh that only ever had the rest.
        let mut half = Map::open(20, 14).navmesh();
        for (k, (&cell, &id)) in blocked.iter().zip(&ids).enumerate() {
            if k % 2 == 0 {
                assert!(mesh.remove_obstacle(id));
            } else {
                half.add_obstacle(&map.cell_corners(cell), ObstacleKind::Blocked)
                    .unwrap();
            }
        }
        for _ in 0..40 {
            let (start, goal) = ask(&mut rng);
            assert_eq!(
                mesh.find_path(start, goal, 1500),
                half.find_path(start, goal, 1500)
            );
        }

        let mut edit = mesh.edit_obstacles();
        ids.iter()
            .skip(1)
            .step_by(2)
            .for_each(|&id| assert!(edit.remove(id)));
        drop(edit);
        assert_eq!(mesh.obstacle_count(), 0);
        for _ in 0..40 {
            let (start, goal) = ask(&mut rng);
            assert_eq!(
                mesh.find_path(start, goal, 0),
                pristine.find_path(start, goal, 0)
            );
        }
    }
}

#[test]
fn a_grown_obstacle_keeps_routes_at_arms_length() {
    let mut mesh = field();
    let building = rect(9, 9, 11, 11);
    mesh.add_obstacle(&grow_convex(&building, 1000), ObstacleKind::Blocked)
        .unwrap();
    let (start, goal) = (p(2 * M, 10 * M), p(18 * M, 10 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    assert!(path.points.len() >= 3);
    check_route(&mesh, &path, start, goal);
    // Distance from the building itself, which is a square.
    let off = |q: Point| {
        let away = |c: i32| f64::from((9 * M - c).max(c - 11 * M).max(0));
        away(q.x).hypot(away(q.y))
    };
    for q in samples(&path) {
        assert!(off(q) >= 999.0, "{q:?} is {} mm from the building", off(q));
    }
}

/// A 2 m square in the middle of a 10 m map, as a unit standing still.
fn standing(kind: ObstacleKind) -> NavMesh {
    let mut mesh = Map::open(10, 10).navmesh();
    mesh.add_obstacle(&rect(4, 4, 6, 6), kind).unwrap();
    mesh
}

#[test]
fn avoided_ground_turns_other_routes_away() {
    let (avoided, blocked) = (
        standing(ObstacleKind::Avoid),
        standing(ObstacleKind::Blocked),
    );
    let (start, goal) = (p(500, 5200), p(9500, 5200));
    let path = avoided.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, p(4 * M, 6 * M), p(6 * M, 6 * M), goal]);
    assert_eq!(
        path.points,
        blocked.find_path(start, goal, 0).unwrap().points
    );
    // It is still ground, unlike what a building stands on.
    let middle = p(5 * M, 5 * M);
    assert!(avoided.locate(middle).is_some());
    assert_eq!(blocked.locate(middle), None);
}

#[test]
fn a_route_may_leave_avoided_ground_but_not_end_on_it() {
    let mesh = standing(ObstacleKind::Avoid);
    let (middle, outside) = (p(5 * M, 5 * M), p(9500, 5 * M));
    // The unit standing there walks straight out, or about within it.
    assert_eq!(
        mesh.find_path(middle, outside, 0).unwrap().points,
        [middle, outside]
    );
    assert_eq!(
        mesh.find_path(middle, p(5500, 5200), 0).unwrap().points,
        [middle, p(5500, 5200)]
    );

    // Anyone else ordered onto it stops at its edge.
    let goal = p(5800, 5 * M);
    let path = mesh.find_path(outside, goal, 0).unwrap();
    assert_eq!(path.points, [outside, p(6 * M, 5 * M)]);
    // From the far side that means walking round to the same spot.
    let path = mesh.find_path(p(500, 5 * M), goal, 0).unwrap();
    assert_eq!(path.points.last(), Some(&p(6 * M, 5 * M)));
    assert_eq!(path.points.len(), 4);
    check_route(&mesh, &path, p(500, 5 * M), p(6 * M, 5 * M));

    // A straight line sees it the same way.
    let at = |point: Point| mesh.nearest(point, 0).unwrap();
    assert_eq!(mesh.line_of_sight(at(p(500, 5 * M)), outside), None);
    assert!(mesh.line_of_sight(at(middle), outside).is_some());
}

#[test]
fn a_goal_that_cannot_be_reached_is_approached() {
    let mut mesh = field();
    mesh.add_obstacle(&rect(9, 9, 11, 11), ObstacleKind::Blocked)
        .unwrap();
    // Half a metre north of the middle, so round the north side is shorter.
    let (start, inside) = (p(2 * M, 10_500), p(10_400, 10 * M));
    assert_eq!(
        mesh.find_path(start, inside, 0),
        Err(PathError::GoalOffMesh)
    );
    // The nearest ground is the east wall, 600 mm away and round the back.
    assert_eq!(
        mesh.find_path_toward(start, inside, 500),
        Err(PathError::GoalOffMesh)
    );
    let path = mesh.find_path_toward(start, inside, 600).unwrap();
    // Past two corners of the building to reach it.
    assert_eq!(
        path.points,
        [
            start,
            p(9 * M, 11 * M),
            p(11 * M, 11 * M),
            p(11 * M, 10 * M)
        ]
    );
    // A goal that can be reached is reached as usual.
    let open = p(18 * M, 3 * M);
    assert_eq!(
        mesh.find_path_toward(start, open, 600),
        mesh.find_path(start, open, 0)
    );

    // Across a gap, the nearest point on the start's own side.
    let map = Map::drawn(&["S.#G", "..##"]);
    let mesh = map.navmesh();
    let (start, goal) = (map.at('S'), map.at('G'));
    let nearest = map.corner(2, 1).x;
    let path = mesh.find_path_toward(start, goal, 2 * M).unwrap();
    assert_eq!(path.points, [start, p(nearest, 1500)]);
    assert_eq!(
        mesh.find_path_toward(start, goal, M),
        Err(PathError::GoalOffMesh)
    );
    let from = mesh.nearest(start, 0).unwrap();
    let reached = mesh.nearest_reachable(from, goal, 2 * M).unwrap();
    assert_eq!(reached.point, p(nearest, 1500));
    assert_eq!(mesh.nearest_reachable(from, goal, M), None);
}

/// Random convex shapes scattered over a 20 m by 14 m map.
fn scatter(rng: &mut Rng, count: usize) -> Vec<Vec<Point>> {
    let mut shapes = Vec::new();
    while shapes.len() < count {
        let middle = (rng.below(20_000) as i32, rng.below(14_000) as i32);
        let size = 300 + rng.below(2500);
        let spot = |rng: &mut Rng, c: i32| c - size as i32 + rng.below(2 * size) as i32;
        let spots: Vec<Point> = (0..3 + rng.below(4))
            .map(|_| p(spot(rng, middle.0), spot(rng, middle.1)))
            .collect();
        let hull = convex_hull(&spots);
        if hull.len() >= 3 {
            shapes.push(hull);
        }
    }
    shapes
}

#[test]
fn no_route_passes_through_a_scattered_obstacle() {
    let (mut found, mut refused) = (0, 0);
    for seed in 1..=10_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let pristine = Map::open(20, 14).navmesh();
        let mut mesh = Map::open(20, 14).navmesh();
        let shapes = scatter(&mut rng, 30);
        let mut edit = mesh.edit_obstacles();
        let ids: Vec<ObstacleId> = shapes
            .iter()
            .map(|shape| edit.add(shape, ObstacleKind::Blocked).unwrap())
            .collect();
        drop(edit);

        let anywhere = |rng: &mut Rng| p(rng.below(20_000) as i32, rng.below(14_000) as i32);
        for _ in 0..80 {
            let (start, goal) = (anywhere(&mut rng), anywhere(&mut rng));
            let there = mesh.find_path(start, goal, 3 * M);
            // With nothing one-way on the mesh, what can be walked can be walked back.
            let back = mesh.find_path(goal, start, 3 * M);
            assert_eq!(
                there.is_ok(),
                back.is_ok(),
                "seed {seed}: {start:?} and {goal:?}"
            );
            let Ok(path) = there else {
                refused += 1;
                continue;
            };
            found += 1;
            assert!(path.points.windows(2).all(|leg| leg[0] != leg[1]));
            for step in path.corridor.windows(2) {
                assert!(mesh.neighbors(step[0]).any(|n| n == Some(step[1])));
            }
            for q in samples(&path) {
                assert!(
                    mesh.nearest(q, 2).is_some(),
                    "seed {seed}: route leaves the ground at {q:?}"
                );
                let hit = shapes.iter().position(|shape| deep_inside(shape, q));
                assert_eq!(hit, None, "seed {seed}: route enters an obstacle at {q:?}");
            }
            // An obstacle can only make a route longer.
            let clear = pristine
                .find_path(path.points[0], *path.points.last().unwrap(), 0)
                .unwrap();
            assert!(path.length() + path.points.len() as i64 >= clear.length());
        }

        let mut edit = mesh.edit_obstacles();
        ids.iter().for_each(|&id| assert!(edit.remove(id)));
        drop(edit);
        for _ in 0..40 {
            let (start, goal) = (anywhere(&mut rng), anywhere(&mut rng));
            assert_eq!(
                mesh.find_path(start, goal, 0),
                pristine.find_path(start, goal, 0)
            );
        }
    }
    assert!(
        found > 400 && refused > 0,
        "{found} found, {refused} refused"
    );
}

#[test]
fn mixed_obstacles_keep_routes_out_of_the_blocking_ones() {
    for seed in 11..=16_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let mut mesh = Map::open(20, 14).navmesh();
        let shapes = scatter(&mut rng, 24);
        let kind = |k: usize| {
            if k.is_multiple_of(3) {
                ObstacleKind::Avoid
            } else {
                ObstacleKind::Blocked
            }
        };
        let mut edit = mesh.edit_obstacles();
        for (k, shape) in shapes.iter().enumerate() {
            edit.add(shape, kind(k)).unwrap();
        }
        drop(edit);
        let walls: Vec<&Vec<Point>> = shapes
            .iter()
            .enumerate()
            .filter(|&(k, _)| !k.is_multiple_of(3))
            .map(|(_, shape)| shape)
            .collect();
        for _ in 0..80 {
            let start = p(rng.below(20_000) as i32, rng.below(14_000) as i32);
            let goal = p(rng.below(20_000) as i32, rng.below(14_000) as i32);
            let Ok(path) = mesh.find_path_toward(start, goal, 4 * M) else {
                continue;
            };
            for q in samples(&path) {
                assert!(
                    mesh.nearest(q, 2).is_some(),
                    "seed {seed}: route leaves the ground at {q:?}"
                );
                assert!(
                    !walls.iter().any(|shape| deep_inside(shape, q)),
                    "seed {seed}: {q:?}"
                );
            }
            assert_eq!(mesh.find_path_toward(start, goal, 4 * M).unwrap(), path);
        }
    }
}
