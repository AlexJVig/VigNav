//! Cost areas: ground that stays walkable but costs more to cross. They are
//! laid like obstacles, combined where they overlap, lifted again, and read
//! back with `cost_at`. The first tests look at the ground the areas leave,
//! and at routes only to see that the mesh the areas cut is sound. The tests
//! from `a_route_goes_round_a_dear_area...` on look at routes, which pay the
//! cost: the way they go, the places they start and end on, and how dear they
//! are against the cheapest route over the cells of a grid.

use super::support::*;
use vignav::ORDINARY_COST;

/// Costs for random areas: a hair over ordinary, then dearer, then the top.
const COSTS: [u16; 6] = [1001, 1500, 2500, 4000, 8000, u16::MAX];

/// The cost of the ground at a point that is on the mesh.
fn cost(mesh: &NavMesh, at: Point) -> u16 {
    mesh.cost_at(standing(mesh, at)).unwrap()
}

/// Whether `q` is strictly inside a rectangle made by [`rect`].
fn within(shape: &[Point; 4], q: Point) -> bool {
    shape[0].x < q.x && q.x < shape[2].x && shape[0].y < q.y && q.y < shape[2].y
}

/// How far `q` is inside a convex shape, in millimetres: negative outside.
fn depth(shape: &[Point], q: Point) -> f64 {
    (0..shape.len())
        .map(|i| {
            let (a, b) = (shape[i], shape[(i + 1) % shape.len()]);
            cross(a, b, q) as f64 / (dist_sq(a, b) as f64).sqrt()
        })
        .fold(f64::MAX, f64::min)
}

/// The cost the ground at `q` should have where `areas` are laid: the
/// largest cost of the areas it is in. `None` if `q` is too near the edge of
/// an area to say which side it is on.
fn expected(areas: &[(Vec<Point>, u16)], q: Point) -> Option<u16> {
    let mut found = ORDINARY_COST;
    for (shape, cost) in areas {
        match depth(shape, q) {
            d if d > 3.0 => found = found.max(*cost),
            d if d < -3.0 => {}
            _ => return None,
        }
    }
    Some(found)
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
fn a_cost_area_reads_back_inside_it_and_ordinary_ground_beside_it() {
    let mut mesh = field();
    let middle = p(10 * M, 10 * M);
    assert_eq!(cost(&mesh, middle), ORDINARY_COST);

    let id = mesh
        .add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Costly(2500))
        .unwrap();
    assert_eq!(mesh.obstacle_count(), 1);
    assert_eq!(cost(&mesh, middle), 2500);
    assert_eq!(cost(&mesh, p(8500, 11_500)), 2500);
    assert_eq!(cost(&mesh, p(11_500, 8500)), 2500);
    // Beside it on every side, and far off, the ground is as it was.
    for beside in [
        p(7500, 10 * M),
        p(12_500, 10 * M),
        p(10 * M, 7500),
        p(10 * M, 12_500),
        p(M, M),
        p(19 * M, 19 * M),
    ] {
        assert_eq!(cost(&mesh, beside), ORDINARY_COST, "{beside:?}");
    }
    // It is still ground, and still the one polygon.
    assert_eq!(mesh.locate(middle), Some(PolyId(0)));
    assert_eq!(mesh.polygon_count(), 1);

    assert!(mesh.remove_obstacle(id));
    assert_eq!(cost(&mesh, middle), ORDINARY_COST);
    assert_eq!(cost(&mesh, p(8500, 11_500)), ORDINARY_COST);
}

#[test]
fn the_scale_runs_from_ordinary_to_the_top_of_a_u16() {
    assert_eq!(ORDINARY_COST, 1000);
    for cost_laid in [ORDINARY_COST, 1001, 2000, 65_534, u16::MAX] {
        let mut mesh = field();
        mesh.add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Costly(cost_laid))
            .unwrap();
        assert_eq!(cost(&mesh, p(10 * M, 10 * M)), cost_laid);
    }
}

#[test]
fn a_cost_area_reaches_across_the_polygons_it_lies_over_and_no_further() {
    // A diamond on the middle of B, reaching into A and C and out past the
    // foot and the right of the L.
    let diamond = [p(2200, 500), p(1500, 1200), p(800, 500), p(1500, -200)];
    let mut mesh = l_shape();
    mesh.add_obstacle(&diamond, ObstacleKind::Costly(4000))
        .unwrap();
    assert_eq!(cost(&mesh, p(1500, 500)), 4000);
    assert_eq!(cost(&mesh, p(1950, 500)), 4000);
    assert_eq!(cost(&mesh, p(900, 500)), 4000, "in A");
    assert_eq!(cost(&mesh, p(1500, 1100)), 4000, "in C");
    // Just outside it, in each polygon.
    assert_eq!(cost(&mesh, p(500, 500)), ORDINARY_COST);
    assert_eq!(cost(&mesh, p(1500, 1500)), ORDINARY_COST);
    assert_eq!(cost(&mesh, p(1990, 900)), ORDINARY_COST);

    // A cost area that is exactly one polygon leaves its neighbours alone.
    let mut mesh = l_shape();
    mesh.add_obstacle(&rect(1, 0, 2, 1), ObstacleKind::Costly(2500))
        .unwrap();
    assert_eq!(cost(&mesh, p(500, 500)), ORDINARY_COST);
    assert_eq!(cost(&mesh, p(1500, 500)), 2500);
    assert_eq!(cost(&mesh, p(1500, 1500)), ORDINARY_COST);
}

#[test]
fn where_cost_areas_overlap_the_largest_wins_in_either_order() {
    let areas = [
        (rect(2, 2, 10, 10), 3000),
        (rect(6, 6, 14, 14), 2000),
        (rect(8, 1, 18, 8), 5000),
    ];
    let largest = |q: Point| {
        let costs = areas
            .iter()
            .filter(|(shape, _)| within(shape, q))
            .map(|&(_, cost)| cost);
        costs.max().unwrap_or(ORDINARY_COST)
    };
    // The three overlap each other in every way: alone, in pairs, and all
    // together.
    assert_eq!(largest(p(3500, 3500)), 3000);
    assert_eq!(largest(p(12_500, 12_500)), 2000);
    assert_eq!(largest(p(6500, 6500)), 3000);
    assert_eq!(largest(p(9500, 7500)), 5000);
    assert_eq!(largest(p(16_500, 2500)), 5000);
    assert_eq!(largest(p(19_500, 19_500)), ORDINARY_COST);

    // The middle of every metre square.
    let probes: Vec<Point> = (0..20)
        .flat_map(|x| (0..20).map(move |y| p(x * M + 500, y * M + 500)))
        .collect();
    let orders = [
        [0, 1, 2],
        [0, 2, 1],
        [1, 0, 2],
        [1, 2, 0],
        [2, 0, 1],
        [2, 1, 0],
    ];
    for order in orders {
        // One polygon, the areas laid one at a time.
        let mut single = field();
        for k in order {
            let (shape, cost) = areas[k];
            single
                .add_obstacle(&shape, ObstacleKind::Costly(cost))
                .unwrap();
        }
        // Twenty polygons, the areas laid in one edit.
        let mut rows = Map::open(20, 20).navmesh();
        let mut edit = rows.edit_obstacles();
        for k in order {
            let (shape, cost) = areas[k];
            edit.add(&shape, ObstacleKind::Costly(cost)).unwrap();
        }
        drop(edit);
        for &q in &probes {
            assert_eq!(cost(&single, q), largest(q), "{order:?}: {q:?}");
            assert_eq!(cost(&rows, q), largest(q), "{order:?}: {q:?}");
        }
    }
}

/// A 10 m square of ground, a polygon to each metre of height, with a cost
/// area and an area to avoid laid over it, in the order asked. Returns the
/// mesh and the ids of the two areas.
fn costly_and_avoided(avoid_first: bool) -> (NavMesh, ObstacleId, ObstacleId) {
    let mut mesh = Map::open(10, 10).navmesh();
    let costly = (rect(1, 3, 7, 7), ObstacleKind::Costly(3000));
    let avoided = (rect(4, 1, 9, 9), ObstacleKind::Avoid);
    let order = if avoid_first {
        [avoided, costly]
    } else {
        [costly, avoided]
    };
    let ids: Vec<ObstacleId> = order
        .iter()
        .map(|(shape, kind)| mesh.add_obstacle(shape, *kind).unwrap())
        .collect();
    let (costly_id, avoided_id) = if avoid_first {
        (ids[1], ids[0])
    } else {
        (ids[0], ids[1])
    };
    (mesh, costly_id, avoided_id)
}

#[test]
fn avoided_ground_over_a_cost_area_stays_avoided_in_either_order() {
    let avoided = rect(4, 1, 9, 9);
    for avoid_first in [false, true] {
        let (mesh, ..) = costly_and_avoided(avoid_first);
        let name = if avoid_first {
            "avoid first"
        } else {
            "cost first"
        };

        // Each ground reads its own cost, and the overlap keeps both.
        assert_eq!(cost(&mesh, p(2500, 5500)), 3000, "{name}: only the cost");
        assert_eq!(cost(&mesh, p(5500, 5500)), 3000, "{name}: both");
        assert_eq!(
            cost(&mesh, p(8500, 2500)),
            ORDINARY_COST,
            "{name}: only avoided"
        );
        assert_eq!(cost(&mesh, p(500, 9500)), ORDINARY_COST, "{name}: neither");

        // A goal on the overlap is moved to the edge of the avoided ground,
        // onto the cost area's other ground.
        let (start, goal) = (p(500, 5500), p(5500, 5500));
        let path = mesh.find_path(start, goal, 0).unwrap();
        assert_eq!(path.points, [start, p(4 * M, 5500)], "{name}");
        // A goal on the cost area alone is reached.
        let goal = p(2500, 5500);
        let path = mesh.find_path(start, goal, 0).unwrap();
        assert_eq!(path.points, [start, goal], "{name}");

        // A route across does not enter the avoided ground.
        let far = p(9500, 5500);
        let path = mesh.find_path(start, far, 0).unwrap();
        assert!(path.points.len() >= 3, "{name}: {:?}", path.points);
        check_route(&mesh, &path, start, far);
        for q in samples(&path) {
            assert!(!deep_inside(&avoided, q), "{name}: route enters at {q:?}");
        }
    }
}

#[test]
fn lifting_one_of_a_cost_area_and_an_avoided_one_leaves_the_other() {
    let (start, goal) = (p(500, 5500), p(5500, 5500));
    for avoid_first in [false, true] {
        // Lift the avoided area: the overlap is cost ground and no more.
        let (mut mesh, costly, avoided) = costly_and_avoided(avoid_first);
        assert!(mesh.remove_obstacle(avoided));
        assert_eq!(cost(&mesh, p(5500, 5500)), 3000);
        assert_eq!(cost(&mesh, p(8500, 2500)), ORDINARY_COST);
        assert_eq!(
            mesh.find_path(start, goal, 0).unwrap().points,
            [start, goal]
        );
        assert!(mesh.remove_obstacle(costly));
        assert_eq!(cost(&mesh, p(5500, 5500)), ORDINARY_COST);

        // Lift the cost area: the overlap is avoided ground and no more.
        let (mut mesh, costly, avoided) = costly_and_avoided(avoid_first);
        assert!(mesh.remove_obstacle(costly));
        assert_eq!(cost(&mesh, p(5500, 5500)), ORDINARY_COST);
        let path = mesh.find_path(start, goal, 0).unwrap();
        assert_eq!(path.points.last(), Some(&p(4 * M, 5500)));
        assert!(mesh.remove_obstacle(avoided));
        assert_eq!(
            mesh.find_path(start, goal, 0).unwrap().points,
            [start, goal]
        );
    }
}

#[test]
fn blocked_ground_over_a_cost_area_is_off_the_mesh_in_either_order() {
    let costly = (rect(2, 2, 8, 8), ObstacleKind::Costly(3000));
    let blocked = (rect(4, 4, 6, 6), ObstacleKind::Blocked);
    let middle = p(5500, 5500);
    for order in [[costly, blocked], [blocked, costly]] {
        let mut mesh = Map::open(10, 10).navmesh();
        let ids: Vec<ObstacleId> = order
            .iter()
            .map(|(shape, kind)| mesh.add_obstacle(shape, *kind).unwrap())
            .collect();

        // The ground under the building is gone, as it is without a cost.
        assert_eq!(mesh.locate(middle), None, "{order:?}");
        assert_eq!(mesh.locate_all(middle), []);
        assert_eq!(
            mesh.find_path(p(500, 5500), middle, 0),
            Err(PathError::GoalOffMesh)
        );
        // The rest of the cost area is still cost ground, and the rest is not.
        assert_eq!(cost(&mesh, p(3500, 5500)), 3000, "{order:?}");
        assert_eq!(cost(&mesh, p(6500, 5500)), 3000);
        assert_eq!(cost(&mesh, p(5500, 3500)), 3000);
        assert_eq!(cost(&mesh, p(500, 500)), ORDINARY_COST);
        assert_eq!(cost(&mesh, p(8500, 5500)), ORDINARY_COST);

        // A location on the ground that went has no cost.
        let gone = Location {
            poly: mesh.locate(p(3500, 5500)).unwrap(),
            point: middle,
        };
        assert_eq!(mesh.cost_at(gone), None);

        // Lift the building: the cost area is whole again.
        let blocked_id = ids[order
            .iter()
            .position(|(_, kind)| *kind == blocked.1)
            .unwrap()];
        assert!(mesh.remove_obstacle(blocked_id));
        assert_eq!(cost(&mesh, middle), 3000, "{order:?}");
    }
}

#[test]
fn a_location_on_no_ground_has_no_cost() {
    let mut mesh = field();
    mesh.add_obstacle(&rect(8, 8, 12, 12), ObstacleKind::Costly(3000))
        .unwrap();
    mesh.add_obstacle(&rect(9, 9, 11, 11), ObstacleKind::Blocked)
        .unwrap();
    let middle = p(10 * M, 10 * M);
    assert_eq!(mesh.locate(middle), None);

    // Under a building, which no route starts from either.
    let gone = Location {
        poly: PolyId(0),
        point: middle,
    };
    assert_eq!(mesh.cost_at(gone), None);
    let there = standing(&mesh, p(2 * M, 2 * M));
    assert_eq!(mesh.find_path_between(gone, there), None);
    // On a polygon the mesh does not have, and off the mesh.
    let no_polygon = Location {
        poly: PolyId(9),
        point: p(8500, 10 * M),
    };
    assert_eq!(mesh.cost_at(no_polygon), None);
    let off = Location {
        poly: PolyId(0),
        point: p(30 * M, 30 * M),
    };
    assert_eq!(mesh.cost_at(off), None);
    // The ground round the building has its cost.
    assert_eq!(cost(&mesh, p(8500, 10 * M)), 3000);
}

#[test]
fn adding_then_removing_cost_areas_gives_back_the_mesh_as_it_was() {
    // Whether two meshes have the same ground, the same costs and the same
    // routes.
    let same_ground = |a: &NavMesh, b: &NavMesh, rng: &mut Rng| {
        assert_eq!(a.obstacle_count(), b.obstacle_count());
        for _ in 0..120 {
            let spot = |rng: &mut Rng| p(rng.below(20_000) as i32, rng.below(14_000) as i32);
            let (start, goal) = (spot(rng), spot(rng));
            assert_eq!(a.nearest(start, 0), b.nearest(start, 0));
            if let Some(at) = a.nearest(start, 0) {
                assert_eq!(a.cost_at(at), b.cost_at(at), "{start:?}");
            }
            assert_eq!(
                a.find_path(start, goal, 1500),
                b.find_path(start, goal, 1500)
            );
        }
    };
    let kind = |k: usize| {
        if k.is_multiple_of(3) {
            ObstacleKind::Avoid
        } else {
            ObstacleKind::Blocked
        }
    };
    for seed in 1..=6_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, 15);
        let walls = scatter(&mut rng, 12);
        let areas = scatter(&mut rng, 12);
        let dearer = |k: usize| ObstacleKind::Costly(1500 + 700 * k as u16);
        // Whether any ground of the mesh reads a cost.
        let any_cost = |mesh: &NavMesh, rng: &mut Rng| {
            (0..400).any(|_| {
                let q = p(rng.below(20_000) as i32, rng.below(14_000) as i32);
                mesh.nearest(q, 0)
                    .and_then(|at| mesh.cost_at(at))
                    .is_some_and(|cost| cost > ORDINARY_COST)
            })
        };

        // The ground as it should be: the walls alone.
        let mut plain = map.navmesh();
        for (k, shape) in walls.iter().enumerate() {
            plain.add_obstacle(shape, kind(k)).unwrap();
        }

        // Areas laid over the walls, one at a time, and lifted in reverse.
        let mut after = map.navmesh();
        for (k, shape) in walls.iter().enumerate() {
            after.add_obstacle(shape, kind(k)).unwrap();
        }
        let ids: Vec<ObstacleId> = areas
            .iter()
            .enumerate()
            .map(|(k, shape)| after.add_obstacle(shape, dearer(k)).unwrap())
            .collect();
        assert!(any_cost(&after, &mut rng), "seed {seed}");
        for &id in ids.iter().rev() {
            assert!(after.remove_obstacle(id));
        }
        same_ground(&plain, &after, &mut rng);

        // Areas laid between the walls, and lifted in one edit.
        let mut between = map.navmesh();
        let mut edit = between.edit_obstacles();
        let mut ids = Vec::new();
        for (k, (wall, area)) in walls.iter().zip(&areas).enumerate() {
            edit.add(wall, kind(k)).unwrap();
            ids.push(edit.add(area, dearer(k)).unwrap());
        }
        drop(edit);
        assert!(any_cost(&between, &mut rng), "seed {seed}");
        let mut edit = between.edit_obstacles();
        ids.iter().rev().for_each(|&id| assert!(edit.remove(id)));
        drop(edit);
        // With the walls' ids spaced out among the areas', the pieces are cut
        // in the same order, so the routes are the same too.
        same_ground(&plain, &between, &mut rng);
    }
}

#[test]
fn changing_a_cost_is_a_remove_and_an_add_in_one_edit() {
    let mut mesh = field();
    let (shape, middle) = (rect(8, 8, 12, 12), p(10 * M, 10 * M));
    let mut id = mesh
        .add_obstacle(&shape, ObstacleKind::Costly(2000))
        .unwrap();
    assert_eq!(cost(&mesh, middle), 2000);
    for now in [6000, ORDINARY_COST, u16::MAX, 1500] {
        let mut edit = mesh.edit_obstacles();
        assert!(edit.remove(id));
        id = edit.add(&shape, ObstacleKind::Costly(now)).unwrap();
        drop(edit);
        assert_eq!(mesh.obstacle_count(), 1);
        assert_eq!(cost(&mesh, middle), now);
    }
}

#[test]
fn a_cost_area_that_sticks_out_past_the_walls_is_laid() {
    let mut mesh = field();
    // Over the bottom left corner of the field, and out beyond it.
    let id = mesh
        .add_obstacle(&rect(-5, -5, 5, 5), ObstacleKind::Costly(2500))
        .unwrap();
    assert_eq!(mesh.obstacle_count(), 1);
    // Only the part on the mesh carries the cost.
    assert_eq!(cost(&mesh, p(0, 0)), 2500);
    assert_eq!(cost(&mesh, p(2 * M, 2 * M)), 2500);
    assert_eq!(cost(&mesh, p(4900, 100)), 2500);
    assert_eq!(cost(&mesh, p(6 * M, 6 * M)), ORDINARY_COST);
    // Nothing was added to the ground outside it.
    assert_eq!(mesh.locate(p(-2 * M, -2 * M)), None);
    assert_eq!(mesh.nearest(p(-2 * M, -2 * M), 0), None);
    assert_eq!(mesh.polygon_count(), 1);

    // An area wholly off the mesh is laid and changes nothing on it.
    mesh.add_obstacle(&rect(30, 30, 35, 35), ObstacleKind::Costly(9000))
        .unwrap();
    assert_eq!(mesh.obstacle_count(), 2);
    assert_eq!(cost(&mesh, p(19 * M, 19 * M)), ORDINARY_COST);
    assert_eq!(cost(&mesh, p(2 * M, 2 * M)), 2500);

    // An area wider than the whole mesh costs all of it.
    let mut flooded = field();
    flooded
        .add_obstacle(&rect(-1, -1, 21, 21), ObstacleKind::Costly(4000))
        .unwrap();
    for at in [p(0, 0), p(20 * M, 20 * M), p(10 * M, 10 * M), p(0, 20 * M)] {
        assert_eq!(cost(&flooded, at), 4000, "{at:?}");
    }

    assert!(mesh.remove_obstacle(id));
    assert_eq!(cost(&mesh, p(2 * M, 2 * M)), ORDINARY_COST);
}

#[test]
fn a_cost_below_ordinary_is_refused_and_lays_nothing() {
    let (shape, middle) = (rect(8, 8, 12, 12), p(10 * M, 10 * M));
    let mut mesh = field();
    for cost_laid in [0, 1, 500, ORDINARY_COST - 1] {
        assert_eq!(
            mesh.add_obstacle(&shape, ObstacleKind::Costly(cost_laid)),
            Err(MeshError::CostBelowOrdinary { cost: cost_laid })
        );
        assert_eq!(mesh.obstacle_count(), 0);
        assert_eq!(cost(&mesh, middle), ORDINARY_COST);
    }
    // In an edit too, where what else is in it is laid.
    let mut edit = mesh.edit_obstacles();
    assert_eq!(
        edit.add(&shape, ObstacleKind::Costly(999)),
        Err(MeshError::CostBelowOrdinary { cost: 999 })
    );
    let laid = edit
        .add(&rect(1, 1, 2, 2), ObstacleKind::Costly(2000))
        .unwrap();
    drop(edit);
    assert_eq!(mesh.obstacle_count(), 1);
    assert_eq!(cost(&mesh, p(1500, 1500)), 2000);
    assert_eq!(cost(&mesh, middle), ORDINARY_COST);
    // A refusal takes no id: the next obstacle gets the one it would have.
    let mut fresh = field();
    assert_eq!(
        fresh
            .add_obstacle(&rect(1, 1, 2, 2), ObstacleKind::Costly(2000))
            .unwrap(),
        laid
    );

    // Ordinary itself, and anything dearer, is laid.
    for cost_laid in [ORDINARY_COST, 1001, u16::MAX] {
        let mut mesh = field();
        mesh.add_obstacle(&shape, ObstacleKind::Costly(cost_laid))
            .unwrap();
        assert_eq!(mesh.obstacle_count(), 1);
        assert_eq!(cost(&mesh, middle), cost_laid);
    }

    // The error says what was wrong, and works where a boxed error is wanted.
    let error = MeshError::CostBelowOrdinary { cost: 999 };
    assert_eq!(
        error.to_string(),
        "cost 999 is below the ordinary cost 1000"
    );
    let boxed: Box<dyn std::error::Error> = Box::new(error);
    assert!(!boxed.to_string().is_empty());
}

#[test]
fn a_cost_area_across_a_corridor_does_not_cut_the_map_in_two() {
    // Three metres wide and ten long, a polygon to each metre of width.
    let map = Map::drawn(&["..........", "S........G", ".........."]);
    let (start, goal) = (map.at('S'), map.at('G'));
    // Across the whole width, and out beyond both walls.
    let across = rect(4, -1, 6, 4);

    // A wall there would cut the map in two.
    let mut sealed = map.navmesh();
    sealed.add_obstacle(&across, ObstacleKind::Blocked).unwrap();
    assert_eq!(
        sealed.find_path(start, goal, 0),
        Err(PathError::Unreachable)
    );

    let mut mesh = map.navmesh();
    mesh.add_obstacle(&across, ObstacleKind::Costly(9000))
        .unwrap();
    for (from, to) in [(start, goal), (goal, start)] {
        let path = mesh.find_path(from, to, 0).unwrap();
        check_route(&mesh, &path, from, to);
    }

    // A winding corridor, crossed at each of its three narrow places: both
    // connecting cells and a stretch of the middle row.
    let winding = Map::drawn(&["S....", "####.", ".....", ".####", "....G"]);
    let (start, goal) = (winding.at('S'), winding.at('G'));
    let across = [rect(3, 3, 6, 4), rect(-1, 1, 1, 2), rect(2, 2, 3, 3)];
    let mut sealed = winding.navmesh();
    let mut mesh = winding.navmesh();
    for shape in across {
        mesh.add_obstacle(&shape, ObstacleKind::Costly(6000))
            .unwrap();
    }
    // One wall across a connecting cell is enough to cut it.
    sealed
        .add_obstacle(&across[0], ObstacleKind::Blocked)
        .unwrap();
    assert_eq!(
        sealed.find_path(start, goal, 0),
        Err(PathError::Unreachable)
    );
    for (from, to) in [(start, goal), (goal, start)] {
        let path = mesh.find_path(from, to, 0).unwrap();
        check_route(&mesh, &path, from, to);
    }
}

#[test]
fn random_maps_with_cost_areas_still_give_valid_routes() {
    let (mut routes, mut checked) = (0, 0);
    for seed in 1..=8_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let map = Map::random(&mut rng, 20, 14, 20 + 2 * seed as usize);
        let free: Vec<usize> = (0..map.blocked.len())
            .filter(|&cell| !map.blocked[cell])
            .collect();

        // A quarter of the free cells, each its own area and so edge to edge
        // with the others, and some shapes at any angle across them.
        let mut areas: Vec<(Vec<Point>, u16)> = Vec::new();
        for &cell in &free {
            if rng.below(4) == 0 {
                let cost_laid = COSTS[rng.below(COSTS.len())];
                areas.push((map.cell_corners(cell).to_vec(), cost_laid));
            }
        }
        for shape in scatter(&mut rng, 8) {
            areas.push((shape, COSTS[rng.below(COSTS.len())]));
        }
        let mut mesh = map.navmesh();
        let mut edit = mesh.edit_obstacles();
        for (shape, cost_laid) in &areas {
            edit.add(shape, ObstacleKind::Costly(*cost_laid)).unwrap();
        }
        drop(edit);
        assert_eq!(mesh.obstacle_count(), areas.len());

        // The areas take nothing off the mesh and cut nothing in two: a route
        // is found exactly where there is a way, and is a sound one.
        let regions = map.regions();
        for _ in 0..60 {
            let (from, to) = (free[rng.below(free.len())], free[rng.below(free.len())]);
            let (start, goal) = (map.centre(from), map.centre(to));
            let found = mesh.find_path(start, goal, 0);
            if regions[from] != regions[to] {
                assert_eq!(found, Err(PathError::Unreachable), "seed {seed}");
                continue;
            }
            let path = found.unwrap_or_else(|error| {
                panic!("seed {seed}: {start:?} to {goal:?} gave {error:?}")
            });
            check_route(&mesh, &path, start, goal);
            routes += 1;
        }

        // And each cell reads the largest cost of the areas over it.
        for &cell in &free {
            let q = map.centre(cell);
            if let Some(want) = expected(&areas, q) {
                assert_eq!(cost(&mesh, q), want, "seed {seed}: {q:?}");
                checked += 1;
            }
        }
    }
    assert!(
        routes > 150 && checked > 600,
        "{routes} routes, {checked} cells"
    );
}

#[test]
fn cost_areas_neither_join_places_nor_cut_them_apart() {
    let mut reachable = 0;
    for seed in 1..=6_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        let mut mesh = Map::open(20, 14).navmesh();
        let shapes = scatter(&mut rng, 24);
        let mut edit = mesh.edit_obstacles();
        for (k, shape) in shapes.iter().enumerate() {
            let kind = if k.is_multiple_of(3) {
                ObstacleKind::Avoid
            } else {
                ObstacleKind::Blocked
            };
            edit.add(shape, kind).unwrap();
        }
        drop(edit);

        let anywhere = |rng: &mut Rng| p(rng.below(20_000) as i32, rng.below(14_000) as i32);
        let pairs: Vec<(Point, Point)> = (0..80)
            .map(|_| (anywhere(&mut rng), anywhere(&mut rng)))
            .collect();
        let ask = |mesh: &NavMesh| -> Vec<Result<(), PathError>> {
            let routed = |&(start, goal): &(Point, Point)| {
                (
                    mesh.find_path(start, goal, 3 * M).map(|_| ()),
                    mesh.find_path_toward(start, goal, 3 * M).map(|_| ()),
                )
            };
            pairs
                .iter()
                .flat_map(|pair| {
                    let (there, near) = routed(pair);
                    [there, near]
                })
                .collect()
        };
        let before = ask(&mesh);
        reachable += before.iter().filter(|answer| answer.is_ok()).count();

        // Cost areas, over the ground and the walls alike.
        let mut edit = mesh.edit_obstacles();
        for (k, shape) in scatter(&mut rng, 24).iter().enumerate() {
            edit.add(shape, ObstacleKind::Costly(COSTS[k % COSTS.len()]))
                .unwrap();
        }
        drop(edit);
        assert_eq!(ask(&mesh), before, "seed {seed}");
    }
    assert!(reachable > 300, "{reachable} routes found");
}

// ---------------------------------------------------------------------------
// Routes pay the cost of the ground.

/// A 100 m square of ground in one polygon, with its corner at `at`.
fn square(at: Point) -> NavMesh {
    let side = 100 * M;
    let corners = [
        p(at.x, at.y),
        p(at.x + side, at.y),
        p(at.x + side, at.y + side),
        p(at.x, at.y + side),
    ];
    NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap()
}

/// The points of a shape moved by `by`.
fn moved(shape: &[Point], by: Point) -> Vec<Point> {
    shape.iter().map(|q| p(q.x + by.x, q.y + by.y)).collect()
}

/// The square with a 10 m square cost area in the middle of it.
fn square_with_area(cost: u16) -> (NavMesh, ObstacleId) {
    let mut mesh = square(p(0, 0));
    let id = mesh
        .add_obstacle(&rect(45, 45, 55, 55), ObstacleKind::Costly(cost))
        .unwrap();
    (mesh, id)
}

/// What a route costs where `cost_at` says what the ground at each point
/// costs, in micrometres of ordinary ground times 1000. The route is walked in
/// steps of at most 10 mm, and each step adds its length in micrometres times
/// the cost of the ground at the middle of it. All in whole numbers, so that
/// the answer is the same on every machine.
fn price_of(points: &[Point], cost_at: impl Fn(Point) -> i64) -> i64 {
    let mut total = 0;
    for leg in points.windows(2) {
        let (a, b) = (leg[0], leg[1]);
        let micrometres = (i128::from(dist_sq(a, b)) * 1_000_000).isqrt() as i64;
        let steps = dist(a, b) / 10 + 1;
        for k in 0..steps {
            let along = |from: i32, to: i32| {
                from + (i64::from(to - from) * (2 * k + 1)).div_euclid(2 * steps) as i32
            };
            let middle = p(along(a.x, b.x), along(a.y, b.y));
            // The steps share the length of the leg out exactly.
            let length = micrometres * (k + 1) / steps - micrometres * k / steps;
            total += length * cost_at(middle);
        }
    }
    total
}

/// Thirty metres to each side of the area, on its middle line.
const START: Point = Point::new(20 * M, 50 * M);
const GOAL: Point = Point::new(80 * M, 50 * M);

#[test]
fn a_route_goes_round_a_dear_area_and_straight_over_a_cheap_one() {
    let area = rect(45, 45, 55, 55);

    // Dear: round it, by two corners of it on one side. Which side is a tie
    // that the piece ids break, so it is the same every time.
    let (mut mesh, id) = square_with_area(5000);
    let path = mesh.find_path(START, GOAL, 0).unwrap();
    check_route(&mesh, &path, START, GOAL);
    let (below, above) = (
        [START, p(45 * M, 45 * M), p(55 * M, 45 * M), GOAL],
        [START, p(45 * M, 55 * M), p(55 * M, 55 * M), GOAL],
    );
    assert!(
        path.points == below || path.points == above,
        "{:?}",
        path.points
    );
    assert!(samples(&path).iter().all(|&q| !deep_inside(&area, q)));
    // The same way round is found from the goal back to the start.
    let back = mesh.find_path(GOAL, START, 0).unwrap();
    let mut forth = back.points.clone();
    forth.reverse();
    assert!(forth == below || forth == above, "{forth:?}");

    // A hair dearer, or no dearer: the detour is about a metre, and not worth
    // it for ground that costs 5% more over 10 m.
    for cost in [1050, ORDINARY_COST] {
        let (mesh, _) = square_with_area(cost);
        let path = mesh.find_path(START, GOAL, 0).unwrap();
        assert_eq!(path.points, [START, GOAL], "cost {cost}");
        check_route(&mesh, &path, START, GOAL);
    }

    // Lifted, the ground is as it was.
    assert!(mesh.remove_obstacle(id));
    let path = mesh.find_path(START, GOAL, 0).unwrap();
    assert_eq!(path.points, [START, GOAL]);
    assert_eq!(path.corridor, [PolyId(0)]);
}

#[test]
fn a_route_goes_round_once_crossing_costs_more_than_the_way_round() {
    // A 20 m band, 80 m long, across the line between start and goal. Straight
    // over it is 60 m of ordinary ground and 20 m at the cost, and round by the
    // end of it is 120 m: they cost the same at three times the ordinary price.
    // Close to that the search may take either way, since it enters each piece
    // where the line to the goal crosses into it and does not weigh the rest of
    // the way, so costs well short of three times and well over it are tried.
    let (start, goal) = (p(10 * M, 50 * M), p(90 * M, 50 * M));
    let band = rect(40, 10, 60, 90);
    for cost in [1000, 1500, 2000, 4000, 5000, 20_000, u16::MAX] {
        let mut mesh = square(p(0, 0));
        mesh.add_obstacle(&band, ObstacleKind::Costly(cost))
            .unwrap();
        let path = mesh.find_path(start, goal, 0).unwrap();
        check_route(&mesh, &path, start, goal);
        if cost <= 2000 {
            assert_eq!(path.points, [start, goal], "cost {cost}");
        } else {
            // Round by the nearer end of it, on either side: two corners.
            let ends = [10 * M, 90 * M];
            assert_eq!(path.points.len(), 4, "cost {cost}: {:?}", path.points);
            assert!(ends.contains(&path.points[1].y), "cost {cost}");
            assert_eq!(path.points[2].y, path.points[1].y, "cost {cost}");
            assert_eq!((path.points[1].x, path.points[2].x), (40 * M, 60 * M));
            assert!(samples(&path).iter().all(|&q| !deep_inside(&band, q)));
        }
    }
    // Near three times: the route still crosses at 2600, and at 2800 it goes
    // round, where straight over would cost 116 m against 120. The test says
    // what is so, and a better search would have to change it.
    let near = |cost: u16| {
        let mut mesh = square(p(0, 0));
        mesh.add_obstacle(&band, ObstacleKind::Costly(cost))
            .unwrap();
        mesh.find_path(start, goal, 0).unwrap().points.len()
    };
    assert_eq!((near(2600), near(2800)), (2, 4));
}

#[test]
fn a_goal_or_a_start_inside_a_cost_area_is_reached_and_not_moved() {
    let (mesh, _) = square_with_area(5000);
    let inside = p(50 * M, 50 * M);

    // A goal inside, straight on from the start.
    let path = mesh.find_path(START, inside, 0).unwrap();
    assert_eq!(path.points, [START, inside]);
    check_route(&mesh, &path, START, inside);
    // And a start inside, straight out.
    let path = mesh.find_path(inside, GOAL, 0).unwrap();
    assert_eq!(path.points, [inside, GOAL]);
    check_route(&mesh, &path, inside, GOAL);

    // From every side, and into a corner of the area, the goal is where it
    // was asked for and the route is a sound one.
    for goal in [
        p(46 * M, 46 * M),
        p(54 * M, 46 * M),
        p(46 * M, 54 * M),
        p(54 * M, 54 * M),
        p(50 * M, 46 * M),
        p(50 * M, 54 * M),
    ] {
        for start in [
            p(10 * M, 10 * M),
            p(90 * M, 10 * M),
            p(10 * M, 90 * M),
            p(90 * M, 90 * M),
            START,
            GOAL,
        ] {
            let path = mesh.find_path(start, goal, 0).unwrap();
            assert_eq!(path.points.last(), Some(&goal), "{start:?} to {goal:?}");
            check_route(&mesh, &path, start, goal);
            // The same from the other end: out of the area.
            let path = mesh.find_path(goal, start, 0).unwrap();
            assert_eq!(path.points.first(), Some(&goal));
            check_route(&mesh, &path, goal, start);
        }
    }

    // Both ends in one area: one piece, and a straight route whatever it costs.
    let (from, to) = (p(46 * M, 47 * M), p(53 * M, 52 * M));
    let path = mesh.find_path(from, to, 0).unwrap();
    assert_eq!(path.points, [from, to]);
    assert_eq!(path.corridor.len(), 1);

    // Between places, as a game plans a unit's route.
    let (there, here) = (standing(&mesh, inside), standing(&mesh, START));
    assert_eq!(mesh.cost_at(there), Some(5000));
    let path = mesh.find_path_between(here, there).unwrap();
    assert_eq!(path.points, [START, inside]);
    let path = mesh.find_path_between(there, here).unwrap();
    assert_eq!(path.points, [inside, START]);
    // Or as near as can be got: the goal is ground, so this is the goal.
    let path = mesh.find_path_toward(START, inside, 1500).unwrap();
    assert_eq!(path.points, [START, inside]);
}

#[test]
fn a_start_inside_a_cost_area_leaves_by_a_corner_and_not_always_by_the_soonest_way() {
    // The limit that costs choose the way and do not bend a route: the search
    // enters, and so leaves, each piece at the point that aims at the goal, and
    // here that is a corner of the opening and not its middle. Half a metre in
    // from the right edge of the area, a unit whose goal is beyond the far side
    // could step out of it and go round, and its route crosses 5 m of the area
    // instead: about a third dearer. The test says what is so, and a better
    // search would have to change it.
    let (mesh, _) = square_with_area(5000);
    let area = rect(45, 45, 55, 55);
    let dear = |q: Point| if within(&area, q) { 5000 } else { 1000 };
    let (start, goal) = (p(54_500, 50 * M), p(10 * M, 50 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    check_route(&mesh, &path, start, goal);
    assert_eq!(path.points[1], p(55 * M, 45 * M), "{:?}", path.points);
    let by_the_edge = [
        start,
        p(55 * M, 50 * M),
        p(55 * M, 45 * M),
        p(45 * M, 45 * M),
        goal,
    ];
    let (found, best) = (price_of(&path.points, dear), price_of(&by_the_edge, dear));
    assert!(found * 100 > best * 125 && found * 100 < best * 140);
}

#[test]
fn a_strip_of_cost_right_across_a_corridor_is_crossed_straight() {
    // 100 m by 10 m, with a strip across it that sticks out past both walls
    // and that nothing goes round.
    let corners = [p(0, 0), p(100 * M, 0), p(100 * M, 10 * M), p(0, 10 * M)];
    let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
    mesh.add_obstacle(&rect(40, -5, 45, 15), ObstacleKind::Costly(5000))
        .unwrap();
    for (start, goal) in [
        (p(5 * M, 5 * M), p(95 * M, 5 * M)),
        // On a slant, up and down.
        (p(5 * M, M), p(95 * M, 9 * M)),
        (p(5 * M, 9 * M), p(95 * M, M)),
        (p(95 * M, 9 * M), p(5 * M, M)),
    ] {
        let path = mesh.find_path(start, goal, 0).unwrap();
        assert_eq!(path.points, [start, goal]);
        check_route(&mesh, &path, start, goal);
    }

    // The same across a wide corridor of many polygons, one to each metre of
    // width, so that the strip is one piece in each. A line along one polygon
    // is crossed straight. A line across several polygons may be bent by the
    // search, by what is only a hair in the price (the strip is about as dear
    // to cross at a slant as straight across), but is never dearer by 1%.
    let mut rows = Map::open(40, 8).navmesh();
    rows.add_obstacle(&rect(18, -1, 22, 9), ObstacleKind::Costly(8000))
        .unwrap();
    let (start, goal) = (p(M, 4500), p(39 * M, 4500));
    let path = rows.find_path(start, goal, 0).unwrap();
    assert_eq!(path.points, [start, goal]);
    check_route(&rows, &path, start, goal);
    let strip = |q: Point| {
        if 18 * M < q.x && q.x < 22 * M {
            8000
        } else {
            1000
        }
    };
    for (start, goal) in [
        (p(M, 1500), p(39 * M, 7500)),
        (p(39 * M, 7500), p(M, 1500)),
        (p(M, 7500), p(39 * M, 500)),
        (p(M, 500), p(39 * M, 7500)),
    ] {
        let path = rows.find_path(start, goal, 0).unwrap();
        check_route(&rows, &path, start, goal);
        let (found, straight) = (
            price_of(&path.points, strip),
            price_of(&[start, goal], strip),
        );
        assert!(
            found * 100 <= straight * 101,
            "{start:?} to {goal:?}: {found} against the straight line's {straight}"
        );
    }
}

#[test]
fn routes_see_the_largest_cost_where_areas_overlap() {
    // A strip 10 m wide and 60 m long across the way.
    let tall = rect(45, 20, 55, 80);
    let route = |mesh: &NavMesh| mesh.find_path(START, GOAL, 0).unwrap();
    let laid = |costs: &[u16]| {
        let mut mesh = square(p(0, 0));
        for &cost in costs {
            mesh.add_obstacle(&tall, ObstacleKind::Costly(cost))
                .unwrap();
        }
        mesh
    };

    // 2000 alone is crossed, 6000 alone is gone round.
    let mild = route(&laid(&[2000]));
    assert_eq!(mild.points, [START, GOAL]);
    let dear = route(&laid(&[6000]));
    assert!(dear.points.len() > 2, "{:?}", dear.points);
    // With the 6000 area laid over the 2000 one, or under it, the ground is
    // 6000: the route is the one the 6000 area gives alone.
    assert_eq!(route(&laid(&[2000, 6000])), dear);
    assert_eq!(route(&laid(&[6000, 2000])), dear);

    // The part of a strip that two areas share is the dear part, and the rest
    // of it is as cheap as its own area says. With a 2000 strip the whole way
    // across the field and a 6000 area over its upper half, a line across the
    // upper half is not crossed for 6000 but bent down to cross where the
    // strip is 2000, and a line across the lower half is simply crossed.
    let upper = rect(45, 50, 55, 100);
    let mut mesh = square(p(0, 0));
    mesh.add_obstacle(&rect(45, 0, 55, 100), ObstacleKind::Costly(2000))
        .unwrap();
    mesh.add_obstacle(&upper, ObstacleKind::Costly(6000))
        .unwrap();
    let (start, goal) = (p(20 * M, 75 * M), p(80 * M, 75 * M));
    let path = mesh.find_path(start, goal, 0).unwrap();
    check_route(&mesh, &path, start, goal);
    assert_eq!(
        path.points,
        [start, p(45 * M, 50 * M), p(55 * M, 50 * M), goal]
    );
    assert!(samples(&path).iter().all(|&q| !deep_inside(&upper, q)));
    let (start, goal) = (p(20 * M, 25 * M), p(80 * M, 25 * M));
    assert_eq!(
        mesh.find_path(start, goal, 0).unwrap().points,
        [start, goal]
    );
}

#[test]
fn avoided_ground_over_a_cost_area_routes_as_avoided_ground_alone() {
    // A cost area and avoided ground of one shape, laid in either order. No
    // route enters avoided ground, so the cost over it is never paid, and the
    // routes are the ones the avoided ground gives alone, exactly: the pieces
    // are the same, and so are the ties.
    let shape = rect(40, 30, 60, 70);
    let build = |layers: &[ObstacleKind]| {
        let mut mesh = square(p(0, 0));
        for &kind in layers {
            mesh.add_obstacle(&shape, kind).unwrap();
        }
        mesh
    };
    let alone = build(&[ObstacleKind::Avoid]);
    let cost_first = build(&[ObstacleKind::Costly(5000), ObstacleKind::Avoid]);
    let avoid_first = build(&[ObstacleKind::Avoid, ObstacleKind::Costly(5000)]);

    let mut rng = Rng(11);
    let (mut round, mut moved_goals) = (0, 0);
    for _ in 0..300 {
        let mut spot = || p(rng.below(100_000) as i32, rng.below(100_000) as i32);
        let (start, goal) = (spot(), spot());
        if deep_inside(&shape, start) {
            // A route that starts on the avoided ground leaves it, and its
            // first steps pay the cost of the ground it starts on, so it may
            // take another way out: it is sound, and no more is said.
            for mesh in [&cost_first, &avoid_first] {
                let path = mesh.find_path(start, goal, 0).unwrap();
                check_route(mesh, &path, start, goal);
            }
            continue;
        }
        let want = alone.find_path(start, goal, 0);
        for mesh in [&cost_first, &avoid_first] {
            assert_eq!(
                mesh.find_path(start, goal, 0),
                want,
                "{start:?} to {goal:?}"
            );
            assert_eq!(
                mesh.find_path_toward(start, goal, 3 * M),
                alone.find_path_toward(start, goal, 3 * M)
            );
        }
        round += usize::from(want.as_ref().is_ok_and(|path| path.points.len() > 2));
        moved_goals += usize::from(deep_inside(&shape, goal));
    }
    // Enough of the routes went round the avoided ground, and enough goals
    // were on it, to say something.
    assert!(
        round > 20 && moved_goals > 10,
        "{round} round, {moved_goals} moved"
    );

    // A goal on the avoided ground is moved to its edge, as without a cost.
    let goal = p(48 * M, 50 * M);
    let want = alone.find_path(START, goal, 0).unwrap();
    assert_eq!(want.points, [START, p(40 * M, 50 * M)]);
    for mesh in [&cost_first, &avoid_first] {
        assert_eq!(mesh.find_path(START, goal, 0).unwrap(), want);
    }
}

#[test]
fn a_cost_area_that_reaches_past_avoided_ground_is_dear_ground_beside_it() {
    // A ring of cost round the avoided ground: ordinary ground to a route, and
    // so a goal on the avoided ground is moved to the edge of it, in the ring.
    let (inner, outer) = (rect(45, 45, 55, 55), rect(40, 40, 60, 60));
    let goal = p(48 * M, 50 * M);
    let mut alone = square(p(0, 0));
    alone.add_obstacle(&inner, ObstacleKind::Avoid).unwrap();
    let want = alone.find_path(START, goal, 0).unwrap();
    assert_eq!(want.points, [START, p(45 * M, 50 * M)]);
    for avoid_first in [false, true] {
        let mut mesh = square(p(0, 0));
        let layers = [
            (&outer, ObstacleKind::Costly(5000)),
            (&inner, ObstacleKind::Avoid),
        ];
        for k in 0..2 {
            let (shape, kind) = layers[if avoid_first { 1 - k } else { k }];
            mesh.add_obstacle(shape, kind).unwrap();
        }
        let path = mesh.find_path(START, goal, 0).unwrap();
        assert_eq!(path.points, want.points, "avoid first: {avoid_first}");
        assert_eq!(mesh.cost_at(standing(&mesh, p(42 * M, 50 * M))), Some(5000));
        // Round it all the way: a route past the ring keeps out of the
        // avoided ground and out of the ring.
        let (start, goal) = (p(50 * M, 20 * M), p(50 * M, 80 * M));
        let path = mesh.find_path(start, goal, 0).unwrap();
        check_route(&mesh, &path, start, goal);
        assert!(samples(&path).iter().all(|&q| !deep_inside(&inner, q)));
        assert!(samples(&path).iter().all(|&q| !deep_inside(&outer, q)));
    }
}

// ---------------------------------------------------------------------------
// Routes on random maps.

/// The costs of the dear cells of the random maps below.
const CELL_COSTS: [u16; 4] = [1500, 2500, 4000, 8000];

/// A random map of 20 by 14 cells with `blocked` per cent of the cells
/// blocked, and a cost area laid over `dear` per cent of the free ones, each
/// over its own cell. Returns the map, its mesh with the areas laid, and what
/// each cell costs: ordinary for a cell with no area, and for a blocked one.
pub(super) fn dear_cells(rng: &mut Rng, blocked: usize, dear: usize) -> (Map, NavMesh, Vec<i64>) {
    let map = Map::random(rng, 20, 14, blocked);
    let mut mesh = map.navmesh();
    let mut cost = vec![i64::from(ORDINARY_COST); map.blocked.len()];
    let mut edit = mesh.edit_obstacles();
    for cell in (0..map.blocked.len()).filter(|&cell| !map.blocked[cell]) {
        if rng.below(100) < dear {
            let laid = CELL_COSTS[rng.below(CELL_COSTS.len())];
            cost[cell] = i64::from(laid);
            edit.add(&map.cell_corners(cell), ObstacleKind::Costly(laid))
                .unwrap();
        }
    }
    drop(edit);
    (map, mesh, cost)
}

/// What the ground at `q` costs on a map whose cells cost `cost`. A point on
/// the border of cells is in each of them that is free, and costs what the
/// cheapest of them does: a route along the edge of a dear cell pays for the
/// ordinary ground beside it. Ground that is in no free cell costs ordinary.
fn cell_cost_at(map: &Map, cost: &[i64], q: Point) -> i64 {
    let across = |v: i32| {
        let v = i64::from(v);
        if v.rem_euclid(1000) == 0 {
            (v.div_euclid(1000) - 1, v.div_euclid(1000))
        } else {
            (v.div_euclid(1000), v.div_euclid(1000))
        }
    };
    let (columns, rows) = (across(q.x - map.origin.x), across(q.y - map.origin.y));
    let mut cheapest = i64::from(ORDINARY_COST);
    let mut found = false;
    for x in columns.0..=columns.1 {
        for y in rows.0..=rows.1 {
            if (0..map.width as i64).contains(&x) && (0..map.height as i64).contains(&y) {
                let cell = (y * map.width as i64 + x) as usize;
                if !map.blocked[cell] && (!found || cost[cell] < cheapest) {
                    (cheapest, found) = (cost[cell], true);
                }
            }
        }
    }
    cheapest
}

/// The price of the cheapest route from one cell centre to another that goes
/// from centre to centre among the eight neighbours, and cuts a corner only
/// where both cells beside the diagonal are free, in the unit of
/// [`price_of`]: each step pays half its length in each cell it joins.
fn grid_price(map: &Map, cost: &[i64], from: usize, to: usize) -> i64 {
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;
    let (width, height) = (map.width as i64, map.height as i64);
    let free = |x: i64, y: i64| {
        (0..width).contains(&x)
            && (0..height).contains(&y)
            && !map.blocked[(y * width + x) as usize]
    };
    let mut best = vec![i64::MAX; map.blocked.len()];
    let mut open = BinaryHeap::from([Reverse((0_i64, from))]);
    best[from] = 0;
    while let Some(Reverse((price, cell))) = open.pop() {
        if cell == to {
            return price;
        }
        if price > best[cell] {
            continue;
        }
        let (x, y) = (cell as i64 % width, cell as i64 / width);
        for (dx, dy) in [
            (-1, -1),
            (0, -1),
            (1, -1),
            (-1, 0),
            (1, 0),
            (-1, 1),
            (0, 1),
            (1, 1),
        ] {
            if !(free(x + dx, y + dy) && free(x + dx, y) && free(x, y + dy)) {
                continue;
            }
            let next = ((y + dy) * width + x + dx) as usize;
            // In micrometres, a diagonal rounded to the nearest of them.
            let length: i64 = if dx != 0 && dy != 0 {
                1_414_214
            } else {
                1_000_000
            };
            let reached = price + length / 2 * (cost[cell] + cost[next]);
            if reached < best[next] {
                best[next] = reached;
                open.push(Reverse((reached, next)));
            }
        }
    }
    panic!("cell {to} cannot be reached from cell {from}");
}

/// `n` in thousandths, as a number of whole units and thousandths.
fn thousandths(n: i64) -> String {
    format!("{}.{:03}", n / 1000, n % 1000)
}

#[test]
fn routes_are_as_cheap_as_the_cheapest_route_over_the_cells_of_a_grid() {
    // Three sets of twelve maps. On each, 80 pairs of free cells in one region:
    // our route from the centre of one to the centre of the other, priced by
    // walking it, against the cheapest route over the centres of the cells.
    // The grid route may go in eight directions only, and from centre to
    // centre, which ours need not, and it is the cheapest of its kind, which
    // ours is not known to be. So it is a mark to compare with, not a bound.
    // The targets:
    //
    // * the routes cost no more in all than the grid routes;
    // * at most 5 in 100 routes cost more than 10% above the grid route;
    // * none costs more than twice the grid route.
    //
    // The first set is open country with a fifth of the free cells dear, the
    // second is mazes, and the third open country with two in five cells dear.
    // Each set: its name, the per cent of the cells blocked as a base and a
    // rise for each seed, and the per cent of the free cells made dear.
    let sets = [
        ("open", 4, 1, 20),
        ("mazes", 20, 2, 20),
        ("open, dense", 4, 1, 40),
    ];
    for (label, base, rise, dear) in sets {
        let (mut routes, mut ours_total, mut grid_total) = (0, 0_i128, 0_i128);
        let (mut over_tenth, mut over_twice, mut worst) = (0, 0, 0_i64);
        let (mut over_hundredth, mut ratio_sum) = (0, 0_i64);
        for seed in 1..=12_u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let (map, mesh, cost) = dear_cells(&mut rng, base + rise * seed as usize, dear);
            let regions = map.regions();
            let free: Vec<usize> = (0..map.blocked.len())
                .filter(|&cell| !map.blocked[cell])
                .collect();
            for _ in 0..80 {
                let (from, to) = (free[rng.below(free.len())], free[rng.below(free.len())]);
                if regions[from] != regions[to] || from == to {
                    continue;
                }
                let (start, goal) = (map.centre(from), map.centre(to));
                let path = mesh.find_path(start, goal, 0).unwrap();
                check_route(&mesh, &path, start, goal);
                let ours = price_of(&path.points, |q| cell_cost_at(&map, &cost, q));
                let grid = grid_price(&map, &cost, from, to);

                routes += 1;
                ours_total += i128::from(ours);
                grid_total += i128::from(grid);
                let ratio = ours * 1000 / grid;
                ratio_sum += ratio;
                worst = worst.max(ratio);
                over_hundredth += usize::from(ours * 100 > grid * 101);
                over_tenth += usize::from(ours * 10 > grid * 11);
                over_twice += usize::from(ours > 2 * grid);
            }
        }
        eprintln!(
            "{label}: {routes} routes; together they cost {} times the grid routes; \
             each costs {} times its grid route on average and {} at worst; \
             {over_hundredth} cost more than 1% over, {over_tenth} more than 10% over, \
             {over_twice} more than twice",
            thousandths((ours_total * 1000 / grid_total) as i64),
            thousandths(ratio_sum / routes as i64),
            thousandths(worst),
        );
        assert!(routes > 600, "{label}: only {routes} routes");
        assert!(
            ours_total <= grid_total,
            "{label}: the routes cost {ours_total} in all, the grid routes {grid_total}"
        );
        assert!(
            over_tenth * 20 <= routes,
            "{label}: {over_tenth} of {routes} routes cost more than 10% over the grid route"
        );
        assert_eq!(
            over_twice,
            0,
            "{label}: {over_twice} routes cost more than twice the grid route (worst {})",
            thousandths(worst)
        );
    }
}

/// A world of cells, with obstacles of all three kinds over it: walls and
/// ground to avoid in diamonds, and cost areas in diamonds and over cells,
/// laid in one edit. The same whatever `origin` is, but for being moved by it.
/// With `costly` false the cost areas are left out and the rest is the same.
fn cost_world(seed: u64, origin: Point, costly: bool) -> (Map, NavMesh) {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    let map = Map::random(&mut rng, 20, 14, 22).moved_to(origin);
    let mut mesh = map.navmesh();
    let mut edit = mesh.edit_obstacles();
    for (k, shape) in scatter(&mut rng, 14).iter().enumerate() {
        let kind = match k % 3 {
            0 => Some(ObstacleKind::Avoid),
            1 => Some(ObstacleKind::Blocked),
            _ => {
                let laid = COSTS[rng.below(COSTS.len())];
                costly.then_some(ObstacleKind::Costly(laid))
            }
        };
        if let Some(kind) = kind {
            edit.add(&moved(shape, origin), kind).unwrap();
        }
    }
    for cell in (0..map.blocked.len()).filter(|&cell| !map.blocked[cell]) {
        if rng.below(4) == 0 {
            let laid = COSTS[rng.below(COSTS.len())];
            if costly {
                let shape = map.cell_corners(cell);
                edit.add(&shape, ObstacleKind::Costly(laid)).unwrap();
            }
        }
    }
    drop(edit);
    (map, mesh)
}

#[test]
fn routes_are_the_same_from_a_mesh_built_twice_and_from_one_moved() {
    let offset = p(-123_457, 98_761);
    let shifted = |q: &Point| p(q.x + offset.x, q.y + offset.y);
    let relocate = |found: Result<Path, PathError>| {
        found.map(|path| Path {
            points: path.points.iter().map(shifted).collect(),
            corridor: path.corridor,
            heights: Vec::new(),
        })
    };

    // The square with the area in the middle, on the line between the two.
    let build = |at: Point| {
        let mut mesh = square(at);
        let area = moved(&rect(45, 45, 55, 55), at);
        mesh.add_obstacle(&area, ObstacleKind::Costly(5000))
            .unwrap();
        mesh
    };
    let (one, two, there) = (build(p(0, 0)), build(p(0, 0)), build(offset));
    let mut rng = Rng(77);
    let mut round = 0;
    for pair in 0..60 {
        let mut spot = || {
            p(
                10 * M + rng.below(80_000) as i32,
                30 * M + rng.below(40_000) as i32,
            )
        };
        let (start, goal) = (spot(), spot());
        let first = one.find_path(start, goal, 0);
        assert_eq!(two.find_path(start, goal, 0), first, "pair {pair}");
        let far = there.find_path(shifted(&start), shifted(&goal), 0);
        assert_eq!(far, relocate(first.clone()), "pair {pair}");
        round += usize::from(first.is_ok_and(|path| path.points.len() > 2));
    }
    assert!(round > 10, "{round} of 60 routes went round the area");

    // Random worlds with obstacles of all three kinds.
    let mut routes = 0;
    for seed in 1..=5_u64 {
        let ((map, mesh), (_, again), (far_map, far)) = (
            cost_world(seed, p(0, 0), true),
            cost_world(seed, p(0, 0), true),
            cost_world(seed, offset, true),
        );
        let mut rng = Rng(seed);
        for _ in 0..60 {
            let (from, to) = (rng.below(20 * 14), rng.below(20 * 14));
            let (start, goal) = (map.centre(from), map.centre(to));
            let (far_start, far_goal) = (far_map.centre(from), far_map.centre(to));
            let first = mesh.find_path(start, goal, 1500);
            assert_eq!(again.find_path(start, goal, 1500), first, "seed {seed}");
            assert_eq!(
                far.find_path(far_start, far_goal, 1500),
                relocate(first.clone()),
                "seed {seed}: cell {from} to cell {to}"
            );
            let near = mesh.find_path_toward(start, goal, 3000);
            assert_eq!(again.find_path_toward(start, goal, 3000), near);
            assert_eq!(
                far.find_path_toward(far_start, far_goal, 3000),
                relocate(near),
                "seed {seed}: cell {from} to cell {to}"
            );
            routes += usize::from(first.is_ok());
        }
    }
    assert!(routes > 150, "{routes} routes found");
}

#[test]
fn routes_on_random_maps_with_all_three_kinds_of_obstacle_are_sound() {
    let (mut routes, mut between, mut turned) = (0, 0, 0);
    for seed in 1..=8_u64 {
        let ((map, mesh), (_, level)) = (
            cost_world(seed, p(0, 0), true),
            cost_world(seed, p(0, 0), false),
        );
        let mut rng = Rng(seed ^ 0x55);
        for _ in 0..60 {
            let (start, goal) = (
                map.centre(rng.below(20 * 14)),
                map.centre(rng.below(20 * 14)),
            );
            let found = mesh.find_path(start, goal, 1500);
            if let Ok(path) = &found {
                let (first, last) = (path.points[0], *path.points.last().unwrap());
                check_route(&mesh, path, first, last);
                routes += 1;
            }
            // Whether the route is another than the one without the areas: the
            // areas are not laid for nothing.
            turned += usize::from(found != level.find_path(start, goal, 1500));
            if let Ok(path) = mesh.find_path_toward(start, goal, 3000) {
                let (first, last) = (path.points[0], *path.points.last().unwrap());
                check_route(&mesh, &path, first, last);
                routes += 1;
            }
            // Between places, from where a unit stands.
            if let (Some(from), Some(to)) = (mesh.nearest(start, 0), mesh.nearest(goal, 0))
                && let Some(path) = mesh.find_path_between(from, to)
            {
                // A goal on ground to avoid is moved to its edge.
                check_route(&mesh, &path, from.point, *path.points.last().unwrap());
                between += 1;
            }
        }
    }
    assert!(
        routes > 500 && between > 150 && turned > 100,
        "{routes} routes, {between} between places, {turned} turned by the areas"
    );
}
