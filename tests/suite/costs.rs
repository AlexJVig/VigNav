//! Cost areas: ground that stays walkable but costs more to cross. They are
//! laid like obstacles, combined where they overlap, lifted again, and read
//! back with `cost_at`. Routes do not read the cost yet, so these tests look
//! at the ground the areas leave, and at routes only to see that the mesh the
//! areas cut is sound.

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
