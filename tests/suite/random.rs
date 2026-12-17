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
