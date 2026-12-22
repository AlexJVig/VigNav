//! Heights on a mesh: building one with a height for each vertex, reading the
//! height of its ground, and linking by height.

use super::support::*;

/// The id of every polygon of a mesh.
fn polys(mesh: &NavMesh) -> impl Iterator<Item = PolyId> {
    (0..mesh.polygon_count() as u32).map(PolyId)
}

/// A mesh of polygons that each have their own vertices, from corners given
/// in millimetres as `(x, y, height)`, counter-clockwise.
fn mesh_in_mm(polygons: &[&[(i32, i32, i32)]]) -> NavMesh {
    let mut vertices = Vec::new();
    let mut heights = Vec::new();
    let mut lists: Vec<Vec<u32>> = Vec::new();
    for corners in polygons {
        let first = vertices.len() as u32;
        for &(x, y, height) in *corners {
            vertices.push(p(x, y));
            heights.push(height);
        }
        lists.push((first..vertices.len() as u32).collect());
    }
    NavMesh::from_polygons_with_heights(&vertices, &heights, &lists).unwrap()
}

/// Five polygons that are not flat, with edges that slope:
///
/// - 0 and 1 share a slanted edge, from 2000 at (10000, 0) to 5000 at
///   (12000, 9000);
/// - 1 and 2 share an edge along x, from 5000 to 6000;
/// - 2 is a pentagon, and shares a slanted edge with 3;
/// - 3 starts with three corners in a line, so the first triangle of its fan
///   has no area, and shares both halves of that line with 4.
fn hand_made() -> NavMesh {
    mesh_in_mm(&[
        &[
            (0, 0, 0),
            (10000, 0, 2000),
            (12000, 9000, 5000),
            (0, 8000, 3000),
        ],
        &[
            (10000, 0, 2000),
            (20000, 0, 3500),
            (20000, 9000, 6000),
            (12000, 9000, 5000),
        ],
        &[
            (12000, 9000, 5000),
            (20000, 9000, 6000),
            (22000, 14000, 7500),
            (16000, 18000, 9000),
            (10000, 14000, 6500),
        ],
        &[
            (26000, 16000, 8000),
            (26000, 20000, 8500),
            (26000, 24000, 9000),
            (16000, 24000, 9500),
            (16000, 18000, 9000),
            (22000, 14000, 7500),
        ],
        &[
            (26000, 16000, 8000),
            (32000, 16000, 8200),
            (32000, 24000, 9800),
            (26000, 24000, 9000),
            (26000, 20000, 8500),
        ],
    ])
}

/// Every mesh with heights that the tests below share.
fn meshes() -> Vec<(String, NavMesh)> {
    let mut all = vec![
        ("flyover".to_string(), flyover()),
        ("platform".to_string(), platform()),
        ("hand made".to_string(), hand_made()),
    ];
    all.extend((1..=20).map(|seed| (format!("block map {seed}"), BlockMap::new(seed).mesh)));
    all
}

/// Every link of a mesh, once: the two polygons and the edge between them,
/// as the first polygon runs along it.
fn shared_edges(mesh: &NavMesh) -> Vec<(PolyId, PolyId, Point, Point)> {
    let mut edges = Vec::new();
    for poly in polys(mesh) {
        let corners: Vec<Point> = mesh.corners(poly).collect();
        for (i, other) in mesh.neighbors(poly).enumerate() {
            if let Some(other) = other
                && other > poly
            {
                edges.push((poly, other, corners[i], corners[(i + 1) % corners.len()]));
            }
        }
    }
    edges
}

fn gcd(a: i64, b: i64) -> i64 {
    if b == 0 { a } else { gcd(b, a % b) }
}

/// Every point with whole-millimetre coordinates on the segment `a`-`b`: `a`,
/// then steps of the reduced direction vector, up to `b`.
fn lattice(a: Point, b: Point) -> impl Iterator<Item = Point> {
    let (dx, dy) = (
        i64::from(b.x) - i64::from(a.x),
        i64::from(b.y) - i64::from(a.y),
    );
    let steps = gcd(dx.abs(), dy.abs());
    (0..=steps).map(move |k| {
        p(
            (i64::from(a.x) + dx / steps * k) as i32,
            (i64::from(a.y) + dy / steps * k) as i32,
        )
    })
}

fn height_at(mesh: &NavMesh, poly: PolyId, point: Point) -> Coord {
    mesh.height_at(Location { poly, point })
}

// Building

#[test]
fn a_mesh_with_no_heights_reads_zero_everywhere() {
    let mesh = l_shape();
    assert!(!mesh.has_heights());
    for poly in [A, B, C] {
        assert_eq!(mesh.corner_heights(poly).collect::<Vec<_>>(), [0; 4]);
        assert_eq!(mesh.corner_heights(poly).len(), 4);
        for point in mesh
            .corners(poly)
            .chain([p(1500, 1500), p(500, 500), p(M, 500)])
        {
            assert_eq!(height_at(&mesh, poly, point), 0);
        }
    }
    // A mesh built from links alone has none either.
    let given: Vec<Vec<Option<u32>>> = [A, B, C]
        .iter()
        .map(|&poly| mesh.neighbors(poly).map(|n| n.map(|id| id.0)).collect())
        .collect();
    let linked = NavMesh::from_linked_polygons(&L_VERTICES, &L_POLYGONS, &given).unwrap();
    assert!(!linked.has_heights());
    assert_eq!(height_at(&linked, B, p(1500, 500)), 0);
}

#[test]
fn a_mesh_with_heights_says_so() {
    for (name, mesh) in meshes() {
        assert!(mesh.has_heights(), "{name}");
    }
    // Heights that are all 0 are still heights, and link as no heights do.
    let flat = NavMesh::from_polygons_with_heights(&L_VERTICES, &[0; 8], &L_POLYGONS).unwrap();
    assert!(flat.has_heights());
    for poly in [A, B, C] {
        assert_eq!(links(&flat, poly), links(&l_shape(), poly));
    }
}

#[test]
fn a_wrong_number_of_heights_is_refused() {
    let build = |heights: &[Coord]| {
        NavMesh::from_polygons_with_heights(&L_VERTICES, heights, &L_POLYGONS).unwrap_err()
    };
    let wrong = |given| MeshError::HeightCount { expected: 8, given };
    assert_eq!(build(&[0; 7]), wrong(7));
    assert_eq!(build(&[0; 9]), wrong(9));
    assert_eq!(build(&[]), wrong(0));
    // The count is checked before the range.
    let mut too_many = vec![0; 9];
    too_many[2] = COORD_LIMIT + 1;
    assert_eq!(build(&too_many), wrong(9));
    // And for links given.
    let none = [[None; 4]; 3];
    assert_eq!(
        NavMesh::from_linked_polygons_with_heights(&L_VERTICES, &[0; 3], &L_POLYGONS, &none)
            .unwrap_err(),
        wrong(3)
    );
    assert_eq!(wrong(7).to_string(), "7 heights given for 8 vertices");
}

#[test]
fn a_height_beyond_the_limit_is_refused() {
    let build = |vertex: usize, height: Coord| {
        let mut heights = vec![0; 8];
        heights[vertex] = height;
        NavMesh::from_polygons_with_heights(&L_VERTICES, &heights, &L_POLYGONS)
    };
    for height in [COORD_LIMIT + 1, -COORD_LIMIT - 1, i32::MAX, i32::MIN] {
        assert_eq!(
            build(5, height).unwrap_err(),
            MeshError::HeightOutOfRange { vertex: 5 },
            "height {height}"
        );
    }
    // The limit itself is fine, in either direction.
    // Vertex 5 is the second corner of polygon C.
    for height in [COORD_LIMIT, -COORD_LIMIT] {
        let mesh = build(5, height).unwrap();
        assert_eq!(mesh.corner_heights(C).nth(1), Some(height));
        assert_eq!(height_at(&mesh, C, mesh.corners(C).nth(1).unwrap()), height);
    }
    // The first vertex that is out of range is the one named.
    let mut heights = vec![0; 8];
    heights[6] = i32::MIN;
    heights[3] = COORD_LIMIT + 1;
    assert_eq!(
        NavMesh::from_polygons_with_heights(&L_VERTICES, &heights, &L_POLYGONS).unwrap_err(),
        MeshError::HeightOutOfRange { vertex: 3 }
    );
    let none = [[None; 4]; 3];
    assert_eq!(
        NavMesh::from_linked_polygons_with_heights(&L_VERTICES, &heights, &L_POLYGONS, &none)
            .unwrap_err(),
        MeshError::HeightOutOfRange { vertex: 3 }
    );
    assert_eq!(
        MeshError::HeightOutOfRange { vertex: 3 }.to_string(),
        "the height of vertex 3 is beyond the limit"
    );
}

#[test]
fn a_bad_polygon_is_refused_as_before_with_heights() {
    // The checks of the polygons are as they were.
    let vertices = [p(0, 0), p(1 << 30, 0), p(0, M)];
    assert_eq!(
        NavMesh::from_polygons_with_heights(&vertices, &[0; 3], &[[0, 1, 2]]).unwrap_err(),
        MeshError::CoordinateOutOfRange { vertex: 1 }
    );
    let vertices = [p(0, 0), p(M, 0), p(0, M)];
    assert_eq!(
        NavMesh::from_polygons_with_heights(&vertices, &[0; 3], &[[0, 2, 1]]).unwrap_err(),
        MeshError::NotCounterClockwise { polygon: 0 }
    );
}

#[test]
fn links_given_with_heights_read_back_the_same() {
    let rebuilt = |mesh: &NavMesh| {
        let mut vertices = Vec::new();
        let mut heights = Vec::new();
        let mut polygons: Vec<Vec<u32>> = Vec::new();
        let mut neighbors: Vec<Vec<Option<u32>>> = Vec::new();
        for poly in polys(mesh) {
            let first = vertices.len() as u32;
            vertices.extend(mesh.corners(poly));
            heights.extend(mesh.corner_heights(poly));
            polygons.push((first..vertices.len() as u32).collect());
            neighbors.push(mesh.neighbors(poly).map(|n| n.map(|id| id.0)).collect());
        }
        NavMesh::from_linked_polygons_with_heights(&vertices, &heights, &polygons, &neighbors)
            .unwrap()
    };
    for (name, mesh) in meshes() {
        let again = rebuilt(&mesh);
        assert!(again.has_heights(), "{name}");
        assert_eq!(again.polygon_count(), mesh.polygon_count(), "{name}");
        for poly in polys(&mesh) {
            assert_eq!(links(&again, poly), links(&mesh, poly), "{name} {poly:?}");
            assert_eq!(
                again.corner_heights(poly).collect::<Vec<_>>(),
                mesh.corner_heights(poly).collect::<Vec<_>>(),
                "{name} {poly:?}"
            );
            assert_eq!(again.island(poly), mesh.island(poly), "{name} {poly:?}");
            let corners: Vec<Point> = mesh.corners(poly).collect();
            let middle = p(
                corners.iter().map(|c| c.x).sum::<i32>() / corners.len() as i32,
                corners.iter().map(|c| c.y).sum::<i32>() / corners.len() as i32,
            );
            for point in corners.into_iter().chain([middle]) {
                assert_eq!(
                    height_at(&again, poly, point),
                    height_at(&mesh, poly, point)
                );
            }
        }
    }
}

#[test]
fn given_links_are_kept_whatever_the_heights() {
    // Two squares side by side whose shared edge has different heights on the
    // two sides. `from_polygons_with_heights` would not link them. Given links
    // are kept as given.
    let (vertices, mut heights) = (two_squares(), vec![0; 8]);
    heights[4] = 700;
    let given = [[None, Some(1), None, None], [None, None, None, Some(0)]];
    let mesh = NavMesh::from_linked_polygons_with_heights(
        &vertices,
        &heights,
        &[[0, 1, 2, 3], [4, 5, 6, 7]],
        &given,
    )
    .unwrap();
    assert_eq!(links(&mesh, A), [None, Some(B), None, None]);
    assert_eq!(links(&mesh, B), [None, None, None, Some(A)]);
    // Each polygon still reads its own heights.
    assert_eq!(height_at(&mesh, A, p(M, 0)), 0);
    assert_eq!(height_at(&mesh, B, p(M, 0)), 700);
}

#[test]
#[should_panic]
fn height_at_panics_for_a_polygon_a_mesh_without_heights_does_not_have() {
    l_shape().height_at(Location {
        poly: PolyId(3),
        point: p(500, 500),
    });
}

#[test]
#[should_panic]
fn height_at_panics_for_a_polygon_a_mesh_with_heights_does_not_have() {
    flyover().height_at(Location {
        poly: PolyId(9),
        point: p(500, 500),
    });
}

#[test]
#[should_panic]
fn corner_heights_panics_for_a_polygon_the_mesh_does_not_have() {
    let _ = flyover().corner_heights(PolyId(9));
}

// Reading the height

#[test]
fn the_height_at_a_corner_is_the_corners_own() {
    for (name, mesh) in meshes() {
        for poly in polys(&mesh) {
            let (corners, heights) = (mesh.corners(poly), mesh.corner_heights(poly));
            assert_eq!(corners.len(), heights.len(), "{name} {poly:?}");
            for (point, corner_height) in corners.zip(heights) {
                assert_eq!(
                    height_at(&mesh, poly, point),
                    corner_height,
                    "{name} {poly:?} at {point:?}"
                );
            }
        }
    }
}

#[test]
fn two_polygons_give_the_same_height_along_a_shared_edge() {
    let (mut edges, mut points, mut slanted_and_sloped) = (0, 0, 0);
    for (name, mesh) in meshes() {
        for (one, other, a, b) in shared_edges(&mesh) {
            edges += 1;
            let sloped = height_at(&mesh, one, a) != height_at(&mesh, one, b);
            if a.x != b.x && a.y != b.y && sloped {
                slanted_and_sloped += 1;
            }
            for point in lattice(a, b) {
                points += 1;
                assert_eq!(
                    height_at(&mesh, one, point),
                    height_at(&mesh, other, point),
                    "{name}: {one:?} and {other:?} at {point:?} on {a:?}-{b:?}"
                );
            }
        }
    }
    // The hand-made mesh alone has two such edges.
    assert!(slanted_and_sloped >= 2, "{slanted_and_sloped}");
    assert!(
        edges > 100 && points > 100_000,
        "{edges} edges, {points} points"
    );
}

#[test]
fn the_height_along_an_edge_is_straight_between_its_ends() {
    // Between 2000 at (10000, 0) and 5000 at (12000, 9000) are 1000 steps of
    // (2, 9), and each rises exactly 3 mm.
    let mesh = hand_made();
    let (a, b) = (p(10000, 0), p(12000, 9000));
    for (k, point) in lattice(a, b).enumerate() {
        let (one, other) = (
            height_at(&mesh, PolyId(0), point),
            height_at(&mesh, PolyId(1), point),
        );
        assert_eq!(one, other);
        assert_eq!(one, 2000 + 3 * k as i32, "step {k}");
    }
}

#[test]
fn a_half_millimetre_rounds_up() {
    // The middle of an edge 2 mm long that rises 1 mm, or falls 1 mm.
    let tiny = |end: Coord| {
        let heights = [0, end, 0];
        NavMesh::from_polygons_with_heights(&[p(0, 0), p(2, 0), p(0, 2)], &heights, &[[0, 1, 2]])
            .unwrap()
    };
    assert_eq!(height_at(&tiny(1), PolyId(0), p(1, 0)), 1);
    assert_eq!(height_at(&tiny(-1), PolyId(0), p(1, 0)), 0);
    assert_eq!(height_at(&tiny(3), PolyId(0), p(1, 0)), 2);
    assert_eq!(height_at(&tiny(-3), PolyId(0), p(1, 0)), -1);
    // And inside a triangle, where the height is a quarter, a half or a
    // quarter and a half of the rise of its second corner.
    let big = |end: Coord| {
        let heights = [0, end, 0];
        NavMesh::from_polygons_with_heights(&[p(0, 0), p(4, 0), p(0, 4)], &heights, &[[0, 1, 2]])
            .unwrap()
    };
    let at = |end| height_at(&big(end), PolyId(0), p(1, 1));
    assert_eq!(
        (at(2), at(-2), at(6), at(-6), at(1), at(-1)),
        (1, 0, 2, -1, 0, 0)
    );
}

#[test]
fn a_polygon_that_is_not_flat_is_read_as_its_fan() {
    // A square whose fourth corner is 4 m up. Its fan from corner 0 is two
    // triangles with the diagonal from (0, 0) to (4 m, 4 m) between them.
    let mesh = mesh_in_mm(&[&[(0, 0, 0), (4000, 0, 0), (4000, 4000, 0), (0, 4000, 4000)]]);
    let at = |x, y| height_at(&mesh, PolyId(0), p(x, y));
    assert_eq!(at(1000, 3000), 2000);
    assert_eq!(at(3000, 1000), 0);
    // On the diagonal, the first triangle takes the point, and the second
    // would give the same.
    assert_eq!(at(2000, 2000), 0);
    assert_eq!(at(3000, 3000), 0);
    // Corners and edges.
    assert_eq!(at(0, 4000), 4000);
    assert_eq!(at(0, 2000), 2000);
    assert_eq!(at(2000, 4000), 2000);
}

#[test]
fn a_triangle_with_no_area_is_skipped() {
    // Corners 0, 1 and 2 are in a line, so the first triangle of the fan has
    // no area.
    let mesh = mesh_in_mm(&[&[
        (0, 0, 0),
        (2000, 0, 1000),
        (4000, 0, 2000),
        (4000, 4000, 2000),
        (0, 4000, 0),
    ]]);
    let at = |x, y| height_at(&mesh, PolyId(0), p(x, y));
    assert_eq!(at(3000, 500), 1500);
    assert_eq!(at(1000, 3000), 500);
    assert_eq!(at(1000, 0), 500);
    assert_eq!(at(3000, 0), 1500);
    assert_eq!(at(2000, 0), 1000);
}

#[test]
fn a_dented_corner_leaves_a_triangle_the_wrong_way_round() {
    // Corner 1 dents into the polygon by half a millimetre, within the slack,
    // so the first triangle of the fan runs clockwise and its area is
    // negative. The weights still sum to it, and the height is the same
    // whichever way round the triangle is.
    let mesh = mesh_in_mm(&[&[
        (0, 0, 0),
        (4000, 0, 1000),
        (8000, -1, 2000),
        (8000, 4000, 2000),
        (0, 4000, 0),
    ]]);
    let at = |x, y| height_at(&mesh, PolyId(0), p(x, y));
    // A millimetre below corner 1, in that triangle.
    assert_eq!(at(4000, -1), 1000);
    assert_eq!(at(4000, 0), 1000);
    assert_eq!(at(4000, 2000), 1000);
    assert_eq!(at(2000, 2000), 500);
}

#[test]
fn a_point_outside_is_read_by_extending_the_fan() {
    let mesh = mesh_in_mm(&[&[(0, 0, 0), (4000, 0, 0), (4000, 4000, 0), (0, 4000, 4000)]]);
    let at = |x, y| height_at(&mesh, PolyId(0), p(x, y));
    // Past the left edge, the second triangle goes on: it is y - x.
    assert_eq!(at(-1000, 2000), 3000);
    assert_eq!(at(-1, 2000), 2001);
    // Past the bottom edge, the first triangle goes on, and it is flat.
    assert_eq!(at(2000, -1000), 0);
}

#[test]
fn a_point_far_off_the_mesh_is_read_without_overflow() {
    let mesh = flyover();
    for point in [p(i32::MAX, i32::MIN), p(i32::MIN, i32::MAX), p(1 << 30, 0)] {
        for poly in polys(&mesh) {
            let h = height_at(&mesh, poly, point);
            assert!(
                h.unsigned_abs() <= COORD_LIMIT.unsigned_abs(),
                "{poly:?} {h}"
            );
        }
    }
}

#[test]
fn a_flat_polygon_has_the_height_of_its_plane() {
    // Corner heights come from the plane z = (3x + 2y) / 10, which is a whole
    // number at corners that are multiples of 10 mm. Inside, the height must be
    // within a millimetre of it, so 10 z is within 10 of 3x + 2y.
    let mut rng = Rng(0xF1A7);
    let (mut checked, mut with_a_line, mut worst) = ([0; 9], 0, 0);
    for n in 0..250 {
        let size = 3 + n % 6;
        // Every fifth polygon has one corner in a line with its neighbours.
        let in_a_line = n % 5 == 0 && size > 3;
        let hull_size = size - usize::from(in_a_line);
        let hull = (0..100_000)
            .find_map(|_| {
                let mut points = Vec::new();
                for _ in 0..hull_size {
                    points.push(p(20 * rng.below(1000) as i32, 20 * rng.below(1000) as i32));
                }
                let hull = convex_hull(&points);
                (hull.len() == hull_size).then_some(hull)
            })
            .expect("a convex polygon");
        let mut corners = hull;
        if in_a_line {
            let at = rng.below(corners.len());
            let (a, b) = (corners[at], corners[(at + 1) % corners.len()]);
            corners.insert(at + 1, p((a.x + b.x) / 2, (a.y + b.y) / 2));
            with_a_line += 1;
        }
        assert_eq!(corners.len(), size);
        let heights: Vec<Coord> = corners.iter().map(|c| (3 * c.x + 2 * c.y) / 10).collect();
        assert!(corners.iter().all(|c| (3 * c.x + 2 * c.y) % 10 == 0));
        let polygon: Vec<u32> = (0..size as u32).collect();
        let mesh = NavMesh::from_polygons_with_heights(&corners, &heights, &[polygon]).unwrap();

        let low = p(
            corners.iter().map(|c| c.x).min().unwrap(),
            corners.iter().map(|c| c.y).min().unwrap(),
        );
        let high = p(
            corners.iter().map(|c| c.x).max().unwrap(),
            corners.iter().map(|c| c.y).max().unwrap(),
        );
        for _ in 0..40 {
            let point = (0..10_000)
                .map(|_| {
                    p(
                        low.x + rng.below((high.x - low.x) as usize + 1) as i32,
                        low.y + rng.below((high.y - low.y) as usize + 1) as i32,
                    )
                })
                .find(|&point| mesh.contains(PolyId(0), point))
                .expect("a point inside");
            let off = (10 * i64::from(height_at(&mesh, PolyId(0), point))
                - (3 * i64::from(point.x) + 2 * i64::from(point.y)))
            .abs();
            assert!(
                off <= 10,
                "polygon {n} at {point:?}: {off} tenths of a millimetre"
            );
            worst = worst.max(off);
            checked[size] += 1;
        }
    }
    assert_eq!(checked.iter().sum::<usize>(), 10_000);
    assert!(checked[3..].iter().all(|&count| count > 0), "{checked:?}");
    assert!(
        with_a_line >= 30,
        "{with_a_line} polygons with a corner in a line"
    );
    // The rounding alone is at most half a millimetre, or 5 tenths.
    assert!(worst <= 5, "{worst}");
}

#[test]
fn laying_and_lifting_obstacles_changes_no_height() {
    let mut mesh = flyover();
    let mut rng = Rng(5);
    let mut places = Vec::new();
    for poly in polys(&mesh) {
        let corners: Vec<Point> = mesh.corners(poly).collect();
        let (low, high) = (corners[0], corners[2]);
        for _ in 0..40 {
            let point = p(
                low.x + rng.below((high.x - low.x) as usize + 1) as i32,
                low.y + rng.below((high.y - low.y) as usize + 1) as i32,
            );
            assert!(mesh.contains(poly, point));
            places.push((
                Location { poly, point },
                mesh.height_at(Location { poly, point }),
            ));
        }
    }
    assert_eq!(places.len(), 360);
    assert!(
        places
            .iter()
            .any(|&(at, h)| h != 0 && h != FLYOVER_DECK && at.poly == PolyId(4))
    );

    // Over the road and the deck above it, over the ramp, over the deck.
    let shapes = [
        (rect(28, 1, 32, 5), ObstacleKind::Blocked),
        (rect(55, 8, 59, 28), ObstacleKind::Avoid),
        (rect(28, 10, 32, 28), ObstacleKind::Costly(3000)),
        (rect(34, 31, 53, 35), ObstacleKind::Blocked),
    ];
    let under = |at: &Location| {
        let (x, y) = (at.point.x, at.point.y);
        shapes.iter().any(|(shape, _)| {
            (shape[0].x..=shape[2].x).contains(&x) && (shape[0].y..=shape[2].y).contains(&y)
        })
    };
    assert!(places.iter().filter(|(at, _)| under(at)).count() > 20);

    let same = |mesh: &NavMesh| places.iter().all(|&(at, h)| mesh.height_at(at) == h);
    assert_eq!(mesh.locate_all(p(30 * M, 3 * M)), [PolyId(1), PolyId(8)]);
    let ids: Vec<ObstacleId> = shapes
        .iter()
        .map(|(shape, kind)| mesh.add_obstacle(shape, *kind).unwrap())
        .collect();
    // The ground is cut, and every height is as it was.
    assert!(mesh.locate_all(p(30 * M, 3 * M)).is_empty());
    assert_eq!(mesh.locate(p(40 * M, 33 * M)), None);
    assert!(same(&mesh));
    // The same while they come off one at a time.
    for id in ids {
        assert!(mesh.remove_obstacle(id));
        assert!(same(&mesh));
    }
    assert_eq!(mesh.locate_all(p(30 * M, 3 * M)), [PolyId(1), PolyId(8)]);
}

// Linking by height

/// Two 1 m squares side by side, each with its own four vertices. The right
/// edge of the first is its vertices 1 and 2, and the left edge of the second
/// is its vertices 7 and 4.
fn two_squares() -> Vec<Point> {
    let square = |x: i32| [p(x, 0), p(x + M, 0), p(x + M, M), p(x, M)];
    [square(0), square(M)].concat()
}

#[test]
fn edges_at_the_same_place_and_different_heights_are_not_linked() {
    let vertices = two_squares();
    let polygons = [[0, 1, 2, 3], [4, 5, 6, 7]];
    // `first` and `second` are the heights of the second square's left edge,
    // at the bottom and at the top. The first square's right edge is at 0.
    let build = |first: Coord, second: Coord| {
        let mut heights = vec![0; 8];
        heights[4] = first;
        heights[7] = second;
        NavMesh::from_polygons_with_heights(&vertices, &heights, &polygons).unwrap()
    };
    for (first, second) in [(0, 500), (300, 0), (300, 500), (-4, 4)] {
        let mesh = build(first, second);
        assert_eq!(links(&mesh, A), [None; 4], "{first} {second}");
        assert_eq!(links(&mesh, B), [None; 4], "{first} {second}");
        assert_ne!(mesh.island(A), mesh.island(B));
    }
    // The same heights, and they link.
    let mesh = build(0, 0);
    assert_eq!(links(&mesh, A), [None, Some(B), None, None]);
    assert_eq!(links(&mesh, B), [None, None, None, Some(A)]);
    assert_eq!(mesh.island(A), mesh.island(B));

    // A slope that agrees from both sides links, and one that is turned over
    // does not.
    let slope = |bottom: Coord, top: Coord| {
        let mut heights = vec![0; 8];
        (heights[1], heights[2]) = (100, 400);
        (heights[4], heights[7]) = (bottom, top);
        NavMesh::from_polygons_with_heights(&vertices, &heights, &polygons).unwrap()
    };
    assert_eq!(links(&slope(100, 400), A), [None, Some(B), None, None]);
    assert_eq!(links(&slope(400, 100), A), [None; 4]);
}

#[test]
fn a_third_edge_on_the_same_place_and_height_is_a_conflict() {
    let mut vertices = two_squares();
    // A thin triangle on the east side of the shared edge, which runs down it
    // as the second square does.
    vertices.extend([p(M, M), p(M, 0), p(M + 500, M / 2)]);
    let polygons: [&[u32]; 3] = [&[0, 1, 2, 3], &[4, 5, 6, 7], &[8, 9, 10]];
    let build =
        |heights: &[Coord]| NavMesh::from_polygons_with_heights(&vertices, heights, &polygons);
    assert_eq!(
        build(&[0; 11]).unwrap_err(),
        MeshError::EdgeConflict {
            polygon: 0,
            edge: 1
        }
    );
    // With the triangle's edge at other heights, it is a separate edge.
    let mut heights = [0; 11];
    heights[8] = 1000;
    let mesh = build(&heights).unwrap();
    assert_eq!(links(&mesh, A), [None, Some(B), None, None]);
    assert_eq!(links(&mesh, PolyId(2)), [None; 3]);

    // Two edges that run the same way at the same heights are a conflict too,
    // as they are without heights. Their heights decide it as well.
    let vertices = [
        p(0, 0),
        p(M, 0),
        p(M, M),
        p(0, M),
        p(M, 0),
        p(M, M),
        p(500, 500),
    ];
    let polygons: [&[u32]; 2] = [&[0, 1, 2, 3], &[4, 5, 6]];
    let conflict = MeshError::EdgeConflict {
        polygon: 0,
        edge: 1,
    };
    assert_eq!(
        NavMesh::from_polygons_with_heights(&vertices, &[0; 7], &polygons).unwrap_err(),
        conflict
    );
    assert_eq!(
        NavMesh::from_polygons(&vertices, &polygons).unwrap_err(),
        conflict
    );
    let mut heights = [0; 7];
    heights[4] = 5000;
    let mesh = NavMesh::from_polygons_with_heights(&vertices, &heights, &polygons).unwrap();
    assert_eq!(links(&mesh, A), [None; 4]);
    assert_eq!(links(&mesh, B), [None; 3]);
}

#[test]
fn a_deck_over_the_ground_is_a_conflict_without_heights_and_not_with_them() {
    // A 1 m square of ground, and a deck 5 m over it that runs along the same
    // edge in the same direction and goes on to 2 m.
    let vertices = [
        p(0, 0),
        p(M, 0),
        p(M, M),
        p(0, M),
        p(0, 0),
        p(M, 0),
        p(M, 2 * M),
        p(0, 2 * M),
    ];
    let polygons = [[0, 1, 2, 3], [4, 5, 6, 7]];
    assert_eq!(
        NavMesh::from_polygons(&vertices, &polygons).unwrap_err(),
        MeshError::EdgeConflict {
            polygon: 0,
            edge: 0
        }
    );
    let heights = [0, 0, 0, 0, 5 * M, 5 * M, 5 * M, 5 * M];
    let mesh = NavMesh::from_polygons_with_heights(&vertices, &heights, &polygons).unwrap();
    assert_eq!(links(&mesh, A), [None; 4]);
    assert_eq!(links(&mesh, B), [None; 4]);
    // Both are there, on top of each other.
    let at = p(500, 500);
    assert_eq!(mesh.locate_all(at), [A, B]);
    assert_eq!(height_at(&mesh, A, at), 0);
    assert_eq!(height_at(&mesh, B, at), 5 * M);
    // A deck that comes down to the ground's own height along that edge is
    // two polygons over one surface, and that is a conflict.
    let heights = [0, 0, 0, 0, 0, 0, 5 * M, 5 * M];
    assert_eq!(
        NavMesh::from_polygons_with_heights(&vertices, &heights, &polygons).unwrap_err(),
        MeshError::EdgeConflict {
            polygon: 0,
            edge: 0
        }
    );
}

// The fixtures

#[test]
fn the_flyover_and_the_platform_are_built_as_described() {
    let (flyover, platform) = (flyover(), platform());
    assert_eq!(flyover.polygon_count(), 9);
    assert_eq!(platform.polygon_count(), 6);
    assert_eq!(flyover.locate_all(p(30 * M, 3 * M)), [PolyId(1), PolyId(8)]);
    assert_eq!(height_at(&flyover, PolyId(1), p(30 * M, 3 * M)), 0);
    assert_eq!(
        height_at(&flyover, PolyId(8), p(30 * M, 3 * M)),
        FLYOVER_DECK
    );
    // The ramp climbs from 0 at y = 6 m to the deck at y = 30 m.
    assert_eq!(height_at(&flyover, PolyId(4), p(57 * M, 6 * M)), 0);
    assert_eq!(
        height_at(&flyover, PolyId(4), p(57 * M, 18 * M)),
        FLYOVER_DECK / 2
    );
    assert_eq!(
        height_at(&flyover, PolyId(4), p(57 * M, 30 * M)),
        FLYOVER_DECK
    );
    // Every polygon of the road is at 0 and every one of the deck at the deck.
    for poly in 0..4 {
        assert!(flyover.corner_heights(PolyId(poly)).all(|h| h == 0));
    }
    for poly in 5..9 {
        assert!(
            flyover
                .corner_heights(PolyId(poly))
                .all(|h| h == FLYOVER_DECK)
        );
    }
    // The flyover is one piece: the ramp joins the road to the deck.
    assert!(polys(&flyover).all(|poly| flyover.island(poly) == 0));

    // The platform is over the plaza at (30 m, 10 m).
    let at = p(30 * M, 10 * M);
    assert_eq!(platform.locate_all(at), [PolyId(3), PolyId(5)]);
    assert_eq!(height_at(&platform, PolyId(3), at), 0);
    assert_eq!(height_at(&platform, PolyId(5), at), PLATFORM_TOP);
    assert_eq!(
        height_at(&platform, PolyId(4), p(15 * M, 10 * M)),
        PLATFORM_TOP / 2
    );
    for poly in 0..4 {
        assert!(platform.corner_heights(PolyId(poly)).all(|h| h == 0));
    }
    assert!(polys(&platform).all(|poly| platform.island(poly) == 0));
}

// Block maps

#[test]
fn block_maps_have_two_storeys_over_each_other() {
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let mesh = &map.mesh;
        assert!(mesh.has_heights());
        let both = map.both_storeys();
        assert!(!both.is_empty(), "seed {seed}");
        for &(col, row) in &both {
            let (ground, deck) = (map.ground(col, row).unwrap(), map.deck(col, row).unwrap());
            let centre = map.centre(col, row);
            assert_eq!(mesh.locate_all(centre), [ground, deck], "seed {seed}");
            assert_eq!(height_at(mesh, ground, centre), 0, "seed {seed}");
            assert_eq!(height_at(mesh, deck, centre), BlockMap::RISE, "seed {seed}");
        }
        // Two or three decks have two ramps each, and a ramp is half the rise
        // at its centre.
        assert!((4..=6).contains(&map.ramps().len()), "seed {seed}");
        let mut seen = Vec::new();
        for row in 0..BlockMap::ROWS {
            for col in 0..BlockMap::COLS {
                let Some(ramp) = map.ramp(col, row) else {
                    continue;
                };
                assert!(map.ground(col, row).is_none() && map.deck(col, row).is_none());
                assert_eq!(
                    height_at(mesh, ramp, map.centre(col, row)),
                    BlockMap::RISE / 2,
                    "seed {seed}"
                );
                let heights: Vec<Coord> = mesh.corner_heights(ramp).collect();
                assert_eq!(heights.iter().filter(|&&h| h == 0).count(), 2);
                assert_eq!(heights.iter().filter(|&&h| h == BlockMap::RISE).count(), 2);
                seen.push(ramp);
            }
        }
        assert_eq!(seen, map.ramps());
        assert_eq!(map.landings().len(), map.ramps().len());
    }
}

#[test]
fn block_maps_are_different_for_different_seeds_and_the_same_for_one() {
    let shape = |seed| {
        let map = BlockMap::new(seed);
        (
            map.mesh.polygon_count(),
            map.ramps().to_vec(),
            map.landings().to_vec(),
        )
    };
    assert_eq!(shape(7), shape(7));
    let shapes: Vec<_> = (1..=20).map(shape).collect();
    for i in 0..shapes.len() {
        assert!(
            shapes[i + 1..].iter().all(|other| *other != shapes[i]),
            "seed {}",
            i + 1
        );
    }
}

#[test]
fn a_route_climbs_a_ramp_from_the_ground_to_a_deck() {
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let mesh = &map.mesh;
        let mut routes = 0;
        for &(col, row) in &map.both_storeys() {
            let deck = map.deck(col, row).unwrap();
            // The ground at the foot of a ramp on the deck's island.
            let landing = map
                .landings()
                .iter()
                .find(|&&(c, r)| mesh.island(map.ground(c, r).unwrap()) == mesh.island(deck))
                .unwrap_or_else(|| panic!("seed {seed}: no way up to ({col}, {row})"));
            let start = Location {
                poly: map.ground(landing.0, landing.1).unwrap(),
                point: map.centre(landing.0, landing.1),
            };
            let goal = Location {
                poly: deck,
                point: map.centre(col, row),
            };
            let path = mesh
                .find_path_between(start, goal)
                .unwrap_or_else(|| panic!("seed {seed}: no route to ({col}, {row})"));
            assert!(path.corridor.iter().any(|poly| map.ramps().contains(poly)));
            assert_eq!(path.corridor.first(), Some(&start.poly));
            assert_eq!(path.corridor.last(), Some(&deck));
            routes += 1;
        }
        assert!(routes > 0, "seed {seed}");
    }
}

#[test]
fn the_storeys_of_a_block_map_meet_only_at_ramps() {
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let mesh = &map.mesh;
        // 'g' for ground, 'd' for a deck and 'r' for a ramp.
        let mut kind = vec![' '; mesh.polygon_count()];
        for row in 0..BlockMap::ROWS {
            for col in 0..BlockMap::COLS {
                for (poly, symbol) in [
                    (map.ground(col, row), 'g'),
                    (map.deck(col, row), 'd'),
                    (map.ramp(col, row), 'r'),
                ] {
                    if let Some(poly) = poly {
                        kind[poly.index()] = symbol;
                    }
                }
            }
        }
        assert!(kind.iter().all(|&symbol| symbol != ' '), "seed {seed}");
        let (mut ground_to_ramp, mut ramp_to_deck) = (0, 0);
        for (one, other, ..) in shared_edges(mesh) {
            let pair = (kind[one.index()], kind[other.index()]);
            assert!(
                pair != ('g', 'd') && pair != ('d', 'g'),
                "seed {seed}: {one:?} {other:?}"
            );
            ground_to_ramp += usize::from(matches!(pair, ('g', 'r') | ('r', 'g')));
            ramp_to_deck += usize::from(matches!(pair, ('d', 'r') | ('r', 'd')));
        }
        // One link at each end of each ramp, and none along its sides.
        assert!(ground_to_ramp >= map.ramps().len(), "seed {seed}");
        assert!(ramp_to_deck >= map.ramps().len(), "seed {seed}");
    }
}
