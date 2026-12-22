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
pub(super) fn hand_made() -> NavMesh {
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
    let mut sides = 0;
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
        // The cells beside a ramp, to the left and to the right of the way it
        // climbs, hold nothing: a wall at the side of a ramp is a cell thick.
        // A ramp at the edge of the grid has no cell on that side.
        for &(col, row) in map.beside_ramps() {
            assert!(
                map.ground(col, row).is_none()
                    && map.deck(col, row).is_none()
                    && map.ramp(col, row).is_none(),
                "seed {seed}: ({col}, {row}) is beside a ramp"
            );
        }
        sides += map.beside_ramps().len();
    }
    // Most ramps have both of their sides on the grid.
    assert!(sides > 100, "{sides} cells beside ramps");
}

#[test]
fn block_maps_have_no_wall_without_thickness_between_surfaces_at_about_one_height() {
    // Two polygons on the two sides of an edge of a cell that do not join, and
    // are within 2 m of each other in height somewhere along it, make a wall
    // with no thickness that a route can turn round in one point.
    for seed in 1..=200 {
        let map = BlockMap::new(seed);
        assert_eq!(map.walls_without_thickness(2_000), [], "seed {seed}");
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

// Lookups by height

/// Where the deck of the flyover passes over its road: the road is polygon 1
/// there and the deck polygon 8.
fn over_the_road() -> Point {
    p(30 * M, 3 * M)
}

/// Any `i32`. (`Rng::below` gives 31 bits at most.)
fn any_i32(rng: &mut Rng) -> i32 {
    ((rng.below(1 << 16) << 16) | rng.below(1 << 16)) as u32 as i32
}

/// The costs of the cost areas of the random worlds.
const COSTS: [u16; 6] = [1001, 1500, 2500, 4000, 8000, u16::MAX];

/// A random map of 20 by 14 cells of 1 m with no heights, and over it, laid in
/// one edit, obstacles of all three kinds: convex shapes of 0.3 m to 5.6 m, one
/// in three of them ground to avoid, a wall and a cost area in turn, and a
/// cost area over a quarter of the free cells.
fn world_without_heights(seed: u64) -> (Map, NavMesh) {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    let map = Map::random(&mut rng, 20, 14, 22);
    let mut mesh = map.navmesh();
    let mut edit = mesh.edit_obstacles();
    for k in 0..18 {
        let middle = (rng.below(20_000) as i32, rng.below(14_000) as i32);
        let size = 300 + rng.below(2500);
        let hull = loop {
            let mut spots = Vec::new();
            for _ in 0..3 + rng.below(4) {
                let mut near = |c: i32| c - size as i32 + rng.below(2 * size) as i32;
                spots.push(p(near(middle.0), near(middle.1)));
            }
            let hull = convex_hull(&spots);
            if hull.len() >= 3 {
                break hull;
            }
        };
        let kind = match k % 3 {
            0 => ObstacleKind::Avoid,
            1 => ObstacleKind::Blocked,
            _ => ObstacleKind::Costly(COSTS[rng.below(COSTS.len())]),
        };
        edit.add(&hull, kind).unwrap();
    }
    for cell in (0..map.blocked.len()).filter(|&cell| !map.blocked[cell]) {
        if rng.below(4) == 0 {
            let cost = COSTS[rng.below(COSTS.len())];
            edit.add(&map.cell_corners(cell), ObstacleKind::Costly(cost))
                .unwrap();
        }
    }
    drop(edit);
    (map, mesh)
}

/// Lays `count` axis-aligned rectangles with whole-millimetre corners over a
/// block map, in one edit, in the three kinds in turn: a wall, ground to avoid
/// and a cost area. They lie over every storey under them. Returns the
/// rectangles.
fn lay_rectangles(mesh: &mut NavMesh, rng: &mut Rng, count: usize) -> Vec<[Point; 4]> {
    let mut rectangles = Vec::new();
    let mut edit = mesh.edit_obstacles();
    for k in 0..count {
        let (x, y) = (rng.below(48_000) as i32, rng.below(40_000) as i32);
        let (width, height) = (1 + rng.below(7_000) as i32, 1 + rng.below(7_000) as i32);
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
        edit.add(&shape, kind).unwrap();
        rectangles.push(shape);
    }
    drop(edit);
    rectangles
}

/// A point to look up on a block map: over the map, in a cell that has both
/// storeys, round the map, anywhere, or at a corner of a rectangle laid over it
/// or a millimetre from one. `middles` are the middles of the cells that have
/// both storeys.
fn block_map_point(rng: &mut Rng, rectangles: &[[Point; 4]], middles: &[Point]) -> Point {
    match rng.below(8) {
        0 | 1 => p(rng.below(48_000) as i32, rng.below(40_000) as i32),
        2 | 3 if !middles.is_empty() => {
            let middle = middles[rng.below(middles.len())];
            let near = |c: i32, rng: &mut Rng| c + rng.below(4_001) as i32 - 2_000;
            p(near(middle.x, rng), near(middle.y, rng))
        }
        4 => p(
            rng.below(60_000) as i32 - 6_000,
            rng.below(52_000) as i32 - 6_000,
        ),
        5 => p(any_i32(rng), any_i32(rng)),
        _ if rectangles.is_empty() => p(0, 0),
        _ => {
            let corner = rectangles[rng.below(rectangles.len())][rng.below(4)];
            let (dx, dy) = (rng.below(3) as i32 - 1, rng.below(3) as i32 - 1);
            p(corner.x + dx, corner.y + dy)
        }
    }
}

/// The middles of the cells of a block map that have both storeys.
fn middles_of_both_storeys(map: &BlockMap) -> Vec<Point> {
    map.both_storeys()
        .iter()
        .map(|&(col, row)| map.centre(col, row))
        .collect()
}

/// A height to ask for on a block map, whose storeys are 0 and `BlockMap::RISE`:
/// either of them, the middle, near them, far off, or anything.
fn block_map_height(rng: &mut Rng) -> Coord {
    match rng.below(10) {
        0 => 0,
        1 => BlockMap::RISE,
        2 => BlockMap::RISE / 2,
        3 => BlockMap::RISE / 2 + rng.below(3) as i32 - 1,
        4 => rng.below(14_001) as i32 - 4_000,
        5 => -COORD_LIMIT,
        6 => i32::MIN,
        7 => i32::MAX,
        8 => COORD_LIMIT,
        _ => any_i32(rng),
    }
}

/// The polygon `locate_at` should give, worked out from `locate_all` and
/// `height_at`: the one of those that `p` is on whose ground is nearest in
/// height to `height`, the lowest id on a tie. The heights are compared as
/// they are: a height beyond the limit is further from every ground than the
/// limit is, in the same order.
fn locate_by_height(mesh: &NavMesh, p: Point, height: Coord) -> Option<PolyId> {
    mesh.locate_all(p).into_iter().min_by_key(|&poly| {
        let ground = i64::from(mesh.height_at(Location { poly, point: p }));
        ((ground - i64::from(height)).abs(), poly)
    })
}

/// What `nearest_at` should give on a mesh with no obstacles whose polygons are
/// all axis-aligned rectangles, worked out by looking at every polygon that
/// `allow` lets through: its point nearest to `at` is `at` moved into its box,
/// and it is judged by the squared distance to that point plus the square of
/// the difference between its ground there and the height asked. The least
/// wins, the lowest id on a tie.
fn nearest_by_looking_at_every_polygon(
    mesh: &NavMesh,
    at: Point,
    height: Coord,
    max_dist: Coord,
    allow: impl Fn(PolyId) -> bool,
) -> Option<Location> {
    if !at.in_range() || max_dist < 0 {
        return None;
    }
    let asked = i64::from(height.clamp(-COORD_LIMIT, COORD_LIMIT));
    let mut best: Option<(i64, PolyId, Point)> = None;
    for poly in polys(mesh).filter(|&poly| allow(poly)) {
        let corners: Vec<Point> = mesh.corners(poly).collect();
        let (lo_x, hi_x) = (
            corners.iter().map(|c| c.x).min().unwrap(),
            corners.iter().map(|c| c.x).max().unwrap(),
        );
        let (lo_y, hi_y) = (
            corners.iter().map(|c| c.y).min().unwrap(),
            corners.iter().map(|c| c.y).max().unwrap(),
        );
        let q = p(at.x.clamp(lo_x, hi_x), at.y.clamp(lo_y, hi_y));
        let off = dist_sq(at, q);
        if off > i64::from(max_dist) * i64::from(max_dist) {
            continue;
        }
        let gap = i64::from(mesh.height_at(Location { poly, point: q })) - asked;
        let judged = off + gap * gap;
        if best.is_none_or(|(least, ..)| judged < least) {
            best = Some((judged, poly, q));
        }
    }
    best.map(|(_, poly, point)| Location { poly, point })
}

#[test]
fn the_flyover_gives_each_height_its_own_surface() {
    let mesh = flyover();
    let at = over_the_road();
    let (road, deck) = (PolyId(1), PolyId(8));
    assert_eq!(mesh.locate_all(at), [road, deck]);
    // The plain lookups take the lowest id, whatever the caller means.
    assert_eq!(mesh.locate(at), Some(road));
    assert_eq!(
        mesh.nearest(at, 0),
        Some(Location {
            poly: road,
            point: at
        })
    );

    // Half way up is a tie, and it goes to the lowest id. Heights that are
    // beyond the limit are read as the limit.
    let half = FLYOVER_DECK / 2;
    for (height, surface) in [
        (0, road),
        (FLYOVER_DECK, deck),
        (half - 1, road),
        (half, road),
        (half + 1, deck),
        (-5_000, road),
        (30_000, deck),
        (i32::MIN, road),
        (i32::MAX, deck),
    ] {
        assert_eq!(mesh.locate_at(at, height), Some(surface), "height {height}");
        assert_eq!(
            mesh.nearest_at(at, height, 0),
            Some(Location {
                poly: surface,
                point: at
            }),
            "height {height}"
        );
    }

    // Where only one surface is, it is the answer at every height.
    let only_deck = p(30 * M, -10 * M);
    assert_eq!(mesh.locate_all(only_deck), [deck]);
    for height in [0, FLYOVER_DECK, i32::MIN] {
        assert_eq!(mesh.locate_at(only_deck, height), Some(deck));
    }
    // Off the mesh there is nothing, and so no answer.
    for off in [p(100 * M, 100 * M), p(i32::MAX, i32::MIN), p(-1, -1)] {
        assert_eq!(mesh.locate_at(off, 0), None);
        assert_eq!(mesh.nearest_at(off, 0, 0), None);
    }
    assert_eq!(mesh.nearest_at(at, 0, -1), None);
}

#[test]
fn the_height_chooses_among_what_is_in_reach_on_the_plan() {
    let mesh = flyover();
    let only_deck = p(30 * M, -10 * M);
    // At the height of the road, the road is 10 m away on the plan and the
    // deck is under the point: the road is judged 10 m, the deck 20 m.
    let nearest = |height, reach| mesh.nearest_at(only_deck, height, reach);
    let deck = Location {
        poly: PolyId(8),
        point: only_deck,
    };
    let road = Location {
        poly: PolyId(1),
        point: p(30 * M, 0),
    };
    assert_eq!(nearest(0, 0), Some(deck));
    assert_eq!(nearest(0, 9_999), Some(deck));
    assert_eq!(nearest(0, 10_000), Some(road));
    assert_eq!(nearest(0, 1 << 30), Some(road));
    // At the height of the deck the deck wins however far the road is in reach.
    assert_eq!(nearest(FLYOVER_DECK, 1 << 30), Some(deck));
    // Half way, the deck is judged 10 m of height, and the road 10 m of plan and
    // 10 m of height: the deck is nearer.
    assert_eq!(nearest(FLYOVER_DECK / 2, 1 << 30), Some(deck));
    // The plain search has no height to go by: it takes the point as it is.
    assert_eq!(mesh.nearest(only_deck, 1 << 30), Some(deck));
}

#[test]
fn a_deck_beside_the_point_is_taken_only_within_reach_on_the_plan() {
    let mesh = flyover();
    // On the road, polygon 2, with the deck's span (polygon 8) 7 m away along x.
    let at = p(40 * M, 3 * M);
    let road = Location {
        poly: PolyId(2),
        point: at,
    };
    let deck = Location {
        poly: PolyId(8),
        point: p(33 * M, 3 * M),
    };
    assert_eq!(mesh.locate_all(at), [PolyId(2)]);
    assert_eq!(mesh.nearest(at, 7 * M), Some(road));
    for reach in [0, M, 6 * M, 6_999] {
        assert_eq!(
            mesh.nearest_at(at, FLYOVER_DECK, reach),
            Some(road),
            "{reach}"
        );
    }
    for reach in [7 * M, 8 * M, 1 << 30] {
        assert_eq!(
            mesh.nearest_at(at, FLYOVER_DECK, reach),
            Some(deck),
            "{reach}"
        );
    }
    // Asked at the road's own height, the deck is never worth it.
    for reach in [0, 6 * M, 7 * M, 1 << 30] {
        assert_eq!(mesh.nearest_at(at, 0, reach), Some(road), "{reach}");
    }
    // `locate_at` says what is under the point, and the deck is not.
    assert_eq!(mesh.locate_at(at, FLYOVER_DECK), Some(PolyId(2)));
}

#[test]
fn the_lookups_by_height_do_not_depend_on_the_numbering_of_the_polygons() {
    // The same flyover with the deck's span before the road under it.
    let mesh = flyover_reversed();
    let at = over_the_road();
    let (deck, road) = (PolyId(0), PolyId(7));
    assert_eq!(mesh.locate_all(at), [deck, road]);
    assert_eq!(height_at(&mesh, deck, at), FLYOVER_DECK);
    assert_eq!(height_at(&mesh, road, at), 0);
    // The plain lookups give the lower id, which is now the deck.
    assert_eq!(mesh.locate(at), Some(deck));
    assert_eq!(
        mesh.nearest(at, 0),
        Some(Location {
            poly: deck,
            point: at
        })
    );

    // Half way is a tie, and the lower id is the deck now.
    let half = FLYOVER_DECK / 2;
    for (height, surface) in [
        (0, road),
        (FLYOVER_DECK, deck),
        (half - 1, road),
        (half, deck),
        (half + 1, deck),
        (i32::MIN, road),
        (i32::MAX, deck),
    ] {
        assert_eq!(mesh.locate_at(at, height), Some(surface), "height {height}");
        assert_eq!(
            mesh.nearest_at(at, height, 0),
            Some(Location {
                poly: surface,
                point: at
            }),
            "height {height}"
        );
    }
    // The deck beside the point.
    let beside = p(40 * M, 3 * M);
    assert_eq!(
        mesh.nearest_at(beside, FLYOVER_DECK, 6 * M).unwrap().poly,
        PolyId(6)
    );
    assert_eq!(
        mesh.nearest_at(beside, FLYOVER_DECK, 7 * M),
        Some(Location {
            poly: deck,
            point: p(33 * M, 3 * M)
        })
    );
}

#[test]
fn a_tie_goes_to_the_lowest_id_whichever_of_the_polygons_the_search_meets_first() {
    // A row of nine squares 1 m across, each in a cell of the lookup grid of
    // its own. The three in the middle are 100 m up. At the height 0, from the
    // middle of the fifth, the squares on either side of them are judged
    // alike, 1500 mm away on the plan; and the search meets the one on the
    // left a ring before the one on the right.
    let row = |order: [i32; 9]| {
        let squares: Vec<Vec<(i32, i32, i32)>> = order
            .iter()
            .map(|&k| {
                let up = if (3..=5).contains(&k) { 100 * M } else { 0 };
                let x = k * M;
                vec![(x, 0, up), (x + M, 0, up), (x + M, M, up), (x, M, up)]
            })
            .collect();
        let slices: Vec<&[(i32, i32, i32)]> = squares.iter().map(Vec::as_slice).collect();
        mesh_in_mm(&slices)
    };
    let at = p(4_500, 500);
    // The square at 2 m is polygon 8, and the one at 6 m is polygon 0.
    let mesh = row([6, 0, 1, 3, 4, 5, 7, 8, 2]);
    let expected = |poly, x| {
        Some(Location {
            poly: PolyId(poly),
            point: p(x, 500),
        })
    };
    assert_eq!(mesh.nearest_at(at, 0, 2 * M), expected(0, 6_000));
    // The same row with the numbers of the two swapped.
    let mesh = row([2, 0, 1, 3, 4, 5, 7, 8, 6]);
    assert_eq!(mesh.nearest_at(at, 0, 2 * M), expected(0, 2_000 + M));
    // From a place on the left side, which joins the squares at 0 and 1 m and
    // 2 m, the one on the right is not reachable, and the tie is not there.
    let from = Location {
        poly: PolyId(0),
        point: p(2_500, 500),
    };
    assert_eq!(
        mesh.nearest_reachable_at(from, at, 0, 2 * M),
        expected(0, 3_000)
    );
    // With less reach than that, neither is in it.
    assert_eq!(mesh.nearest_at(at, 0, 1_499), expected(4, 4_500));
}

#[test]
fn locate_at_gives_each_storey_at_the_middle_of_a_cell_of_a_block_map() {
    let mut checked = 0;
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let mesh = &map.mesh;
        for &(col, row) in &map.both_storeys() {
            let (ground, deck) = (map.ground(col, row).unwrap(), map.deck(col, row).unwrap());
            assert!(ground < deck, "seed {seed}");
            let centre = map.centre(col, row);
            let half = BlockMap::RISE / 2;
            // The storeys, and the middle, where the tie goes to the ground.
            for (height, storey) in [
                (0, ground),
                (BlockMap::RISE, deck),
                (half - 1, ground),
                (half, ground),
                (half + 1, deck),
                (i32::MIN, ground),
                (i32::MAX, deck),
            ] {
                assert_eq!(
                    mesh.locate_at(centre, height),
                    Some(storey),
                    "seed {seed} cell ({col}, {row}) height {height}"
                );
                assert_eq!(
                    mesh.nearest_at(centre, height, 0),
                    Some(Location {
                        poly: storey,
                        point: centre
                    }),
                    "seed {seed} cell ({col}, {row}) height {height}"
                );
            }
            checked += 1;
        }
    }
    assert!(checked >= 20, "{checked} cells");
}

#[test]
fn locate_at_is_the_nearest_in_height_of_what_locate_all_lists_with_obstacles_laid() {
    let (mut points, mut over_two, mut none, mut differ_from_locate, mut ties) = (0, 0, 0, 0, 0);
    for seed in 1..=20 {
        let mut map = BlockMap::new(seed);
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let rectangles = lay_rectangles(&mut map.mesh, &mut rng, 15);
        let middles = middles_of_both_storeys(&map);
        let mesh = &map.mesh;
        for _ in 0..150 {
            let at = block_map_point(&mut rng, &rectangles, &middles);
            let listed = mesh.locate_all(at);
            for _ in 0..6 {
                let height = block_map_height(&mut rng);
                let expected = locate_by_height(mesh, at, height);
                assert_eq!(
                    mesh.locate_at(at, height),
                    expected,
                    "seed {seed} at {at:?} height {height}"
                );
                // It is `None` exactly where `locate` is, and one of the
                // polygons listed otherwise.
                assert_eq!(expected.is_none(), listed.is_empty());
                assert_eq!(
                    mesh.locate_at(at, height),
                    expected.filter(|poly| listed.contains(poly))
                );
                points += 1;
                differ_from_locate += usize::from(expected != mesh.locate(at));
            }
            over_two += usize::from(listed.len() >= 2);
            none += usize::from(listed.is_empty());
            // A tie in height between two polygons goes to the lowest.
            if let [first, second, ..] = listed[..] {
                let (a, b) = (
                    i64::from(height_at(mesh, first, at)),
                    i64::from(height_at(mesh, second, at)),
                );
                let middle = (a + b) / 2;
                if (a + b) % 2 == 0 && a != b && listed.len() == 2 {
                    assert_eq!(mesh.locate_at(at, middle as Coord), Some(first));
                    ties += 1;
                }
            }
        }
    }
    assert!(points == 20 * 150 * 6);
    assert!(over_two > 300, "{over_two} points on more than one polygon");
    assert!(none > 300, "{none} points on none");
    assert!(
        differ_from_locate > 1000,
        "{differ_from_locate} answers that `locate` does not give"
    );
    assert!(ties > 50, "{ties} ties");
}

// Where a lookup judges by plan distance and height together, the answers of
// the plain lookups must be exactly what they were, and the new ones must be
// those of a search that looks at everything.

#[test]
fn nearest_at_is_what_looking_at_every_polygon_gives_where_no_obstacle_is_laid() {
    let (mut asked, mut found, mut moved, mut up, mut reached_up) = (0, 0, 0, 0, 0);
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let mesh = &map.mesh;
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let middles = middles_of_both_storeys(&map);
        for _ in 0..200 {
            let at = block_map_point(&mut rng, &[], &middles);
            let height = block_map_height(&mut rng);
            let reach = [
                -1,
                0,
                1,
                300,
                1_000,
                2_500,
                6_000,
                20_000,
                1 << 30,
                i32::MAX,
            ][rng.below(10)];
            let expected = nearest_by_looking_at_every_polygon(mesh, at, height, reach, |_| true);
            let got = mesh.nearest_at(at, height, reach);
            assert_eq!(
                got, expected,
                "seed {seed} at {at:?} height {height} reach {reach}"
            );
            asked += 1;
            found += usize::from(got.is_some());
            moved += usize::from(got.is_some_and(|r| r.point != at));
            up += usize::from(got.is_some_and(|r| mesh.height_at(r) > BlockMap::RISE / 2));

            // The same from a place, over the polygons a route from there
            // reaches, which with no obstacles are those of its island.
            let from_poly = PolyId(rng.below(mesh.polygon_count()) as u32);
            let from = Location {
                poly: from_poly,
                point: mesh.corners(from_poly).next().unwrap(),
            };
            let expected = nearest_by_looking_at_every_polygon(mesh, at, height, reach, |poly| {
                mesh.island(poly) == mesh.island(from_poly)
            });
            let got = mesh.nearest_reachable_at(from, at, height, reach);
            assert_eq!(
                got, expected,
                "seed {seed} from {from:?} at {at:?} height {height} reach {reach}"
            );
            reached_up += usize::from(got.is_some_and(|r| mesh.height_at(r) > BlockMap::RISE / 2));
        }
    }
    assert_eq!(asked, 4000);
    assert!(found > 2000, "{found} answers");
    assert!(moved > 300, "{moved} answers away from the point");
    assert!(
        up > 250 && reached_up > 150,
        "{up} and {reached_up} answers up"
    );
}

#[test]
fn nearest_at_is_no_worse_than_any_place_sampled_with_obstacles_laid() {
    // Every place within reach on the plan, on a lattice of 500 mm, is
    // compared with the answer: no place on the ground may be judged better.
    //
    // The comparison needs no allowance for rounding, for the places it is made
    // at. The answer is judged at the point it gives, exactly as the search
    // judged it. A place on a polygon that is flat (the ground and the decks)
    // has a height that is a whole number of millimetres, the same all over the
    // polygon. The pieces of these maps are rectangles with whole-millimetre
    // corners, so the point of a piece nearest to `p` is exact, and it is no
    // farther than the place from `p`, so the search judged it no worse. The
    // sampled places are therefore never judged better.
    //
    // A ramp is not compared place by place, because the brief that this
    // comparison was drawn from does not hold there. A piece is judged at its
    // point nearest to `p` on the plan, and not at its best point, and on a
    // ramp the height changes along the piece: a place further up it can be
    // judged better than that point. A ramp is compared at the one place where
    // it is judged whatever its slope, `p` itself, if it is on one.
    let (mut asked, mut answered, mut sampled, mut on_ground, mut exact) = (0, 0, 0, 0, 0);
    for seed in 1..=20 {
        let mut map = BlockMap::new(seed);
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let rectangles = lay_rectangles(&mut map.mesh, &mut rng, 15);
        let mesh = &map.mesh;
        let flat: Vec<bool> = polys(mesh)
            .map(|poly| {
                let heights: Vec<Coord> = mesh.corner_heights(poly).collect();
                heights.iter().all(|&h| h == heights[0])
            })
            .collect();
        let middles = middles_of_both_storeys(&map);
        for _ in 0..30 {
            let at = block_map_point(&mut rng, &rectangles, &middles);
            if !at.in_range() {
                continue;
            }
            let height = block_map_height(&mut rng);
            let reach = [0, 300, 1_000, 2_500, 6_000][rng.below(5)];
            let judged = |poly: PolyId, q: Point| -> i64 {
                let asked = i64::from(height.clamp(-COORD_LIMIT, COORD_LIMIT));
                let gap = i64::from(mesh.height_at(Location { poly, point: q })) - asked;
                dist_sq(at, q) + gap * gap
            };
            let answer = mesh.nearest_at(at, height, reach);
            asked += 1;
            let beaten = answer.map_or(i64::MAX, |r| judged(r.poly, r.point));
            if let Some(r) = answer {
                answered += 1;
                // Within reach on the plan, and on the ground.
                assert!(
                    dist_sq(at, r.point) <= i64::from(reach) * i64::from(reach),
                    "seed {seed} at {at:?}: {r:?} is out of reach"
                );
                assert!(
                    mesh.locate_all(r.point).contains(&r.poly),
                    "seed {seed} at {at:?}: {r:?} is not on its polygon"
                );
            }
            // A point on a polygon at exactly the height asked is unchanged.
            let here = mesh.locate_all(at);
            let exactly = here.iter().find(|&&poly| {
                i64::from(mesh.height_at(Location { poly, point: at }))
                    == i64::from(height.clamp(-COORD_LIMIT, COORD_LIMIT))
            });
            if let Some(&poly) = exactly {
                assert_eq!(
                    answer,
                    Some(Location { poly, point: at }),
                    "seed {seed} at {at:?}"
                );
                exact += 1;
            }
            // The point itself, on any polygon it is on, a ramp too.
            for &poly in &here {
                assert!(
                    judged(poly, at) >= beaten,
                    "seed {seed} at {at:?} on {poly:?}"
                );
            }
            // The lattice.
            let mut any_ground = false;
            for x in ((at.x - reach).div_euclid(500) * 500..=at.x + reach).step_by(500) {
                for y in ((at.y - reach).div_euclid(500) * 500..=at.y + reach).step_by(500) {
                    let q = p(x, y);
                    if !q.in_range() || dist_sq(at, q) > i64::from(reach) * i64::from(reach) {
                        continue;
                    }
                    sampled += 1;
                    for poly in mesh.locate_all(q) {
                        any_ground = true;
                        if flat[poly.index()] {
                            assert!(
                                judged(poly, q) >= beaten,
                                "seed {seed} at {at:?} height {height} reach {reach}: {answer:?} is beaten by {poly:?} at {q:?}"
                            );
                        }
                    }
                }
            }
            // If a place within reach is on the ground, there is an answer.
            if any_ground {
                assert!(answer.is_some(), "seed {seed} at {at:?} reach {reach}");
                on_ground += 1;
            }
        }
    }
    assert!(asked > 500, "{asked} questions");
    assert!(answered > 300, "{answered} answers");
    assert!(sampled > 20_000, "{sampled} places sampled");
    assert!(
        on_ground > 250,
        "{on_ground} questions with ground in reach"
    );
    assert!(exact > 20, "{exact} points on ground at the height asked");
}

// With no heights, there is nothing to choose by

/// A place for a unit on a mesh: a point of the ground, mostly, or a place
/// that is not (a polygon that is not there, or a point that is off its polygon).
fn some_place(rng: &mut Rng, mesh: &NavMesh) -> Location {
    if rng.below(10) < 8 {
        let at = p(rng.below(20_000) as i32, rng.below(14_000) as i32);
        if let Some(place) = mesh.nearest(at, 3_000) {
            return place;
        }
    }
    Location {
        poly: PolyId(rng.below(mesh.polygon_count() + 2) as u32),
        point: p(rng.below(20_000) as i32, rng.below(14_000) as i32),
    }
}

#[test]
fn on_a_mesh_with_no_heights_each_lookup_by_height_gives_what_its_twin_gives() {
    let mut rng = Rng(0xC0FFEE);
    let reaches = [-1, 0, 400, 2_500, 20_000, 100_000, i32::MAX];
    let (mut points, mut on_ground, mut in_obstacles, mut off_the_mesh) = (0, 0, 0, 0);
    let (mut snapped, mut reachable, mut spotted, mut spots_found) = (0, 0, 0, 0);
    for seed in 1..=10 {
        let (_, mesh) = world_without_heights(seed);
        assert!(!mesh.has_heights());
        for k in 0..250 {
            let at = match rng.below(6) {
                0..=2 => p(rng.below(20_000) as i32, rng.below(14_000) as i32),
                3 => p(
                    rng.below(26_000) as i32 - 3_000,
                    rng.below(20_000) as i32 - 3_000,
                ),
                4 => p(any_i32(&mut rng), any_i32(&mut rng)),
                _ => [
                    p(i32::MIN, i32::MIN),
                    p(i32::MAX, i32::MAX),
                    p(i32::MIN, i32::MAX),
                    p(COORD_LIMIT, COORD_LIMIT),
                    p(-COORD_LIMIT, COORD_LIMIT),
                    p(COORD_LIMIT + 1, 0),
                ][rng.below(6)],
            };
            points += 1;
            on_ground += usize::from(mesh.locate(at).is_some());
            // Inside the map, but on no ground: in a wall or in a blocked cell.
            in_obstacles += usize::from(
                mesh.locate(at).is_none()
                    && (0..20_000).contains(&at.x)
                    && (0..14_000).contains(&at.y),
            );
            off_the_mesh += usize::from(!(0..20_000).contains(&at.x));

            // Heights of every kind, and each reach, for the same point.
            let heights = [
                0,
                i32::MIN,
                i32::MAX,
                any_i32(&mut rng),
                COORD_LIMIT + 1,
                -COORD_LIMIT - 1,
            ];
            let height = heights[rng.below(heights.len())];
            let reach = reaches[rng.below(reaches.len())];
            assert_eq!(
                mesh.locate_at(at, height),
                mesh.locate(at),
                "seed {seed} {at:?} {height}"
            );
            let near = mesh.nearest_at(at, height, reach);
            assert_eq!(
                near,
                mesh.nearest(at, reach),
                "seed {seed} {at:?} {height} {reach}"
            );
            snapped += usize::from(near.is_some_and(|near| near.point != at));

            let from = some_place(&mut rng, &mesh);
            let reachable_at = mesh.nearest_reachable_at(from, at, height, reach);
            assert_eq!(
                reachable_at,
                mesh.nearest_reachable(from, at, reach),
                "seed {seed} from {from:?} to {at:?} {height} {reach}"
            );
            reachable += usize::from(reachable_at.is_some());

            // Spots: the centre from `nearest_reachable`, then `spots_round_at`
            // is `spots_round`, and an empty answer where there is no centre.
            if k % 5 == 0 {
                let count = [0, 1, 6, 20][rng.below(4)];
                let spacing = [-5, 0, 1, 400, 1_200, 5_000][rng.below(6)];
                let goal = if rng.below(3) == 0 {
                    at
                } else {
                    some_place(&mut rng, &mesh).point
                };
                let centre = mesh.nearest_reachable(from, goal, 100_000);
                let spots = mesh.spots_round(from, goal, count, spacing);
                let again = centre.map_or_else(Vec::new, |centre| {
                    mesh.spots_round_at(centre, count, spacing)
                });
                assert_eq!(
                    spots, again,
                    "seed {seed} from {from:?} to {goal:?} {count} {spacing}"
                );
                spotted += 1;
                spots_found += usize::from(!spots.is_empty());
                if let (Some(centre), Some(first)) = (centre, spots.first()) {
                    // The centre is the first spot where it sees itself. A
                    // centre that is snapped onto a slanted edge can lie a
                    // rounding outside its ground, and then it does not.
                    let sees_itself = mesh.line_of_sight(centre, centre.point).is_some();
                    assert_eq!(first.point == centre.point, sees_itself);
                    assert!(spots.len() <= count);
                    for spot in &spots {
                        assert_eq!(mesh.line_of_sight(centre, spot.point), Some(*spot));
                    }
                }
            }
        }
    }
    assert!(points >= 2_000, "{points} points");
    assert!(on_ground > 400, "{on_ground} points on the ground");
    assert!(
        in_obstacles > 150,
        "{in_obstacles} points in walls and blocked cells"
    );
    assert!(off_the_mesh > 400, "{off_the_mesh} points off the mesh");
    assert!(snapped > 150, "{snapped} points moved onto the mesh");
    assert!(
        reachable > 300,
        "{reachable} points with ground a unit can reach"
    );
    assert!(
        spotted >= 500 && spots_found > 150,
        "{spotted} and {spots_found} groups"
    );
}

#[test]
fn a_height_beyond_the_limit_reads_as_the_limit_and_nothing_overflows() {
    // Two squares 1 m across, one over the other, in the far corner of the
    // range: the lower at the lowest height there is and the upper at the
    // highest, so that the heights are as far apart as heights can be.
    let (low, high) = (-COORD_LIMIT, COORD_LIMIT);
    let corner = |x: i32, y: i32| [p(x, y), p(x + M, y), p(x + M, y + M), p(x, y + M)];
    let vertices = [corner(low, low), corner(low, low)].concat();
    let heights = [low, low, low, low, high, high, high, high];
    let mesh =
        NavMesh::from_polygons_with_heights(&vertices, &heights, &[[0, 1, 2, 3], [4, 5, 6, 7]])
            .unwrap();
    let (lower, upper) = (PolyId(0), PolyId(1));
    let at = p(low + 500, low + 500);
    assert_eq!(mesh.locate_all(at), [lower, upper]);
    let farthest = p(COORD_LIMIT, COORD_LIMIT);
    for (height, surface) in [
        (i32::MIN, lower),
        (-COORD_LIMIT - 1, lower),
        (-COORD_LIMIT, lower),
        (-1, lower),
        // Half way is a tie, and the tie goes to the lowest id.
        (0, lower),
        (1, upper),
        (COORD_LIMIT, upper),
        (COORD_LIMIT + 1, upper),
        (i32::MAX, upper),
    ] {
        assert_eq!(mesh.locate_at(at, height), Some(surface), "{height}");
        // The point is on the mesh: the answer is where it stands.
        let near = Location {
            poly: surface,
            point: at,
        };
        assert_eq!(mesh.nearest_at(at, height, 0), Some(near), "{height}");
        // From the far corner of the range, a whole range away, by the most the
        // squared distance and the squared gap can come to.
        let one = |height| mesh.nearest_at(farthest, height, i32::MAX).unwrap();
        let clamped = height.clamp(-COORD_LIMIT, COORD_LIMIT);
        assert_eq!(one(height), one(clamped), "{height}");
        assert_eq!(one(height).poly, surface, "{height}");
        let from = Location {
            poly: lower,
            point: at,
        };
        let reached = mesh.nearest_reachable_at(from, farthest, height, i32::MAX);
        // Two polygons that do not join: only the lower can be reached.
        assert_eq!(reached.map(|r| r.poly), Some(lower), "{height}");
        let centre = Location {
            poly: surface,
            point: at,
        };
        assert_eq!(mesh.spots_round_at(centre, 3, 500).len(), 3);
    }
    // And the same on a mesh whose ground is nowhere near the limit.
    let mesh = flyover();
    for point in [
        p(COORD_LIMIT, COORD_LIMIT),
        p(-COORD_LIMIT, 7),
        over_the_road(),
    ] {
        for (height, limit) in [(i32::MAX, COORD_LIMIT), (i32::MIN, -COORD_LIMIT)] {
            assert_eq!(
                mesh.nearest_at(point, height, i32::MAX),
                mesh.nearest_at(point, limit, i32::MAX)
            );
            assert_eq!(mesh.locate_at(point, height), mesh.locate_at(point, limit));
        }
    }
}

// Reaching, and standing on, a surface

/// Where a group on the plaza starts, east of the ramp to the platform of
/// [`platform`], and where it is sent: the middle of the platform, over the
/// plaza.
fn plaza_start_and_platform_goal() -> (Location, Point) {
    let start = Location {
        poly: PolyId(1),
        point: p(35 * M, 2 * M),
    };
    (start, p(30 * M, 10 * M))
}

#[test]
fn nearest_reachable_at_chooses_the_platform_or_the_plaza_by_the_height() {
    let mesh = platform();
    let (start, goal) = plaza_start_and_platform_goal();
    let on = |poly| {
        Some(Location {
            poly: PolyId(poly),
            point: goal,
        })
    };
    assert_eq!(mesh.locate_all(goal), [PolyId(3), PolyId(5)]);
    // The plain lookup takes the plaza, the lower id.
    assert_eq!(mesh.nearest_reachable(start, goal, 2_000), on(3));
    assert_eq!(mesh.nearest_reachable_at(start, goal, 0, 2_000), on(3));
    assert_eq!(
        mesh.nearest_reachable_at(start, goal, PLATFORM_TOP, 2_000),
        on(5)
    );
    assert_eq!(
        mesh.nearest_reachable_at(start, goal, PLATFORM_TOP, 0),
        on(5)
    );
    assert_eq!(mesh.nearest_reachable_at(start, goal, i32::MAX, 0), on(5));
    assert_eq!(mesh.nearest_reachable_at(start, goal, i32::MIN, 0), on(3));
    // Half way up is a tie, and the lower id is the plaza.
    assert_eq!(
        mesh.nearest_reachable_at(start, goal, PLATFORM_TOP / 2, 0),
        on(3)
    );
    assert_eq!(
        mesh.nearest_reachable_at(start, goal, PLATFORM_TOP / 2 + 1, 0),
        on(5)
    );
    // The platform is reached, over the ramp.
    let route = mesh
        .find_path_between(
            start,
            mesh.nearest_reachable_at(start, goal, PLATFORM_TOP, 2_000)
                .unwrap(),
        )
        .unwrap();
    assert!(route.corridor.contains(&PolyId(4)));
    assert_eq!(route.corridor.last(), Some(&PolyId(5)));
    // A reach of less than nothing finds nothing.
    assert_eq!(
        mesh.nearest_reachable_at(start, goal, PLATFORM_TOP, -1),
        None
    );
    // From nowhere, there is no reach.
    let nowhere = Location {
        poly: PolyId(99),
        point: goal,
    };
    assert_eq!(
        mesh.nearest_reachable_at(nowhere, goal, PLATFORM_TOP, 2_000),
        None
    );
}

#[test]
fn nearest_reachable_at_leaves_out_ground_to_avoid_and_ground_cut_off() {
    let mut mesh = platform();
    let (start, goal) = plaza_start_and_platform_goal();
    // Ground to avoid over the middle of the platform and, as an obstacle cuts
    // every surface, the plaza under it.
    let avoided = rect(28, 9, 32, 11);
    mesh.add_obstacle(&avoided, ObstacleKind::Avoid).unwrap();
    let there = mesh
        .nearest_reachable_at(start, goal, PLATFORM_TOP, 5_000)
        .unwrap();
    assert_eq!(there.poly, PolyId(5));
    // On the edge of the avoided ground, a metre from the goal.
    assert_eq!(dist(there.point, goal), M as i64);
    assert_eq!(height_at(&mesh, there.poly, there.point), PLATFORM_TOP);
    assert!(mesh.find_path_between(start, there).is_some());
    // Where the platform is walled off the plaza is the nearest it gets.
    mesh.add_obstacle(&rect(19, 7, 39, 13), ObstacleKind::Blocked)
        .unwrap();
    let below = mesh.nearest_reachable_at(start, goal, PLATFORM_TOP, 5_000);
    assert!(below.is_none_or(|at| at.poly != PolyId(5)), "{below:?}");
}

#[test]
fn nearest_reachable_at_gives_a_place_a_route_reaches_on_block_maps_with_obstacles() {
    let (mut asked, mut answered, mut routed, mut on_decks) = (0, 0, 0, 0);
    for seed in 1..=20 {
        let mut map = BlockMap::new(seed);
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let rectangles = lay_rectangles(&mut map.mesh, &mut rng, 15);
        let middles = middles_of_both_storeys(&map);
        let mesh = &map.mesh;
        for _ in 0..60 {
            // From a place on the ground, if the point has ground near it.
            let start = block_map_point(&mut rng, &rectangles, &middles);
            let Some(from) = mesh.nearest(start, 2_000) else {
                continue;
            };
            let at = block_map_point(&mut rng, &rectangles, &middles);
            let height = block_map_height(&mut rng);
            let reach = [0, 1_000, 6_000, 1 << 30][rng.below(4)];
            asked += 1;
            if let Some(found) = mesh.nearest_reachable_at(from, at, height, reach) {
                answered += 1;
                assert!(
                    mesh.find_path_between(from, found).is_some(),
                    "seed {seed} from {from:?} to {found:?}"
                );
                routed += 1;
                assert!(dist_sq(at, found.point) <= i64::from(reach) * i64::from(reach));
                on_decks += usize::from(mesh.height_at(found) == BlockMap::RISE);
            }
        }
    }
    assert!(asked > 600, "{asked} questions");
    assert!(
        answered > 300 && routed == answered,
        "{answered} answers, {routed} routed"
    );
    assert!(on_decks > 20, "{on_decks} answers on a deck");
}

#[test]
fn spots_round_a_centre_follow_the_surface_the_centre_is_on() {
    let mesh = platform();
    let (start, goal) = plaza_start_and_platform_goal();
    let ids = |spots: &[Location]| -> Vec<PolyId> { spots.iter().map(|spot| spot.poly).collect() };

    // The plain spots are on the plaza, under the platform.
    let plain = mesh.spots_round(start, goal, 6, 1_500);
    assert_eq!(ids(&plain), [PolyId(3); 6]);

    // A centre found at the height of the platform gives spots on it.
    let top = mesh
        .nearest_reachable_at(start, goal, PLATFORM_TOP, 2_000)
        .unwrap();
    assert_eq!(
        top,
        Location {
            poly: PolyId(5),
            point: goal
        }
    );
    let up = mesh.spots_round_at(top, 6, 1_500);
    assert_eq!(ids(&up), [PolyId(5); 6]);
    assert_eq!(up[0], top);
    for spot in &up {
        assert_eq!(mesh.height_at(*spot), PLATFORM_TOP);
        assert!(mesh.find_path_between(start, *spot).is_some(), "{spot:?}");
    }
    // They are on a lattice of side 1500 round the goal, nearest first.
    assert_eq!(
        up.iter().map(|spot| spot.point).collect::<Vec<_>>(),
        [
            goal,
            p(goal.x, goal.y - 1_500),
            p(goal.x - 1_500, goal.y),
            p(goal.x + 1_500, goal.y),
            p(goal.x, goal.y + 1_500),
            p(goal.x - 1_500, goal.y - 1_500),
        ]
    );

    // A centre found at the height of the plaza gives the plain spots.
    let low = mesh.nearest_reachable_at(start, goal, 0, 2_000).unwrap();
    assert_eq!(
        low,
        Location {
            poly: PolyId(3),
            point: goal
        }
    );
    let down = mesh.spots_round_at(low, 6, 1_500);
    assert_eq!(ids(&down), [PolyId(3); 6]);
    assert_eq!(down, plain);

    // The count and the spacing are those of `spots_round`.
    assert!(mesh.spots_round_at(top, 0, 1_500).is_empty());
    assert_eq!(mesh.spots_round_at(top, 3, 1_500), up[..3]);
    assert_eq!(
        mesh.spots_round_at(top, 6, 0),
        mesh.spots_round_at(top, 6, 1)
    );
    assert_eq!(
        mesh.spots_round_at(top, 6, -9),
        mesh.spots_round_at(top, 6, 1)
    );
    // The search stops 32 steps from the centre: on open ground, at every place
    // of the lattice that is no more than 32 steps away.
    let open = field();
    let middle = standing(&open, p(10 * M, 10 * M));
    let all = open.spots_round_at(middle, usize::MAX, 100);
    let disc = (-32..=32_i32)
        .flat_map(|i| (-32..=32_i32).map(move |j| (i, j)))
        .filter(|&(i, j)| i * i + j * j <= 32 * 32)
        .count();
    assert_eq!(all.len(), disc);
    assert_eq!(all, open.spots_round(middle, middle.point, usize::MAX, 100));
    // The spots go on as far as sight goes from the centre, down the ramp and
    // out onto the ground beyond it, but never to the plaza under the platform.
    let many = mesh.spots_round_at(top, 1_000, 1_500);
    assert!(many.len() > 36, "{}", many.len());
    assert!(many.iter().all(|spot| spot.poly != PolyId(3)));
    assert!(many.iter().any(|spot| spot.poly == PolyId(4)));
}

#[test]
fn a_centre_that_is_on_no_ground_gives_no_spots() {
    let mut mesh = platform();
    let (start, goal) = plaza_start_and_platform_goal();
    // A polygon the mesh does not have, and a point off its polygon.
    let missing = Location {
        poly: PolyId(99),
        point: goal,
    };
    assert!(mesh.spots_round_at(missing, 6, 1_500).is_empty());
    let off = Location {
        poly: PolyId(5),
        point: p(0, 0),
    };
    assert!(mesh.spots_round_at(off, 6, 1_500).is_empty());
    // Under a blocking obstacle, whichever surface the centre names.
    mesh.add_obstacle(&rect(28, 9, 32, 11), ObstacleKind::Blocked)
        .unwrap();
    for poly in [PolyId(3), PolyId(5)] {
        let centre = Location { poly, point: goal };
        assert!(mesh.spots_round_at(centre, 6, 1_500).is_empty(), "{poly:?}");
    }
    // Beside it the centre is ground, on the platform at its height.
    let top = mesh
        .nearest_reachable_at(start, goal, PLATFORM_TOP, 2_000)
        .unwrap();
    assert_eq!(top.poly, PolyId(5));
    assert!(
        mesh.spots_round_at(top, 6, 1_500)
            .iter()
            .all(|spot| spot.poly == PolyId(5))
    );
}

#[test]
fn a_group_is_put_on_the_deck_or_on_the_ground_by_the_height_of_its_centre_on_block_maps() {
    let (mut decks, mut grounds) = (0, 0);
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let mesh = &map.mesh;
        for &(col, row) in &map.both_storeys() {
            let (ground, deck) = (map.ground(col, row).unwrap(), map.deck(col, row).unwrap());
            // From the ground at the foot of a ramp that climbs to this deck.
            let landing = map
                .landings()
                .iter()
                .find(|&&(c, r)| mesh.island(map.ground(c, r).unwrap()) == mesh.island(deck))
                .unwrap_or_else(|| panic!("seed {seed}: no way up to ({col}, {row})"));
            let from = Location {
                poly: map.ground(landing.0, landing.1).unwrap(),
                point: map.centre(landing.0, landing.1),
            };
            let goal = map.centre(col, row);

            // On the deck.
            let centre = mesh
                .nearest_reachable_at(from, goal, BlockMap::RISE, 1_000)
                .unwrap();
            assert_eq!(
                centre,
                Location {
                    poly: deck,
                    point: goal
                },
                "seed {seed}"
            );
            let spots = mesh.spots_round_at(centre, 4, 1_000);
            assert_eq!(spots.len(), 4, "seed {seed} cell ({col}, {row})");
            for spot in &spots {
                assert_eq!(spot.poly, deck, "seed {seed} cell ({col}, {row})");
                assert_eq!(mesh.height_at(*spot), BlockMap::RISE);
                assert!(mesh.find_path_between(from, *spot).is_some());
            }
            decks += 1;

            // On the ground under it, if a route from the landing reaches it.
            if mesh.island(ground) != mesh.island(from.poly) {
                continue;
            }
            let centre = mesh.nearest_reachable_at(from, goal, 0, 1_000).unwrap();
            assert_eq!(
                centre,
                Location {
                    poly: ground,
                    point: goal
                },
                "seed {seed}"
            );
            let spots = mesh.spots_round_at(centre, 4, 1_000);
            assert_eq!(spots.len(), 4, "seed {seed} cell ({col}, {row})");
            for spot in &spots {
                assert_eq!(spot.poly, ground, "seed {seed} cell ({col}, {row})");
                assert_eq!(mesh.height_at(*spot), 0);
            }
            // The plain spots are these, on the lower id.
            assert_eq!(spots, mesh.spots_round(from, goal, 4, 1_000), "seed {seed}");
            grounds += 1;
        }
    }
    assert!(decks > 20, "{decks} cells with a deck checked");
    assert!(
        grounds > 0,
        "{grounds} cells with ground under a deck checked"
    );
}

// Obstacles with a range of heights

use vignav::ObstacleEdit;

/// A crate 2 m square on the road of the flyover, under the span of its deck.
fn the_crate() -> [Point; 4] {
    rect(29, 2, 31, 4)
}

/// A place on the span of the deck of the flyover, polygon 8, at `y` metres.
fn on_the_span(y: i32) -> Location {
    Location {
        poly: PolyId(8),
        point: p(30 * M, y * M),
    }
}

/// The route along the span of the deck, from 20 m south of the road to 20 m
/// north of it, over the crate's place.
fn along_the_deck(mesh: &NavMesh) -> Path {
    mesh.find_path_between(on_the_span(-20), on_the_span(20))
        .expect("a route along the deck")
}

/// The ends of a route along the road, from polygon 0 to polygon 2, past the
/// crate's place.
fn road_ends() -> (Location, Location) {
    (
        Location {
            poly: PolyId(0),
            point: p(3 * M, 3 * M),
        },
        Location {
            poly: PolyId(2),
            point: p(50 * M, 3 * M),
        },
    )
}

fn along_the_road(mesh: &NavMesh) -> Path {
    let (from, to) = road_ends();
    mesh.find_path_between(from, to)
        .expect("a route along the road")
}

/// How many points a route has, and how long it is in millimetres.
fn size_of(path: &Path) -> (usize, i64) {
    (path.points.len(), path.length())
}

/// Every polygon of the bare mesh under each point of a lattice, `step` mm
/// apart (a multiple of 100), from `from` (whole metres) to `to`, set 331 mm off
/// the lines of whole metres, so that no place is on the edge of a polygon of a
/// mesh drawn on them.
fn places(bare: &NavMesh, from: Point, to: Point, step: usize) -> Vec<Location> {
    let mut places = Vec::new();
    for x in (from.x..to.x).step_by(step) {
        for y in (from.y..to.y).step_by(step) {
            let point = p(x + 331, y + 331);
            for poly in bare.locate_all(point) {
                places.push(Location { poly, point });
            }
        }
    }
    places
}

/// What a mesh says of its ground at each place: whether the polygon has
/// ground there, and the cost of it.
fn ground(mesh: &NavMesh, places: &[Location]) -> Vec<(bool, Option<u16>)> {
    places
        .iter()
        .map(|&at| {
            (
                mesh.locate_all(at.point).contains(&at.poly),
                mesh.cost_at(at),
            )
        })
        .collect()
}

/// `count` pairs of places, from a seed.
fn pairs_of(places: &[Location], seed: u64, count: usize) -> Vec<(Location, Location)> {
    let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
    (0..count)
        .map(|_| {
            (
                places[rng.below(places.len())],
                places[rng.below(places.len())],
            )
        })
        .collect()
}

/// The route between each pair of places.
fn routes(mesh: &NavMesh, pairs: &[(Location, Location)]) -> Vec<Option<Path>> {
    pairs
        .iter()
        .map(|&(from, to)| mesh.find_path_between(from, to))
        .collect()
}

/// Whether a route between each pair of places arrives at the goal as given,
/// and not on the edge of ground to avoid: `None` where no route leads.
fn arrivals(mesh: &NavMesh, pairs: &[(Location, Location)]) -> Vec<Option<bool>> {
    routes(mesh, pairs)
        .into_iter()
        .zip(pairs)
        .map(|(path, &(_, to))| path.map(|path| path.points.last() == Some(&to.point)))
        .collect()
}

/// Whether `q` is within 4 mm of the boundary of a convex shape: near enough
/// that the rounding of a cut along a slanted side could put it on either side.
fn near_the_edge(shape: &[Point], q: Point) -> bool {
    let depth = (0..shape.len())
        .map(|i| {
            let (a, b) = (shape[i], shape[(i + 1) % shape.len()]);
            cross(a, b, q) as f64 / (dist_sq(a, b) as f64).sqrt()
        })
        .fold(f64::MAX, f64::min);
    depth.abs() <= 4.0
}

/// An obstacle of a random test: its shape, its kind, and its range of
/// heights if it has one.
struct Laid {
    shape: Vec<Point>,
    kind: ObstacleKind,
    range: Option<(Coord, Coord)>,
}

/// A random obstacle over a map of `width` by `height` millimetres: half the
/// time an axis-aligned rectangle with whole-millimetre corners, and otherwise
/// the hull of a few points, which has slanted sides. Its kind is any of the
/// three, and half of them have the range that `range_of` makes.
fn random_laid(
    rng: &mut Rng,
    (width, height): (usize, usize),
    range_of: fn(&mut Rng) -> (Coord, Coord),
) -> Laid {
    let (x, y) = (rng.below(width) as i32, rng.below(height) as i32);
    let shape = if rng.below(2) == 0 {
        let (w, h) = (500 + rng.below(7_000) as i32, 500 + rng.below(7_000) as i32);
        vec![p(x, y), p(x + w, y), p(x + w, y + h), p(x, y + h)]
    } else {
        let size = 500 + rng.below(4_500);
        loop {
            let near = |c: i32, rng: &mut Rng| c - size as i32 + rng.below(2 * size) as i32;
            let spots: Vec<Point> = (0..3 + rng.below(4))
                .map(|_| p(near(x, rng), near(y, rng)))
                .collect();
            let hull = convex_hull(&spots);
            if hull.len() >= 3 {
                break hull;
            }
        }
    };
    let cost = COSTS[rng.below(COSTS.len())];
    let kind = [
        ObstacleKind::Blocked,
        ObstacleKind::Avoid,
        ObstacleKind::Costly(cost),
    ][rng.below(3)];
    let range = (rng.below(2) == 0).then(|| range_of(rng));
    Laid { shape, kind, range }
}

/// A range for an obstacle on a block map, whose storeys are at 0 and
/// `BlockMap::RISE`: now and then with an end at one of them or beside one, and
/// otherwise anywhere from below the ground to above the deck.
fn range_on_a_block_map(rng: &mut Rng) -> (Coord, Coord) {
    let at = [
        -1,
        0,
        1,
        BlockMap::RISE - 1,
        BlockMap::RISE,
        BlockMap::RISE + 1,
    ];
    let pick = |rng: &mut Rng| {
        if rng.below(3) == 0 {
            at[rng.below(at.len())]
        } else {
            rng.below(14_001) as i32 - 4_000
        }
    };
    let (a, b) = (pick(rng), pick(rng));
    (a.min(b), a.max(b))
}

/// A range for an obstacle on a mesh with no heights, where every height is 0:
/// below 0, above 0, or round it, whole or with an end on it.
fn range_round_zero(rng: &mut Rng) -> (Coord, Coord) {
    let (a, b) = (rng.below(6_000) as i32 + 1, rng.below(6_000) as i32 + 1);
    match rng.below(6) {
        0 => (-a - b, -a),
        1 => (a, a + b),
        2 => (-a, b),
        3 => (0, b),
        4 => (-a, 0),
        _ => (0, 0),
    }
}

/// Lays an obstacle in an edit, with its range if it has one.
fn lay_in(edit: &mut ObstacleEdit<'_>, laid: &Laid) -> ObstacleId {
    match laid.range {
        Some((low, high)) => edit.add_between(&laid.shape, laid.kind, low, high),
        None => edit.add(&laid.shape, laid.kind),
    }
    .unwrap()
}

/// Lays an obstacle on its own, with its range if it has one.
fn lay_one(mesh: &mut NavMesh, laid: &Laid) -> ObstacleId {
    match laid.range {
        Some((low, high)) => mesh.add_obstacle_between(&laid.shape, laid.kind, low, high),
        None => mesh.add_obstacle(&laid.shape, laid.kind),
    }
    .unwrap()
}

/// Lays obstacles in one edit, in the order given.
fn lay_together(mesh: &mut NavMesh, all: &[&Laid]) -> Vec<ObstacleId> {
    let mut edit = mesh.edit_obstacles();
    all.iter().map(|laid| lay_in(&mut edit, laid)).collect()
}

/// Lifts obstacles in one edit.
fn lift_together(mesh: &mut NavMesh, ids: &[ObstacleId]) {
    let mut edit = mesh.edit_obstacles();
    for &id in ids {
        assert!(edit.remove(id));
    }
}

#[test]
fn a_crate_laid_with_a_range_that_takes_the_road_leaves_the_deck_over_it_whole() {
    let at = over_the_road();
    let bare = flyover();
    assert_eq!(bare.locate_all(at), [PolyId(1), PolyId(8)]);
    assert_eq!(size_of(&along_the_deck(&bare)), (2, 40_000));
    assert_eq!(size_of(&along_the_road(&bare)), (2, 47_000));

    // The range reaches the road, which is at 0, and not the deck, at 20 m.
    let mut mesh = flyover();
    mesh.add_obstacle_between(&the_crate(), ObstacleKind::Blocked, 0, 3_000)
        .unwrap();
    assert_eq!(mesh.obstacle_count(), 1);
    assert_eq!(size_of(&along_the_deck(&mesh)), (2, 40_000));
    assert_eq!(mesh.locate_all(at), [PolyId(8)]);
    let (from, to) = road_ends();
    let road = along_the_road(&mesh);
    assert!(road.points.len() > 2, "{:?}", road.points);
    check_route(&mesh, &road, from.point, to.point);
    assert!(
        samples(&road)
            .iter()
            .all(|&q| !deep_inside(&the_crate(), q))
    );

    // Laid with `add_obstacle` the crate cuts the deck as well.
    let mut plain = flyover();
    plain
        .add_obstacle(&the_crate(), ObstacleKind::Blocked)
        .unwrap();
    assert_eq!(size_of(&along_the_deck(&plain)), (4, 40_053));
    assert!(plain.locate_all(at).is_empty());
    assert!(along_the_road(&plain).points.len() > 2);
}

#[test]
fn a_crate_laid_with_a_range_that_takes_the_deck_leaves_the_road_under_it_whole() {
    let at = over_the_road();
    let mut mesh = flyover();
    mesh.add_obstacle_between(
        &the_crate(),
        ObstacleKind::Blocked,
        FLYOVER_DECK,
        FLYOVER_DECK + 3_000,
    )
    .unwrap();
    assert_eq!(mesh.locate_all(at), [PolyId(1)]);
    assert_eq!(size_of(&along_the_road(&mesh)), (2, 47_000));
    let deck = along_the_deck(&mesh);
    assert!(deck.points.len() > 2, "{:?}", deck.points);
    let (from, to) = (on_the_span(-20), on_the_span(20));
    check_route(&mesh, &deck, from.point, to.point);
    assert!(
        samples(&deck)
            .iter()
            .all(|&q| !deep_inside(&the_crate(), q))
    );
    // The same route as round a crate laid on the deck by `add_obstacle` on a
    // mesh whose road is not there to cut.
    let mut plain = flyover();
    plain
        .add_obstacle(&the_crate(), ObstacleKind::Blocked)
        .unwrap();
    assert_eq!(deck.points, along_the_deck(&plain).points);
}

#[test]
fn a_range_includes_both_its_ends_and_a_bottom_a_millimetre_over_the_ground_misses_it() {
    let at = over_the_road();
    let both = [PolyId(1), PolyId(8)];
    let cut_by = |low: Coord, high: Coord| {
        let mut mesh = flyover();
        mesh.add_obstacle_between(&the_crate(), ObstacleKind::Blocked, low, high)
            .unwrap();
        mesh.locate_all(at)
    };
    // An end on the ground takes it, at either end of the range.
    assert_eq!(cut_by(0, 0), [PolyId(8)]);
    assert_eq!(cut_by(-5_000, 0), [PolyId(8)]);
    assert_eq!(cut_by(0, 5_000), [PolyId(8)]);
    assert_eq!(cut_by(FLYOVER_DECK, FLYOVER_DECK), [PolyId(1)]);
    assert_eq!(cut_by(FLYOVER_DECK, FLYOVER_DECK + 9), [PolyId(1)]);
    assert_eq!(cut_by(FLYOVER_DECK - 9, FLYOVER_DECK), [PolyId(1)]);
    // A millimetre past it, on either side, misses it.
    assert_eq!(cut_by(1, 3_000), both);
    assert_eq!(cut_by(-3_000, -1), both);
    assert_eq!(cut_by(1, FLYOVER_DECK - 1), both);
    assert_eq!(cut_by(FLYOVER_DECK + 1, FLYOVER_DECK + 3_000), both);
    // Between the road and the deck there is nothing to cut.
    assert_eq!(cut_by(5_000, 15_000), both);
    // A range that takes both cuts both.
    assert!(cut_by(0, FLYOVER_DECK).is_empty());
    assert!(cut_by(i32::MIN, i32::MAX).is_empty());
    // A range of one height is a range.
    assert_eq!(cut_by(7, 7), both);
}

#[test]
fn the_range_does_not_depend_on_the_numbering_of_the_polygons() {
    // In the reversed flyover the deck's span is polygon 0 and the road under
    // it polygon 7.
    let at = over_the_road();
    for (low, high, left) in [
        (0, 3_000, PolyId(0)),
        (FLYOVER_DECK, FLYOVER_DECK + 3_000, PolyId(7)),
    ] {
        let mut mesh = flyover_reversed();
        assert_eq!(mesh.locate_all(at), [PolyId(0), PolyId(7)]);
        mesh.add_obstacle_between(&the_crate(), ObstacleKind::Blocked, low, high)
            .unwrap();
        assert_eq!(mesh.locate_all(at), [left], "{low} to {high}");
    }
}

#[test]
fn a_range_that_takes_both_surfaces_gives_the_ground_add_obstacle_gives() {
    let shapes = [
        (the_crate().to_vec(), ObstacleKind::Blocked),
        (rect(55, 8, 59, 28).to_vec(), ObstacleKind::Avoid),
        (rect(28, 10, 32, 28).to_vec(), ObstacleKind::Costly(3_000)),
        (rect(34, 31, 53, 35).to_vec(), ObstacleKind::Blocked),
        (rect(20, -5, 40, 10).to_vec(), ObstacleKind::Avoid),
        (rect(26, -40, 34, 40).to_vec(), ObstacleKind::Costly(1_500)),
        (
            vec![p(10 * M, M), p(14 * M, 2 * M), p(12 * M, 5 * M)],
            ObstacleKind::Blocked,
        ),
    ];
    let bare = flyover();
    let spots = places(&bare, p(0, -30 * M), p(60 * M, 36 * M), 1_700);
    let pairs = pairs_of(&spots, 3, 300);

    let (mut plain, mut ranged) = (flyover(), flyover());
    let mut edit = plain.edit_obstacles();
    for (shape, kind) in &shapes {
        edit.add(shape, *kind).unwrap();
    }
    drop(edit);
    let mut edit = ranged.edit_obstacles();
    for (shape, kind) in &shapes {
        edit.add_between(shape, *kind, 0, FLYOVER_DECK).unwrap();
    }
    drop(edit);

    assert_eq!(ranged.obstacle_count(), shapes.len());
    assert_eq!(ground(&ranged, &spots), ground(&plain, &spots));
    assert_eq!(routes(&ranged, &pairs), routes(&plain, &pairs));
    // The obstacles do cut: the ground is not the bare ground, and routes
    // between places are found among them.
    assert_ne!(ground(&ranged, &spots), ground(&bare, &spots));
    let found = routes(&ranged, &pairs).iter().flatten().count();
    assert!(found > 100, "{found} routes");
}

#[test]
fn a_ramp_is_judged_by_the_ground_under_the_shape_and_not_by_the_whole_ramp() {
    let ramp = PolyId(4);
    let bare = flyover();
    // The ramp climbs from 0 at y = 6 m to 20 m at y = 30 m.
    assert_eq!(
        (
            bare.corner_heights(ramp).min().unwrap(),
            bare.corner_heights(ramp).max().unwrap()
        ),
        (0, FLYOVER_DECK)
    );
    // The shape lies over it from y = 16 m to y = 20 m, and its part of the
    // ramp runs from 8333 mm up to 11667 mm.
    let shape = rect(53, 16, 61, 20);
    let (bottom, top) = (
        height_at(&bare, ramp, p(54 * M, 16 * M)),
        height_at(&bare, ramp, p(60 * M, 20 * M)),
    );
    assert_eq!((bottom, top), (8_333, 11_667));
    for corner in [p(54 * M, 20 * M), p(60 * M, 16 * M)] {
        assert!([bottom, top].contains(&height_at(&bare, ramp, corner)));
    }

    let under = p(57 * M, 18 * M);
    assert_eq!(bare.locate_all(under), [ramp]);
    let cuts = |low: Coord, high: Coord| {
        let mut mesh = flyover();
        mesh.add_obstacle_between(&shape, ObstacleKind::Blocked, low, high)
            .unwrap();
        let cut = mesh.locate_all(under).is_empty();
        // Cut where the shape is, and nowhere else on the ramp.
        let beyond = [p(57 * M, 15 * M), p(57 * M, 21 * M), p(57 * M, 7 * M)];
        for q in beyond {
            assert_eq!(mesh.locate_all(q), [ramp], "{low} to {high}: {q:?}");
        }
        assert_eq!(mesh.locate_all(p(57 * M, 16_500)).is_empty(), cut);
        assert_eq!(mesh.locate_all(p(57 * M, 19_500)).is_empty(), cut);
        cut
    };
    // Below the part, and above it: not cut, though the whole ramp is in range.
    assert!(!cuts(0, 8_000));
    assert!(!cuts(11_700, 30_000));
    assert!(!cuts(0, bottom - 1));
    assert!(!cuts(top + 1, 30_000));
    // Reaching into it: cut, to the millimetre.
    assert!(cuts(0, 8_400));
    assert!(cuts(11_600, 30_000));
    assert!(cuts(0, bottom));
    assert!(cuts(top, 30_000));
    // Inside it, and over it.
    assert!(cuts(9_000, 10_000));
    assert!(cuts(bottom, top));
    assert!(cuts(0, 30_000));
}

#[test]
fn an_obstacle_is_judged_on_the_polygon_as_built_whatever_is_laid_before_it() {
    let ramp = PolyId(4);
    // A wall over the upper half of the stretch of the ramp under the shape.
    let wall = rect(53, 18, 61, 31);
    let shape = rect(53, 16, 61, 20);
    // On the ramp as built, the shape's part runs from 8333 mm up to 11667 mm,
    // so a range from 10500 mm reaches it. The piece the wall leaves of the
    // ramp, under the shape, runs only up to 10000 mm.
    let (low, high) = (10_500, 30_000);
    let (near, far) = (p(57 * M, 17 * M), p(57 * M, 19 * M));
    for walls_first in [true, false] {
        let mut mesh = flyover();
        let mut edit = mesh.edit_obstacles();
        if walls_first {
            edit.add(&wall, ObstacleKind::Blocked).unwrap();
        }
        edit.add_between(&shape, ObstacleKind::Blocked, low, high)
            .unwrap();
        if !walls_first {
            edit.add(&wall, ObstacleKind::Blocked).unwrap();
        }
        drop(edit);
        assert!(mesh.locate_all(near).is_empty(), "{walls_first}");
        assert!(mesh.locate_all(far).is_empty(), "{walls_first}");
        assert_eq!(mesh.locate_all(p(57 * M, 15 * M)), [ramp]);
    }
    // And in the other direction: a range that misses the ramp as built
    // misses it whatever else is laid.
    let mut mesh = flyover();
    mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
    mesh.add_obstacle_between(&shape, ObstacleKind::Blocked, 0, 8_000)
        .unwrap();
    assert_eq!(mesh.locate_all(near), [ramp]);
}

#[test]
fn the_ground_with_ranged_obstacles_down_does_not_depend_on_how_they_were_laid() {
    let mut changed_by_ranges = 0;
    let (mut cut, mut costly, mut walked, mut avoided) = (0, 0, 0, 0);
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let size = (48_000, 40_000);
        let obstacles: Vec<Laid> = (0..30)
            .map(|_| random_laid(&mut rng, size, range_on_a_block_map))
            .collect();
        let extras: Vec<Laid> = (0..10)
            .map(|_| random_laid(&mut rng, size, range_on_a_block_map))
            .collect();
        let (all, back): (Vec<&Laid>, Vec<&Laid>) =
            (obstacles.iter().collect(), obstacles.iter().rev().collect());
        let (more, spare): (Vec<&Laid>, Vec<&Laid>) =
            (extras.iter().collect(), extras.iter().rev().collect());

        // Places clear of every edge, where rounding cannot matter.
        let spots: Vec<Location> = places(&map.mesh, p(0, 0), p(48 * M, 40 * M), 1_700)
            .into_iter()
            .filter(|at| {
                !obstacles
                    .iter()
                    .any(|laid| near_the_edge(&laid.shape, at.point))
            })
            .collect();
        let pairs = pairs_of(&spots, seed, 150);
        let look = |mesh: &NavMesh| (ground(mesh, &spots), arrivals(mesh, &pairs));

        let mut together = map.mesh.clone();
        lay_together(&mut together, &all);
        let expected = look(&together);
        assert_eq!(together.obstacle_count(), 30);

        let mut reversed = map.mesh.clone();
        lay_together(&mut reversed, &back);
        assert_eq!(look(&reversed), expected, "seed {seed}: reverse order");

        let mut each = map.mesh.clone();
        all.iter().for_each(|&laid| _ = lay_one(&mut each, laid));
        assert_eq!(look(&each), expected, "seed {seed}: one edit each");

        let mut each_back = map.mesh.clone();
        back.iter()
            .for_each(|&laid| _ = lay_one(&mut each_back, laid));
        assert_eq!(
            look(&each_back),
            expected,
            "seed {seed}: one edit each, reversed"
        );

        // Ten more laid before them and lifted again, and ten more laid after
        // them, one at a time, and lifted again.
        let mut around = map.mesh.clone();
        let ids = lay_together(&mut around, &more);
        lay_together(&mut around, &back);
        lift_together(&mut around, &ids);
        assert_eq!(around.obstacle_count(), 30);
        assert_eq!(look(&around), expected, "seed {seed}: extras round them");

        let mut after = map.mesh.clone();
        lay_together(&mut after, &all);
        let ids: Vec<ObstacleId> = spare
            .iter()
            .map(|&laid| lay_one(&mut after, laid))
            .collect();
        for id in ids.into_iter().rev() {
            assert!(after.remove_obstacle(id));
        }
        assert_eq!(after.obstacle_count(), 30);
        assert_eq!(look(&after), expected, "seed {seed}: extras laid after");

        // The ranges matter: laid with none, the same shapes make other ground.
        let mut plain = map.mesh.clone();
        let flat: Vec<Laid> = obstacles
            .iter()
            .map(|laid| Laid {
                shape: laid.shape.clone(),
                kind: laid.kind,
                range: None,
            })
            .collect();
        lay_together(&mut plain, &flat.iter().collect::<Vec<_>>());
        changed_by_ranges += usize::from(look(&plain) != expected);

        cut += expected
            .0
            .iter()
            .filter(|&&(_, cost)| cost.is_none())
            .count();
        costly += expected
            .0
            .iter()
            .filter(|&&(_, cost)| cost.is_some_and(|cost| cost > 1_000))
            .count();
        walked += expected.1.iter().flatten().count();
        avoided += expected.1.iter().filter(|&&a| a == Some(false)).count();
    }
    assert!(
        changed_by_ranges >= 18,
        "{changed_by_ranges} seeds changed by the ranges"
    );
    assert!(cut > 250 && costly > 250, "{cut} cut, {costly} dear");
    assert!(
        walked > 1_500 && avoided > 50,
        "{walked} walks, {avoided} to avoided ground"
    );
}

/// Whether the rule lays an obstacle with the range `low..=high`, of a
/// rectangle with sides along the axes, on a polygon of a mesh whose polygons
/// are rectangles with sides along the axes too, worked out from the corners
/// of the part of the polygon under the shape: where the two overlap, a
/// rectangle.
fn rule_lays_a_rectangle(
    mesh: &NavMesh,
    poly: PolyId,
    shape: &[Point; 4],
    (low, high): (Coord, Coord),
) -> bool {
    let corners: Vec<Point> = mesh.corners(poly).collect();
    let (left, right) = (
        corners.iter().map(|c| c.x).min().unwrap().max(shape[0].x),
        corners.iter().map(|c| c.x).max().unwrap().min(shape[2].x),
    );
    let (bottom, top) = (
        corners.iter().map(|c| c.y).min().unwrap().max(shape[0].y),
        corners.iter().map(|c| c.y).max().unwrap().min(shape[2].y),
    );
    if left >= right || bottom >= top {
        return false;
    }
    let heights = [(left, bottom), (right, bottom), (right, top), (left, top)]
        .map(|(x, y)| height_at(mesh, poly, p(x, y)));
    heights.iter().min().unwrap() <= &high && heights.iter().max().unwrap() >= &low
}

#[test]
fn a_ranged_wall_is_laid_on_a_polygon_exactly_where_the_ground_under_it_reaches_the_range() {
    let (mut laid, mut missed) = (0, 0);
    let (mut laid_on_ramps, mut missed_on_ramps) = (0, 0);
    let (mut laid_on_decks, mut missed_on_decks) = (0, 0);
    for seed in 1..=20 {
        let map = BlockMap::new(seed);
        let bare = &map.mesh;
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        for trial in 0..30 {
            // Every other shape over a ramp, where the ground is not flat.
            let (x, y) = if trial % 2 == 0 {
                let ramp = map.ramps()[rng.below(map.ramps().len())];
                let foot = bare.corners(ramp).next().unwrap();
                (
                    foot.x - 3_000 + rng.below(8_000) as i32,
                    foot.y - 3_000 + rng.below(8_000) as i32,
                )
            } else {
                (rng.below(48_000) as i32, rng.below(40_000) as i32)
            };
            let (width, height) = (2 + rng.below(7_000) as i32, 2 + rng.below(7_000) as i32);
            let shape = [
                p(x, y),
                p(x + width, y),
                p(x + width, y + height),
                p(x, y + height),
            ];
            let range = range_on_a_block_map(&mut rng);
            let mut mesh = bare.clone();
            mesh.add_obstacle_between(&shape, ObstacleKind::Blocked, range.0, range.1)
                .unwrap();

            for _ in 0..12 {
                // A point strictly inside the shape, to the millimetre.
                let q = p(
                    x + 1 + rng.below(width as usize - 1) as i32,
                    y + 1 + rng.below(height as usize - 1) as i32,
                );
                let after = mesh.locate_all(q);
                for poly in bare.locate_all(q) {
                    let rule = rule_lays_a_rectangle(bare, poly, &shape, range);
                    assert_eq!(
                        !after.contains(&poly),
                        rule,
                        "seed {seed}, {shape:?} over {range:?}: polygon {poly:?} at {q:?}"
                    );
                    let on_a_ramp = map.ramps().contains(&poly);
                    let on_a_deck = !on_a_ramp && bare.height_at(Location { poly, point: q }) != 0;
                    match (rule, on_a_ramp, on_a_deck) {
                        (true, true, _) => laid_on_ramps += 1,
                        (false, true, _) => missed_on_ramps += 1,
                        (true, _, true) => laid_on_decks += 1,
                        (false, _, true) => missed_on_decks += 1,
                        _ => {}
                    }
                    if rule {
                        laid += 1;
                    } else {
                        missed += 1;
                    }
                }
            }
        }
    }
    assert!(
        laid > 1_500 && missed > 1_500,
        "{laid} laid, {missed} missed"
    );
    assert!(
        laid_on_ramps > 150 && missed_on_ramps > 150,
        "{laid_on_ramps} laid on ramps, {missed_on_ramps} missed"
    );
    assert!(
        laid_on_decks > 150 && missed_on_decks > 150,
        "{laid_on_decks} laid on decks, {missed_on_decks} missed"
    );
}

#[test]
fn on_a_mesh_with_no_heights_a_range_is_not_read() {
    let (mut cut, mut costly, mut found) = (0, 0, 0);
    for seed in 1..=10_u64 {
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let map = Map::random(&mut rng, 20, 14, 22);
        let (mut plain, mut ranged) = (map.navmesh(), map.navmesh());
        assert!(!plain.has_heights() && !ranged.has_heights());

        // Eighteen obstacles of the three kinds, each given a range: below 0,
        // above 0, or round it.
        let mut obstacles: Vec<Laid> = (0..18)
            .map(|_| random_laid(&mut rng, (20_000, 14_000), range_round_zero))
            .collect();
        for laid in &mut obstacles {
            laid.range.get_or_insert_with(|| range_round_zero(&mut rng));
        }
        let ranges: Vec<(Coord, Coord)> = obstacles.iter().flat_map(|laid| laid.range).collect();
        assert!(ranges.iter().any(|&(_, high)| high < 0));
        assert!(ranges.iter().any(|&(low, _)| low > 0));
        assert!(ranges.iter().any(|&(low, high)| low <= 0 && high >= 0));

        // One mesh gets them with `add_obstacle`, a copy of each with its
        // range laid in one edit on the other.
        for laid in &obstacles {
            plain.add_obstacle(&laid.shape, laid.kind).unwrap();
        }
        let mut edit = ranged.edit_obstacles();
        for laid in &obstacles {
            lay_in(&mut edit, laid);
        }
        drop(edit);

        let spots = places(&map.navmesh(), p(0, 0), p(20 * M, 14 * M), 700);
        let pairs = pairs_of(&spots, seed, 200);
        assert_eq!(
            ground(&ranged, &spots),
            ground(&plain, &spots),
            "seed {seed}"
        );
        let walks = routes(&ranged, &pairs);
        assert_eq!(walks, routes(&plain, &pairs), "seed {seed}");
        for _ in 0..40 {
            let (start, goal) = (
                p(rng.below(20_000) as i32, rng.below(14_000) as i32),
                p(rng.below(20_000) as i32, rng.below(14_000) as i32),
            );
            assert_eq!(
                ranged.find_path(start, goal, 1_500),
                plain.find_path(start, goal, 1_500),
                "seed {seed}"
            );
        }

        let after = ground(&ranged, &spots);
        cut += after.iter().filter(|&&(_, cost)| cost.is_none()).count();
        costly += after
            .iter()
            .filter(|&&(_, cost)| cost.is_some_and(|cost| cost > 1_000))
            .count();
        found += walks.iter().flatten().count();
    }
    assert!(cut > 600 && costly > 400, "{cut} cut, {costly} dear");
    assert!(found > 800, "{found} routes");
}

#[test]
fn a_range_that_is_the_wrong_way_round_is_refused_after_the_checks_of_add() {
    let (low, high) = (3_000, 0);
    let refused = Err(MeshError::HeightsOutOfOrder { low, high });
    // On a mesh with heights, and on one with none.
    let meshes = [
        (flyover(), the_crate(), p(0, -30 * M), p(60 * M, 36 * M)),
        (field(), rect(8, 8, 12, 12), p(0, 0), p(20 * M, 20 * M)),
    ];
    for (mut mesh, shape, from, to) in meshes {
        let spots = places(&mesh, from, to, 1_700);
        let before = ground(&mesh, &spots);
        assert_eq!(
            mesh.add_obstacle_between(&shape, ObstacleKind::Blocked, low, high),
            refused
        );
        assert_eq!(mesh.obstacle_count(), 0);
        assert_eq!(ground(&mesh, &spots), before);
        // Nothing was laid, and the next id is the one it would have been.
        let first = mesh
            .add_obstacle_between(&shape, ObstacleKind::Blocked, 0, 3_000)
            .unwrap();
        let mut fresh = if mesh.has_heights() {
            flyover()
        } else {
            field()
        };
        assert_eq!(
            first,
            fresh
                .add_obstacle_between(&shape, ObstacleKind::Blocked, 0, 3_000)
                .unwrap()
        );
        assert_eq!(mesh.obstacle_count(), 1);
        assert_ne!(ground(&mesh, &spots), before);
    }

    // Two heights the same are not the wrong way round.
    let mut mesh = flyover();
    assert!(
        mesh.add_obstacle_between(&the_crate(), ObstacleKind::Blocked, 7, 7)
            .is_ok()
    );
    // One apart, and the furthest apart.
    for (low, high) in [(1, 0), (0, -1), (i32::MAX, i32::MIN), (FLYOVER_DECK, 0)] {
        assert_eq!(
            mesh.add_obstacle_between(&the_crate(), ObstacleKind::Blocked, low, high),
            Err(MeshError::HeightsOutOfOrder { low, high })
        );
    }
    assert_eq!(mesh.obstacle_count(), 1);

    // The errors of `add` come first, in their order: the cost, the
    // coordinates, then the shape.
    let clockwise = [p(M, M), p(M, 2 * M), p(2 * M, 2 * M), p(2 * M, M)];
    let far = [p(0, 0), p(i32::MAX, 0), p(0, M)];
    let costly = ObstacleKind::Costly(999);
    let blocked = ObstacleKind::Blocked;
    let wrong = |mesh: &mut NavMesh, shape: &[Point], kind| {
        mesh.add_obstacle_between(shape, kind, low, high)
    };
    assert_eq!(
        wrong(&mut mesh, &far, costly),
        Err(MeshError::CostBelowOrdinary { cost: 999 })
    );
    assert_eq!(
        wrong(&mut mesh, &clockwise, costly),
        Err(MeshError::CostBelowOrdinary { cost: 999 })
    );
    assert_eq!(
        wrong(&mut mesh, &far, blocked),
        Err(MeshError::CoordinateOutOfRange { vertex: 1 })
    );
    assert_eq!(
        wrong(&mut mesh, &clockwise, blocked),
        Err(MeshError::NotCounterClockwise { polygon: 0 })
    );
    assert_eq!(
        wrong(&mut mesh, &clockwise[..2], blocked),
        Err(MeshError::TooFewCorners { polygon: 0 })
    );
    assert_eq!(wrong(&mut mesh, &the_crate(), blocked), refused);
    assert_eq!(mesh.obstacle_count(), 1);
    // With a range the right way round, the same errors as `add` gives.
    for (shape, kind) in [
        (&far[..], costly),
        (&clockwise[..], blocked),
        (&far[..], blocked),
    ] {
        assert_eq!(
            mesh.add_obstacle_between(shape, kind, 0, 3_000),
            mesh.add_obstacle(shape, kind)
        );
        assert!(mesh.add_obstacle(shape, kind).is_err());
    }
    assert_eq!(mesh.obstacle_count(), 1);

    // The line that says so.
    assert_eq!(
        MeshError::HeightsOutOfOrder { low, high }.to_string(),
        "the bottom 3000 of the range is above its top 0"
    );

    // In an edit, one that is refused leaves the others as they were.
    let mut mesh = flyover();
    let mut edit = mesh.edit_obstacles();
    edit.add(&rect(1, 1, 2, 2), ObstacleKind::Blocked).unwrap();
    assert_eq!(
        edit.add_between(&the_crate(), ObstacleKind::Blocked, 5, 4),
        Err(MeshError::HeightsOutOfOrder { low: 5, high: 4 })
    );
    edit.add_between(&the_crate(), ObstacleKind::Blocked, 0, 4)
        .unwrap();
    drop(edit);
    assert_eq!(mesh.obstacle_count(), 2);
    assert_eq!(mesh.locate_all(over_the_road()), [PolyId(8)]);
}

#[test]
fn an_obstacle_with_a_range_is_lifted_and_leaves_the_ground_as_it_was() {
    let (low, high) = (0, 3_000);
    let bare = flyover();
    let spots = places(&bare, p(0, -30 * M), p(60 * M, 36 * M), 1_700);
    let pairs = pairs_of(&spots, 9, 300);
    let (ground_before, routes_before) = (ground(&bare, &spots), routes(&bare, &pairs));

    // One at a time, with each kind and each range.
    let ranges = [
        (low, high),
        (FLYOVER_DECK, FLYOVER_DECK + 3_000),
        (0, FLYOVER_DECK),
        (7, 8),
    ];
    for (k, &(low, high)) in ranges.iter().enumerate() {
        for kind in [
            ObstacleKind::Blocked,
            ObstacleKind::Avoid,
            ObstacleKind::Costly(2_500),
        ] {
            let mut mesh = flyover();
            let shape = rect(26, 1, 34 + k as i32, 5);
            let id = mesh.add_obstacle_between(&shape, kind, low, high).unwrap();
            let laid =
                ground(&mesh, &spots) != ground_before || routes(&mesh, &pairs) != routes_before;
            // A range that misses both surfaces lays nothing to lift.
            assert_eq!(laid, (low, high) != (7, 8), "{kind:?} {low} to {high}");
            assert!(mesh.remove_obstacle(id));
            assert!(!mesh.remove_obstacle(id));
            assert_eq!(mesh.obstacle_count(), 0);
            assert_eq!(ground(&mesh, &spots), ground_before);
            assert_eq!(routes(&mesh, &pairs), routes_before);
        }
    }

    // Together, with plain ones among them, lifted together and a second time.
    let mut mesh = flyover();
    let mut edit = mesh.edit_obstacles();
    let ids = [
        edit.add_between(&the_crate(), ObstacleKind::Blocked, low, high)
            .unwrap(),
        edit.add(&rect(55, 8, 59, 28), ObstacleKind::Avoid).unwrap(),
        edit.add_between(
            &rect(28, 10, 32, 28),
            ObstacleKind::Costly(3_000),
            FLYOVER_DECK,
            FLYOVER_DECK,
        )
        .unwrap(),
        edit.add_between(&rect(54, 8, 60, 12), ObstacleKind::Blocked, 100, 900)
            .unwrap(),
    ];
    drop(edit);
    assert_ne!(ground(&mesh, &spots), ground_before);
    let mut edit = mesh.edit_obstacles();
    for &id in ids.iter().rev() {
        assert!(edit.remove(id));
    }
    for &id in &ids {
        assert!(!edit.remove(id));
    }
    drop(edit);
    assert_eq!(mesh.obstacle_count(), 0);
    assert_eq!(ground(&mesh, &spots), ground_before);
    assert_eq!(routes(&mesh, &pairs), routes_before);

    // On block maps: ranged obstacles of every kind, lifted in another order.
    for seed in 1..=5 {
        let map = BlockMap::new(seed);
        let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1);
        let obstacles: Vec<Laid> = (0..20)
            .map(|_| random_laid(&mut rng, (48_000, 40_000), range_on_a_block_map))
            .collect();
        let spots = places(&map.mesh, p(0, 0), p(48 * M, 40 * M), 1_700);
        let pairs = pairs_of(&spots, seed, 150);
        let (before, walks) = (ground(&map.mesh, &spots), routes(&map.mesh, &pairs));
        let mut mesh = map.mesh.clone();
        let ids = lay_together(&mut mesh, &obstacles.iter().collect::<Vec<_>>());
        assert_ne!(ground(&mesh, &spots), before, "seed {seed}");
        for &id in ids.iter().step_by(2).chain(ids.iter().skip(1).step_by(2)) {
            assert!(mesh.remove_obstacle(id));
            assert!(!mesh.remove_obstacle(id));
        }
        assert_eq!(mesh.obstacle_count(), 0);
        assert_eq!(ground(&mesh, &spots), before, "seed {seed}");
        assert_eq!(routes(&mesh, &pairs), walks, "seed {seed}");
    }
}
