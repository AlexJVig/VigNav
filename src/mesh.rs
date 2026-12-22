//! The navigation mesh: convex polygons joined along shared edges.
//!
//! One [`NavMesh`] is one walkable layer, typically the ground as one class
//! of unit sees it. A game with several unit classes keeps one mesh per
//! class. A mesh may also carry a height for each vertex, so that it can say
//! how high its ground is at a place. `locate_at`, `nearest_at` and
//! `nearest_reachable_at` take a height too, and choose the surface nearest to
//! it where one passes over another. Routes record heights, followers keep their
//! level, and an obstacle can be laid on the surfaces in a range of heights
//! only (see [`NavMesh::add_obstacle_between`]).

use std::fmt;
use std::ops::{Range, RangeInclusive};

use crate::geom::{COORD_LIMIT, Coord, Point, cross, dist_sq, dot};
use crate::live::{Live, ORDINARY_COST};

/// How far, in millimetres, a corner may dent inwards and still count as
/// convex.
///
/// A mesh converted from floating point carries about this much error:
/// rounding a vertex to the nearest millimetre moves it by up to √2/2 mm, and
/// its two neighbours can move the line between them by as much again.
pub const CONVEX_SLACK: i64 = 2;

/// Marks "no polygon" in the packed index arrays.
const NONE: u32 = u32::MAX;

/// Index of a polygon within its [`NavMesh`].
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct PolyId(pub u32);

impl PolyId {
    /// The id as an array index.
    pub const fn index(self) -> usize {
        self.0 as usize
    }
}

/// A point together with the polygon it is on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Location {
    /// The polygon.
    pub poly: PolyId,
    /// The point, inside the polygon or within a millimetre of its boundary.
    pub point: Point,
}

/// Why a set of polygons was rejected.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum MeshError {
    /// More vertices, polygons or edges than a `u32` can index.
    TooLarge,
    /// A vertex lies beyond [`COORD_LIMIT`].
    CoordinateOutOfRange {
        /// Index of the vertex.
        vertex: usize,
    },
    /// A polygon has fewer than three corners.
    TooFewCorners {
        /// Index of the polygon.
        polygon: usize,
    },
    /// A corner names a vertex that does not exist.
    VertexOutOfRange {
        /// Index of the polygon.
        polygon: usize,
        /// Which of its corners.
        corner: usize,
    },
    /// A polygon is wound clockwise or has no area.
    NotCounterClockwise {
        /// Index of the polygon.
        polygon: usize,
    },
    /// A corner sits at the same position as the corner before it.
    ZeroLengthEdge {
        /// Index of the polygon.
        polygon: usize,
        /// Which of its corners.
        corner: usize,
    },
    /// A corner dents inwards by more than [`CONVEX_SLACK`], or doubles back.
    NotConvex {
        /// Index of the polygon.
        polygon: usize,
        /// Which of its corners.
        corner: usize,
    },
    /// An edge is used by more than two polygons, or by two polygons running
    /// along it in the same direction.
    EdgeConflict {
        /// Index of one polygon using the edge.
        polygon: usize,
        /// Which of its edges; edge `i` runs from corner `i` to corner `i + 1`.
        edge: usize,
    },
    /// The neighbour lists do not match the polygons in number or length.
    LinkCountMismatch {
        /// Index of the first list that does not fit.
        polygon: usize,
    },
    /// A link names a missing polygon, the polygon itself, or a polygon that
    /// does not link back along the same edge.
    BadLink {
        /// Index of the polygon.
        polygon: usize,
        /// Which of its edges; edge `i` runs from corner `i` to corner `i + 1`.
        edge: usize,
    },
    /// A cost area costs less than [`ORDINARY_COST`]. Ground is never cheaper
    /// than ordinary ground, so nothing is laid.
    CostBelowOrdinary {
        /// The cost that was given.
        cost: u16,
    },
    /// There is not one height for each vertex.
    HeightCount {
        /// How many vertices there are.
        expected: usize,
        /// How many heights were given.
        given: usize,
    },
    /// A height lies beyond [`COORD_LIMIT`] in either direction.
    HeightOutOfRange {
        /// Index of the vertex.
        vertex: usize,
    },
    /// The bottom of an obstacle's range of heights is above its top. Nothing
    /// is laid.
    HeightsOutOfOrder {
        /// The bottom that was given, in millimetres.
        low: Coord,
        /// The top that was given, in millimetres.
        high: Coord,
    },
}

impl fmt::Display for MeshError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::TooLarge => write!(f, "mesh is too large to index with 32 bits"),
            Self::CoordinateOutOfRange { vertex } => {
                write!(f, "vertex {vertex} is beyond the coordinate limit")
            }
            Self::TooFewCorners { polygon } => {
                write!(f, "polygon {polygon} has fewer than three corners")
            }
            Self::VertexOutOfRange { polygon, corner } => {
                write!(
                    f,
                    "polygon {polygon} corner {corner} names a missing vertex"
                )
            }
            Self::NotCounterClockwise { polygon } => {
                write!(f, "polygon {polygon} is clockwise or has no area")
            }
            Self::ZeroLengthEdge { polygon, corner } => {
                write!(
                    f,
                    "polygon {polygon} corner {corner} repeats the corner before it"
                )
            }
            Self::NotConvex { polygon, corner } => {
                write!(f, "polygon {polygon} is not convex at corner {corner}")
            }
            Self::EdgeConflict { polygon, edge } => {
                write!(f, "polygon {polygon} edge {edge} is shared inconsistently")
            }
            Self::LinkCountMismatch { polygon } => {
                write!(f, "neighbour list {polygon} does not match its polygon")
            }
            Self::BadLink { polygon, edge } => {
                write!(
                    f,
                    "polygon {polygon} edge {edge} has a link that is not answered"
                )
            }
            Self::CostBelowOrdinary { cost } => {
                write!(f, "cost {cost} is below the ordinary cost {ORDINARY_COST}")
            }
            Self::HeightCount { expected, given } => {
                write!(f, "{given} heights given for {expected} vertices")
            }
            Self::HeightOutOfRange { vertex } => {
                write!(f, "the height of vertex {vertex} is beyond the limit")
            }
            Self::HeightsOutOfOrder { low, high } => {
                write!(f, "the bottom {low} of the range is above its top {high}")
            }
        }
    }
}

impl std::error::Error for MeshError {}

/// A set of convex polygons and the links between them.
///
/// Polygons are wound counter-clockwise. Edge `i` of a polygon runs from its
/// corner `i` to its corner `i + 1`, wrapping at the end. An edge either lies
/// on the outside of the mesh or links to exactly one polygon across it.
///
/// The polygons never change once the mesh is built. Obstacles are laid over
/// them (see [`NavMesh::add_obstacle`]); lookups and path queries see the
/// ground the obstacles leave.
///
/// A mesh may carry a height for each vertex (see
/// [`from_polygons_with_heights`](NavMesh::from_polygons_with_heights)) and
/// say how high its ground is at a place with [`height_at`](NavMesh::height_at).
#[derive(Clone, Debug)]
pub struct NavMesh {
    vertices: Vec<Point>,
    /// Height of each vertex, in millimetres, or empty for a mesh with no
    /// heights.
    heights: Vec<Coord>,
    /// Vertex each edge starts at. It ends where the polygon's next edge starts.
    edge_origin: Vec<u32>,
    /// Polygon across each edge, or `NONE` on the outside of the mesh.
    edge_neighbor: Vec<u32>,
    /// The same edge as the polygon across it holds it, or `NONE`.
    edge_twin: Vec<u32>,
    /// Polygon each edge belongs to.
    edge_poly: Vec<u32>,
    /// First edge of each polygon, then one past the last edge of all.
    first_edge: Vec<u32>,
    /// Connected group each polygon belongs to, ignoring obstacles.
    island: Vec<u32>,
    /// Bounding box of each polygon.
    boxes: Vec<(Point, Point)>,
    pub(crate) grid: Grid,
    pub(crate) live: Live,
}

impl NavMesh {
    /// Builds a mesh, linking polygons wherever two of them share an edge.
    ///
    /// Each polygon lists its corners as indices into `vertices`,
    /// counter-clockwise. Two edges are shared when they join the same two
    /// positions in opposite directions; the polygons need not use the same
    /// vertex indices.
    pub fn from_polygons<P: AsRef<[u32]>>(
        vertices: &[Point],
        polygons: &[P],
    ) -> Result<Self, MeshError> {
        Self::linking_shared_edges(vertices, None, polygons)
    }

    /// Builds a mesh like [`from_polygons`](NavMesh::from_polygons), with a
    /// height in millimetres for each vertex. `heights[v]` is the height of
    /// `vertices[v]`.
    ///
    /// Two edges are shared only when they join the same two positions in
    /// opposite directions and have the same height at each of the two ends.
    /// Two edges at the same positions with different heights are two
    /// separate edges: they are not linked, and they are not a conflict. So a
    /// deck can run exactly over a road, and the two join only where an edge
    /// meets an edge of its own height, as at a ramp.
    ///
    /// Besides the errors of `from_polygons`, this returns
    /// [`MeshError::HeightCount`] when there is not one height for each
    /// vertex, and [`MeshError::HeightOutOfRange`] for a height beyond
    /// [`COORD_LIMIT`]. Both are reported before anything else.
    pub fn from_polygons_with_heights<P: AsRef<[u32]>>(
        vertices: &[Point],
        heights: &[Coord],
        polygons: &[P],
    ) -> Result<Self, MeshError> {
        Self::linking_shared_edges(vertices, Some(heights), polygons)
    }

    /// Builds a mesh whose links are already known, as in a mesh exported
    /// from another tool.
    ///
    /// `neighbors[p][i]` is the polygon across edge `i` of polygon `p`, or
    /// `None` on the outside of the mesh. Every link must be answered by the
    /// other polygon along the same two positions.
    pub fn from_linked_polygons<P, N>(
        vertices: &[Point],
        polygons: &[P],
        neighbors: &[N],
    ) -> Result<Self, MeshError>
    where
        P: AsRef<[u32]>,
        N: AsRef<[Option<u32>]>,
    {
        Self::linking_as_given(vertices, None, polygons, neighbors)
    }

    /// Builds a mesh like [`from_linked_polygons`](NavMesh::from_linked_polygons),
    /// with a height in millimetres for each vertex, as
    /// [`from_polygons_with_heights`](NavMesh::from_polygons_with_heights)
    /// takes them.
    ///
    /// The links are kept as given. Heights are not compared across them, so
    /// a link may join two edges whose heights differ.
    pub fn from_linked_polygons_with_heights<P, N>(
        vertices: &[Point],
        heights: &[Coord],
        polygons: &[P],
        neighbors: &[N],
    ) -> Result<Self, MeshError>
    where
        P: AsRef<[u32]>,
        N: AsRef<[Option<u32>]>,
    {
        Self::linking_as_given(vertices, Some(heights), polygons, neighbors)
    }

    /// How many polygons the mesh has. Their ids run from zero.
    pub fn polygon_count(&self) -> usize {
        self.first_edge.len() - 1
    }

    /// The corners of a polygon, counter-clockwise.
    ///
    /// Panics if `poly` is not a polygon of this mesh.
    pub fn corners(&self, poly: PolyId) -> impl ExactSizeIterator<Item = Point> {
        self.edges_of(poly.index())
            .map(|edge| self.vertices[self.edge_origin[edge] as usize])
    }

    /// Whether the mesh carries a height for each vertex. A mesh built with
    /// [`from_polygons`](NavMesh::from_polygons) or
    /// [`from_linked_polygons`](NavMesh::from_linked_polygons) has none.
    pub fn has_heights(&self) -> bool {
        !self.heights.is_empty()
    }

    /// The heights of a polygon's corners, in millimetres, in the order of
    /// [`corners`](NavMesh::corners). All 0 for a mesh with no heights.
    ///
    /// Panics if `poly` is not a polygon of this mesh.
    pub fn corner_heights(&self, poly: PolyId) -> impl ExactSizeIterator<Item = Coord> {
        self.edges_of(poly.index())
            .map(|edge| self.height_of_vertex(self.edge_origin[edge]))
    }

    /// The height of the ground of polygon `at.poly` at `at.point`, in
    /// millimetres. It is 0 for a mesh with no heights.
    ///
    /// The height is exact at every corner. On an edge it comes from the two
    /// ends of that edge alone: it runs in a straight line from the height at
    /// one end to the height at the other. Two polygons that share an edge
    /// give the same height at every point of it. Inside the polygon it comes
    /// from a fan of triangles drawn from the polygon's first corner, each
    /// tilted to fit the heights of its three corners. A polygon that is not
    /// flat is taken to be that fan. A point outside the polygon, as a
    /// `Location` may be by a millimetre or two, is read from the triangle of
    /// the fan on its side, tilted on past its edge. The result is rounded to
    /// the nearest millimetre, and a half rounds up.
    ///
    /// The height is read from the polygon as built, never from the pieces
    /// that obstacles cut it into, so obstacles never change it. A point
    /// beyond [`COORD_LIMIT`] is read as the nearest point within it, and a
    /// height beyond the limit is cut to it.
    ///
    /// Panics if `at.poly` is not a polygon of this mesh.
    pub fn height_at(&self, at: Location) -> Coord {
        self.height_in(at.poly.index(), at.point)
    }

    /// The polygon across each edge of a polygon, in edge order.
    ///
    /// Panics if `poly` is not a polygon of this mesh.
    pub fn neighbors(&self, poly: PolyId) -> impl ExactSizeIterator<Item = Option<PolyId>> {
        self.edges_of(poly.index())
            .map(|edge| self.neighbor_across(edge).map(|other| PolyId(other as u32)))
    }

    /// The connected group a polygon belongs to in the mesh as built. With no
    /// obstacles, a path exists between two polygons exactly when they are in
    /// the same group. Obstacles are not taken into account.
    ///
    /// Panics if `poly` is not a polygon of this mesh.
    pub fn island(&self, poly: PolyId) -> u32 {
        self.island[poly.index()]
    }

    /// Whether `p` is inside a polygon or on its boundary. Obstacles are not
    /// taken into account; [`locate`](NavMesh::locate) is the test for
    /// ground a unit can stand on.
    ///
    /// Panics if `poly` is not a polygon of this mesh.
    pub fn contains(&self, poly: PolyId, p: Point) -> bool {
        p.in_range()
            && self.edges_of(poly.index()).all(|edge| {
                let (a, b) = self.edge_points(edge);
                cross(a, b, p) >= 0
            })
    }

    /// The polygon whose ground `p` is on. On a shared edge, where polygons
    /// overlap, and at a corner where polygons touch at that one point, this
    /// is the one with the lowest id; see [`locate_all`](NavMesh::locate_all).
    /// A point inside a blocking obstacle is on no polygon.
    ///
    /// Where polygons do not join at `p`, a unit standing there may be on
    /// another than this one: plan its route from its own [`Location`] with
    /// [`find_path_between`](NavMesh::find_path_between). Where one surface
    /// passes over another, such as a deck over a road, and the caller knows
    /// the height of the surface it means, use
    /// [`locate_at`](NavMesh::locate_at).
    pub fn locate(&self, p: Point) -> Option<PolyId> {
        self.piece_at(p).map(|(polygon, _)| PolyId(polygon))
    }

    /// The polygon whose ground `p` is on and whose ground there is nearest in
    /// height to `height`, in millimetres: the one a caller means by a point
    /// and a height, where one surface passes over another.
    ///
    /// The polygons to choose from are those that [`locate_all`](NavMesh::locate_all)
    /// lists, so ground under a blocking obstacle does not count. Each is
    /// judged by the difference between `height` and the height of its ground at
    /// `p` (see [`height_at`](NavMesh::height_at)); the least wins, and a tie
    /// goes to the lowest id. It is `None` where [`locate`](NavMesh::locate) is.
    ///
    /// A `height` beyond [`COORD_LIMIT`] is read as the limit. A mesh with no
    /// heights gives what `locate` gives, whatever the height.
    ///
    /// This does not allocate.
    pub fn locate_at(&self, p: Point, height: Coord) -> Option<PolyId> {
        if !self.has_heights() {
            return self.locate(p);
        }
        let cell = self.grid.cell_at(p)?;
        let asked = i64::from(asked_height(height));
        let mut best: Option<(i64, u32)> = None;
        // The grid lists polygons in ascending order, so keeping the first of
        // equal gaps keeps the lowest id.
        for &polygon in self.grid.polygons_in(cell) {
            let on = self.live.pieces[polygon as usize]
                .iter()
                .any(|piece| piece.contains(p));
            if !on {
                continue;
            }
            let gap = (i64::from(self.height_in(polygon as usize, p)) - asked).abs();
            if best.is_none_or(|(least, _)| gap < least) {
                best = Some((gap, polygon));
            }
        }
        best.map(|(_, polygon)| PolyId(polygon))
    }

    /// Every polygon whose ground `p` is on, in ascending order. There is
    /// more than one on a shared edge, wherever one surface passes over
    /// another, such as a bridge over a road, and at a corner where polygons
    /// touch at that one point, as across the corner where two walls meet.
    pub fn locate_all(&self, p: Point) -> Vec<PolyId> {
        let Some(cell) = self.grid.cell_at(p) else {
            return Vec::new();
        };
        let on = |&&polygon: &&u32| {
            self.live.pieces[polygon as usize]
                .iter()
                .any(|piece| piece.contains(p))
        };
        self.grid
            .polygons_in(cell)
            .iter()
            .filter(on)
            .map(|&polygon| PolyId(polygon))
            .collect()
    }

    /// The point of the mesh nearest to `p`, if one lies within `max_dist`
    /// millimetres. A point already on the mesh is returned unchanged, on the
    /// polygon [`locate`](NavMesh::locate) gives: where one surface passes
    /// over another that is the lowest id, whatever surface the caller means.
    /// For a mesh with heights, [`nearest_at`](NavMesh::nearest_at) takes the
    /// height of the surface.
    pub fn nearest(&self, p: Point, max_dist: Coord) -> Option<Location> {
        if let Some(poly) = self.locate(p) {
            return Some(Location { poly, point: p });
        }
        self.nearest_piece(p, max_dist, |_| true)
            .map(|((polygon, _), point)| Location {
                poly: PolyId(polygon),
                point,
            })
    }

    /// The point of the mesh nearest to `p` and to `height`, in millimetres,
    /// if one lies within `max_dist` millimetres of `p` on the plan: the twin
    /// of [`nearest`](NavMesh::nearest) for a mesh where one surface passes over
    /// another.
    ///
    /// Each piece of ground within `max_dist` of `p` on the plan has a point
    /// `q` that is nearest to `p` on the plan. The piece is judged by the
    /// square of the distance from `p` to `q`, plus the square of the
    /// difference between `height` and the height of its polygon's ground at
    /// `q` (see [`height_at`](NavMesh::height_at)). The least wins; a tie goes
    /// to the lowest polygon id, then to the lowest piece of it. So `max_dist`
    /// limits the distance on the plan alone, and the height chooses among
    /// what is within it.
    ///
    /// A point on the mesh is not returned unchanged for that alone, as
    /// `nearest` returns it. It is returned unchanged where it is on a polygon
    /// whose ground is at exactly `height` there. Where it is on a road, and
    /// a deck at `height` lies a millimetre away, the answer is the deck.
    ///
    /// A `height` beyond [`COORD_LIMIT`] is read as the limit. A mesh with no
    /// heights gives what `nearest` gives, whatever the height.
    pub fn nearest_at(&self, p: Point, height: Coord, max_dist: Coord) -> Option<Location> {
        if !self.has_heights() {
            return self.nearest(p, max_dist);
        }
        self.nearest_piece_at(p, asked_height(height), max_dist, |_| true)
            .map(|((polygon, _), point)| Location {
                poly: PolyId(polygon),
                point,
            })
    }

    /// The cost of the ground a route from `at` starts on, in thousandths of
    /// the ordinary price: [`ORDINARY_COST`] unless a cost area (see
    /// [`ObstacleKind::Costly`](crate::ObstacleKind::Costly)) lies over it,
    /// and the largest cost of the cost areas that do. Ground to be avoided
    /// has its cost too.
    ///
    /// The piece is found as [`find_path_between`](NavMesh::find_path_between)
    /// finds the start of a route: the polygon `at.poly`, and in it the piece
    /// that holds `at.point`, or is within rounding of it. On the border of
    /// two pieces the point is on both, and the answer is that of the piece
    /// the route code takes.
    ///
    /// `None` for a location on no piece: under a blocking obstacle, off the
    /// mesh, or with a polygon the mesh does not have. A route from there is
    /// `None` too.
    pub fn cost_at(&self, at: Location) -> Option<u16> {
        let node = self.piece_in(at.poly.index(), at.point)?;
        Some(self.live.piece(node).cost)
    }

    /// The edges of a polygon, as indices into the edge arrays.
    pub(crate) fn edges_of(&self, polygon: usize) -> Range<usize> {
        self.first_edge[polygon] as usize..self.first_edge[polygon + 1] as usize
    }

    /// Where an edge starts and ends.
    pub(crate) fn edge_points(&self, edge: usize) -> (Point, Point) {
        let next = self.next_edge(edge);
        (
            self.vertices[self.edge_origin[edge] as usize],
            self.vertices[self.edge_origin[next] as usize],
        )
    }

    /// The edge of the same polygon that starts where this one ends.
    fn next_edge(&self, edge: usize) -> usize {
        let range = self.edges_of(self.owner_of(edge));
        if edge + 1 == range.end {
            range.start
        } else {
            edge + 1
        }
    }

    /// The height of a vertex, 0 for a mesh with no heights.
    fn height_of_vertex(&self, vertex: u32) -> Coord {
        self.heights.get(vertex as usize).copied().unwrap_or(0)
    }

    /// The heights at the start and at the end of an edge.
    fn edge_heights(&self, edge: usize) -> (Coord, Coord) {
        let next = self.next_edge(edge);
        (
            self.height_of_vertex(self.edge_origin[edge]),
            self.height_of_vertex(self.edge_origin[next]),
        )
    }

    /// The height of the ground of a polygon at `p`; see
    /// [`height_at`](NavMesh::height_at).
    pub(crate) fn height_in(&self, polygon: usize, p: Point) -> Coord {
        // Look the polygon up first, so that a bad id panics on every mesh.
        let edges = self.edges_of(polygon);
        if self.heights.is_empty() {
            return 0;
        }
        let limit = COORD_LIMIT;
        let p = Point::new(p.x.clamp(-limit, limit), p.y.clamp(-limit, limit));
        let n = edges.len();
        let corner = |i: usize| {
            let vertex = self.edge_origin[edges.start + i % n] as usize;
            (self.vertices[vertex], i128::from(self.heights[vertex]))
        };

        // On an edge, the height comes from its two ends. Take them in the
        // order of `Point`, so that the polygon on the other side of a shared
        // edge works out the same number.
        for i in 0..n {
            let ((a, h_a), (b, h_b)) = (corner(i), corner(i + 1));
            if cross(a, b, p) == 0 && (0..=dist_sq(a, b)).contains(&dot(a, b, p)) {
                let ((lo, h_lo), (hi, h_hi)) = if a < b {
                    ((a, h_a), (b, h_b))
                } else {
                    ((b, h_b), (a, h_a))
                };
                let along = i128::from(dot(lo, hi, p));
                let rise = rounded_div((h_hi - h_lo) * along, i128::from(dist_sq(lo, hi)));
                return within_limit(h_lo + rise);
            }
        }

        // Otherwise, the fan of triangles from corner 0. Take the first
        // triangle whose far side `p` is not beyond, or the last one. A
        // triangle with no area cannot hold a height, so skip it. The polygon
        // has area, so one triangle is left.
        let (c0, h0) = corner(0);
        let mut chosen = 1;
        for i in 1..n - 1 {
            let (ci, cj) = (corner(i).0, corner(i + 1).0);
            if cross(c0, ci, cj) == 0 {
                continue;
            }
            chosen = i;
            if cross(c0, cj, p) <= 0 {
                break;
            }
        }
        let ((ci, h_i), (cj, h_j)) = (corner(chosen), corner(chosen + 1));
        let area = i128::from(cross(c0, ci, cj));
        let weighted = i128::from(cross(ci, cj, p)) * h0
            + i128::from(cross(cj, c0, p)) * h_i
            + i128::from(cross(c0, ci, p)) * h_j;
        within_limit(rounded_div(weighted, area))
    }

    /// The square of the difference between the height of the ground of a
    /// polygon at `p` and `asked`, the height a caller asked for, already cut
    /// to [`COORD_LIMIT`] by [`asked_height`].
    ///
    /// It fits an `i64` with room to spare. The ground is within the limit
    /// (see [`height_in`](NavMesh::height_in)) and so is `asked`, so the
    /// difference is at most 2^30 and its square at most 2^60. The squared
    /// distance on the plan between two points within the limit is at most
    /// 2 · (2^30)² = 2^61, so the two together are at most 3 · 2^60, which is
    /// less than `i64::MAX`, nearly 2^63.
    pub(crate) fn height_gap_sq(&self, polygon: usize, p: Point, asked: Coord) -> i64 {
        let gap = i64::from(self.height_in(polygon, p)) - i64::from(asked);
        gap * gap
    }

    /// The polygon across an edge.
    pub(crate) fn neighbor_across(&self, edge: usize) -> Option<usize> {
        let other = self.edge_neighbor[edge];
        (other != NONE).then_some(other as usize)
    }

    /// The polygon an edge belongs to.
    pub(crate) fn owner_of(&self, edge: usize) -> usize {
        self.edge_poly[edge] as usize
    }

    /// The same edge as held by the polygon across it.
    pub(crate) fn twin_of(&self, edge: usize) -> Option<usize> {
        let twin = self.edge_twin[edge];
        (twin != NONE).then_some(twin as usize)
    }

    /// The bounding box of a polygon.
    pub(crate) fn box_of(&self, polygon: usize) -> (Point, Point) {
        self.boxes[polygon]
    }

    /// Builds the mesh of [`from_polygons`](NavMesh::from_polygons) and its
    /// `_with_heights` form, which passes the heights.
    fn linking_shared_edges<P: AsRef<[u32]>>(
        vertices: &[Point],
        heights: Option<&[Coord]>,
        polygons: &[P],
    ) -> Result<Self, MeshError> {
        let mut mesh = Self::unlinked(vertices, heights, polygons)?;
        mesh.link_shared_edges()?;
        Ok(mesh.finished())
    }

    /// Builds the mesh of [`from_linked_polygons`](NavMesh::from_linked_polygons)
    /// and its `_with_heights` form, which passes the heights.
    fn linking_as_given<P, N>(
        vertices: &[Point],
        heights: Option<&[Coord]>,
        polygons: &[P],
        neighbors: &[N],
    ) -> Result<Self, MeshError>
    where
        P: AsRef<[u32]>,
        N: AsRef<[Option<u32>]>,
    {
        let mut mesh = Self::unlinked(vertices, heights, polygons)?;
        mesh.link_as_given(neighbors)?;
        Ok(mesh.finished())
    }

    /// Checks every polygon and stores its edges, with no links yet. `heights`
    /// is `None` for a mesh with no heights.
    fn unlinked<P: AsRef<[u32]>>(
        vertices: &[Point],
        heights: Option<&[Coord]>,
        polygons: &[P],
    ) -> Result<Self, MeshError> {
        if let Some(heights) = heights {
            if heights.len() != vertices.len() {
                return Err(MeshError::HeightCount {
                    expected: vertices.len(),
                    given: heights.len(),
                });
            }
            let limit = COORD_LIMIT.unsigned_abs();
            if let Some(vertex) = heights.iter().position(|h| h.unsigned_abs() > limit) {
                return Err(MeshError::HeightOutOfRange { vertex });
            }
        }
        if let Some(vertex) = vertices.iter().position(|v| !v.in_range()) {
            return Err(MeshError::CoordinateOutOfRange { vertex });
        }
        let edge_total: usize = polygons.iter().map(|p| p.as_ref().len()).sum();
        let limit = NONE as usize;
        if vertices.len() >= limit || polygons.len() >= limit || edge_total >= limit {
            return Err(MeshError::TooLarge);
        }
        let mut mesh = Self {
            vertices: vertices.to_vec(),
            heights: heights.map(<[Coord]>::to_vec).unwrap_or_default(),
            edge_origin: Vec::with_capacity(edge_total),
            edge_neighbor: vec![NONE; edge_total],
            edge_twin: vec![NONE; edge_total],
            edge_poly: Vec::with_capacity(edge_total),
            first_edge: Vec::with_capacity(polygons.len() + 1),
            island: Vec::new(),
            boxes: Vec::new(),
            grid: Grid::default(),
            live: Live::default(),
        };
        for (polygon, corners) in polygons.iter().enumerate() {
            let corners = corners.as_ref();
            check_polygon(vertices, polygon, corners)?;
            mesh.first_edge.push(mesh.edge_origin.len() as u32);
            mesh.edge_origin.extend_from_slice(corners);
            mesh.edge_poly
                .extend(std::iter::repeat_n(polygon as u32, corners.len()));
        }
        mesh.first_edge.push(mesh.edge_origin.len() as u32);
        Ok(mesh)
    }

    /// Links every pair of edges that join the same two positions, at the same
    /// two heights where the mesh has heights.
    fn link_shared_edges(&mut self) -> Result<(), MeshError> {
        // Key each edge by its endpoints, each with its height, in sorted
        // order, so that the two sides of a shared edge sort next to each
        // other. A mesh with no heights has height 0 everywhere.
        let mut keyed: Vec<(Point, Coord, Point, Coord, usize)> = (0..self.edge_origin.len())
            .map(|edge| {
                let ((a, b), (h_a, h_b)) = (self.edge_points(edge), self.edge_heights(edge));
                if a <= b {
                    (a, h_a, b, h_b, edge)
                } else {
                    (b, h_b, a, h_a, edge)
                }
            })
            .collect();
        keyed.sort_unstable();
        for group in keyed.chunk_by(|l, r| (l.0, l.1, l.2, l.3) == (r.0, r.1, r.2, r.3)) {
            match *group {
                [_] => {}
                [(.., e), (.., f)]
                    if self.owner_of(e) != self.owner_of(f)
                        && self.edge_points(e).0 != self.edge_points(f).0 =>
                {
                    self.edge_neighbor[e] = self.edge_poly[f];
                    self.edge_neighbor[f] = self.edge_poly[e];
                    self.edge_twin[e] = f as u32;
                    self.edge_twin[f] = e as u32;
                }
                _ => {
                    let edge = group[0].4;
                    let polygon = self.owner_of(edge);
                    let edge = edge - self.edges_of(polygon).start;
                    return Err(MeshError::EdgeConflict { polygon, edge });
                }
            }
        }
        Ok(())
    }

    /// Stores the caller's links after checking each is answered. Heights are
    /// not compared: a given link is kept as given.
    fn link_as_given<N: AsRef<[Option<u32>]>>(&mut self, neighbors: &[N]) -> Result<(), MeshError> {
        let count = self.polygon_count();
        if neighbors.len() != count {
            return Err(MeshError::LinkCountMismatch {
                polygon: neighbors.len().min(count),
            });
        }
        for (polygon, links) in neighbors.iter().enumerate() {
            let (links, edges) = (links.as_ref(), self.edges_of(polygon));
            if links.len() != edges.len() {
                return Err(MeshError::LinkCountMismatch { polygon });
            }
            for (edge, link) in links.iter().enumerate() {
                let Some(other) = *link else { continue };
                if other as usize >= count || other as usize == polygon {
                    return Err(MeshError::BadLink { polygon, edge });
                }
                self.edge_neighbor[edges.start + edge] = other;
            }
        }
        for edge in 0..self.edge_origin.len() {
            let Some(other) = self.neighbor_across(edge) else {
                continue;
            };
            let (a, b) = self.edge_points(edge);
            let polygon = self.owner_of(edge);
            let answer = self.edges_of(other).find(|&back| {
                self.neighbor_across(back) == Some(polygon) && self.edge_points(back) == (b, a)
            });
            let Some(back) = answer else {
                let edge = edge - self.edges_of(polygon).start;
                return Err(MeshError::BadLink { polygon, edge });
            };
            self.edge_twin[edge] = back as u32;
        }
        Ok(())
    }

    /// Derives the islands, the lookup grid and the live ground once the
    /// links are in place.
    fn finished(mut self) -> Self {
        let count = self.polygon_count();
        self.island = vec![NONE; count];
        let mut islands = 0;
        let mut pending = Vec::new();
        for seed in 0..count {
            if self.island[seed] != NONE {
                continue;
            }
            self.island[seed] = islands;
            pending.push(seed);
            while let Some(polygon) = pending.pop() {
                for edge in self.edges_of(polygon) {
                    if let Some(next) = self.neighbor_across(edge)
                        && self.island[next] == NONE
                    {
                        self.island[next] = islands;
                        pending.push(next);
                    }
                }
            }
            islands += 1;
        }
        self.boxes = (0..count).map(|p| self.bounding_box(p)).collect();
        self.grid = Grid::new(&self.boxes);
        self.start_live();
        self
    }

    fn bounding_box(&self, polygon: usize) -> (Point, Point) {
        let first = self.vertices[self.edge_origin[self.edges_of(polygon).start] as usize];
        self.corners(PolyId(polygon as u32))
            .fold((first, first), |(lo, hi), p| {
                (
                    Point::new(lo.x.min(p.x), lo.y.min(p.y)),
                    Point::new(hi.x.max(p.x), hi.y.max(p.y)),
                )
            })
    }
}

/// `num / den` rounded to the nearest integer, a half rounding up. `den` is
/// not zero, and may be negative.
fn rounded_div(num: i128, den: i128) -> i128 {
    let (num, den) = if den < 0 { (-num, -den) } else { (num, den) };
    (2 * num + den).div_euclid(2 * den)
}

/// A height cut to [`COORD_LIMIT`] in either direction. Only a point outside
/// its polygon can be read as a height beyond it.
fn within_limit(height: i128) -> Coord {
    height.clamp(-i128::from(COORD_LIMIT), i128::from(COORD_LIMIT)) as Coord
}

/// The height a caller asks for, cut to [`COORD_LIMIT`] in either direction,
/// as the heights of a mesh are. It may be any `i32`; the squares of the
/// differences from the ground are then at most 2^60.
pub(crate) fn asked_height(height: Coord) -> Coord {
    height.clamp(-COORD_LIMIT, COORD_LIMIT)
}

/// Checks one polygon's corner list against the rules in [`MeshError`].
pub(crate) fn check_polygon(
    vertices: &[Point],
    polygon: usize,
    corners: &[u32],
) -> Result<(), MeshError> {
    let n = corners.len();
    if n < 3 {
        return Err(MeshError::TooFewCorners { polygon });
    }
    if let Some(corner) = corners.iter().position(|&v| v as usize >= vertices.len()) {
        return Err(MeshError::VertexOutOfRange { polygon, corner });
    }
    let at = |i: usize| vertices[corners[i % n] as usize];
    let doubled_area: i128 = (1..n - 1)
        .map(|i| i128::from(cross(at(0), at(i), at(i + 1))))
        .sum();
    if doubled_area <= 0 {
        return Err(MeshError::NotCounterClockwise { polygon });
    }
    if let Some(corner) = (0..n).find(|&corner| at(corner + n - 1) == at(corner)) {
        return Err(MeshError::ZeroLengthEdge { polygon, corner });
    }
    let dented =
        |&corner: &usize| !turns_left_within_slack(at(corner + n - 1), at(corner), at(corner + 1));
    if let Some(corner) = (0..n).find(dented) {
        return Err(MeshError::NotConvex { polygon, corner });
    }
    Ok(())
}

/// Whether the corner `b`, between `a` and `c`, is convex up to
/// [`CONVEX_SLACK`].
fn turns_left_within_slack(a: Point, b: Point, c: Point) -> bool {
    let turn = cross(a, b, c);
    if turn > 0 {
        return true;
    }
    if turn == 0 {
        // Collinear: fine while the boundary keeps going forwards.
        let forwards = (i64::from(b.x) - i64::from(a.x)) * (i64::from(c.x) - i64::from(b.x))
            + (i64::from(b.y) - i64::from(a.y)) * (i64::from(c.y) - i64::from(b.y));
        return forwards > 0;
    }
    // A dent: `b` may sit at most CONVEX_SLACK inside the line a-c. Its
    // distance from that line is |turn| / |ac|; compare the squares.
    let turn = i128::from(turn);
    turn * turn <= i128::from(CONVEX_SLACK * CONVEX_SLACK) * i128::from(dist_sq(a, c))
}

/// A uniform grid over the mesh. Each cell lists the polygons whose bounding
/// box touches it, in ascending order.
#[derive(Clone, Debug, Default)]
pub(crate) struct Grid {
    min: Point,
    max: Point,
    /// Side of a cell, in millimetres.
    pub(crate) cell: i64,
    pub(crate) cols: i64,
    pub(crate) rows: i64,
    /// Where each cell's polygons start in `items`, plus the total at the end.
    starts: Vec<usize>,
    items: Vec<u32>,
}

impl Grid {
    fn new(boxes: &[(Point, Point)]) -> Self {
        let Some(&(mut min, mut max)) = boxes.first() else {
            return Self::default();
        };
        for &(lo, hi) in boxes {
            min = Point::new(min.x.min(lo.x), min.y.min(lo.y));
            max = Point::new(max.x.max(hi.x), max.y.max(hi.y));
        }
        let width = i64::from(max.x) - i64::from(min.x) + 1;
        let height = i64::from(max.y) - i64::from(min.y) + 1;
        let count = boxes.len() as i64;
        // Aim for about one polygon per cell. A long thin mesh would need far
        // more cells than polygons at that size, so grow the cell until the
        // grid is of the same order as the mesh.
        let dims = |cell: i64| ((width + cell - 1) / cell, (height + cell - 1) / cell);
        let mut cell = (width * height / count).isqrt().max(1);
        while dims(cell).0 * dims(cell).1 > 4 * count + 16 {
            cell *= 2;
        }
        let (cols, rows) = dims(cell);
        let cells = (cols * rows) as usize;
        let mut grid = Self {
            min,
            max,
            cell,
            cols,
            rows,
            starts: vec![0; cells + 1],
            items: Vec::new(),
        };

        // Count each cell's polygons, turn the counts into offsets, then fill.
        let corners = |p: Point| (i64::from(p.x), i64::from(p.y));
        for &(lo, hi) in boxes {
            let (cols_hit, rows_hit) = grid.span(corners(lo), corners(hi));
            for row in rows_hit {
                for col in cols_hit.clone() {
                    grid.starts[(row * cols + col) as usize + 1] += 1;
                }
            }
        }
        for index in 0..cells {
            grid.starts[index + 1] += grid.starts[index];
        }
        grid.items = vec![0; grid.starts[cells]];
        let mut next = grid.starts.clone();
        for (polygon, &(lo, hi)) in boxes.iter().enumerate() {
            let (cols_hit, rows_hit) = grid.span(corners(lo), corners(hi));
            for row in rows_hit {
                for col in cols_hit.clone() {
                    let index = (row * cols + col) as usize;
                    grid.items[next[index]] = polygon as u32;
                    next[index] += 1;
                }
            }
        }
        grid
    }

    /// The columns and rows touched by the box `lo`..=`hi`, clamped to the
    /// grid. The grid must not be empty.
    pub(crate) fn span(
        &self,
        lo: (i64, i64),
        hi: (i64, i64),
    ) -> (RangeInclusive<i64>, RangeInclusive<i64>) {
        let col = |x: i64| ((x - i64::from(self.min.x)) / self.cell).clamp(0, self.cols - 1);
        let row = |y: i64| ((y - i64::from(self.min.y)) / self.cell).clamp(0, self.rows - 1);
        (col(lo.0)..=col(hi.0), row(lo.1)..=row(hi.1))
    }

    /// The cell holding `p`, if `p` is within the grid.
    pub(crate) fn cell_at(&self, p: Point) -> Option<usize> {
        let inside = self.cols > 0
            && (self.min.x..=self.max.x).contains(&p.x)
            && (self.min.y..=self.max.y).contains(&p.y);
        inside.then(|| {
            let col = (i64::from(p.x) - i64::from(self.min.x)) / self.cell;
            let row = (i64::from(p.y) - i64::from(self.min.y)) / self.cell;
            (row * self.cols + col) as usize
        })
    }

    pub(crate) fn polygons_in(&self, cell: usize) -> &[u32] {
        &self.items[self.starts[cell]..self.starts[cell + 1]]
    }
}
