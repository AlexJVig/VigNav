//! The live ground: each polygon as the obstacles on it currently leave it.
//!
//! Obstacles never change the polygons a mesh was built from. Each polygon
//! instead keeps a list of *pieces*: the convex parts of it that are left
//! once every obstacle touching it has been cut out. A polygon with nothing
//! on it has one piece, itself. Lookups and path queries run over pieces.
//!
//! Adding or removing an obstacle re-cuts only the polygons it touches and
//! re-links only those and their neighbours. The islands are brought up to
//! date from those polygons too, unless one may have split, joined another,
//! appeared or gone: then every piece is numbered again.
//!
//! A cost area cuts the polygons as any obstacle does, but the part under it
//! stays ground, and each piece carries the cost of the ground it is.
//!
//! The corners of pieces are rounded to the millimetre, and a later cut
//! crosses the rounded edges. Where two walls meet at a point, that alone can
//! open a way between them, so near such a point corners are worked out from
//! the true lines instead: see `Meetings`.

use std::cmp::Ordering;
use std::collections::BTreeMap;

use crate::geom::{
    COORD_LIMIT, Coord, Point, closest_on_segment, cross, dist_sq, dot, near_segment, split_point,
};
use crate::mesh::{CONVEX_SLACK, MeshError, NavMesh, check_polygon};

/// The cost of ordinary ground, in thousandths of the ordinary price: 1000, so
/// the ordinary price itself. Ground that no cost area lies over costs this,
/// and a cost area (see [`ObstacleKind::Costly`]) may not cost less.
pub const ORDINARY_COST: u16 = 1000;

/// Marks a piece that belongs to no island.
pub(crate) const NO_ISLAND: u32 = u32::MAX;

/// A piece, named by its polygon and its place in that polygon's list.
pub(crate) type Node = (u32, u32);

/// What an obstacle does to the ground it covers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ObstacleKind {
    /// Nothing may stand on or cross the ground: a building, a wall, a rock.
    Blocked,
    /// Routes may not enter the ground, but one that starts on it may leave,
    /// and a goal on it is moved to its edge: a unit standing still.
    Avoid,
    /// The ground stays walkable but costs more to cross. The number is the
    /// price of the ground in thousandths of the ordinary price:
    /// [`ORDINARY_COST`] (1000) is ordinary, 2000 makes each metre count as
    /// two, and the top is 65 535. A number below [`ORDINARY_COST`] is
    /// refused. Where cost areas overlap, the largest cost wins, whichever was
    /// laid first.
    ///
    /// A cost area over ground to be avoided leaves it avoided, and an
    /// [`Avoid`](ObstacleKind::Avoid) obstacle over a cost area leaves its
    /// cost: where both lie, the ground is avoided and costs more. Under a
    /// [`Blocked`](ObstacleKind::Blocked) obstacle the ground is off the mesh.
    ///
    /// The cost is read back with [`NavMesh::cost_at`]. Routes pay it (see
    /// [`NavMesh::find_path`]): a route goes round a cost area where that is
    /// cheaper than crossing it, takes a straight shortcut only over ground
    /// that costs the ordinary price, and reaches a goal inside one where it
    /// is, without moving it. Costs choose the way a route goes and do not
    /// bend it. A [`Follow`](crate::Follow) keeps to what its route chose: it
    /// skips a corner, or passes one by sight, only by a straight walk that
    /// never steps onto ground that costs more than the ground it steps from.
    /// A unit on ordinary ground cuts only over ordinary ground; a unit inside
    /// a cost area cuts across all of it and out onto cheaper ground, but not
    /// into ground that costs more. Nothing else reads the cost: straight walks
    /// such as
    /// [`line_of_sight`](NavMesh::line_of_sight) and [`cast`](NavMesh::cast),
    /// a unit's moves, its steering, the spots of a group and a unit going home
    /// treat the ground as ordinary, so a cost area never stops a unit.
    Costly(u16),
}

/// Names an obstacle on the mesh it was added to. Ids are handed out in
/// order and never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct ObstacleId(u32);

#[derive(Clone, Debug)]
struct Obstacle {
    corners: Vec<Point>,
    kind: ObstacleKind,
    lo: Point,
    hi: Point,
    /// The polygons it is laid on: those its bounding box touches and, for an
    /// obstacle with a range on a mesh with heights, whose ground under the
    /// shape is in the range.
    polygons: Vec<u32>,
}

/// How near two edges must be, in millimetres, to be taken for one line cut
/// twice. Two sides within a millimetre of each other can be cut to corners
/// that are [`CONVEX_SLACK`] apart, since each corner is rounded.
const RUN: i128 = CONVEX_SLACK as i128;

/// The shortest stretch of such a pair that is opened, in millimetres. Edges
/// that only cross or touch at a corner share less.
const SHORTEST_JOIN: i64 = 4;

/// Where an edge of a piece came from. Edges with the same tag lie on the
/// same straight line, which is how pieces are matched up again.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
enum Tag {
    /// Part of this edge of the polygon, by its index in the mesh.
    Base(u32),
    /// Part of the cut along this edge of this obstacle.
    Cut(u32, u32),
}

/// An opening from one piece into another: the stretch of boundary they
/// share, from its start to its end as the first piece winds.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Link {
    pub(crate) to: Node,
    pub(crate) from: Point,
    pub(crate) until: Point,
    /// Whether the piece it opens onto is ground to be avoided. Kept here
    /// so that a search need not look at the piece to find out.
    pub(crate) avoid: bool,
    /// The cost of the piece it opens onto, kept here as `avoid` is.
    pub(crate) cost: u16,
}

impl Link {
    /// An opening onto `piece`, which is at `to`.
    fn onto(to: Node, piece: &Piece, from: Point, until: Point) -> Self {
        Self {
            to,
            from,
            until,
            avoid: piece.avoid,
            cost: piece.cost,
        }
    }
}

#[derive(Clone, Debug)]
pub(crate) struct Piece {
    pub(crate) corners: Vec<Point>,
    tags: Vec<Tag>,
    pub(crate) links: Vec<Link>,
    /// Inside an [`ObstacleKind::Avoid`] obstacle.
    pub(crate) avoid: bool,
    /// The price of the ground in thousandths of the ordinary price:
    /// [`ORDINARY_COST`], or the largest cost of the cost areas it is inside.
    pub(crate) cost: u16,
    /// The connected group of ordinary ground this piece is in.
    pub(crate) island: u32,
    lo: Point,
    hi: Point,
}

impl Piece {
    fn new(corners: Vec<Point>, tags: Vec<Tag>, avoid: bool, cost: u16) -> Self {
        let (mut lo, mut hi) = (corners[0], corners[0]);
        for p in &corners {
            lo = Point::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Point::new(hi.x.max(p.x), hi.y.max(p.y));
        }
        Self {
            corners,
            tags,
            links: Vec::new(),
            avoid,
            cost,
            island: NO_ISLAND,
            lo,
            hi,
        }
    }

    fn edge(&self, i: usize) -> (Point, Point) {
        (self.corners[i], self.corners[(i + 1) % self.corners.len()])
    }

    /// Whether `p` is inside the piece or on its boundary.
    pub(crate) fn contains(&self, p: Point) -> bool {
        (self.lo.x..=self.hi.x).contains(&p.x)
            && (self.lo.y..=self.hi.y).contains(&p.y)
            && (0..self.corners.len()).all(|i| {
                let (a, b) = self.edge(i);
                cross(a, b, p) >= 0
            })
    }

    /// The point of the piece nearest to `p`.
    pub(crate) fn closest_point(&self, p: Point) -> Point {
        if self.contains(p) {
            return p;
        }
        (0..self.corners.len())
            .map(|i| {
                let (a, b) = self.edge(i);
                closest_on_segment(p, a, b)
            })
            .min_by_key(|&q| dist_sq(p, q))
            .expect("a piece has at least three edges")
    }
}

/// The pieces of every polygon and the obstacles that shaped them.
#[derive(Clone, Debug, Default)]
pub(crate) struct Live {
    pub(crate) pieces: Vec<Vec<Piece>>,
    /// The number of pieces before each polygon's, then the total.
    pub(crate) first: Vec<u32>,
    obstacles: BTreeMap<u32, Obstacle>,
    next_id: u32,
    /// The obstacles touching each polygon, in ascending order.
    on_polygon: Vec<Vec<u32>>,
    /// Polygons whose obstacles changed since they were last cut.
    dirty: Vec<u32>,
    /// The lowest piece of each island. Islands are numbered in the order of
    /// their lowest pieces, so the numbers depend only on the ground.
    lowest: Vec<Node>,
    /// How many times every island has been numbered afresh.
    #[cfg(test)]
    fresh_counts: usize,
}

impl Live {
    pub(crate) fn piece(&self, node: Node) -> &Piece {
        &self.pieces[node.0 as usize][node.1 as usize]
    }

    /// The place of a piece in an array with one entry per piece.
    pub(crate) fn slot(&self, node: Node) -> usize {
        (self.first[node.0 as usize] + node.1) as usize
    }

    /// How many pieces there are in all.
    pub(crate) fn total(&self) -> usize {
        self.first.last().map_or(0, |&total| total as usize)
    }

    /// Numbers the connected groups of ordinary ground afresh. Avoided
    /// ground is in none: a route may leave it but not cross it. Ground that
    /// costs more is ordinary ground, and joins and splits nothing.
    fn number_islands(&mut self) {
        self.first.clear();
        let mut total = 0;
        for pieces in &self.pieces {
            self.first.push(total);
            total += pieces.len() as u32;
        }
        self.first.push(total);
        let (islands, lowest) = self.count_islands();
        for (polygon, pieces) in self.pieces.iter_mut().enumerate() {
            let first = self.first[polygon] as usize;
            for (piece, &island) in pieces.iter_mut().zip(&islands[first..]) {
                piece.island = island;
            }
        }
        self.lowest = lowest;
        #[cfg(test)]
        {
            self.fresh_counts += 1;
        }
    }

    /// The island of every piece, by slot, and the lowest piece of each
    /// island, worked out from nothing but the pieces and their links.
    fn count_islands(&self) -> (Vec<u32>, Vec<Node>) {
        let mut islands = vec![NO_ISLAND; self.total()];
        let mut lowest = Vec::new();
        let mut pending = Vec::new();
        for (polygon, pieces) in self.pieces.iter().enumerate() {
            for (i, seed) in pieces.iter().enumerate() {
                let node = (polygon as u32, i as u32);
                if seed.avoid || islands[self.slot(node)] != NO_ISLAND {
                    continue;
                }
                let island = lowest.len() as u32;
                islands[self.slot(node)] = island;
                lowest.push(node);
                pending.push(node);
                while let Some(node) = pending.pop() {
                    for link in &self.piece(node).links {
                        let slot = self.slot(link.to);
                        if !self.piece(link.to).avoid && islands[slot] == NO_ISLAND {
                            islands[slot] = island;
                            pending.push(link.to);
                        }
                    }
                }
            }
        }
        (islands, lowest)
    }

    /// Whether the islands are as numbering them afresh would leave them.
    fn islands_are_fresh(&self) -> bool {
        if self.first.len() != self.pieces.len() + 1 {
            return false;
        }
        let mut total = 0;
        for (polygon, pieces) in self.pieces.iter().enumerate() {
            if self.first[polygon] != total {
                return false;
            }
            total += pieces.len() as u32;
        }
        let (islands, lowest) = self.count_islands();
        self.total() == total as usize
            && lowest == self.lowest
            && self
                .pieces
                .iter()
                .flatten()
                .map(|piece| piece.island)
                .eq(islands)
    }

    /// Whether every link has the flag and the cost of the piece it opens
    /// onto.
    fn links_are_current(&self) -> bool {
        self.pieces.iter().flatten().all(|piece| {
            piece.links.iter().all(|link| {
                let onto = self.piece(link.to);
                link.avoid == onto.avoid && link.cost == onto.cost
            })
        })
    }

    /// Before the polygons in `dirty` are cut again: the pieces round them
    /// that open onto ordinary ground in them, and the islands with ground
    /// in them. `touched` is `dirty` and every polygon next to it.
    fn islands_round(&self, dirty: &[u32], touched: &[u32]) -> (Vec<Node>, Vec<u32>) {
        let inside = |polygon: u32| dirty.binary_search(&polygon).is_ok();
        let (mut ports, mut held) = (Vec::new(), Vec::new());
        for &polygon in touched {
            for (i, piece) in self.pieces[polygon as usize].iter().enumerate() {
                if piece.avoid {
                    continue;
                }
                if inside(polygon) {
                    held.push(piece.island);
                } else if piece
                    .links
                    .iter()
                    .any(|link| inside(link.to.0) && !self.piece(link.to).avoid)
                {
                    ports.push((polygon, i as u32));
                }
            }
        }
        held.sort_unstable();
        held.dedup();
        (ports, held)
    }

    /// Brings the islands up to date once the polygons in `dirty` have been
    /// cut again and those in `touched` linked again, looking at little more
    /// than those polygons. `ports` and `held` are what
    /// [`islands_round`](Live::islands_round) found before the cut.
    ///
    /// Returns false, with no piece's island changed, where an island may
    /// have split, joined another, appeared, gone or moved in the order of
    /// islands. They must then all be numbered afresh.
    fn renumber_near(
        &mut self,
        dirty: &[u32],
        touched: &[u32],
        ports: &[Node],
        held: &[u32],
    ) -> bool {
        let inside = |polygon: u32| dirty.binary_search(&polygon).is_ok();

        // The ordinary pieces of the touched polygons, in order, joined into
        // groups wherever they open onto each other.
        let mut nodes: Vec<Node> = Vec::new();
        for &polygon in touched {
            let pieces = self.pieces[polygon as usize].iter();
            let open = (0..).zip(pieces).filter(|(_, piece)| !piece.avoid);
            nodes.extend(open.map(|(i, _)| (polygon, i)));
        }
        let mut parent: Vec<usize> = (0..nodes.len()).collect();
        for (k, &node) in nodes.iter().enumerate() {
            for link in &self.piece(node).links {
                if let Ok(j) = nodes.binary_search(&link.to) {
                    let (a, b) = (root(&mut parent, k), root(&mut parent, j));
                    parent[a.max(b)] = a.min(b);
                }
            }
        }

        // Each group is part of the island of the pieces in it that were not
        // cut again. A group with two such islands has joined them, and a
        // group with none is a new island.
        let mut group = vec![NO_ISLAND; nodes.len()];
        for (k, &node) in nodes.iter().enumerate() {
            if !inside(node.0) {
                let (top, island) = (root(&mut parent, k), self.piece(node).island);
                if group[top] == NO_ISLAND {
                    group[top] = island;
                } else if group[top] != island {
                    return false;
                }
            }
        }
        let mut gained = Vec::new();
        for (k, &node) in nodes.iter().enumerate() {
            if inside(node.0) {
                let island = group[root(&mut parent, k)];
                if island == NO_ISLAND {
                    return false;
                }
                gained.push((island, node));
            }
        }

        // Every part of an island left outside the cut polygons opened onto
        // its old pieces in them. If the island is still whole, those parts
        // now hang together through one group. If it had no part outside,
        // it has gone.
        let mut ends: Vec<(u32, usize)> = ports
            .iter()
            .map(|&port| {
                let k = nodes
                    .binary_search(&port)
                    .expect("a port is ordinary ground");
                (self.piece(port).island, root(&mut parent, k))
            })
            .collect();
        ends.sort_unstable();
        ends.dedup();
        if ends.windows(2).any(|pair| pair[0].0 == pair[1].0) {
            return false;
        }
        let kept = |island: &u32| ends.binary_search_by_key(island, |end| end.0).is_ok();
        if !held.iter().all(kept) {
            return false;
        }

        // Only an island that gained or lost pieces can have a new lowest
        // piece, and the islands must stay in the order of those.
        gained.sort_unstable();
        let mut changed: Vec<u32> = gained.iter().map(|&(island, _)| island).collect();
        changed.extend_from_slice(held);
        changed.sort_unstable();
        changed.dedup();
        for &island in &changed {
            let at = gained.partition_point(|&(other, _)| other < island);
            let new = gained.get(at).filter(|&&(other, _)| other == island);
            let new = new.map(|&(_, node)| node);
            let old = self.lowest[island as usize];
            let outside = if inside(old.0) {
                // Its lowest piece was cut again. Its lowest piece outside
                // comes later, and counts only if it comes before `new`.
                (old.0 + 1..self.pieces.len() as u32)
                    .take_while(|&polygon| new.is_none_or(|new| polygon < new.0))
                    .filter(|&polygon| !inside(polygon))
                    .find_map(|polygon| {
                        let pieces = &self.pieces[polygon as usize];
                        let at = pieces.iter().position(|piece| piece.island == island);
                        at.map(|i| (polygon, i as u32))
                    })
            } else {
                Some(old)
            };
            self.lowest[island as usize] = match (new, outside) {
                (Some(new), Some(outside)) => new.min(outside),
                (new, outside) => new.or(outside).expect("an island keeps some ground"),
            };
        }
        let lowest = &self.lowest;
        let in_order = |island: usize| {
            (island == 0 || lowest[island - 1] < lowest[island])
                && (island + 1 == lowest.len() || lowest[island] < lowest[island + 1])
        };
        if !changed.iter().all(|&island| in_order(island as usize)) {
            return false;
        }

        for (island, node) in gained {
            self.pieces[node.0 as usize][node.1 as usize].island = island;
        }
        let from = dirty[0] as usize;
        let mut total = self.first[from];
        for (polygon, pieces) in self.pieces.iter().enumerate().skip(from) {
            self.first[polygon] = total;
            total += pieces.len() as u32;
        }
        self.first[self.pieces.len()] = total;
        true
    }
}

/// The first member of the group `k` is in, halving the way there.
fn root(parent: &mut [usize], mut k: usize) -> usize {
    while parent[k] != k {
        parent[k] = parent[parent[k]];
        k = parent[k];
    }
    k
}

/// A set of changes to the obstacles of a mesh, applied together when it is
/// dropped. Re-cutting the ground once for many obstacles is much cheaper
/// than once for each.
pub struct ObstacleEdit<'a> {
    mesh: &'a mut NavMesh,
}

impl ObstacleEdit<'_> {
    /// Lays an obstacle over the mesh. `corners` is a convex shape,
    /// counter-clockwise, already grown by the clearance of the units the
    /// mesh is for (see [`grow_convex`](crate::geom::grow_convex)).
    ///
    /// The shape is checked as a polygon of a mesh is; an error names
    /// polygon 0. A cost area (see [`ObstacleKind::Costly`]) with a cost
    /// below [`ORDINARY_COST`] is refused with
    /// [`MeshError::CostBelowOrdinary`]. Nothing is laid when this returns an
    /// error.
    ///
    /// The obstacle cuts every surface it lies over, whatever the height of
    /// the ground: on a mesh with heights, a crate on a road cuts the deck
    /// that passes over the road too. To cut only the surfaces at the height
    /// of the obstacle, use [`add_between`](ObstacleEdit::add_between).
    pub fn add(&mut self, corners: &[Point], kind: ObstacleKind) -> Result<ObstacleId, MeshError> {
        check_obstacle(corners, kind)?;
        Ok(self.mesh.place(corners, kind, None))
    }

    /// Lays an obstacle over the surfaces of the mesh that are in a range of
    /// heights, so that a crate on a road does not cut the deck that passes
    /// over it. `low` is the bottom of the obstacle and `high` its top, in
    /// millimetres.
    ///
    /// All the checks of [`add`](ObstacleEdit::add) are made first, in the
    /// same order. Then a `low` above `high` is refused with
    /// [`MeshError::HeightsOutOfOrder`]. Nothing is laid when this returns an
    /// error.
    ///
    /// The obstacle is laid on a polygon only if the ground of the polygon
    /// under the shape is in the range, `low` and `high` included. The part of
    /// the polygon under the shape is found on the polygon as it was built,
    /// whole, before any obstacle is cut from it: it is cut down to the shape
    /// as the obstacle itself would cut it. If nothing is left, the obstacle
    /// is not laid on the polygon. Otherwise the height of the ground is read
    /// (see [`NavMesh::height_at`]) at each corner of that part, and the
    /// obstacle is laid on the polygon if the least of those heights is at
    /// most `high` and the greatest at least `low`. For a polygon that is flat,
    /// or tilted as a plane, that is every point of the part, so the obstacle
    /// is laid if any ground under the shape is in the range. A polygon that is
    /// not a plane is judged at the corners of the part only: ground inside the
    /// part that lies above or below all of its corners is not read.
    ///
    /// The polygon is judged as it was built, and never as the pieces other
    /// obstacles left of it, so the ground depends only on which obstacles
    /// are down, whatever the order in which they were laid.
    ///
    /// Give a range that reaches down to the ground the obstacle stands on, or
    /// a little below it: a `low` that is a millimetre above the ground misses
    /// it, and the obstacle is not laid there.
    ///
    /// A mesh with no heights does not read the range: an obstacle laid with
    /// `add_between` there is laid exactly as one laid with
    /// [`add`](ObstacleEdit::add) is, for any `low` that is not above `high`.
    pub fn add_between(
        &mut self,
        corners: &[Point],
        kind: ObstacleKind,
        low: Coord,
        high: Coord,
    ) -> Result<ObstacleId, MeshError> {
        check_obstacle(corners, kind)?;
        if low > high {
            return Err(MeshError::HeightsOutOfOrder { low, high });
        }
        Ok(self.mesh.place(corners, kind, Some((low, high))))
    }

    /// Takes an obstacle away again. Returns whether it was there.
    pub fn remove(&mut self, id: ObstacleId) -> bool {
        self.mesh.lift(id)
    }
}

/// Checks an obstacle as [`ObstacleEdit::add`] does, in its order: the cost,
/// then the coordinates, then the shape.
fn check_obstacle(corners: &[Point], kind: ObstacleKind) -> Result<(), MeshError> {
    if let ObstacleKind::Costly(cost) = kind
        && cost < ORDINARY_COST
    {
        return Err(MeshError::CostBelowOrdinary { cost });
    }
    if let Some(vertex) = corners.iter().position(|v| !v.in_range()) {
        return Err(MeshError::CoordinateOutOfRange { vertex });
    }
    let order: Vec<u32> = (0..corners.len() as u32).collect();
    check_polygon(corners, 0, &order)
}

impl Drop for ObstacleEdit<'_> {
    fn drop(&mut self) {
        self.mesh.settle();
    }
}

impl NavMesh {
    /// Lays one obstacle over the mesh; see [`ObstacleEdit::add`]. To change
    /// several at once, use [`edit_obstacles`](NavMesh::edit_obstacles).
    pub fn add_obstacle(
        &mut self,
        corners: &[Point],
        kind: ObstacleKind,
    ) -> Result<ObstacleId, MeshError> {
        self.edit_obstacles().add(corners, kind)
    }

    /// Lays one obstacle over the surfaces of the mesh that are in a range of
    /// heights; see [`ObstacleEdit::add_between`].
    pub fn add_obstacle_between(
        &mut self,
        corners: &[Point],
        kind: ObstacleKind,
        low: Coord,
        high: Coord,
    ) -> Result<ObstacleId, MeshError> {
        self.edit_obstacles().add_between(corners, kind, low, high)
    }

    /// Takes one obstacle away again. Returns whether it was there.
    pub fn remove_obstacle(&mut self, id: ObstacleId) -> bool {
        self.edit_obstacles().remove(id)
    }

    /// Starts a set of changes to the obstacles, applied when the returned
    /// value is dropped.
    pub fn edit_obstacles(&mut self) -> ObstacleEdit<'_> {
        ObstacleEdit { mesh: self }
    }

    /// How many obstacles are on the mesh.
    pub fn obstacle_count(&self) -> usize {
        self.live.obstacles.len()
    }

    /// The piece `p` is on, lowest polygon first.
    pub(crate) fn piece_at(&self, p: Point) -> Option<Node> {
        let cell = self.grid.cell_at(p)?;
        self.grid.polygons_in(cell).iter().find_map(|&polygon| {
            let at = self.live.pieces[polygon as usize]
                .iter()
                .position(|piece| piece.contains(p));
            at.map(|piece| (polygon, piece as u32))
        })
    }

    /// The piece of one polygon that `p` is on, or within rounding of.
    pub(crate) fn piece_in(&self, polygon: usize, p: Point) -> Option<Node> {
        let pieces = self.live.pieces.get(polygon)?;
        if !p.in_range() {
            return None;
        }
        let exact = pieces.iter().position(|piece| piece.contains(p));
        let near = || {
            let reach = CONVEX_SLACK * CONVEX_SLACK;
            let off = |piece: &Piece| dist_sq(p, piece.closest_point(p));
            let best = (0..pieces.len()).min_by_key(|&i| off(&pieces[i]))?;
            (off(&pieces[best]) <= reach).then_some(best)
        };
        exact
            .or_else(near)
            .map(|piece| (polygon as u32, piece as u32))
    }

    /// The nearest point to `p`, within `max_dist`, on a piece `allow`
    /// accepts, and the piece it is on.
    ///
    /// Searches the lookup grid in growing rings round `p` and stops at the
    /// first ring that cannot hold anything nearer than what is in hand.
    pub(crate) fn nearest_piece(
        &self,
        p: Point,
        max_dist: Coord,
        allow: impl Fn(&Piece) -> bool,
    ) -> Option<(Node, Point)> {
        self.nearest_piece_judged(p, max_dist, allow, |_, _| 0)
    }

    /// Like [`nearest_piece`](NavMesh::nearest_piece), for a mesh with heights,
    /// where the point is judged by its height as well: see
    /// [`nearest_at`](NavMesh::nearest_at). `height` is the height asked for,
    /// cut to the limit by the caller. On a mesh with no heights every point
    /// is judged by the plan alone, whatever the height, but the plain search
    /// is quicker, so the callers use it there.
    pub(crate) fn nearest_piece_at(
        &self,
        p: Point,
        height: Coord,
        max_dist: Coord,
        allow: impl Fn(&Piece) -> bool,
    ) -> Option<(Node, Point)> {
        self.nearest_piece_judged(p, max_dist, allow, |polygon, q| {
            self.height_gap_sq(polygon, q, height)
        })
    }

    /// The search behind [`nearest_piece`](NavMesh::nearest_piece) and
    /// [`nearest_piece_at`](NavMesh::nearest_piece_at).
    ///
    /// A piece is a candidate if the point of it nearest to `p` on the plan is
    /// within `max_dist` of `p` on the plan. A candidate is judged by the
    /// squared distance on the plan to that point plus `extra(polygon, point)`,
    /// which is never negative, and the least judged wins. A tie goes to the
    /// lowest polygon, then to the lowest piece of it. `extra` is 0 for the
    /// plain search.
    ///
    /// The rings are cut short by the squared distance on the plan alone, which
    /// is never more than the judged value, so no ring that is left out could
    /// have held a candidate that is judged less.
    fn nearest_piece_judged(
        &self,
        p: Point,
        max_dist: Coord,
        allow: impl Fn(&Piece) -> bool,
        extra: impl Fn(usize, Point) -> i64,
    ) -> Option<(Node, Point)> {
        if !p.in_range() || max_dist < 0 || self.polygon_count() == 0 {
            return None;
        }
        let grid = &self.grid;
        let reach = i64::from(max_dist);
        let here = (i64::from(p.x), i64::from(p.y));
        let (cols, rows) = grid.span(here, here);
        let (col, row) = (*cols.start(), *rows.start());
        let mut best: Option<(i64, Node, Point)> = None;
        for ring in 0..=grid.cols.max(grid.rows) {
            // Everything first met in this ring is at least this far away.
            let floor = (ring - 1).max(0) * grid.cell;
            if floor > reach || best.is_some_and(|(nearest, ..)| floor * floor > nearest) {
                break;
            }
            for r in (row - ring).max(0)..=(row + ring).min(grid.rows - 1) {
                let rim = r == row - ring || r == row + ring;
                let step = if rim { 1 } else { 2 * ring.max(1) };
                for c in (col - ring..=col + ring).step_by(step as usize) {
                    if c < 0 || c >= grid.cols {
                        continue;
                    }
                    for &polygon in grid.polygons_in((r * grid.cols + c) as usize) {
                        for (i, piece) in self.live.pieces[polygon as usize].iter().enumerate() {
                            if !allow(piece) {
                                continue;
                            }
                            let point = piece.closest_point(p);
                            let off = dist_sq(p, point);
                            if off > reach * reach {
                                continue;
                            }
                            let found = (
                                off + extra(polygon as usize, point),
                                (polygon, i as u32),
                                point,
                            );
                            if best.is_none_or(|best| found < best) {
                                best = Some(found);
                            }
                        }
                    }
                }
            }
        }
        best.map(|(_, node, point)| (node, point))
    }

    /// Gives every polygon its one whole piece and links them all.
    pub(crate) fn start_live(&mut self) {
        let count = self.polygon_count();
        self.live.on_polygon = vec![Vec::new(); count];
        self.live.pieces = (0..count)
            .map(|polygon| vec![self.whole(polygon)])
            .collect();
        for polygon in 0..count {
            self.relink(polygon);
        }
        self.live.number_islands();
    }

    /// A polygon as one piece, with nothing cut from it.
    fn whole(&self, polygon: usize) -> Piece {
        let edges = self.edges_of(polygon);
        let corners = edges.clone().map(|edge| self.edge_points(edge).0).collect();
        Piece::new(
            corners,
            edges.map(|edge| Tag::Base(edge as u32)).collect(),
            false,
            ORDINARY_COST,
        )
    }

    /// Records a checked obstacle and marks the polygons under it. `levels` is
    /// the range of heights it was laid with, if any; a mesh with no heights
    /// does not read it.
    fn place(
        &mut self,
        corners: &[Point],
        kind: ObstacleKind,
        levels: Option<(Coord, Coord)>,
    ) -> ObstacleId {
        let shape = Piece::new(corners.to_vec(), Vec::new(), false, ORDINARY_COST);
        let (lo, hi) = (shape.lo, shape.hi);
        let mut polygons = Vec::new();
        if self.polygon_count() > 0 {
            let far = |p: Point| (i64::from(p.x), i64::from(p.y));
            let (cols, rows) = self.grid.span(far(lo), far(hi));
            for row in rows {
                for col in cols.clone() {
                    polygons.extend_from_slice(
                        self.grid.polygons_in((row * self.grid.cols + col) as usize),
                    );
                }
            }
            polygons.sort_unstable();
            polygons.dedup();
            polygons.retain(|&polygon| {
                let (box_lo, box_hi) = self.box_of(polygon as usize);
                box_lo.x < hi.x && lo.x < box_hi.x && box_lo.y < hi.y && lo.y < box_hi.y
            });
            if let Some((low, high)) = levels
                && self.has_heights()
            {
                polygons.retain(|&polygon| self.reaches(polygon as usize, corners, low, high));
            }
        }
        let id = self.live.next_id;
        self.live.next_id += 1;
        for &polygon in &polygons {
            // Ids only grow, so pushing keeps each list in order.
            self.live.on_polygon[polygon as usize].push(id);
        }
        self.live.dirty.extend_from_slice(&polygons);
        self.live.obstacles.insert(
            id,
            Obstacle {
                corners: corners.to_vec(),
                kind,
                lo,
                hi,
                polygons,
            },
        );
        ObstacleId(id)
    }

    /// Whether an obstacle with the range `low..=high`, both ends included, is
    /// laid on a polygon: whether the ground of the polygon under `shape`
    /// reaches into the range.
    ///
    /// The part of the polygon under the shape is the polygon as built, whole,
    /// cut down to the shape by peeling it along each edge of the shape in
    /// turn and keeping what is on the left, as [`cut_out`] does. If nothing is
    /// left, the answer is no. Otherwise the height of the ground is read at
    /// each corner of the part, and the answer is yes if the least of them is
    /// at most `high` and the greatest at least `low`.
    ///
    /// It reads the polygon as built and never the pieces other obstacles have
    /// left of it, so it does not depend on what else is down, or on the order
    /// in which the obstacles were laid.
    fn reaches(&self, polygon: usize, shape: &[Point], low: Coord, high: Coord) -> bool {
        let whole = self.whole(polygon);
        let mut inside = Some((whole.corners, whole.tags));
        for side in 0..shape.len() {
            let Some((corners, tags)) = inside.take() else {
                return false;
            };
            let (a, b) = (shape[side], shape[(side + 1) % shape.len()]);
            // The tag of the cut is not read here.
            inside = split(
                &corners,
                &tags,
                a,
                b,
                Tag::Cut(0, side as u32),
                |_, _, _, _| None,
            )
            .0;
        }
        let Some((part, _)) = inside else {
            return false;
        };
        let heights = part.iter().map(|&corner| self.height_in(polygon, corner));
        let (least, greatest) = heights.fold((Coord::MAX, Coord::MIN), |(least, greatest), h| {
            (least.min(h), greatest.max(h))
        });
        least <= high && greatest >= low
    }

    /// Forgets an obstacle and marks the polygons that were under it.
    fn lift(&mut self, id: ObstacleId) -> bool {
        let Some(obstacle) = self.live.obstacles.remove(&id.0) else {
            return false;
        };
        for &polygon in &obstacle.polygons {
            self.live.on_polygon[polygon as usize].retain(|&other| other != id.0);
        }
        self.live.dirty.extend_from_slice(&obstacle.polygons);
        true
    }

    /// Brings the pieces up to date with the obstacles: re-cuts the marked
    /// polygons, then re-links them and the polygons round them, then
    /// brings the islands up to date.
    fn settle(&mut self) {
        let mut dirty = std::mem::take(&mut self.live.dirty);
        if dirty.is_empty() {
            return;
        }
        dirty.sort_unstable();
        dirty.dedup();
        let mut touched = dirty.clone();
        for &polygon in &dirty {
            let around = self
                .edges_of(polygon as usize)
                .filter_map(|edge| self.neighbor_across(edge));
            touched.extend(around.map(|other| other as u32));
        }
        touched.sort_unstable();
        touched.dedup();
        // For a change over much of the mesh, checking the islands where it
        // happened costs more than numbering them all afresh.
        let round = (touched.len() * 4 <= self.polygon_count())
            .then(|| self.live.islands_round(&dirty, &touched));
        for &polygon in &dirty {
            self.recut(polygon as usize);
        }
        for &polygon in &touched {
            self.relink(polygon as usize);
        }
        let near = round
            .is_some_and(|(ports, held)| self.live.renumber_near(&dirty, &touched, &ports, &held));
        if !near {
            self.live.number_islands();
        }
        debug_assert!(
            self.live.islands_are_fresh(),
            "the islands differ from a fresh count"
        );
        debug_assert!(
            self.live.links_are_current(),
            "a link differs from the piece it opens onto"
        );
    }

    /// Cuts every obstacle on a polygon out of it, in the order they were
    /// added.
    fn recut(&mut self, polygon: usize) {
        let mut pieces = vec![self.whole(polygon)];
        let meetings = self.meetings(polygon);
        // The line an edge with this tag lies on.
        let line_of = |tag: Tag| match tag {
            Tag::Base(edge) => self.edge_points(edge as usize),
            Tag::Cut(id, side) => side_of(&self.live.obstacles[&id].corners, side as usize),
        };
        for id in &self.live.on_polygon[polygon] {
            let obstacle = &self.live.obstacles[id];
            pieces = cut_out(pieces, *id, obstacle, &meetings, line_of);
        }
        self.live.pieces[polygon] = pieces;
    }

    /// The points of `polygon` where two walls meet. Walls here are the sides
    /// of the blocked obstacles on the polygon, and its edges with no polygon
    /// beyond them. A meeting point is a corner of an obstacle that is on
    /// another wall, or an end of such an edge that is on an obstacle.
    ///
    /// Only the polygon's own obstacles and edges are read, so its pieces
    /// still depend only on which obstacles are down on it.
    fn meetings(&self, polygon: usize) -> Meetings {
        let obstacles: Vec<(u32, &Obstacle)> = self.live.on_polygon[polygon]
            .iter()
            .map(|&id| (id, &self.live.obstacles[&id]))
            .filter(|(_, obstacle)| obstacle.kind == ObstacleKind::Blocked)
            .collect();
        if obstacles.is_empty() {
            return Meetings(Vec::new());
        }
        let walls: Vec<(Point, Point)> = self
            .edges_of(polygon)
            .filter(|&edge| self.twin_of(edge).is_none())
            .map(|edge| self.edge_points(edge))
            .collect();
        // By where they begin along x, so that a point need be tried only
        // against those that begin no more than the widest of them before it.
        let mut along_x = obstacles.clone();
        along_x.sort_unstable_by_key(|&(id, obstacle)| (obstacle.lo.x, id));
        let widest = along_x.iter().map(|(_, o)| o.hi.x - o.lo.x).max();
        let widest = widest.unwrap_or(0);
        // Whether `p` is on the boundary of an obstacle other than `but`.
        let on_an_obstacle = |p: Point, but: Option<u32>| {
            let first = along_x.partition_point(|(_, o)| o.lo.x < p.x.saturating_sub(widest));
            along_x[first..]
                .iter()
                .take_while(|(_, o)| o.lo.x <= p.x)
                .any(|&(id, other)| {
                    Some(id) != but
                        && p.x <= other.hi.x
                        && (other.lo.y..=other.hi.y).contains(&p.y)
                        && on_boundary(&other.corners, p)
                })
        };
        // A corner far outside the polygon is of no use to it.
        let (lo, hi) = self.box_of(polygon);
        let slack = CONVEX_SLACK as Coord;
        let close = |p: &Point| {
            (lo.x - slack..=hi.x + slack).contains(&p.x)
                && (lo.y - slack..=hi.y + slack).contains(&p.y)
        };
        let mut found = Vec::new();
        for &(id, obstacle) in &obstacles {
            found.extend(obstacle.corners.iter().copied().filter(|p| {
                close(p)
                    && (on_an_obstacle(*p, Some(id))
                        || walls.iter().any(|&(a, b)| on_segment(a, b, *p)))
            }));
        }
        let ends = walls.iter().flat_map(|&(a, b)| [a, b]);
        found.extend(ends.filter(|&p| on_an_obstacle(p, None)));
        found.sort_unstable();
        found.dedup();
        Meetings(found)
    }

    /// Works out afresh what every piece of a polygon opens onto: the other
    /// pieces of the polygon, and the pieces of the polygons round it.
    fn relink(&mut self, polygon: usize) {
        let pieces = &self.live.pieces[polygon];
        let mut found: Vec<Vec<(u32, Link)>> = vec![Vec::new(); pieces.len()];

        // Inside the polygon, pieces meet along the cuts.
        let mut cuts: Vec<(Tag, u32, u32)> = Vec::new();
        for (i, piece) in pieces.iter().enumerate() {
            for (edge, &tag) in piece.tags.iter().enumerate() {
                if matches!(tag, Tag::Cut(..)) {
                    cuts.push((tag, i as u32, edge as u32));
                }
            }
        }
        cuts.sort_unstable();
        for group in cuts.chunk_by(|l, r| l.0 == r.0) {
            let Tag::Cut(id, side) = group[0].0 else {
                continue;
            };
            let shape = &self.live.obstacles[&id].corners;
            let line = (
                shape[side as usize],
                shape[(side as usize + 1) % shape.len()],
            );
            let spans: Vec<Span> = group
                .iter()
                .map(|&(_, i, edge)| Span::of(line, &pieces[i as usize], i, edge))
                .collect();
            for (a, x) in spans.iter().enumerate() {
                for y in &spans[a + 1..] {
                    if let Some((low, high)) = x.overlap(y) {
                        let (ahead, back) = if x.forward { (x, y) } else { (y, x) };
                        let there = (polygon as u32, back.piece);
                        found[ahead.piece as usize].push((
                            ahead.edge,
                            Link {
                                to: there,
                                from: low,
                                until: high,
                                avoid: pieces[back.piece as usize].avoid,
                                cost: pieces[back.piece as usize].cost,
                            },
                        ));
                        let here = (polygon as u32, ahead.piece);
                        found[back.piece as usize].push((
                            back.edge,
                            Link {
                                to: here,
                                from: high,
                                until: low,
                                avoid: pieces[ahead.piece as usize].avoid,
                                cost: pieces[ahead.piece as usize].cost,
                            },
                        ));
                    }
                }
            }
        }

        self.join_cuts(polygon, &mut found);

        // Across each edge of the polygon, they meet the neighbour's pieces.
        for edge in self.edges_of(polygon) {
            let Some(twin) = self.twin_of(edge) else {
                continue;
            };
            let other = self.owner_of(twin);
            let line = self.edge_points(edge);
            let theirs_pieces = &self.live.pieces[other];
            // Where an obstacle is down on either side, a cut may run along
            // the edge, and an edge of a piece there can bear its tag.
            let is_cut = !self.live.on_polygon[polygon].is_empty()
                || !self.live.on_polygon[other].is_empty();
            let spans = |pieces: &[Piece], lies_along: &dyn Fn(Tag, (Point, Point)) -> bool| {
                let mut spans = Vec::new();
                for (i, piece) in pieces.iter().enumerate() {
                    for (at, &tag) in piece.tags.iter().enumerate() {
                        if lies_along(tag, piece.edge(at)) {
                            spans.push(Span::of(line, piece, i as u32, at as u32));
                        }
                    }
                }
                spans
            };
            let (base, twin_base) = (Tag::Base(edge as u32), Tag::Base(twin as u32));
            let mine = spans(pieces, &|tag, _| tag == base);
            let theirs = spans(theirs_pieces, &|tag, _| tag == twin_base);
            // How much of the edge is open between two parts of it.
            let mut open = 0;
            for x in mine.iter().filter(|x| x.forward) {
                for y in theirs.iter().filter(|y| !y.forward) {
                    if let Some((low, high)) = x.overlap(y) {
                        let there = (other as u32, y.piece);
                        let link = Link::onto(there, &theirs_pieces[y.piece as usize], low, high);
                        found[x.piece as usize].push((x.edge, link));
                        open += run_length(low, high);
                    }
                }
            }
            // Where those leave some of the edge shut, a cut that runs along
            // it may stand for it on either side.
            if !is_cut || run_length(line.0, line.1) <= open + SHORTEST_JOIN {
                continue;
            }
            let by = |p: Point| near_box(line, p) && near_segment(line.0, line.1, p, RUN);
            let cut = |tag, (a, b)| matches!(tag, Tag::Cut(..)) && by(a) && by(b);
            let my_cuts = spans(pieces, &cut);
            let their_cuts = spans(theirs_pieces, &cut);
            if my_cuts.is_empty() && their_cuts.is_empty() {
                continue;
            }
            let pairs = my_cuts
                .iter()
                .flat_map(|x| theirs.iter().chain(&their_cuts).map(move |y| (x, y)))
                .chain(
                    mine.iter()
                        .flat_map(|x| their_cuts.iter().map(move |y| (x, y))),
                );
            for (x, y) in pairs.filter(|(x, y)| x.forward && !y.forward) {
                let Some((low, high)) = x.overlap(y) else {
                    continue;
                };
                if !runs_together(x, y, low, high) {
                    continue;
                }
                // What is open from either side already, which is the same
                // from whichever of the two polygons it is asked.
                let open = mine
                    .iter()
                    .flat_map(|m| theirs.iter().map(move |t| (m, t)))
                    .filter(|(m, t)| m.forward && !t.forward)
                    .filter(|(m, t)| m.piece == x.piece || t.piece == y.piece)
                    .filter_map(|(m, t)| m.overlap(t));
                for (low, high) in self.unwalled(&[polygon, other], line, (low, high), open) {
                    let there = (other as u32, y.piece);
                    let link = Link::onto(there, &theirs_pieces[y.piece as usize], low, high);
                    found[x.piece as usize].push((x.edge, link));
                }
            }
        }

        for (i, links) in found.into_iter().enumerate() {
            let merged = merge(links, &self.live.pieces[polygon][i].corners);
            self.live.pieces[polygon][i].links = merged;
        }
    }

    /// Opens pieces of a polygon onto each other where edges cut along
    /// different sides run together: see [`runs_together`].
    ///
    /// Cuts are matched by the side they were made along, which is not enough
    /// where two lines lie on each other or all but: the sides of two
    /// obstacles that stand in one line, or a side whose line passes along an
    /// edge already there. Rounding can then leave nothing between two pieces
    /// and two names for where they meet, and with no opening that is a wall.
    fn join_cuts(&self, polygon: usize, found: &mut [Vec<(u32, Link)>]) {
        if found.len() < 2 || self.live.on_polygon[polygon].is_empty() {
            return;
        }
        let pieces = &self.live.pieces[polygon];
        // The edges cut that are shut for some of their length, each with its
        // box.
        let mut cuts: Vec<(Point, Point, u32, u32)> = Vec::new();
        for (i, piece) in pieces.iter().enumerate() {
            for (edge, &tag) in piece.tags.iter().enumerate() {
                if !matches!(tag, Tag::Cut(..)) {
                    continue;
                }
                let (a, b) = piece.edge(edge);
                let open: i64 = found[i]
                    .iter()
                    .filter(|l| l.0 == edge as u32)
                    .map(|l| run_length(l.1.from, l.1.until))
                    .sum();
                if run_length(a, b) <= open + SHORTEST_JOIN {
                    continue;
                }
                let lo = Point::new(a.x.min(b.x), a.y.min(b.y));
                let hi = Point::new(a.x.max(b.x), a.y.max(b.y));
                cuts.push((lo, hi, i as u32, edge as u32));
            }
        }
        cuts.sort_unstable_by_key(|&(lo, _, piece, edge)| (lo.x, piece, edge));
        // Only what was open before any of this covers a stretch.
        let mut made: Option<Vec<usize>> = None;
        let reach = RUN as Coord;
        for (at, &(lo, hi, i, e)) in cuts.iter().enumerate() {
            let near = cuts[at + 1..].iter();
            for &(low, high, j, f) in near.take_while(|c| c.0.x <= hi.x + reach) {
                if low.y > hi.y + reach
                    || lo.y > high.y + reach
                    || i == j
                    || pieces[i as usize].tags[e as usize] == pieces[j as usize].tags[f as usize]
                {
                    continue;
                }
                // The lower piece first, whichever edge came first along x.
                let ((i, e), (j, f)) = if i < j {
                    ((i, e), (j, f))
                } else {
                    ((j, f), (i, e))
                };
                let line = pieces[i as usize].edge(e as usize);
                let x = Span::of(line, &pieces[i as usize], i, e);
                let y = Span::of(line, &pieces[j as usize], j, f);
                let Some((low, high)) = x.overlap(&y) else {
                    continue;
                };
                // All of the stretch runs together, or else one end of it
                // does and the rest may be shut in an obstacle: two cuts
                // past the point of a thin one part further back, inside it.
                let all = runs_together(&x, &y, low, high);
                if !all
                    && !(all_but_in_line(&x, &y)
                        && (runs_together(&x, &y, low, low) || runs_together(&x, &y, high, high)))
                {
                    continue;
                }
                let made = made.get_or_insert_with(|| found.iter().map(Vec::len).collect());
                let open = [(i, e), (j, f)].into_iter().flat_map(|(piece, edge)| {
                    found[piece as usize][..made[piece as usize]]
                        .iter()
                        .filter(move |l| l.0 == edge)
                        .map(|l| (l.1.from, l.1.until))
                });
                for (low, high) in self.unwalled(&[polygon], line, (low, high), open) {
                    if !all && !runs_together(&x, &y, low, high) {
                        continue;
                    }
                    for (from, edge, to, ends) in [(i, e, j, (low, high)), (j, f, i, (high, low))] {
                        let there = (polygon as u32, to);
                        let link = Link::onto(there, &pieces[to as usize], ends.0, ends.1);
                        found[from as usize].push((edge, link));
                    }
                }
            }
        }
    }

    /// The parts of a stretch of `line` that are not yet `open` and are no
    /// nearer than 1 mm to a blocked obstacle on one of the polygons.
    fn unwalled(
        &self,
        polygons: &[usize],
        line: (Point, Point),
        (low, high): (Point, Point),
        open: impl Iterator<Item = (Point, Point)>,
    ) -> Vec<(Point, Point)> {
        let free = uncovered(line, low, high, open);
        if free.is_empty() {
            return free;
        }
        // The stretch from its lesser end, so that both sides of an edge
        // round the same way.
        let (start, end) = (low.min(high), low.max(high));
        let at = |(part, whole): (i128, i128)| {
            let along = |from: Coord, to: Coord| {
                let delta = i128::from(to) - i128::from(from);
                let offset = (2 * delta * part + whole).div_euclid(2 * whole);
                (i128::from(from) + offset) as Coord
            };
            Point::new(along(start.x, end.x), along(start.y, end.y))
        };
        let mut walls = Vec::new();
        let (lo, hi) = (
            Point::new(low.x.min(high.x) - 2, low.y.min(high.y) - 2),
            Point::new(low.x.max(high.x) + 2, low.y.max(high.y) + 2),
        );
        for &polygon in polygons {
            for id in &self.live.on_polygon[polygon] {
                let obstacle = &self.live.obstacles[id];
                if obstacle.kind == ObstacleKind::Blocked
                    && obstacle.lo.x <= hi.x
                    && lo.x <= obstacle.hi.x
                    && obstacle.lo.y <= hi.y
                    && lo.y <= obstacle.hi.y
                    && let Some((from, until)) = stretch_in(start, end, &obstacle.corners, 1)
                {
                    walls.push((at(from), at(until)));
                }
            }
        }
        free.into_iter()
            .flat_map(|(p, q)| uncovered(line, p, q, walls.iter().copied()))
            .collect()
    }
}

/// The parts of the stretch from `low` to `high` of `line` that none of the
/// `covered` stretches covers, longer than [`SHORTEST_JOIN`].
fn uncovered(
    line: (Point, Point),
    low: Point,
    high: Point,
    covered: impl Iterator<Item = (Point, Point)>,
) -> Vec<(Point, Point)> {
    let along = |p: Point| dot(line.0, line.1, p);
    let mut covered: Vec<(i64, i64, Point, Point)> = covered
        .map(|(p, q)| {
            if along(p) <= along(q) {
                (along(p), along(q), p, q)
            } else {
                (along(q), along(p), q, p)
            }
        })
        .collect();
    covered.sort_unstable();
    let mut free = Vec::new();
    let (mut at, end) = ((along(low), low), along(high));
    for (from, until, first, last) in covered {
        if from > at.0 && at.0 < end {
            free.push((at.1, if from < end { first } else { high }));
        }
        if until > at.0 {
            at = (until, last);
        }
    }
    if at.0 < end {
        free.push((at.1, high));
    }
    free.retain(|&(p, q)| dist_sq(p, q) > SHORTEST_JOIN * SHORTEST_JOIN);
    free
}

/// Whether two edges that face each other stay within [`RUN`] of each other
/// along the stretch they share.
fn runs_together(one: &Span, other: &Span, low: Point, high: Point) -> bool {
    [low, high].into_iter().all(|p| {
        near_segment(one.from, one.until, p, RUN) && near_segment(other.from, other.until, p, RUN)
    })
}

/// Whether two edges are at a slope of no more than 1 in 16 to one another,
/// about 3.6 degrees, as the cuts along the two sides of a sharp point are.
/// Walls that meet at a corner mostly are not, and are not worth a closer
/// look.
fn all_but_in_line(one: &Span, other: &Span) -> bool {
    let way = |span: &Span| {
        let x = i128::from(span.until.x) - i128::from(span.from.x);
        (x, i128::from(span.until.y) - i128::from(span.from.y))
    };
    let ((ax, ay), (bx, by)) = (way(one), way(other));
    16 * (ax * by - ay * bx).abs() <= (ax * bx + ay * by).abs()
}

/// The length of a stretch along x and along y together: in proportion to
/// its length, among stretches of one line.
fn run_length(a: Point, b: Point) -> i64 {
    (i64::from(a.x) - i64::from(b.x)).abs() + (i64::from(a.y) - i64::from(b.y)).abs()
}

/// Whether `p` is within [`RUN`] of the box of a segment.
fn near_box((a, b): (Point, Point), p: Point) -> bool {
    let reach = RUN as Coord;
    (a.x.min(b.x) - reach..=a.x.max(b.x) + reach).contains(&p.x)
        && (a.y.min(b.y) - reach..=a.y.max(b.y) + reach).contains(&p.y)
}

/// One edge of a piece, measured along the line it lies on.
struct Span {
    piece: u32,
    edge: u32,
    from: Point,
    until: Point,
    /// Where the edge starts and ends along the line.
    low: i64,
    high: i64,
    /// Whether the edge runs the way the line does.
    forward: bool,
}

impl Span {
    fn of(line: (Point, Point), piece: &Piece, index: u32, edge: u32) -> Self {
        let (from, until) = piece.edge(edge as usize);
        let (start, end) = (dot(line.0, line.1, from), dot(line.0, line.1, until));
        let forward = start < end;
        let (low, high) = if forward { (start, end) } else { (end, start) };
        Self {
            piece: index,
            edge,
            from,
            until,
            low,
            high,
            forward,
        }
    }

    /// The stretch two edges on one line share, if they face each other and
    /// overlap by more than a point: its ends, lower first.
    fn overlap(&self, other: &Span) -> Option<(Point, Point)> {
        if self.forward == other.forward {
            return None;
        }
        if self.low.max(other.low) >= self.high.min(other.high) {
            return None;
        }
        // Each end of the overlap is an end of one of the two edges. Where
        // both end level, take the lesser point so that the two sides agree.
        let ends = |span: &Span| {
            if span.forward {
                (span.from, span.until)
            } else {
                (span.until, span.from)
            }
        };
        let ((my_low, my_high), (their_low, their_high)) = (ends(self), ends(other));
        let low = match self.low.cmp(&other.low) {
            Ordering::Greater => my_low,
            Ordering::Less => their_low,
            Ordering::Equal => my_low.min(their_low),
        };
        let high = match self.high.cmp(&other.high) {
            Ordering::Less => my_high,
            Ordering::Greater => their_high,
            Ordering::Equal => my_high.min(their_high),
        };
        Some((low, high))
    }
}

/// Puts a piece's links in order round it and joins those that open onto
/// the same piece end to end. Two convex pieces meet along one straight
/// stretch, however many edges it is divided into.
fn merge(mut links: Vec<(u32, Link)>, corners: &[Point]) -> Vec<Link> {
    links.sort_by_key(|&(edge, link)| (edge, dist_sq(corners[edge as usize], link.from)));
    let mut merged: Vec<Link> = Vec::with_capacity(links.len());
    for (_, link) in links {
        match merged.last_mut() {
            Some(last) if last.to == link.to && last.until == link.from => last.until = link.until,
            _ => merged.push(link),
        }
    }
    if merged.len() > 1 {
        let (first, last) = (merged[0], merged[merged.len() - 1]);
        if first.to == last.to && last.until == first.from {
            merged[0].from = last.from;
            merged.pop();
        }
    }
    merged
}

/// The points of a polygon where two walls meet, in order and each once: see
/// [`NavMesh::meetings`]. With none, the pieces are cut as they would be if
/// there were no such list.
///
/// Nothing may pass between two walls that meet, but the pieces on the two
/// sides of the point are cut from one another by rounded corners, and a
/// corner a millimetre out is a way through. Two things keep that from
/// happening. Within [`CONVEX_SLACK`] of such a point a corner is where the
/// true lines cross, not where a rounded edge is crossed, and next to the
/// point it is the point itself. And an obstacle with a tip there is cut from a
/// piece even where the tip has no area left in whole millimetres.
struct Meetings(Vec<Point>);

impl Meetings {
    /// The points from `low` to `high` along x.
    fn between(&self, low: Coord, high: Coord) -> impl Iterator<Item = Point> {
        let first = self.0.partition_point(|m| m.x < low);
        let points = self.0[first..].iter().copied();
        points.take_while(move |m| m.x <= high)
    }

    /// The first of the points that is no more than the square root of
    /// `reach_squared` from `p`; no further than [`CONVEX_SLACK`] is looked.
    fn within(&self, p: Point, reach_squared: i64) -> Option<Point> {
        let slack = CONVEX_SLACK as Coord;
        self.between(p.x.saturating_sub(slack), p.x.saturating_add(slack))
            .find(|&m| dist_sq(m, p) <= reach_squared)
    }

    /// The corner to make where the line `cut` crosses the edge `edge`, which
    /// lies on the line `along` gives and is crossed at `at`, if it is not to
    /// be `at`.
    fn corner(
        &self,
        cut: (Point, Point),
        along: impl FnOnce() -> (Point, Point),
        edge: (Point, Point),
        at: Point,
    ) -> Option<Point> {
        // Both of what follows need a point within twice the slack of the
        // edge's box, which most edges do not have.
        let margin = 2 * CONVEX_SLACK as Coord;
        let (v, w) = edge;
        let heights = v.y.min(w.y) - margin..=v.y.max(w.y) + margin;
        let mut close = self.between(v.x.min(w.x) - margin, v.x.max(w.x) + margin);
        if !close.any(|m| heights.contains(&m.y)) {
            return None;
        }
        let crossing = lines_cross(cut, along())?;
        let reach = CONVEX_SLACK * CONVEX_SLACK;
        // Lines that are nearly one may cross far along from the edge.
        let near = self
            .within(crossing, reach)
            .or_else(|| self.within(at, reach));
        if near.is_none() || !near_segment(edge.0, edge.1, crossing, i128::from(CONVEX_SLACK)) {
            return None;
        }
        // Next to such a point, a millimetre off on each axis at most, it is
        // the point.
        Some(self.within(crossing, 2).unwrap_or(crossing))
    }

    /// Whether `shape` has one of the points on its boundary and `piece`
    /// comes to it.
    fn tip_at(&self, shape: &[Point], piece: &Piece) -> bool {
        let slack = CONVEX_SLACK as Coord;
        self.between(piece.lo.x - slack, piece.hi.x + slack)
            .any(|m| {
                (piece.lo.y - slack..=piece.hi.y + slack).contains(&m.y)
                    && on_boundary(shape, m)
                    && dist_sq(piece.closest_point(m), m) <= CONVEX_SLACK * CONVEX_SLACK
            })
    }
}

/// Cuts one obstacle out of a set of pieces.
///
/// Each piece the obstacle overlaps is peeled along the obstacle's edges in
/// turn: what lies outside an edge is kept as a piece of its own, and what
/// lies inside goes on to the next edge. What is left after the last edge
/// is the part under the obstacle.
///
/// The part inside an edge can be too thin for whole millimetres to hold,
/// and is then lost to rounding though it has length: the point of a narrow
/// wedge, where both crossings round to one point. Nothing is left after the
/// last edge then, as where the obstacle misses the piece, but if the piece
/// [`reaches_in`] to a [`Blocked`](ObstacleKind::Blocked) obstacle it is not
/// a miss: what lies outside the edges is kept, and the thin part goes with
/// what is under the obstacle. Left whole, the piece would be ground inside
/// the obstacle for as far as the wedge reaches into it.
///
/// What lies outside keeps the piece's flag and cost. What is under the
/// obstacle is dropped if the obstacle is [`Blocked`](ObstacleKind::Blocked);
/// kept as ground to be avoided, with the piece's cost, if it is
/// [`Avoid`](ObstacleKind::Avoid); and kept with the piece's flag and the
/// larger of the piece's cost and the obstacle's if it is
/// [`Costly`](ObstacleKind::Costly).
fn cut_out(
    pieces: Vec<Piece>,
    id: u32,
    obstacle: &Obstacle,
    meetings: &Meetings,
    line_of: impl Fn(Tag) -> (Point, Point),
) -> Vec<Piece> {
    let mut kept = Vec::with_capacity(pieces.len() + obstacle.corners.len());
    for piece in pieces {
        let apart = piece.hi.x <= obstacle.lo.x
            || obstacle.hi.x <= piece.lo.x
            || piece.hi.y <= obstacle.lo.y
            || obstacle.hi.y <= piece.lo.y;
        if apart {
            kept.push(piece);
            continue;
        }
        let mut peeled = Vec::new();
        let mut inside = Some((piece.corners.clone(), piece.tags.clone()));
        // Whether rounding lost the part inside an edge.
        let mut lost = false;
        for side in 0..obstacle.corners.len() {
            let Some((corners, tags)) = inside.take() else {
                break;
            };
            let (a, b) = side_of(&obstacle.corners, side);
            let cut = Tag::Cut(id, side as u32);
            let (left, right) = split(&corners, &tags, a, b, cut, |tag, v, w, at| {
                meetings.corner((a, b), || line_of(tag), (v, w), at)
            });
            lost = left.is_none() && corners.iter().any(|&v| cross(a, b, v) > 0);
            peeled.extend(right);
            inside = left;
        }
        match inside {
            // Nothing is left under the obstacle, but it is no miss: the piece
            // is left in the parts round the obstacle. Either the part under
            // it was too thin for whole millimetres and the piece reaches into
            // it, or it is a tip at a point where walls meet, with no area,
            // which still blocks: the parts do not join across it.
            None if obstacle.kind == ObstacleKind::Blocked
                && ((lost && reaches_in(&piece.corners, &obstacle.corners))
                    || (!meetings.0.is_empty()
                        && overlap(&obstacle.corners, &piece.corners)
                        && meetings.tip_at(&obstacle.corners, &piece))) =>
            {
                kept.extend(
                    peeled
                        .into_iter()
                        .map(|(c, t)| Piece::new(c, t, piece.avoid, piece.cost)),
                );
            }
            // The obstacle misses this piece after all: leave it whole.
            None => kept.push(piece),
            Some((corners, tags)) => {
                kept.extend(
                    peeled
                        .into_iter()
                        .map(|(c, t)| Piece::new(c, t, piece.avoid, piece.cost)),
                );
                match obstacle.kind {
                    ObstacleKind::Blocked => {}
                    ObstacleKind::Avoid => {
                        kept.push(Piece::new(corners, tags, true, piece.cost));
                    }
                    ObstacleKind::Costly(cost) => {
                        let cost = piece.cost.max(cost);
                        kept.push(Piece::new(corners, tags, piece.avoid, cost));
                    }
                }
            }
        }
    }
    kept
}

/// Whether some edge of `shape` has a stretch more than a millimetre inside
/// the convex shape `obstacle`, wound counter-clockwise, worked out exactly.
///
/// Each edge is clipped to the obstacle moved in by a millimetre, or a hair
/// more: `cross` of a side and a point is how far inside the side the point is
/// times the length of the side, which `reach` rounds up.
fn reaches_in(shape: &[Point], obstacle: &[Point]) -> bool {
    (0..shape.len()).any(|i| {
        let (p, q) = side_of(shape, i);
        stretch_in(p, q, obstacle, -1).is_some()
    })
}

/// The stretch of the segment inside the obstacle with each side moved `grow`
/// mm outwards, or a hair more, from one fraction of the way along it to
/// another: `None` if there is none. `grow` is 1 or -1. Grown, the shape is
/// also held within 2 mm of its box, or a needle's tip would reach on for
/// metres.
///
/// `cross` of a side and a point is how far inside the side the point is times
/// the length of the side, which `reach` rounds up.
fn stretch_in(
    p: Point,
    q: Point,
    obstacle: &[Point],
    grow: i64,
) -> Option<((i128, i128), (i128, i128))> {
    // The stretch that is inside every side so far.
    let (mut from, mut until) = ((0_i128, 1_i128), (1_i128, 1_i128));
    // Keeps the part where a value that runs evenly from `at` to `end` along
    // the segment is above zero.
    let mut keep = |at: i64, end: i64| {
        let (at, end) = (i128::from(at), i128::from(end));
        if at <= 0 && end <= 0 {
            return false;
        }
        if at < 0 && -at * from.1 > from.0 * (end - at) {
            from = (-at, end - at);
        }
        if end < 0 && at * until.1 < until.0 * (at - end) {
            until = (at, at - end);
        }
        true
    };
    for j in 0..obstacle.len() {
        let (a, b) = side_of(obstacle, j);
        let reach = grow * (dist_sq(a, b).isqrt() + 1);
        if !keep(cross(a, b, p) + reach, cross(a, b, q) + reach) {
            return None;
        }
    }
    if grow > 0 {
        for coordinate in [|p: Point| i64::from(p.x), |p: Point| i64::from(p.y)] {
            let low = obstacle.iter().map(|&c| coordinate(c)).min()? - 2;
            let high = obstacle.iter().map(|&c| coordinate(c)).max()? + 2;
            if !keep(coordinate(p) - low, coordinate(q) - low)
                || !keep(high - coordinate(p), high - coordinate(q))
            {
                return None;
            }
        }
    }
    (from.0 * until.1 < until.0 * from.1).then_some((from, until))
}

type Shape = (Vec<Point>, Vec<Tag>);

/// Splits a convex shape along the line through `a` and `b` into the part
/// on the line's left and the part on its right. The new edge along the
/// line is tagged `cut` on both; every other edge keeps its tag.
///
/// Where the line crosses an edge, `corner` is asked for the corner to make:
/// it is given the edge's tag, its two ends and where it is crossed, and
/// answers `None` to make it there.
fn split(
    corners: &[Point],
    tags: &[Tag],
    a: Point,
    b: Point,
    cut: Tag,
    corner: impl Fn(Tag, Point, Point, Point) -> Option<Point>,
) -> (Option<Shape>, Option<Shape>) {
    let sides: Vec<i64> = corners.iter().map(|&v| cross(a, b, v)).collect();
    if sides.iter().all(|&side| side >= 0) {
        return (Some((corners.to_vec(), tags.to_vec())), None);
    }
    if sides.iter().all(|&side| side <= 0) {
        return (None, Some((corners.to_vec(), tags.to_vec())));
    }
    let (mut left, mut right): (Shape, Shape) = Default::default();
    let push = |shape: &mut Shape, corner: Point, tag: Tag| {
        shape.0.push(corner);
        shape.1.push(tag);
    };
    let n = corners.len();
    for i in 0..n {
        let (v, w) = (corners[i], corners[(i + 1) % n]);
        let (here, next) = (sides[i], sides[(i + 1) % n]);
        let crosses = (here > 0 && next < 0) || (here < 0 && next > 0);
        let crossing = crosses.then(|| {
            let at = split_point(v, w, here, next);
            corner(tags[i], v, w, at).unwrap_or(at)
        });
        // Each part keeps the corners on its side and on the line. Where
        // the boundary leaves a part, that part's next edge is the cut.
        for (shape, here, next) in [(&mut left, here, next), (&mut right, -here, -next)] {
            if here >= 0 {
                if next >= 0 {
                    push(shape, v, tags[i]);
                } else if here == 0 {
                    push(shape, v, cut);
                } else {
                    push(shape, v, tags[i]);
                    push(shape, crossing.expect("the edge crosses the line"), cut);
                }
            } else if next > 0 {
                push(shape, crossing.expect("the edge crosses the line"), tags[i]);
            }
        }
    }
    (tidy(left), tidy(right))
}

/// The side of a shape from its corner `side` to the next.
fn side_of(corners: &[Point], side: usize) -> (Point, Point) {
    (corners[side], corners[(side + 1) % corners.len()])
}

/// Whether `p` is on the segment `a`-`b`, exactly.
fn on_segment(a: Point, b: Point, p: Point) -> bool {
    cross(a, b, p) == 0 && dot(a, b, p) >= 0 && dot(b, a, p) >= 0
}

/// Whether `p` is on the boundary of a shape, exactly.
fn on_boundary(corners: &[Point], p: Point) -> bool {
    (0..corners.len()).any(|side| {
        let (a, b) = side_of(corners, side);
        on_segment(a, b, p)
    })
}

/// Where the line through the two points of `one` crosses the line through
/// those of `other`, to the nearest millimetre: `None` if they are parallel,
/// or cross beyond [`COORD_LIMIT`].
fn lines_cross(one: (Point, Point), other: (Point, Point)) -> Option<Point> {
    let (c, d) = other;
    let (from, to) = (
        i128::from(cross(one.0, one.1, c)),
        i128::from(cross(one.0, one.1, d)),
    );
    // c + (d - c) * from / (from - to), halves rounded up, as `split_point`.
    let (part, whole) = match from.cmp(&to) {
        Ordering::Greater => (from, from - to),
        Ordering::Less => (-from, to - from),
        Ordering::Equal => return None,
    };
    let along = |start: Coord, end: Coord| {
        let delta = i128::from(end) - i128::from(start);
        let offset = (2 * delta * part + whole).div_euclid(2 * whole);
        Coord::try_from(i128::from(start) + offset)
            .ok()
            .filter(|at| at.unsigned_abs() <= COORD_LIMIT.unsigned_abs())
    };
    Some(Point::new(along(c.x, d.x)?, along(c.y, d.y)?))
}

/// Whether two convex shapes, both wound counter-clockwise, have ground in
/// common with some area: whether no side of either has the whole of the other
/// on it or outside it.
fn overlap(one: &[Point], other: &[Point]) -> bool {
    let apart = |shape: &[Point], from: &[Point]| {
        (0..shape.len()).any(|side| {
            let (a, b) = side_of(shape, side);
            from.iter().all(|&p| cross(a, b, p) <= 0)
        })
    };
    !apart(one, other) && !apart(other, one)
}

/// Drops edges that rounding left with no length, and the shape itself if
/// it is left with no area.
fn tidy((mut corners, mut tags): Shape) -> Option<Shape> {
    let mut i = 0;
    while corners.len() >= 3 && i < corners.len() {
        if corners[i] == corners[(i + 1) % corners.len()] {
            corners.remove(i);
            tags.remove(i);
        } else {
            i += 1;
        }
    }
    unfold(&mut corners, &mut tags);
    let doubled_area: i128 = (1..corners.len().saturating_sub(1))
        .map(|i| i128::from(cross(corners[0], corners[i], corners[i + 1])))
        .sum();
    (corners.len() >= 3 && doubled_area > 0).then_some((corners, tags))
}

/// How far, in millimetres, a corner of a shape cut from a polygon may lie
/// outside the line of one of its edges before the shape counts as folded
/// (see [`unfold`]).
const FOLD: i64 = 4 * CONVEX_SLACK;

/// Drops the corners at which rounding folded a shape back on itself, so that
/// a corner of it lies more than [`FOLD`] outside the line of one of its
/// edges. The edge that does this is short, and its direction is whatever
/// rounding made of it, but [`Piece::contains`] takes the whole of its line:
/// left in, a fold a millimetre or two long takes metres of ground out of the
/// piece.
fn unfold(corners: &mut Vec<Point>, tags: &mut Vec<Tag>) {
    while corners.len() > 3 {
        let n = corners.len();
        let folds = |k: usize| {
            let (u, v, w) = (corners[(k + n - 1) % n], corners[k], corners[(k + 1) % n]);
            let turn = cross(u, v, w);
            turn < 0 || (turn == 0 && dot(v, u, w) > 0)
        };
        // Most shapes turn left at every corner: nothing more to look at.
        if !(0..n).any(folds) {
            return;
        }
        let reach = i128::from(FOLD * FOLD);
        let broken = |i: usize| {
            let (a, b) = (corners[i], corners[(i + 1) % n]);
            corners.iter().any(|&p| {
                let side = i128::from(cross(a, b, p));
                side < 0 && side * side > reach * i128::from(dist_sq(a, b))
            })
        };
        // The corner to drop: one that folds, at an end of an edge that has a
        // corner too far outside it.
        let Some(k) = (0..n)
            .filter(|&i| broken(i))
            .flat_map(|i| [i, (i + 1) % n])
            .find(|&k| folds(k))
        else {
            return;
        };
        // The edge that takes the place of two keeps the name of the longer.
        let before = (k + n - 1) % n;
        if dist_sq(corners[k], corners[(k + 1) % n]) > dist_sq(corners[before], corners[k]) {
            tags[before] = tags[k];
        }
        corners.remove(k);
        tags.remove(k);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Rng(u64);

    impl Rng {
        fn below(&mut self, n: usize) -> usize {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            ((self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n as u64) as usize
        }
    }

    /// A grid of 4 m squares, `cols` by `rows`, with about one in five left
    /// out, so that there are narrow ways for obstacles to close.
    fn holed_grid(rng: &mut Rng, cols: usize, rows: usize) -> NavMesh {
        let vertices: Vec<Point> = (0..(cols + 1) * (rows + 1))
            .map(|i| {
                Point::new(
                    (i % (cols + 1)) as i32 * 4000,
                    (i / (cols + 1)) as i32 * 4000,
                )
            })
            .collect();
        let corner = |x: usize, y: usize| (y * (cols + 1) + x) as u32;
        let mut polygons = Vec::new();
        for y in 0..rows {
            for x in 0..cols {
                if rng.below(5) != 0 {
                    let square = [corner(x, y), corner(x + 1, y), corner(x + 1, y + 1)];
                    polygons.push([square[0], square[1], square[2], corner(x, y + 1)]);
                }
            }
        }
        NavMesh::from_polygons(&vertices, &polygons).unwrap()
    }

    fn rectangle(rng: &mut Rng, cols: usize, rows: usize) -> [Point; 4] {
        let x = rng.below(cols * 4000) as i32;
        let y = rng.below(rows * 4000) as i32;
        let (w, h) = (300 + rng.below(4500) as i32, 300 + rng.below(4500) as i32);
        [
            Point::new(x, y),
            Point::new(x + w, y),
            Point::new(x + w, y + h),
            Point::new(x, y + h),
        ]
    }

    #[test]
    fn islands_brought_up_to_date_match_a_fresh_count() {
        let (mut near, mut fresh) = (0, 0);
        for seed in 1..=6_u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let (cols, rows) = (14, 10);
            let mut mesh = holed_grid(&mut rng, cols, rows);
            let mut down = Vec::new();
            for step in 0..300 {
                let counted = mesh.live.fresh_counts;
                let mut edit = mesh.edit_obstacles();
                // Mostly one change at a time, sometimes a few together.
                let changes = if step % 7 == 0 { 1 + rng.below(4) } else { 1 };
                for _ in 0..changes {
                    if !down.is_empty() && rng.below(5) < 2 {
                        let id = down.swap_remove(rng.below(down.len()));
                        assert!(edit.remove(id));
                    } else {
                        let kind = if rng.below(3) == 0 {
                            ObstacleKind::Blocked
                        } else {
                            ObstacleKind::Avoid
                        };
                        let shape = rectangle(&mut rng, cols, rows);
                        down.push(edit.add(&shape, kind).unwrap());
                    }
                }
                drop(edit);
                assert!(mesh.live.islands_are_fresh(), "seed {seed}, step {step}");
                if mesh.live.fresh_counts == counted {
                    near += 1;
                } else {
                    fresh += 1;
                }
            }
        }
        // Both ways of bringing the islands up to date were tried, the near
        // one most often.
        assert!(
            near > 3 * fresh && fresh > 50,
            "{near} near, {fresh} afresh"
        );
    }

    #[test]
    fn islands_are_numbered_again_when_their_order_changes() {
        // Squares 0 and 2 side by side are one island, square 1 apart is
        // another, and squares 3 to 8 in a row far off are a third. Island
        // 0 starts in square 0 and island 1 in square 1.
        let lefts = [0, 20, 4, 40, 44, 48, 52, 56, 60].map(|metres| metres * 1000);
        let vertices: Vec<Point> = lefts
            .iter()
            .flat_map(|&x| [0, 4000].map(|y| [Point::new(x, y), Point::new(x + 4000, y)]))
            .flatten()
            .collect();
        let polygons: Vec<[u32; 4]> = (0..lefts.len() as u32)
            .map(|i| [4 * i, 4 * i + 1, 4 * i + 3, 4 * i + 2])
            .collect();
        let mut mesh = NavMesh::from_polygons(&vertices, &polygons).unwrap();
        let islands = |mesh: &NavMesh| -> Vec<u32> {
            mesh.live
                .pieces
                .iter()
                .map(|pieces| pieces[0].island)
                .collect()
        };
        assert_eq!(islands(&mesh), [0, 1, 0, 2, 2, 2, 2, 2, 2]);

        // Standing on all of square 0, without touching square 2, moves the
        // first island's lowest piece past the second's, so their numbers
        // change places.
        let cover = [
            Point::new(-1000, -1000),
            Point::new(4000, -1000),
            Point::new(4000, 5000),
            Point::new(-1000, 5000),
        ];
        let id = mesh.add_obstacle(&cover, ObstacleKind::Avoid).unwrap();
        assert!(mesh.live.islands_are_fresh());
        assert_eq!(islands(&mesh), [NO_ISLAND, 0, 1, 2, 2, 2, 2, 2, 2]);

        mesh.remove_obstacle(id);
        assert!(mesh.live.islands_are_fresh());
        assert_eq!(islands(&mesh), [0, 1, 0, 2, 2, 2, 2, 2, 2]);
    }

    /// The island of the ground at each of `probes`, numbered in the order
    /// the islands are first met: `None` where there is no ordinary ground,
    /// off the mesh or avoided.
    fn islands_at(mesh: &NavMesh, probes: &[Point]) -> Vec<Option<usize>> {
        let mut met: Vec<u32> = Vec::new();
        probes
            .iter()
            .map(|&q| {
                let piece = mesh.live.piece(mesh.piece_at(q)?);
                if piece.avoid {
                    return None;
                }
                let at = met.iter().position(|&island| island == piece.island);
                Some(at.unwrap_or_else(|| {
                    met.push(piece.island);
                    met.len() - 1
                }))
            })
            .collect()
    }

    #[test]
    fn cost_areas_change_no_island() {
        let (mut near, mut fresh) = (0, 0);
        for seed in 1..=6_u64 {
            let mut rng = Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15));
            let (cols, rows) = (14, 10);
            let mut mesh = holed_grid(&mut rng, cols, rows);
            let mut edit = mesh.edit_obstacles();
            for k in 0..12 {
                let kind = if k % 3 == 0 {
                    ObstacleKind::Blocked
                } else {
                    ObstacleKind::Avoid
                };
                edit.add(&rectangle(&mut rng, cols, rows), kind).unwrap();
            }
            drop(edit);
            let probes: Vec<Point> = (0..cols as i32 * 4)
                .flat_map(|x| (0..rows as i32 * 4).map(move |y| (x, y)))
                .map(|(x, y)| Point::new(x * 1000 + 333, y * 1000 + 333))
                .collect();
            let before = islands_at(&mesh, &probes);

            let mut down = Vec::new();
            for step in 0..60 {
                let counted = mesh.live.fresh_counts;
                let mut edit = mesh.edit_obstacles();
                if !down.is_empty() && step % 3 == 2 {
                    let id = down.swap_remove(rng.below(down.len()));
                    assert!(edit.remove(id));
                } else {
                    let cost = ORDINARY_COST + 1 + rng.below(5000) as u16;
                    let shape = rectangle(&mut rng, cols, rows);
                    let id = edit.add(&shape, ObstacleKind::Costly(cost)).unwrap();
                    down.push(id);
                }
                drop(edit);
                assert!(mesh.live.islands_are_fresh(), "seed {seed}, step {step}");
                assert!(mesh.live.links_are_current(), "seed {seed}, step {step}");
                assert_eq!(
                    islands_at(&mesh, &probes),
                    before,
                    "seed {seed}, step {step}"
                );
                if mesh.live.fresh_counts == counted {
                    near += 1;
                } else {
                    fresh += 1;
                }
            }
        }
        // Ground that costs more splits and joins nothing, so the islands are
        // nearly always brought up to date from the polygons that changed.
        assert!(near > 5 * fresh, "{near} near, {fresh} afresh");
    }

    #[cfg(target_pointer_width = "64")]
    #[test]
    fn a_link_and_a_piece_hold_a_cost_in_the_room_they_had() {
        assert_eq!(size_of::<Link>(), 28);
        assert_eq!(size_of::<Piece>(), 96);
    }
}
