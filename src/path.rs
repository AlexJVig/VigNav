//! Path queries. A straight walk over ordinary ground is tried first. Failing
//! that, A* picks a corridor of pieces, paying each piece's cost for the
//! ground crossed in it, the funnel algorithm pulls the route taut inside it,
//! and corners the route can see past over ordinary ground are dropped.
//!
//! Cost areas (see [`ObstacleKind::Costly`](crate::ObstacleKind::Costly))
//! change which way a route goes, and nothing else. The search chooses the
//! corridor by price, and a shortcut is taken only over ordinary ground, so
//! it never costs more than the route it replaces. Inside the corridor the
//! route is by length alone: the funnel pulls it taut, and the search enters
//! each piece where the line to the goal crosses into it, so costs choose the
//! way and do not bend a route.

use std::cell::RefCell;
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::fmt;

use crate::geom::{Coord, Point, cross, crossing_point, dist, dot};
use crate::live::{Node, ORDINARY_COST, Piece};
use crate::mesh::{CONVEX_SLACK, Location, NavMesh, PolyId, asked_height};

/// A route across the mesh.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Path {
    /// The corners of the route, from the start to the goal inclusive. No
    /// two consecutive points are equal, so a route that starts on its goal
    /// is a single point. Every point between the first and the last is a
    /// corner of the mesh or of an obstacle.
    pub points: Vec<Point>,
    /// The polygons the route crosses or touches, in order. Each opens onto
    /// the next.
    pub corridor: Vec<PolyId>,
    /// The height of the ground at each point of `points`, in millimetres, on
    /// the surface the route is on there: where one surface passes over
    /// another, the point may lie over a polygon that is not the one the route
    /// walks. On a mesh with heights there is one for each point; on a mesh
    /// with no heights the list is empty. The heights are taken from the
    /// polygons the route is made from, never found again from the plan.
    ///
    /// A [`Follow`](crate::Follow) made from the route keeps them, and counts a
    /// point as seen, passed or arrived at only on its own level.
    pub heights: Vec<Coord>,
}

impl Path {
    /// Length of the route in millimetres, each leg rounded down.
    pub fn length(&self) -> i64 {
        self.points.windows(2).map(|leg| dist(leg[0], leg[1])).sum()
    }
}

/// Why no path was returned.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PathError {
    /// The start is further from the mesh than the snap distance.
    StartOffMesh,
    /// The goal is further from the mesh than the snap distance.
    GoalOffMesh,
    /// The start and the goal are on ground that does not connect.
    Unreachable,
}

impl fmt::Display for PathError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::StartOffMesh => "the start is off the mesh",
            Self::GoalOffMesh => "the goal is off the mesh",
            Self::Unreachable => "the goal cannot be reached from the start",
        })
    }
}

impl std::error::Error for PathError {}

/// How far off the mesh a point may be and still count as on it. Rounding
/// to the millimetre can leave a point this far outside the piece it
/// belongs to.
const TOUCHING: Coord = CONVEX_SLACK as Coord;

/// The most pieces a straight walk will look at before giving up. A route
/// query treats a walk that gives up as blocked, and the search takes over.
/// A walk that gives up has a trail of this many pieces and arrives nowhere,
/// which is how [`Follow`](crate::Follow) tells it from a walk that is blocked.
pub(crate) const TRAIL_LIMIT: usize = 2048;

/// What A* knows about a piece it has reached.
#[derive(Clone, Copy)]
struct Reached {
    cost: i64,
    closed: bool,
    /// The piece it was reached from.
    parent: Node,
    /// The opening it was entered by, left end first as the route sees it.
    gate: (Point, Point),
    /// Where the route is taken to enter it.
    entry: Point,
}

/// Working memory for a thread's queries. It is kept between them, so a
/// query costs what it touches and not the size of the mesh.
#[derive(Default)]
struct Scratch {
    /// The query that last wrote each slot of `state`.
    stamp: Vec<u32>,
    query: u32,
    state: Vec<Reached>,
    open: BinaryHeap<Reverse<(i64, i64, Node)>>,
    /// The pieces a straight walk has reached, each with the place in this
    /// list of the piece it was reached from.
    trail: Vec<(Node, u32)>,
    /// The walk that last reached each piece.
    walked: Vec<u32>,
    walk: u32,
}

impl Scratch {
    /// Makes ready for a straight walk over `total` pieces.
    fn begin_walk(&mut self, total: usize, root: Node) {
        if self.walked.len() < total {
            self.walked.resize(total, 0);
        }
        self.walk = self.walk.wrapping_add(1);
        if self.walk == 0 {
            self.walked.fill(0);
            self.walk = 1;
        }
        self.trail.clear();
        self.trail.push((root, u32::MAX));
    }

    /// Makes ready for a search over `total` pieces without clearing them.
    fn begin(&mut self, total: usize, start: Node, at: Point) {
        if self.stamp.len() < total {
            let blank = Reached {
                cost: 0,
                closed: false,
                parent: start,
                gate: (at, at),
                entry: at,
            };
            self.stamp.resize(total, 0);
            self.state.resize(total, blank);
        }
        self.query = self.query.wrapping_add(1);
        if self.query == 0 {
            self.stamp.fill(0);
            self.query = 1;
        }
        self.open.clear();
    }
}

thread_local! {
    static SCRATCH: RefCell<Scratch> = RefCell::new(Scratch::default());
}

/// Which ground a straight walk may step onto.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Ground {
    /// Not ground to be avoided, unless the walk already stands on some:
    /// what a route may cross.
    Ordinary,
    /// As `Ordinary`, and the walk never stands on a piece that costs more
    /// than [`ORDINARY_COST`]: it does not step through a link onto one, and
    /// it fails at once if it starts on one, even when it would arrive in
    /// that same piece. All of a walk that arrives is over ordinary ground, so
    /// its price is its length, which is as little as ground can cost: what a
    /// route may cut across without costing more. It is strict because a
    /// route's shortcut must provably never cost more than the corners it
    /// replaces.
    Cheap,
    /// As `Ordinary`, and the walk does not step through a link onto a piece
    /// that costs more than the piece it is leaving. There is no test on the
    /// piece it starts on, so a walk that starts on dear ground goes on over
    /// ground that costs the same or less, and one that starts on ordinary
    /// ground goes only over ordinary ground, as `Cheap` does. With no cost
    /// area it is `Ordinary` exactly. It is what a unit that follows a route
    /// sees by: it must not undo the route's choice by crossing dearer ground
    /// than it stands on, and it must not be stopped from seeing at all by
    /// standing on dear ground, which `Cheap` would do (a route's shortcut is
    /// the strict `Cheap`; a unit's need not be, as its price is not at stake).
    NoDearer,
    /// Any ground there is: what a unit may walk on.
    Any,
}

/// The level of a point that a walk is trying to get to: the height of the
/// route's ground there, and how far from it the ground that the walk arrives
/// on may be.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Level {
    /// The height of the point, in millimetres.
    pub(crate) height: Coord,
    /// The most the ground may differ from `height` and still be on the point's
    /// level, at the point itself. A negative gap is taken as 0.
    pub(crate) gap: Coord,
}

impl Level {
    /// Whether ground at `ground` millimetres is on this level at the point.
    fn holds(self, ground: Coord) -> bool {
        same_level(ground, self.height, self.gap, 0)
    }

    /// Whether the ground of the polygon of `node` at `point` is on this level.
    pub(crate) fn holds_at(self, mesh: &NavMesh, node: Node, point: Point) -> bool {
        self.holds(mesh.height_in(node.0 as usize, point))
    }
}

/// Whether two places are on one level: their heights, `a` and `b`, differ by
/// no more than `gap` plus `apart`, their distance on the plan. A negative
/// `gap` is taken as 0. Where the two are at one point on the plan, `apart` is
/// 0 and the heights must be within `gap` of each other.
///
/// Heights are within the coordinate limit, so the difference fits an `i64`
/// with room to spare. The distance is rounded down, which changes nothing:
/// the difference and the gap are whole.
pub(crate) fn same_level(a: Coord, b: Coord, gap: Coord, apart: i64) -> bool {
    i64::from(a).abs_diff(i64::from(b)) <= (i64::from(gap.max(0)) + apart) as u64
}

/// Where a straight walk is trying to get to.
#[derive(Clone, Copy)]
enum Arrive {
    /// This piece.
    At(Node),
    /// Any piece with this point in or on it.
    Around(Point),
    /// Any piece with this point in or on it whose polygon's ground there is on
    /// this level. A walk that reaches a piece with the point on it at another
    /// level, a deck over a road, goes on, and may arrive on the right one.
    Level(Point, Level),
}

impl Arrive {
    /// To any piece with `to` on it, and on `level` if there is one.
    fn around(to: Point, level: Option<Level>) -> Self {
        match level {
            Some(level) => Self::Level(to, level),
            None => Self::Around(to),
        }
    }
}

impl Path {
    fn straight(start: Point, goal: Point, corridor: Vec<PolyId>, heights: Vec<Coord>) -> Self {
        let points = if start == goal {
            vec![start]
        } else {
            vec![start, goal]
        };
        Self {
            points,
            corridor,
            heights,
        }
    }
}

impl NavMesh {
    /// Finds a route between two points, first moving each onto the mesh if
    /// it is within `snap` millimetres of it.
    ///
    /// The returned route starts and ends at the moved points. A goal on
    /// ground to be avoided is moved to the nearest ordinary ground the
    /// start can reach.
    ///
    /// A route is the cheapest one the search finds, where a millimetre of
    /// ground costs the thousandths of an ordinary millimetre that a cost area
    /// laid over it says (see [`ObstacleKind::Costly`](crate::ObstacleKind::Costly)).
    /// With no cost area on the mesh that is the shortest one it finds. A
    /// straight route is returned whenever a straight walk over ordinary
    /// ground is clear, and a corner is dropped only where the corner before
    /// it can see past it over ordinary ground, so a shortcut never costs more
    /// than the route it replaces. A goal or a start inside a cost area is
    /// reached, not moved, and the route is straight there where the search
    /// finds the straight corridor and the funnel pulls it straight.
    ///
    /// Costs choose the way a route goes, and do not bend it: the route is
    /// pulled taut by length inside the pieces the search chose, and each piece
    /// is entered at the point that aims at the goal. A route can therefore
    /// clip the corner of a cost area that a route bent at its border would
    /// miss. Routes read the cost, and so does a [`Follow`](crate::Follow),
    /// which skips and cuts corners only over ground that costs no more than
    /// the ground it steps from, so that it keeps to the ground its route
    /// chose. [`line_of_sight`](NavMesh::line_of_sight),
    /// [`cast`](NavMesh::cast) and a unit's moves treat the ground as ordinary.
    ///
    /// Each point is looked up by itself alone. Where a point is on more than
    /// one polygon (one surface over another, or a corner at which two walls
    /// meet, where the polygons on its two sides touch only at the corner) it
    /// is taken to be on the one with the lowest id. That may not be the one a
    /// unit standing there is on, and the first leg of the route can then be
    /// one the unit cannot walk. Plan a unit's route from its own
    /// [`Location`] with [`find_path_between`](NavMesh::find_path_between).
    ///
    /// On a mesh with heights, where one surface passes over another, the
    /// lowest id may not be the surface that is meant, for the goal as for the
    /// start. Find each end with [`nearest_at`](NavMesh::nearest_at) or
    /// [`nearest_reachable_at`](NavMesh::nearest_reachable_at), at the height
    /// of the surface meant, and route between the two places with
    /// [`find_path_between`](NavMesh::find_path_between).
    pub fn find_path(&self, start: Point, goal: Point, snap: Coord) -> Result<Path, PathError> {
        let reach = snap.max(TOUCHING);
        let (from, start) = self.snapped(start, reach).ok_or(PathError::StartOffMesh)?;
        let (to, goal) = self.snapped(goal, reach).ok_or(PathError::GoalOffMesh)?;
        self.route(from, start, to, goal)
            .ok_or(PathError::Unreachable)
    }

    /// Finds a route from `start` to the point nearest `goal` that the
    /// start can reach, if there is one within `reach` millimetres of the
    /// goal. The start is moved onto the mesh within the same distance.
    ///
    /// Use this where a unit ordered to somewhere it cannot go should get as
    /// near as it can: a goal inside a building or across a gap. The route
    /// pays the cost of the ground, as for [`find_path`](NavMesh::find_path).
    ///
    /// The start is looked up by its point alone, as for
    /// [`find_path`](NavMesh::find_path): where it is on more than one polygon
    /// it is taken to be on the one with the lowest id, which may not be the
    /// one a unit there is on. Plan a unit's route from its own [`Location`]
    /// instead: find the point with
    /// [`nearest_reachable`](NavMesh::nearest_reachable) and route to it with
    /// [`find_path_between`](NavMesh::find_path_between). On a mesh with
    /// heights, where one surface passes over another, the goal is taken on the
    /// lowest id too: find it with
    /// [`nearest_reachable_at`](NavMesh::nearest_reachable_at), at the height of
    /// the surface meant, and route to it the same way.
    pub fn find_path_toward(
        &self,
        start: Point,
        goal: Point,
        reach: Coord,
    ) -> Result<Path, PathError> {
        let reach = reach.max(TOUCHING);
        let (from, start) = self.snapped(start, reach).ok_or(PathError::StartOffMesh)?;
        let islands = self.outlets(from).0;
        let open = |piece: &Piece| !piece.avoid && islands.contains(&piece.island);
        let (to, goal) = self
            .nearest_piece(goal, reach, open)
            .ok_or(PathError::GoalOffMesh)?;
        self.route(from, start, to, goal)
            .ok_or(PathError::Unreachable)
    }

    /// Finds a route between two points whose polygons are already known,
    /// or `None` if they do not connect or either is under a blocking
    /// obstacle.
    ///
    /// Use this where the caller tracks which polygon a unit is on, and
    /// wherever polygons overlap and [`locate`](NavMesh::locate) cannot tell
    /// them apart. The place of a unit ([`Mover::at`](crate::Mover::at), or
    /// [`AgentView::at`](crate::AgentView::at) for a crowd) is the start to
    /// plan its route from. The polygon `locate` gives for its point can be
    /// another, with no way across to it from the unit: at a corner where two
    /// walls meet, say.
    ///
    /// The route pays the cost of the ground, as for
    /// [`find_path`](NavMesh::find_path).
    pub fn find_path_between(&self, start: Location, goal: Location) -> Option<Path> {
        let from = self.piece_in(start.poly.index(), start.point)?;
        let to = self.piece_in(goal.poly.index(), goal.point)?;
        self.route(from, start.point, to, goal.point)
    }

    /// The point nearest to `p`, within `max_dist` millimetres, that a route
    /// from `from` can reach.
    ///
    /// Where one surface passes over another, a nearest point that lies over
    /// both is on the one with the lowest id, whatever surface the caller
    /// means. For a mesh with heights,
    /// [`nearest_reachable_at`](NavMesh::nearest_reachable_at) takes the height
    /// of the surface.
    pub fn nearest_reachable(&self, from: Location, p: Point, max_dist: Coord) -> Option<Location> {
        let node = self.piece_in(from.poly.index(), from.point)?;
        let islands = self.outlets(node).0;
        let open = |piece: &Piece| !piece.avoid && islands.contains(&piece.island);
        let ((polygon, _), point) = self.nearest_piece(p, max_dist, open)?;
        Some(Location {
            poly: PolyId(polygon),
            point,
        })
    }

    /// The point nearest to `p` and to `height`, in millimetres, that a route
    /// from `from` can reach, if one lies within `max_dist` millimetres of `p`
    /// on the plan: the twin of
    /// [`nearest_reachable`](NavMesh::nearest_reachable) for a mesh where one
    /// surface passes over another.
    ///
    /// It judges as [`nearest_at`](NavMesh::nearest_at) does, over the pieces
    /// of ground that `nearest_reachable` allows: those that are not to be
    /// avoided, on an island a route from `from` reaches. Each is judged by
    /// the square of the distance on the plan from `p` to its point nearest
    /// to `p`, plus the square of the difference between `height` and the
    /// ground there. The least wins; a tie goes to the lowest polygon id, then
    /// the lowest piece. `max_dist` limits the distance on the plan alone.
    ///
    /// A `height` beyond [`COORD_LIMIT`](crate::geom::COORD_LIMIT) is read as
    /// the limit. A mesh with no heights gives what `nearest_reachable` gives,
    /// whatever the height.
    pub fn nearest_reachable_at(
        &self,
        from: Location,
        p: Point,
        height: Coord,
        max_dist: Coord,
    ) -> Option<Location> {
        if !self.has_heights() {
            return self.nearest_reachable(from, p, max_dist);
        }
        let node = self.piece_in(from.poly.index(), from.point)?;
        let islands = self.outlets(node).0;
        let open = |piece: &Piece| !piece.avoid && islands.contains(&piece.island);
        let ((polygon, _), point) =
            self.nearest_piece_at(p, asked_height(height), max_dist, open)?;
        Some(Location {
            poly: PolyId(polygon),
            point,
        })
    }

    /// Whether a unit at `from` can walk straight to `to`. Returns where it
    /// arrives, which is `to` with the polygon it is on, or `None` if
    /// anything is in the way or `to` is off the mesh.
    ///
    /// Touching a wall or a corner is allowed; squeezing between two
    /// obstacles that meet at a point is not.
    pub fn line_of_sight(&self, from: Location, to: Point) -> Option<Location> {
        self.sight(from, to, Ground::Ordinary, None)
    }

    /// [`line_of_sight`](NavMesh::line_of_sight) to a point on a given level: the
    /// walk arrives only on a piece that has `to` on it and whose polygon's
    /// ground there is within `gap` of `height` (see [`same_level`]), and goes
    /// on past a piece with `to` on it at another level. Not public: a
    /// [`Follow`](crate::Follow) with a route that has heights sees by it.
    pub(crate) fn line_of_sight_at(
        &self,
        from: Location,
        to: Point,
        height: Coord,
        gap: Coord,
    ) -> Option<Location> {
        self.sight(from, to, Ground::Ordinary, Some(Level { height, gap }))
    }

    /// Whether a unit at `from` can walk straight to `to` without stepping
    /// onto ground that costs more than the ground it steps from: where it is
    /// `Some` it is what [`line_of_sight`](NavMesh::line_of_sight) gives, and it
    /// is `None` where the walk would step up onto dearer ground. With no cost
    /// area on the mesh it is `line_of_sight` exactly.
    ///
    /// From ordinary ground it sees only over ordinary ground, so a unit
    /// beside a cost area does not see across it. From inside a cost area it
    /// sees the whole of that area and out onto ground that costs less, but
    /// not into ground that costs more. A follower uses it to skip and to cut
    /// corners, so that it does not undo what its route chose (a route goes
    /// round a cost area where that is cheaper) and is not stopped from seeing
    /// by standing on dear ground (see
    /// [`Follow::update`](crate::Follow::update)). A route's own shortcut is
    /// stricter: it must never cost more than the corners it drops, so it goes
    /// only over ordinary ground. Not public: the straight walks of the
    /// crate's users stay blind to the cost.
    pub(crate) fn sight_no_dearer(&self, from: Location, to: Point) -> Option<Location> {
        self.sight(from, to, Ground::NoDearer, None)
    }

    /// [`sight_no_dearer`](NavMesh::sight_no_dearer) to a point on a given
    /// level, as [`line_of_sight_at`](NavMesh::line_of_sight_at) is to
    /// [`line_of_sight`](NavMesh::line_of_sight).
    pub(crate) fn sight_no_dearer_at(
        &self,
        from: Location,
        to: Point,
        height: Coord,
        gap: Coord,
    ) -> Option<Location> {
        self.sight(from, to, Ground::NoDearer, Some(Level { height, gap }))
    }

    /// The walk behind [`line_of_sight`](NavMesh::line_of_sight) and
    /// [`sight_no_dearer`](NavMesh::sight_no_dearer), over the ground `ground`
    /// allows, to a piece with `to` on it, on `level` if there is one.
    fn sight(
        &self,
        from: Location,
        to: Point,
        ground: Ground,
        level: Option<Level>,
    ) -> Option<Location> {
        let root = self.piece_in(from.poly.index(), from.point)?;
        if !to.in_range() {
            return None;
        }
        SCRATCH.with_borrow_mut(|scratch| {
            let arrive = Arrive::around(to, level);
            let end = self.walk(scratch, root, from.point, to, arrive, ground)?;
            Some(Location {
                poly: PolyId(scratch.trail[end].0.0),
                point: to,
            })
        })
    }

    /// Walks the straight line from `s`, on the piece `root`, to `t`, over any
    /// ground, and hands what it found to `then`: the piece the walk
    /// arrived on, if it did, and every piece it reached, each with the place
    /// in the list of the piece it was reached from. With a `level`, the walk
    /// arrives only on a piece whose polygon's ground at `t` is on it.
    ///
    /// A walk that reaches more than `TRAIL_LIMIT` pieces gives up, as it
    /// does for [`line_of_sight`](NavMesh::line_of_sight).
    pub(crate) fn straight_walk<R>(
        &self,
        root: Node,
        s: Point,
        t: Point,
        level: Option<Level>,
        then: impl FnOnce(Option<Node>, &[(Node, u32)]) -> R,
    ) -> R {
        self.walk_around(root, s, t, Ground::Any, level, then)
    }

    /// Walks one leg of a route as [`shorten`](NavMesh::shorten) walks it: from
    /// `s`, on the piece `root`, to `t`, over ordinary ground, never stepping
    /// onto ground to be avoided unless the walk already stands on some. As
    /// [`straight_walk`](NavMesh::straight_walk) does, it hands what it found
    /// to `then`: the piece the walk arrived on, if it did, and every piece it
    /// reached, each with the place in the list of the piece it was reached
    /// from.
    ///
    /// The piece arrived on has `t` in it or on it, and is on `level` if there
    /// is one. A point on a corner of the mesh is on several pieces, and the
    /// walk of the next leg, which starts there, may have to start on another
    /// of them. `then` must not start another walk.
    pub(crate) fn leg_walk<R>(
        &self,
        root: Node,
        s: Point,
        t: Point,
        level: Option<Level>,
        then: impl FnOnce(Option<Node>, &[(Node, u32)]) -> R,
    ) -> R {
        self.walk_around(root, s, t, Ground::Ordinary, level, then)
    }

    /// The walk behind [`straight_walk`](NavMesh::straight_walk) and
    /// [`leg_walk`](NavMesh::leg_walk): to any piece with `t` in or on it, on
    /// `level` if there is one, over the ground `ground` allows.
    fn walk_around<R>(
        &self,
        root: Node,
        s: Point,
        t: Point,
        ground: Ground,
        level: Option<Level>,
        then: impl FnOnce(Option<Node>, &[(Node, u32)]) -> R,
    ) -> R {
        SCRATCH.with_borrow_mut(|scratch| {
            let end = self.walk(scratch, root, s, t, Arrive::around(t, level), ground);
            then(end.map(|at| scratch.trail[at].0), &scratch.trail)
        })
    }

    /// The piece `p` is on, or the nearest point of the mesh within `reach`.
    fn snapped(&self, p: Point, reach: Coord) -> Option<(Node, Point)> {
        match self.piece_at(p) {
            Some(node) => Some((node, p)),
            None => self.nearest_piece(p, reach, |_| true),
        }
    }

    /// The islands a route starting on this piece can reach, and the
    /// avoided ground it may cross on the way out.
    fn outlets(&self, from: Node) -> (Vec<u32>, Vec<Node>) {
        let piece = self.live.piece(from);
        if !piece.avoid {
            return (vec![piece.island], Vec::new());
        }
        let (mut islands, mut ground) = (Vec::new(), vec![from]);
        let mut next = 0;
        while next < ground.len() {
            for link in &self.live.piece(ground[next]).links {
                let other = self.live.piece(link.to);
                if !other.avoid {
                    if !islands.contains(&other.island) {
                        islands.push(other.island);
                    }
                } else if !ground.contains(&link.to) {
                    ground.push(link.to);
                }
            }
            next += 1;
        }
        (islands, ground)
    }

    /// A route between two points on known pieces.
    fn route(&self, from: Node, start: Point, to: Node, goal: Point) -> Option<Path> {
        let (first, last) = (self.live.piece(from), self.live.piece(to));
        let (to, goal) = if first.avoid || last.avoid {
            let (islands, ground) = self.outlets(from);
            if last.avoid && !ground.contains(&to) {
                // The goal is on ground this route may not enter: stop at
                // the nearest ordinary ground instead. On a mesh with heights
                // that is the nearest to the goal's own surface too, so that a
                // goal on a deck does not end on the road beneath it.
                let open = |piece: &Piece| !piece.avoid && islands.contains(&piece.island);
                if self.has_heights() {
                    let height = self.height_in(to.0 as usize, goal);
                    self.nearest_piece_at(goal, height, Coord::MAX, open)?
                } else {
                    self.nearest_piece(goal, Coord::MAX, open)?
                }
            } else if !last.avoid && !islands.contains(&last.island) {
                return None;
            } else {
                (to, goal)
            }
        } else if first.island != last.island {
            return None;
        } else {
            (to, goal)
        };
        if from == to {
            let heights = self.straight_heights(from, start, to, goal);
            return Some(Path::straight(start, goal, vec![PolyId(from.0)], heights));
        }
        SCRATCH.with_borrow_mut(|scratch| {
            // The straight line first, but only where it is over ordinary
            // ground: over dearer ground it may cost more than a way round.
            if let Some(end) = self.walk(scratch, from, start, goal, Arrive::At(to), Ground::Cheap)
            {
                let mut corridor = Vec::new();
                extend_corridor(&mut corridor, &scratch.trail, end);
                let heights = self.straight_heights(from, start, to, goal);
                return Some(Path::straight(start, goal, corridor, heights));
            }
            let (gates, chain) = self.search(scratch, from, start, to, goal)?;
            let (points, heights) = if self.has_heights() {
                // Each corner is the end of a gate between two pieces of the
                // chain: read its height from the first of them. The funnel
                // says which gate each point came from (the start from none,
                // the goal from the last).
                let mut at = vec![0];
                let points = funnel(start, goal, &gates, |gate| at.push(gate));
                let heights = points
                    .iter()
                    .zip(&at)
                    .map(|(&point, &gate)| {
                        let piece = chain[gate.saturating_sub(1)];
                        self.height_in(piece.0 as usize, point)
                    })
                    .collect();
                (points, heights)
            } else {
                (pull_taut(start, goal, &gates), Vec::new())
            };
            Some(self.shorten(scratch, points, heights, chain))
        })
    }

    /// The heights of a straight route from `start` on the piece `from` to
    /// `goal` on the piece `to`: the start from the polygon of the one, the goal
    /// from the polygon of the other, and one height for a route of one point.
    /// Empty on a mesh with no heights.
    fn straight_heights(&self, from: Node, start: Point, to: Node, goal: Point) -> Vec<Coord> {
        if !self.has_heights() {
            return Vec::new();
        }
        let first = self.height_in(from.0 as usize, start);
        if start == goal {
            vec![first]
        } else {
            vec![first, self.height_in(to.0 as usize, goal)]
        }
    }

    /// Follows the straight line from `s`, on the piece `root`, to `t`,
    /// stepping from piece to piece through the openings the line passes
    /// through. Returns the place in `trail` of the piece arrived in.
    ///
    /// Every opening stepped through holds a point of the line, and a
    /// convex piece holds the line between any two of its points, so the
    /// pieces on the way to the arrival cover the line without a gap. An
    /// opening is closed at both ends: the line may run along a wall or
    /// touch a corner, and the walk then goes round that corner through
    /// whatever pieces meet there.
    ///
    /// With [`Ground::Ordinary`] the walk will not step from ordinary
    /// ground onto ground to be avoided; with [`Ground::Any`] it will. With
    /// [`Ground::Cheap`] it also never stands on a piece that costs more than
    /// [`ORDINARY_COST`]: it fails at once if the piece it starts on does, and
    /// does not step through a link onto one that does. With
    /// [`Ground::NoDearer`] it does not step through a link onto a piece that
    /// costs more than the piece it leaves, and starts on any piece. The cost
    /// of ground is read nowhere else in a walk.
    ///
    /// With [`Arrive::Level`] the walk arrives on a piece that has the point on
    /// it only if the ground of the piece's polygon there is on the point's
    /// level; on any other it goes on, through the links it would have taken, so
    /// that it can still arrive on a piece of another surface that has the
    /// point on it. Only a piece that has the point on it reads a height.
    fn walk(
        &self,
        scratch: &mut Scratch,
        root: Node,
        s: Point,
        t: Point,
        arrive: Arrive,
        ground: Ground,
    ) -> Option<usize> {
        let live = &self.live;
        if ground == Ground::Cheap && live.piece(root).cost > ORDINARY_COST {
            return None;
        }
        scratch.begin_walk(live.total(), root);
        scratch.walked[live.slot(root)] = scratch.walk;
        let mut head = 0;
        while head < scratch.trail.len() {
            let node = scratch.trail[head].0;
            let piece = live.piece(node);
            let there = match arrive {
                Arrive::At(goal) => node == goal,
                Arrive::Around(point) => piece.contains(point),
                Arrive::Level(point, level) => {
                    piece.contains(point) && level.holds_at(self, node, point)
                }
            };
            if there {
                return Some(head);
            }
            for link in piece.links.iter().filter(|_| s != t) {
                let slot = live.slot(link.to);
                if scratch.walked[slot] == scratch.walk {
                    continue;
                }
                if link.avoid && !piece.avoid && ground != Ground::Any {
                    continue;
                }
                if ground == Ground::Cheap && link.cost > ORDINARY_COST {
                    continue;
                }
                if ground == Ground::NoDearer && link.cost > piece.cost {
                    continue;
                }
                // Seen from inside, an opening starts on the right of
                // anything leaving through it and ends on the left.
                if cross(s, t, link.from) > 0 || cross(s, t, link.until) < 0 {
                    continue;
                }
                // It must also lie between the two ends of the line.
                let before = |p: Point| dot(s, t, p) < 0;
                let beyond = |p: Point| dot(t, s, p) < 0;
                if (before(link.from) && before(link.until))
                    || (beyond(link.from) && beyond(link.until))
                {
                    continue;
                }
                if scratch.trail.len() == TRAIL_LIMIT {
                    return None;
                }
                scratch.walked[slot] = scratch.walk;
                scratch.trail.push((link.to, head as u32));
            }
            head += 1;
        }
        None
    }

    /// A* over pieces. Returns the openings from start to goal, left end
    /// first, and the pieces they lead through.
    ///
    /// Each piece is entered where the shortest route from the previous
    /// entry point to the goal crosses the opening into it. That is exact
    /// while the goal is in sight and a close estimate otherwise, so the
    /// corridor is good rather than provably shortest.
    ///
    /// Prices are in thousandths of a millimetre of ordinary ground. A step
    /// costs the distance from where the piece was entered to where it is
    /// left, times the cost of the piece crossed. The estimate of what is
    /// left is the straight distance at [`ORDINARY_COST`], which no ground
    /// undercuts; but for a link onto the goal's own piece it is the distance
    /// from the crossing to the goal times that piece's cost, which is exact,
    /// the rest of the way lying in that one convex piece. The heap's order
    /// and the ties are as they always were: by estimated total, then by what
    /// is left, then by piece. With every cost at [`ORDINARY_COST`], each
    /// number is the one a search by length would have, times 1000, so the
    /// order of the heap is the same and so is every route.
    ///
    /// Prices are `i64`. One step is at most the longest distance on the
    /// mesh (under 2^31 millimetres) times the largest cost (under 2^16),
    /// under 2^47, so a product cannot overflow. A sum could only after
    /// 2^16 such steps, a route of over 10^8 km, so the sums saturate and
    /// nothing more is done about it: a saturated price is the same on every
    /// machine, and ties then break as always.
    #[allow(clippy::type_complexity)]
    fn search(
        &self,
        scratch: &mut Scratch,
        from: Node,
        start: Point,
        to: Node,
        goal: Point,
    ) -> Option<(Vec<(Point, Point)>, Vec<Node>)> {
        let live = &self.live;
        scratch.begin(live.total(), from, start);
        let first = live.slot(from);
        scratch.stamp[first] = scratch.query;
        scratch.state[first] = Reached {
            cost: 0,
            closed: false,
            parent: from,
            gate: (start, start),
            entry: start,
        };
        // Ordered by estimated total, then by price left, then by piece, so
        // ties always break the same way.
        let remaining = dist(start, goal) * i64::from(ORDINARY_COST);
        scratch.open.push(Reverse((remaining, remaining, from)));

        let mut arrived = false;
        while let Some(Reverse((_, _, node))) = scratch.open.pop() {
            let slot = live.slot(node);
            if scratch.state[slot].closed {
                continue;
            }
            scratch.state[slot].closed = true;
            if node == to {
                arrived = true;
                break;
            }
            let Reached { cost, entry, .. } = scratch.state[slot];
            let piece = live.piece(node);
            for link in &piece.links {
                if link.avoid && !piece.avoid {
                    continue;
                }
                let at = live.slot(link.to);
                let known = scratch.stamp[at] == scratch.query;
                if known && scratch.state[at].closed {
                    continue;
                }
                let crossing = crossing_point(entry, goal, link.from, link.until);
                let reached = cost.saturating_add(dist(entry, crossing) * i64::from(piece.cost));
                if !known || reached < scratch.state[at].cost {
                    scratch.stamp[at] = scratch.query;
                    scratch.state[at] = Reached {
                        cost: reached,
                        closed: false,
                        parent: node,
                        gate: (link.until, link.from),
                        entry: crossing,
                    };
                    let price = if link.to == to {
                        link.cost
                    } else {
                        ORDINARY_COST
                    };
                    let remaining = dist(crossing, goal) * i64::from(price);
                    scratch.open.push(Reverse((
                        reached.saturating_add(remaining),
                        remaining,
                        link.to,
                    )));
                }
            }
        }
        if !arrived {
            return None;
        }

        let mut gates = Vec::new();
        let mut chain = vec![to];
        let mut node = to;
        while node != from {
            let reached = scratch.state[live.slot(node)];
            gates.push(reached.gate);
            node = reached.parent;
            chain.push(node);
        }
        gates.reverse();
        chain.reverse();
        Some((gates, chain))
    }

    /// Drops every corner of a taut route that the corner before it can see
    /// past over ordinary ground ([`Ground::Cheap`]), and lists the polygons
    /// the result crosses. `taut_heights` are the heights of the taut route's
    /// points, empty on a mesh with no heights.
    ///
    /// The taut route is the shortest inside the corridor A* chose. Where a
    /// straight line reaches further than the corridor allowed, the corridor
    /// was the wrong one there and the line is better: the line is over
    /// ordinary ground, so it costs its length and no more, and the two legs
    /// it replaces are together no shorter, with no millimetre of them
    /// cheaper. So a shortcut never raises the price of a route. A corner is
    /// kept where the line past it would cross ground that costs more, even
    /// where that would be cheaper than the way round: the search weighs
    /// that, and a line is not weighed against it.
    ///
    /// A route that has lost a corner is walked again, leg by leg, and each of
    /// its points is read from the polygon of the piece that walk arrived on,
    /// the first from the start piece: a point may lie over a polygon of the
    /// corridor that the route does not walk there. Where the route falls back
    /// to the taut one, so do its heights.
    fn shorten(
        &self,
        scratch: &mut Scratch,
        taut: Vec<Point>,
        taut_heights: Vec<Coord>,
        chain: Vec<Node>,
    ) -> Path {
        let (from, to) = (chain[0], chain[chain.len() - 1]);
        let as_found = |points: Vec<Point>, heights: Vec<Coord>| {
            let mut corridor: Vec<PolyId> = chain.iter().map(|node| PolyId(node.0)).collect();
            corridor.dedup();
            Path {
                points,
                corridor,
                heights,
            }
        };
        let arrive = |points: &[Point], k: usize| {
            if k + 1 == points.len() {
                Arrive::At(to)
            } else {
                Arrive::Around(points[k])
            }
        };

        // A route with one corner cannot lose it: the straight line from
        // start to goal has already been tried.
        let mut points = taut.clone();
        let mut dropped = false;
        let (mut i, mut along) = (0, 0);
        while points.len() > 3 && i + 2 < points.len() {
            // Stand on a piece of the corridor that has this corner on it.
            while along + 1 < chain.len() && !self.live.piece(chain[along]).contains(points[i]) {
                along += 1;
            }
            let past = arrive(&points, i + 2);
            if self
                .walk(
                    scratch,
                    chain[along],
                    points[i],
                    points[i + 2],
                    past,
                    Ground::Cheap,
                )
                .is_some()
            {
                points.remove(i + 1);
                dropped = true;
            } else {
                i += 1;
            }
        }
        if !dropped {
            return as_found(taut, taut_heights);
        }

        // The route has left the corridor, so find what it crosses now.
        let mut corridor = vec![PolyId(from.0)];
        let mut heights = Vec::new();
        let tracking = self.has_heights();
        if tracking {
            heights.reserve_exact(points.len());
            heights.push(self.height_in(from.0 as usize, points[0]));
        }
        let mut root = from;
        for i in 0..points.len() - 1 {
            let next = arrive(&points, i + 1);
            let Some(end) = self.walk(
                scratch,
                root,
                points[i],
                points[i + 1],
                next,
                Ground::Ordinary,
            ) else {
                // Every leg was walked once already. If rounding now says
                // otherwise, keep the route as A* found it.
                return as_found(taut, taut_heights);
            };
            root = scratch.trail[end].0;
            if tracking {
                heights.push(self.height_in(root.0 as usize, points[i + 1]));
            }
            extend_corridor(&mut corridor, &scratch.trail, end);
        }
        Path {
            points,
            corridor,
            heights,
        }
    }
}

/// Adds the polygons a straight walk passed through, from its start to the
/// piece at `end`, leaving out any repeat of the polygon before.
fn extend_corridor(corridor: &mut Vec<PolyId>, trail: &[(Node, u32)], end: usize) {
    let mut walked = Vec::new();
    let mut at = end as u32;
    while at != u32::MAX {
        let (node, parent) = trail[at as usize];
        walked.push(PolyId(node.0));
        at = parent;
    }
    for &poly in walked.iter().rev() {
        if corridor.last() != Some(&poly) {
            corridor.push(poly);
        }
    }
}

/// The funnel algorithm: the shortest route from `start` to `goal` that
/// passes through every portal in order. Each portal is `(left, right)` as
/// seen by someone walking the route.
fn pull_taut(start: Point, goal: Point, portals: &[(Point, Point)]) -> Vec<Point> {
    funnel(start, goal, portals, |_| {})
}

/// [`pull_taut`], and `note` is called, as each point after the first is added
/// to the route, with the gate it came from. The start is gate 0, the portal `k`
/// of `portals` is gate `k + 1`, and the goal is the last gate. A corner is an
/// end of a portal, so it is noted as that portal's gate; the goal is noted as
/// the last.
fn funnel(
    start: Point,
    goal: Point,
    portals: &[(Point, Point)],
    mut note: impl FnMut(usize),
) -> Vec<Point> {
    let mut gates = Vec::with_capacity(portals.len() + 2);
    gates.push((start, start));
    gates.extend_from_slice(portals);
    gates.push((goal, goal));

    let mut points = vec![start];
    let mut push = |p: Point, gate: usize| {
        if points.last() != Some(&p) {
            points.push(p);
            note(gate);
        }
    };

    // The funnel is the wedge at `apex` between the rays to `right` and to
    // `left`. Each gate narrows it; when one side crosses the other, the
    // side that was crossed is a corner of the route and the next apex.
    let (mut apex, mut left, mut right) = (start, start, start);
    let (mut left_at, mut right_at) = (0, 0);
    let mut i = 1;
    while i < gates.len() {
        let (new_left, new_right) = gates[i];

        if cross(apex, right, new_right) >= 0 {
            if apex == right || cross(apex, left, new_right) < 0 {
                right = new_right;
                right_at = i;
            } else {
                push(left, left_at);
                apex = left;
                i = left_at + 1;
                (left, right, left_at, right_at) = (apex, apex, left_at, left_at);
                continue;
            }
        }

        if cross(apex, left, new_left) <= 0 {
            if apex == left || cross(apex, right, new_left) > 0 {
                left = new_left;
                left_at = i;
            } else {
                push(right, right_at);
                apex = right;
                i = right_at + 1;
                (left, right, left_at, right_at) = (apex, apex, right_at, right_at);
                continue;
            }
        }

        i += 1;
    }
    push(goal, gates.len() - 1);
    points
}

#[cfg(test)]
pub(crate) mod tests {
    use super::*;
    use crate::live::ObstacleKind;

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    /// A 20 m square of ground, one polygon, with `areas` laid over it as
    /// rectangles given in metres (left, bottom, right, top).
    fn square_with(areas: &[([Coord; 4], ObstacleKind)]) -> NavMesh {
        let corners = [p(0, 0), p(20_000, 0), p(20_000, 20_000), p(0, 20_000)];
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        for &([x0, y0, x1, y1], kind) in areas {
            let shape = [
                p(x0 * 1000, y0 * 1000),
                p(x1 * 1000, y0 * 1000),
                p(x1 * 1000, y1 * 1000),
                p(x0 * 1000, y1 * 1000),
            ];
            mesh.add_obstacle(&shape, kind).unwrap();
        }
        mesh
    }

    /// A plaza with a platform over part of it, and a ramp up to it that lies
    /// flush against the plaza at each side. Polygons 0 (the strip west of the
    /// ramp), 1 (south), 2 (north) and 3 (under the platform) are at height 0; 4
    /// is the ramp, from its foot on the edge x = 10 m between 0 and 4 up to 6 m
    /// at x = 20 m; 5 is the platform at 6 m. The foot of the ramp, (10 m, 8 m),
    /// is a corner of polygons 0, 1 and 4.
    pub(crate) fn plaza_and_platform() -> NavMesh {
        let polygons: [&[(i32, i32, i32)]; 6] = [
            &[
                (0, 0, 0),
                (10, 0, 0),
                (10, 8, 0),
                (10, 12, 0),
                (10, 20, 0),
                (0, 20, 0),
            ],
            &[(10, 0, 0), (40, 0, 0), (40, 8, 0), (16, 8, 0), (10, 8, 0)],
            &[
                (10, 12, 0),
                (16, 12, 0),
                (40, 12, 0),
                (40, 20, 0),
                (10, 20, 0),
            ],
            &[(16, 8, 0), (40, 8, 0), (40, 12, 0), (16, 12, 0)],
            &[(10, 8, 0), (20, 8, 6), (20, 12, 6), (10, 12, 0)],
            &[(20, 8, 6), (38, 8, 6), (38, 12, 6), (20, 12, 6)],
        ];
        let (mut vertices, mut heights, mut lists) = (Vec::new(), Vec::new(), Vec::new());
        for corners in polygons {
            let first = vertices.len() as u32;
            for &(x, y, height) in corners {
                vertices.push(p(x * 1000, y * 1000));
                heights.push(height * 1000);
            }
            lists.push((first..vertices.len() as u32).collect::<Vec<u32>>());
        }
        NavMesh::from_polygons_with_heights(&vertices, &heights, &lists).unwrap()
    }

    fn at(poly: u32, point: Point) -> Location {
        Location {
            poly: PolyId(poly),
            point,
        }
    }

    /// Whether a straight walk from `s` to `t` over any ground, starting on the
    /// piece `s` is on, arrives where `arrive` says, and on which polygon.
    fn walks_to(mesh: &NavMesh, s: Location, t: Point, arrive: Arrive) -> Option<u32> {
        let root = mesh.piece_in(s.poly.index(), s.point).unwrap();
        SCRATCH.with_borrow_mut(|scratch| {
            let head = mesh.walk(scratch, root, s.point, t, arrive, Ground::Any)?;
            Some(scratch.trail[head].0.0)
        })
    }

    /// Whether a straight walk over `ground` from `s` to `t` arrives, starting
    /// on the piece `s` is on.
    fn walks(mesh: &NavMesh, s: Point, t: Point, ground: Ground) -> bool {
        let root = mesh.piece_at(s).unwrap();
        SCRATCH
            .with_borrow_mut(|scratch| mesh.walk(scratch, root, s, t, Arrive::Around(t), ground))
            .is_some()
    }

    #[test]
    fn a_cheap_walk_never_stands_on_ground_that_costs_more() {
        let dear = ([8, 0, 12, 20], ObstacleKind::Costly(1001));
        let mesh = square_with(&[dear]);
        let (left, right, inside) = (p(2_000, 10_000), p(18_000, 10_000), p(10_000, 10_000));
        // Across the area: any other walk goes, a cheap one does not, however
        // little more the ground costs.
        assert!(walks(&mesh, left, right, Ground::Ordinary));
        assert!(walks(&mesh, left, right, Ground::Any));
        assert!(!walks(&mesh, left, right, Ground::Cheap));
        // Up to the area, and in it.
        assert!(walks(&mesh, left, inside, Ground::Ordinary));
        assert!(!walks(&mesh, left, inside, Ground::Cheap));
        // From inside it, out, and to another point in the same piece: a walk
        // that starts on ground that costs more fails at once, even when it
        // would arrive in the piece it starts on.
        assert!(walks(&mesh, inside, right, Ground::Ordinary));
        assert!(!walks(&mesh, inside, right, Ground::Cheap));
        let also_inside = p(11_000, 12_000);
        assert!(walks(&mesh, inside, also_inside, Ground::Ordinary));
        assert!(walks(&mesh, inside, also_inside, Ground::Any));
        assert!(!walks(&mesh, inside, also_inside, Ground::Cheap));
        // Beside the area, and along its edge, the ground is ordinary.
        assert!(walks(
            &mesh,
            p(2_000, 2_000),
            p(7_000, 18_000),
            Ground::Cheap
        ));
        assert!(walks(&mesh, left, p(8_000, 15_000), Ground::Cheap));
    }

    fn walks_no_dearer(mesh: &NavMesh, from: Point, to: Point) -> bool {
        walks(mesh, from, to, Ground::NoDearer)
    }

    #[test]
    fn a_walk_that_steps_no_dearer_starts_on_any_ground_and_never_steps_up() {
        // A 4000 area with an 8000 area inside it, and a 1500 area beside it
        // that touches it, on ground that is ordinary elsewhere.
        let mesh = square_with(&[
            ([4, 0, 12, 20], ObstacleKind::Costly(4000)),
            ([7, 5, 9, 15], ObstacleKind::Costly(8000)),
            ([12, 0, 16, 20], ObstacleKind::Costly(1500)),
        ]);
        let ordinary = p(2_000, 10_000);
        let (shallow, deep) = (p(5_000, 3_000), p(8_000, 10_000));
        let (light, far) = (p(14_000, 10_000), p(18_000, 10_000));
        let sees = |from, to| walks_no_dearer(&mesh, from, to);
        // From ordinary ground, only over ordinary ground.
        assert!(sees(ordinary, p(3_000, 4_000)));
        assert!(!sees(ordinary, shallow));
        assert!(!sees(ordinary, far));
        // From inside the 4000 area, all of it, and out onto cheaper ground; but
        // not into the 8000 area inside it.
        assert!(sees(shallow, p(6_000, 2_000)));
        assert!(sees(shallow, ordinary));
        assert!(sees(shallow, p(14_000, 3_000)));
        assert!(sees(shallow, p(18_000, 3_000)));
        assert!(!sees(shallow, deep));
        // From the 8000 area, everywhere that costs no more: up onto the 4000,
        // across it, and out.
        assert!(sees(deep, p(8_000, 12_000)));
        assert!(sees(deep, shallow));
        assert!(sees(deep, ordinary));
        assert!(sees(deep, far));
        // From the 1500 area, onto ordinary ground, but not up into the 4000.
        assert!(sees(light, far));
        assert!(sees(light, p(15_000, 3_000)));
        assert!(!sees(light, shallow));
        // A walk that comes down and then goes up again is stopped where it
        // goes up: out of the 1500 area across ordinary ground into a 4000 one.
        let mesh = square_with(&[
            ([4, 0, 8, 20], ObstacleKind::Costly(4000)),
            ([12, 0, 16, 20], ObstacleKind::Costly(1500)),
        ]);
        assert!(walks_no_dearer(&mesh, p(14_000, 10_000), p(10_000, 10_000)));
        assert!(!walks_no_dearer(&mesh, p(14_000, 10_000), p(6_000, 10_000)));
        assert!(walks_no_dearer(&mesh, p(6_000, 10_000), p(10_000, 10_000)));
        assert!(!walks_no_dearer(&mesh, p(6_000, 10_000), p(14_000, 10_000)));
    }

    #[test]
    fn a_walk_that_steps_no_dearer_is_an_ordinary_walk_where_no_ground_costs_more() {
        let (left, right) = (p(2_000, 10_000), p(18_000, 10_000));
        // Ground that costs the ordinary price, and none at all.
        for mesh in [
            square_with(&[([8, 0, 12, 20], ObstacleKind::Costly(1000))]),
            square_with(&[]),
        ] {
            assert!(walks_no_dearer(&mesh, left, right));
        }
        // Ground to be avoided: as `Ordinary`, whatever its cost.
        let avoided = ([8, 0, 12, 20], ObstacleKind::Avoid);
        let mesh = square_with(&[avoided]);
        let inside = p(9_000, 10_000);
        assert!(!walks_no_dearer(&mesh, left, right));
        assert!(walks_no_dearer(&mesh, inside, right));
        // A walk that starts inside an area that costs more goes on to the
        // ordinary ground beside it, where a cheap walk fails at once.
        let mesh = square_with(&[([8, 0, 12, 20], ObstacleKind::Costly(2000))]);
        assert!(walks_no_dearer(&mesh, inside, right));
        assert!(!walks(&mesh, inside, right, Ground::Cheap));
        assert!(walks_no_dearer(&mesh, inside, p(11_000, 12_000)));
        // But not across it from the ordinary ground beside it.
        assert!(!walks_no_dearer(&mesh, left, right));
    }

    #[test]
    fn a_cheap_walk_is_an_ordinary_walk_where_no_ground_costs_more() {
        // Ground that costs the ordinary price, and the walls and avoided
        // ground of an ordinary walk, are as they were.
        let plain = ObstacleKind::Costly(1000);
        let mesh = square_with(&[([8, 0, 12, 20], plain)]);
        let (left, right) = (p(2_000, 10_000), p(18_000, 10_000));
        assert!(walks(&mesh, left, right, Ground::Cheap));

        let avoided = ([8, 0, 12, 20], ObstacleKind::Avoid);
        let mesh = square_with(&[avoided]);
        assert!(!walks(&mesh, left, right, Ground::Ordinary));
        assert!(!walks(&mesh, left, right, Ground::Cheap));
        assert!(walks(&mesh, left, right, Ground::Any));
        // A walk that starts on avoided ground may go on over it.
        let inside = p(9_000, 10_000);
        assert!(walks(&mesh, inside, right, Ground::Cheap));
        // But not if the avoided ground costs more.
        let mesh = square_with(&[avoided, ([8, 0, 12, 20], ObstacleKind::Costly(2000))]);
        assert!(walks(&mesh, inside, right, Ground::Ordinary));
        assert!(!walks(&mesh, inside, right, Ground::Cheap));
    }

    /// Runs `shorten` on a taut route over `mesh` whose corridor is the pieces
    /// at `along`, and gives the points that are left.
    fn shortened(mesh: &NavMesh, taut: &[Point], along: &[Point]) -> Vec<Point> {
        let chain: Vec<Node> = along.iter().map(|&q| mesh.piece_at(q).unwrap()).collect();
        SCRATCH.with_borrow_mut(|scratch| {
            mesh.shorten(scratch, taut.to_vec(), Vec::new(), chain)
                .points
        })
    }

    #[test]
    fn a_corner_is_dropped_only_where_the_line_past_it_is_over_ordinary_ground() {
        // A taut route with a corner that the corner before it can see past:
        // the third point is in sight of the first, across the strip between.
        let taut = [
            p(2_000, 5_000),
            p(5_000, 15_000),
            p(18_000, 5_000),
            p(18_000, 15_000),
        ];
        let along = [p(2_000, 5_000), p(10_000, 10_000), p(18_000, 15_000)];

        // Over ordinary ground, and over ground that costs the ordinary price,
        // the corner goes.
        for kind in [None, Some(ObstacleKind::Costly(1000))] {
            let areas: Vec<_> = kind
                .map(|kind| ([8, 0, 12, 20], kind))
                .into_iter()
                .collect();
            let mesh = square_with(&areas);
            assert_eq!(
                shortened(&mesh, &taut, &along),
                [taut[0], taut[2], taut[3]],
                "{kind:?}"
            );
        }
        // Over ground that costs more, however little, it stays, and so does
        // the corner after it: its line crosses the strip too.
        for cost in [1001, 1500, u16::MAX] {
            let mesh = square_with(&[([8, 0, 12, 20], ObstacleKind::Costly(cost))]);
            assert_eq!(shortened(&mesh, &taut, &along), taut, "cost {cost}");
        }
        // Over dear ground that the line misses, it goes.
        let mesh = square_with(&[([8, 8, 12, 20], ObstacleKind::Costly(5000))]);
        assert_eq!(shortened(&mesh, &taut, &along), [taut[0], taut[2], taut[3]]);
    }

    #[test]
    fn a_corner_is_kept_where_the_line_past_it_starts_on_dear_ground() {
        // The start of the line, and its end, are in one piece that costs
        // more. The line is as short as a line can be, but it is not over
        // ordinary ground.
        let area = ([2, 2, 18, 18], ObstacleKind::Costly(3000));
        let mesh = square_with(&[area]);
        let taut = [
            p(4_000, 4_000),
            p(10_000, 16_000),
            p(16_000, 4_000),
            p(19_000, 19_000),
        ];
        let along = [p(4_000, 4_000), p(19_000, 19_000)];
        assert_eq!(shortened(&mesh, &taut, &along), taut);

        // With the area at the ordinary price the corner goes.
        let mesh = square_with(&[([2, 2, 18, 18], ObstacleKind::Costly(1000))]);
        assert_eq!(shortened(&mesh, &taut, &along), [taut[0], taut[2], taut[3]]);
    }

    #[test]
    fn no_portals_is_a_straight_line() {
        assert_eq!(pull_taut(p(0, 0), p(5, 5), &[]), [p(0, 0), p(5, 5)]);
        assert_eq!(pull_taut(p(3, 3), p(3, 3), &[]), [p(3, 3)]);
    }

    #[test]
    fn a_visible_goal_ignores_the_portals() {
        // Heading in +x, so left is +y.
        let portals = [(p(10, 5), p(10, -5)), (p(20, 5), p(20, -5))];
        assert_eq!(pull_taut(p(0, 0), p(30, 0), &portals), [p(0, 0), p(30, 0)]);
    }

    #[test]
    fn the_route_wraps_each_corner_it_has_to_pass() {
        // The second portal sits wholly to the left of the first, and the
        // goal is below the line from the first corner through the second
        // portal, so the route touches a left corner and then a right one.
        let portals = [(p(10, 5), p(10, -5)), (p(20, 30), p(20, 20))];
        let route = pull_taut(p(0, 0), p(30, 25), &portals);
        assert_eq!(route, [p(0, 0), p(10, 5), p(20, 20), p(30, 25)]);

        // And mirrored.
        let portals = [(p(10, 5), p(10, -5)), (p(20, -20), p(20, -30))];
        let route = pull_taut(p(0, 0), p(30, -25), &portals);
        assert_eq!(route, [p(0, 0), p(10, -5), p(20, -20), p(30, -25)]);
    }

    #[test]
    fn portals_fanning_round_one_corner_add_it_once() {
        // Three portals share the left point (10, 10), as when a route turns
        // left through a fan of polygons.
        let hub = p(10, 10);
        let portals = [(hub, p(10, 0)), (hub, p(20, 10)), (hub, p(10, 20))];
        let route = pull_taut(p(0, 5), p(0, 15), &portals);
        assert_eq!(route, [p(0, 5), hub, p(0, 15)]);
    }

    const ON_TOP: Point = Point::new(30_000, 10_000);
    const FOOT: Point = Point::new(10_000, 8_000);

    #[test]
    fn a_walk_that_must_arrive_on_a_level_does_not_arrive_on_another() {
        let mesh = plaza_and_platform();
        let under = at(3, p(20_000, 10_000));
        let at_level = |height, gap| Arrive::Level(ON_TOP, Level { height, gap });
        // By the plan, from under the platform, it arrives on the plaza.
        assert_eq!(
            walks_to(&mesh, under, ON_TOP, Arrive::Around(ON_TOP)),
            Some(3)
        );
        // On the level of the plaza, it does too.
        assert_eq!(walks_to(&mesh, under, ON_TOP, at_level(0, 2_000)), Some(3));
        // On the level of the platform it does not: the walk reaches the only
        // piece with the point on it, which is on the other level, and there is
        // nowhere to go on to.
        assert_eq!(walks_to(&mesh, under, ON_TOP, at_level(6_000, 2_000)), None);
        // Nor 2 m short of it, and not at all with no gap at the rim.
        assert_eq!(walks_to(&mesh, under, ON_TOP, at_level(2_001, 0)), None);
        assert_eq!(walks_to(&mesh, under, ON_TOP, at_level(2_000, 0)), None);
        // But it does with a gap as wide as the platform is high.
        assert_eq!(
            walks_to(&mesh, under, ON_TOP, at_level(6_000, 6_000)),
            Some(3)
        );
    }

    #[test]
    fn a_walk_up_the_ramp_arrives_on_the_platform_and_only_there() {
        let mesh = plaza_and_platform();
        let strip = at(0, p(5_000, 10_000));
        let at_level = |height| Arrive::Level(ON_TOP, Level { height, gap: 2_000 });
        assert_eq!(
            walks_to(&mesh, strip, ON_TOP, Arrive::Around(ON_TOP)),
            Some(5)
        );
        assert_eq!(walks_to(&mesh, strip, ON_TOP, at_level(6_000)), Some(5));
        assert_eq!(walks_to(&mesh, strip, ON_TOP, at_level(0)), None);
        // A point on the ramp itself, halfway up, is on the level of the ramp
        // there.
        let halfway = p(15_000, 10_000);
        let ramp = |height| Arrive::Level(halfway, Level { height, gap: 0 });
        assert_eq!(walks_to(&mesh, strip, halfway, ramp(3_000)), Some(4));
        assert_eq!(walks_to(&mesh, strip, halfway, ramp(0)), None);
    }

    #[test]
    fn a_level_is_judged_by_the_gap_plus_the_distance_on_the_plan() {
        assert!(same_level(0, 2_000, 2_000, 0));
        assert!(!same_level(0, 2_001, 2_000, 0));
        assert!(same_level(2_001, 0, 2_000, 1));
        assert!(!same_level(2_002, 0, 2_000, 1));
        assert!(same_level(6_000, 0, 0, 6_000));
        // A negative gap is none.
        assert!(same_level(5, 5, -1, 0));
        assert!(!same_level(5, 6, -1, 0));
        assert!(!same_level(5, 6, Coord::MIN, 0));
        assert!(same_level(5, 6, Coord::MIN, 1));
        // The extremes do not overflow.
        assert!(!same_level(Coord::MIN, Coord::MAX, Coord::MAX, 0));
        assert!(same_level(
            Coord::MIN,
            Coord::MAX,
            Coord::MAX,
            i64::from(u32::MAX) / 2 + 1
        ));
        assert!(same_level(Coord::MIN, Coord::MIN, 0, 0));
    }

    #[test]
    fn a_route_records_the_height_of_each_of_its_points() {
        let mesh = plaza_and_platform();
        // Straight, on the plaza.
        let route = mesh
            .find_path_between(at(1, p(35_000, 2_000)), at(2, p(20_000, 18_000)))
            .unwrap();
        assert_eq!(route.points.len(), route.heights.len());
        assert!(route.heights.iter().all(|&height| height == 0));
        // Straight, from the strip up the ramp to the platform.
        let route = mesh
            .find_path_between(at(0, p(5_000, 10_000)), at(5, ON_TOP))
            .unwrap();
        assert_eq!(route.points, [p(5_000, 10_000), ON_TOP]);
        assert_eq!(route.heights, [0, 6_000]);
        // Taut: round the foot of the ramp, from the plaza.
        let route = mesh
            .find_path_between(at(1, p(35_000, 2_000)), at(5, ON_TOP))
            .unwrap();
        assert_eq!(route.points, [p(35_000, 2_000), FOOT, ON_TOP]);
        assert_eq!(route.corridor, [PolyId(1), PolyId(0), PolyId(4), PolyId(5)]);
        assert_eq!(route.heights, [0, 0, 6_000]);
        // A place that is the goal: one point, one height, on the polygon asked.
        let route = mesh
            .find_path_between(at(5, ON_TOP), at(5, ON_TOP))
            .unwrap();
        assert_eq!(route.points, [ON_TOP]);
        assert_eq!(route.heights, [6_000]);
        let route = mesh
            .find_path_between(at(3, ON_TOP), at(3, ON_TOP))
            .unwrap();
        assert_eq!(route.heights, [0]);
    }

    #[test]
    fn a_route_on_a_mesh_without_heights_has_none() {
        let mesh = square_with(&[]);
        let route = mesh
            .find_path(p(1_000, 1_000), p(19_000, 15_000), 0)
            .unwrap();
        assert!(route.heights.is_empty());
        let route = mesh.find_path(p(1_000, 1_000), p(1_000, 1_000), 0).unwrap();
        assert_eq!(route.points.len(), 1);
        assert!(route.heights.is_empty());
    }

    #[test]
    fn a_shortened_route_reads_each_height_from_the_piece_it_arrived_on() {
        // A block of ordinary ground to avoid does not move the foot of the
        // ramp: laid on the plaza south of the route, it is a leg that is
        // walked again, and the heights are the same as before.
        let mut mesh = plaza_and_platform();
        let (start, goal) = (at(1, p(35_000, 2_000)), at(5, ON_TOP));
        let before = mesh.find_path_between(start, goal).unwrap();
        let area = [
            p(30_000, 0),
            p(34_000, 0),
            p(34_000, 1_000),
            p(30_000, 1_000),
        ];
        mesh.add_obstacle(&area, ObstacleKind::Costly(2_000))
            .unwrap();
        let after = mesh.find_path_between(start, goal).unwrap();
        assert_eq!(after.points.len(), after.heights.len());
        assert_eq!(after.heights.first(), Some(&0));
        assert_eq!(after.heights.last(), Some(&6_000));
        assert!(after.heights.windows(2).all(|pair| pair[0] <= pair[1]));
        assert_eq!(before.heights, [0, 0, 6_000]);
    }
}
