//! Moving a unit over the ground: velocities and limits, a mover that keeps to
//! them, and the three questions it asks of the mesh each tick.
//!
//! - [`NavMesh::cast`] walks a straight line until it meets a wall. It reuses
//!   the walk behind [`line_of_sight`](NavMesh::line_of_sight), then finds
//!   where the line leaves the last pieces it reached by clipping it to
//!   each convex piece (Cyrus and Beck, "Generalized two- and
//!   three-dimensional clipping", Computers & Graphics, 1978).
//! - [`NavMesh::move_along`] is "collide and slide": walk as far as the
//!   ground allows, then slide along the wall that stopped the walk (Nettle,
//!   "Generic Collision Detection for Games Using Ellipsoids", 2000;
//!   Fauerby, "Improved Collision Detection and Response", 2003).
//! - [`NavMesh::walls_near`] lists the walls round a point, for the
//!   steering in [`avoid`](crate::avoid). [`NavMesh::walls_near_into`] does
//!   the same into a list the caller keeps, without allocating.
//!
//! Speeds are in micrometres a tick, a thousandth of a millimetre, so that a
//! slow unit or a gentle acceleration loses nothing to rounding. A [`Mover`]
//! keeps the micrometres a millimetre position cannot hold; everything a
//! caller reads as a place is whole millimetres.

use std::cell::RefCell;
use std::cmp::Ordering;

use crate::angle::Angle;
use crate::geom::{Coord, Point, closest_on_segment, cross, dist, dist_sq, dot, near_segment};
use crate::live::{Node, Piece};
use crate::mesh::{CONVEX_SLACK, Location, NavMesh, PolyId};
use crate::path::same_level;

/// The most pieces [`NavMesh::walls_near`] looks at.
const WALL_PIECES: usize = 256;

/// The most pieces a unit's piece is joined to, near a point, that the check
/// for its own side looks at.
const SIDE_PIECES: usize = 32;

/// The offsets, in millimetres, within 2 mm of a point, nearest first, then
/// the lower y, then the lower x: where a move ends instead of on a point that
/// reads as another side.
const BESIDE: [(Coord, Coord); 12] = [
    (0, -1),
    (-1, 0),
    (1, 0),
    (0, 1),
    (-1, -1),
    (1, -1),
    (-1, 1),
    (1, 1),
    (0, -2),
    (-2, 0),
    (2, 0),
    (0, 2),
];

/// The lists [`NavMesh::walls_near_into`] works in, kept between calls so that
/// a call allocates nothing once they have grown to the size it needs.
#[derive(Default)]
struct WallScratch {
    /// The pieces reached, in the order the search reached them.
    seen: Vec<Node>,
    /// The stretches of one edge that links cover.
    covers: Vec<(i64, i64, Point, Point)>,
}

thread_local! {
    static WALL_SCRATCH: RefCell<WallScratch> = RefCell::new(WallScratch::default());
}

/// A velocity, in micrometres a tick.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct Velocity {
    /// Micrometres a tick along the first ground axis.
    pub x: i32,
    /// Micrometres a tick along the second ground axis.
    pub y: i32,
}

impl Velocity {
    /// Standing still.
    pub const ZERO: Self = Self { x: 0, y: 0 };

    /// The velocity of moving along `heading` at `speed`, each axis rounded
    /// to the nearest micrometre. Exact along the axes. A speed above
    /// `i32::MAX` is taken as that.
    pub fn of(heading: Angle, speed: u32) -> Self {
        let (cos, sin) = heading.unit();
        let speed = i64::from(speed.min(i32::MAX as u32));
        // |unit| <= 2^30 and speed < 2^31, so the products fit.
        let along = |unit: i32| ((i64::from(unit) * speed + (Angle::UNIT >> 1)) >> 30) as i32;
        Self {
            x: along(cos),
            y: along(sin),
        }
    }

    /// The length of the velocity, in micrometres a tick, rounded down.
    pub fn speed(self) -> u32 {
        // Each square is at most 2^62, so their sum fits in 64 bits.
        let (x, y) = (
            u64::from(self.x.unsigned_abs()),
            u64::from(self.y.unsigned_abs()),
        );
        (x * x + y * y).isqrt() as u32
    }
}

/// How a unit turns: what its speed does while it turns. Either way it turns
/// by no more than [`Kinematics::turn`] a tick, and its speed changes by no
/// more than [`Kinematics::accel`] and [`Kinematics::brake`] a tick.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Default)]
pub enum Turning {
    /// The unit slows for its turns. It goes for the speed it is asked for
    /// times the cosine of the turn it still has to make, and for no speed at
    /// all while that turn is a quarter turn or more. At rest it turns on the
    /// spot. This is the default.
    #[default]
    Slowing,
    /// The unit keeps the speed it is asked for while it turns. At a speed of
    /// `s` and a turn of `w` radians a tick it drives an arc of radius `s / w`.
    /// It goes for no speed only while the turn it still has to make is more
    /// than `pivot`: then it brakes, and once at rest it turns on the spot.
    Driving {
        /// The most turn left that the unit drives through. With more left to
        /// turn it stands. A pivot of a half turn never stands.
        pivot: Angle,
    },
}

/// What a kind of unit can do: how fast it goes, how quickly it speeds up,
/// slows down and turns, and how it turns.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub struct Kinematics {
    /// The unit's radius in millimetres. The mesh a unit walks on is already
    /// shrunk by it, so a mover does not read this; it is kept for the
    /// steering that has to know how big a unit is.
    pub radius: Coord,
    /// The most speed it can have, in micrometres a tick.
    pub top_speed: u32,
    /// The most speed it gains in a tick, in micrometres a tick.
    pub accel: u32,
    /// The most speed it loses in a tick, in micrometres a tick.
    pub brake: u32,
    /// The most it turns in a tick. A unit at rest turns on the spot: there is
    /// no minimum turning radius.
    pub turn: Angle,
    /// How it turns: it slows for the turn, or drives through it.
    pub turning: Turning,
}

impl Kinematics {
    /// The same limits for a unit that drives through its turns: it keeps its
    /// speed while it turns, and stands to turn only while the turn it still
    /// has to make is more than `pivot`. See [`Turning::Driving`].
    pub fn driving(mut self, pivot: Angle) -> Self {
        self.turning = Turning::Driving { pivot };
        self
    }

    /// Limits from per-second values, as a game's unit data gives them. Each
    /// value is rounded to the nearest whole unit once, from exact integer
    /// arithmetic. The unit slows for its turns ([`Turning::Slowing`]);
    /// [`driving`](Kinematics::driving) changes that.
    ///
    /// A speed of `top_mm_s` millimetres a second at `ticks_per_second`
    /// ticks a second is `top_mm_s · 1000 / ticks_per_second` micrometres a
    /// tick; an acceleration of `accel_mm_s2` millimetres a second² is
    /// `accel_mm_s2 · 1000 / ticks_per_second²` micrometres a tick gained
    /// each tick; and `turn_mrad_s` milliradians a second is that many
    /// thousandths of a radian over `ticks_per_second`, as an [`Angle`], no
    /// more than a half turn. A `ticks_per_second` of 0 is taken as 1.
    pub fn per_second(
        radius_mm: Coord,
        top_mm_s: u32,
        accel_mm_s2: u32,
        brake_mm_s2: u32,
        turn_mrad_s: u32,
        ticks_per_second: u32,
    ) -> Self {
        let ticks = u128::from(ticks_per_second.max(1));
        let micro = |per_second_squared: u32, divisor: u128| {
            let numerator = u128::from(per_second_squared) * 1000;
            let rounded = (2 * numerator + divisor) / (2 * divisor);
            u32::try_from(rounded).unwrap_or(u32::MAX)
        };
        Self {
            radius: radius_mm,
            top_speed: micro(top_mm_s, ticks),
            accel: micro(accel_mm_s2, ticks * ticks),
            brake: micro(brake_mm_s2, ticks * ticks),
            turn: Angle::per_tick(turn_mrad_s, ticks_per_second),
            turning: Turning::Slowing,
        }
    }
}

/// Where a straight walk met a wall.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hit {
    /// The furthest point of the line still on the ground, rounded to the
    /// nearest millimetre, so on the ground to within 2 mm.
    pub at: Location,
    /// The wall the line leaves the ground through: an edge of the piece of
    /// ground the walk stopped in, from its start to its end as the ground
    /// winds round, so with the ground on its left. Both ends are equal if
    /// the walk could not start.
    pub wall: (Point, Point),
}

/// Where a walk stopped, before the point is rounded to a millimetre.
struct Blocked {
    poly: PolyId,
    /// The piece the walk stopped on, which `poly` is the polygon of. `None`
    /// if the walk could not start.
    node: Option<Node>,
    /// The line the walk was along.
    line: (Point, Point),
    /// How far along it the walk got, as the fraction `along / whole`, from 0
    /// to 1, with `whole` positive.
    along: i128,
    whole: i128,
    wall: (Point, Point),
}

impl Blocked {
    /// A walk that could not start.
    fn stay(from: Location) -> Self {
        Self {
            poly: from.poly,
            node: None,
            line: (from.point, from.point),
            along: 0,
            whole: 1,
            wall: (from.point, from.point),
        }
    }

    /// The stop, rounded to the nearest millimetre on each axis, halves up.
    fn nearest(&self) -> Point {
        point_along(self.line, self.along, self.whole)
    }

    fn into_hit(self) -> Hit {
        Hit {
            at: Location {
                poly: self.poly,
                point: self.nearest(),
            },
            wall: self.wall,
        }
    }
}

/// How a move along the ground ended.
#[derive(Clone, Copy)]
enum Ended {
    /// It got where it was going.
    Free,
    /// A wall stopped it and it slid along the wall to the end of the slide.
    Slid { wall: (Point, Point) },
    /// A wall stopped it and it got no further, or the slide was stopped too,
    /// or its end was a point that reads as another side and it ended beside
    /// that point instead, or stayed where it started.
    Held,
}

/// How a place reads to a unit on a piece of ground: see
/// [`NavMesh::reads_as`].
enum Side {
    /// As the side of that piece.
    Own,
    /// As another side.
    Another,
    /// On no ground: no piece of the polygon is within [`CONVEX_SLACK`] of it.
    Nowhere,
}

impl NavMesh {
    /// Walks the straight line from `from` to `to` and says where it ends.
    ///
    /// Avoided ground is walkable here, since it only turns routes away.
    /// Blocked ground and the edge of the mesh stop the walk. Touching a wall
    /// or a corner is allowed; squeezing between two obstacles that meet at a
    /// point is not.
    ///
    /// Returns `Ok` with `to` and the polygon it is on if the line gets
    /// there. Otherwise returns a [`Hit`]: the furthest point of the line
    /// still on the ground, rounded to the nearest millimetre, so on the
    /// ground to within 2 mm, and the wall the line leaves the ground
    /// through. A line can leave the ground at a corner, where several edges
    /// meet. If it runs along a wall on from there, to within a millimetre,
    /// that wall is the one given: a wall on a slant that no whole millimetres
    /// follow has the ends of lines along it rounded to just beyond it.
    ///
    /// A `from` that is not on the ground of its polygon (within 2 mm), and a
    /// `to` beyond [`COORD_LIMIT`](crate::geom::COORD_LIMIT), give a hit at `from` whose wall has both
    /// ends at `from`. A line that crosses more than 2048 pieces of ground is
    /// given up as it is for [`line_of_sight`](NavMesh::line_of_sight), and
    /// stops where those pieces end.
    pub fn cast(&self, from: Location, to: Point) -> Result<Location, Hit> {
        self.walk_to(from, to)
            .map(|(at, _)| at)
            .map_err(Blocked::into_hit)
    }

    /// Moves a unit from `from` toward `to`, sliding along a wall in the way.
    ///
    /// This is "collide and slide", with one slide. The unit [`cast`]s toward
    /// `to`. If a wall stops it, what is left of the move is projected onto
    /// the wall and the unit casts along the wall from where it stopped; the
    /// place that ends is the result. A unit that walks straight into a wall
    /// stops at it, and one that meets a corner stops in the corner, except at
    /// a point where two obstacles meet (below). A unit on a corner whose move
    /// runs along a wall on from it, as `cast` tells it, goes along that wall.
    /// A unit that is not on the ground stays where it is.
    ///
    /// The stop and the slide are each rounded to the millimetre, on the
    /// ground side of the wall, so the unit is never further from `from` than
    /// `to` is, by more than 2 mm of rounding, and is always on the ground to
    /// within 2 mm. Past the sharp end of a strip of ground a millimetre high,
    /// rounding can put the stop or the slide further off than that; then the
    /// unit stays where it started. A move that ends beside a point, as below,
    /// can be 2 mm further again.
    ///
    /// A move never ends on a point that reads as another side. Two obstacles
    /// that meet at a point leave two pieces of ground that touch only there,
    /// and a [`Location`] does not say which of them a unit is on: the point
    /// reads as the first piece that holds it. A unit that comes to the point
    /// on that piece stops on it, as in any corner. A unit that comes to it
    /// on the other piece ends beside it instead: on the nearest whole
    /// millimetre within 2 mm that is on its own piece and reads as that
    /// piece (of two as near, the one with the lower y, then the lower x), or
    /// where the move started if there is none. Such a move counts as one
    /// that a wall stopped. A unit that a game places exactly on the point
    /// reads as the first piece too, whichever side the game meant (see
    /// [`Mover::place`]).
    ///
    /// [`cast`]: NavMesh::cast
    pub fn move_along(&self, from: Location, to: Point) -> Location {
        self.move_core(from, to).0
    }

    /// [`move_along`](NavMesh::move_along), and how the move ended.
    fn move_core(&self, from: Location, to: Point) -> (Location, Ended) {
        let blocked = match self.walk_to(from, to) {
            // A unit that did not move is not looked at again.
            Ok((there, _)) if from.point == to => return (there, Ended::Free),
            Ok((there, node)) => return self.ended(from, there, node, Ended::Free),
            Err(blocked) => blocked,
        };
        // A stop and a slide are worked out from the line of a wall. Past the
        // tip of a thin piece, rounding can put one where there is no ground,
        // and no later move could start there: such a move is not taken. Each
        // way out below looks for that.
        let (a, b) = blocked.wall;
        let Some(stop_node) = blocked.node.filter(|_| a != b) else {
            // The walk could not start, or the wall has no length.
            let at = blocked.into_hit().at;
            let ground = self.piece_in(at.poly.index(), at.point).is_some();
            return (if ground { at } else { from }, Ended::Held);
        };

        // Stop at the wall, on the ground side of it: the pieces on its far
        // stretches are only reachable by a line that starts and ends there.
        let on_ground = |p: Point| cross(a, b, p) >= 0;
        let (from_point, to_point) = blocked.line;
        let (delta_x, delta_y) = (
            i128::from(to_point.x) - i128::from(from_point.x),
            i128::from(to_point.y) - i128::from(from_point.y),
        );
        let scale = blocked.whole;
        let stopped = nearest_point(
            i128::from(from_point.x) * scale + delta_x * blocked.along,
            i128::from(from_point.y) * scale + delta_y * blocked.along,
            scale,
            on_ground,
        )
        .unwrap_or_else(|| blocked.nearest());
        let here = Location {
            poly: blocked.poly,
            point: stopped,
        };

        // The piece the stop reads as, and whether that is the side the walk
        // stopped on: at a point where two obstacles meet it may not be.
        let read = self.piece_in(here.poly.index(), stopped);
        let own =
            read.is_none_or(|read| read == stop_node || self.joined_near(read, stop_node, stopped));

        // Slide: the rest of the move, projected onto the wall.
        let (wx, wy) = (
            i128::from(b.x) - i128::from(a.x),
            i128::from(b.y) - i128::from(a.y),
        );
        let rest = (
            i128::from(to.x) - i128::from(stopped.x),
            i128::from(to.y) - i128::from(stopped.y),
        );
        let (length_squared, along) = (wx * wx + wy * wy, rest.0 * wx + rest.1 * wy);
        let Some(slide) = nearest_point(
            i128::from(stopped.x) * length_squared + wx * along,
            i128::from(stopped.y) * length_squared + wy * along,
            length_squared,
            on_ground,
        ) else {
            if !own {
                return self.held_beside(from, here, stop_node);
            }
            return (if read.is_some() { here } else { from }, Ended::Held);
        };
        // With no ground at the stop there is nothing to slide from.
        let Some(read) = read else {
            return (from, Ended::Held);
        };
        // From the piece the stop reads as, unless that is another side: then
        // from the piece the first walk stopped on.
        match self.walk_from(if own { read } else { stop_node }, here, slide) {
            Ok((there, node)) => self.ended(from, there, node, Ended::Slid { wall: (a, b) }),
            Err(second) => {
                let node = second.node.unwrap_or(stop_node);
                self.ended(from, second.into_hit().at, node, Ended::Held)
            }
        }
    }

    /// `end`, a place on the piece `node`, if it reads as `node`'s own side
    /// (see [`reads_as`](NavMesh::reads_as)). If it reads as another side, the
    /// place beside it that [`held_beside`](NavMesh::held_beside) gives. If a
    /// wall stopped the move and `end` is on no ground, `from`.
    fn ended(&self, from: Location, end: Location, node: Node, how: Ended) -> (Location, Ended) {
        let stopped = !matches!(how, Ended::Free);
        match self.reads_as(node, end.point, stopped) {
            Side::Own => (end, how),
            Side::Another => self.held_beside(from, end, node),
            Side::Nowhere if stopped => (from, Ended::Held),
            // A walk that arrived is taken as it is.
            Side::Nowhere => (end, how),
        }
    }

    /// Where a move ends instead of on `end`, a place on the piece `node`
    /// that reads as another side: the first place within 2 mm of it, in the
    /// order of [`BESIDE`], that is on `node` and reads as its own side, or
    /// `from` if there is none. Either way the move is held.
    fn held_beside(&self, from: Location, end: Location, node: Node) -> (Location, Ended) {
        let piece = self.live.piece(node);
        let beside = BESIDE.iter().find_map(|&(dx, dy)| {
            let point = Point::new(end.point.x + dx, end.point.y + dy);
            let own =
                piece.contains(point) && matches!(self.reads_as(node, point, false), Side::Own);
            own.then_some(point)
        });
        match beside {
            Some(point) => (
                Location {
                    poly: PolyId(node.0),
                    point,
                },
                Ended::Held,
            ),
            None => (from, Ended::Held),
        }
    }

    /// How a unit on the piece `node` that is at `p` is read. A [`Location`]
    /// is a polygon and a point, so `p` is read as the first piece of the
    /// polygon that holds it. That is `node`'s own side if it is `node`, or a
    /// piece joined to `node` by openings that each pass within
    /// [`CONVEX_SLACK`] of `p`. A polygon in one piece has no other side, and
    /// unless `stopped`, a wall having stopped the move, it is not looked at:
    /// it is answered [`Side::Own`] wherever `p` is.
    fn reads_as(&self, node: Node, p: Point, stopped: bool) -> Side {
        if !stopped && self.live.pieces[node.0 as usize].len() == 1 {
            return Side::Own;
        }
        match self.piece_in(node.0 as usize, p) {
            None => Side::Nowhere,
            Some(read) if read == node || self.joined_near(read, node, p) => Side::Own,
            Some(_) => Side::Another,
        }
    }

    /// Whether `to` can be reached from `from` through openings that each
    /// pass within [`CONVEX_SLACK`] of `p`, over pieces of any polygon. The
    /// search is breadth first, in link order, and looks at no more than
    /// `SIDE_PIECES` pieces: beyond that, none are added.
    fn joined_near(&self, from: Node, to: Node, p: Point) -> bool {
        let mut seen = [from; SIDE_PIECES];
        let (mut head, mut len) = (0, 1);
        while head < len {
            let piece = self.live.piece(seen[head]);
            head += 1;
            for link in &piece.links {
                if !near_segment(link.from, link.until, p, i128::from(CONVEX_SLACK)) {
                    continue;
                }
                if link.to == to {
                    return true;
                }
                if len < SIDE_PIECES && !seen[..len].contains(&link.to) {
                    seen[len] = link.to;
                    len += 1;
                }
            }
        }
        false
    }

    /// The stretches of wall within `reach` millimetres of `at`, each from
    /// its start to its end as the ground winds, so with the ground on its
    /// left, in a fixed order.
    ///
    /// A wall is blocked ground or the edge of the mesh; the boundary of
    /// ground to be avoided is not one. The search runs breadth first from
    /// the piece `at` is on, over links in link order, and within a piece in
    /// edge order. It goes on into a neighbouring piece only if the opening
    /// into it is within `reach`, and it looks at no more than 256 pieces:
    /// beyond that, walls are left out. Each wall is whole, not cut to the
    /// reach; one is listed if any of it is within `reach`. Empty if `at`
    /// is not on the ground, or `reach` is negative.
    ///
    /// It judges by the plan. Where one surface passes over another, the
    /// walls of a deck are listed for a unit on the road under it, and the
    /// other way round; a [`Crowd`](crate::Crowd) on a mesh with heights
    /// leaves out the walls of another level (see the level of a wall in the
    /// [crowd](crate::crowd) docs), and a game that steers by this list itself
    /// has to do the same.
    pub fn walls_near(&self, at: Location, reach: Coord) -> Vec<(Point, Point)> {
        let mut walls = Vec::new();
        self.walls_near_into(at, reach, &mut walls);
        walls
    }

    /// [`walls_near`](NavMesh::walls_near) into a list the caller keeps:
    /// `out` is cleared and then holds exactly what `walls_near` returns, so
    /// it judges by the plan too.
    ///
    /// The lists the search works in are kept between calls, so a call whose
    /// `out` has room for the answer allocates nothing.
    pub fn walls_near_into(&self, at: Location, reach: Coord, out: &mut Vec<(Point, Point)>) {
        self.collect_walls(at, reach, None, out);
    }

    /// [`walls_near_into`](NavMesh::walls_near_into) on a mesh with heights,
    /// leaving out the walls that are on another level than the unit at `at`:
    /// a list that is `walls_near_into`'s with some walls left out, in the same
    /// order. Not public: a crowd on a mesh with heights steers by it.
    ///
    /// Each stretch of wall is judged at its point nearest to `at` on the plan
    /// (rounded to the nearest millimetre): the height of the wall there is the
    /// height of the ground of the polygon whose piece the wall bounds, and the
    /// wall is on the unit's level if that height and the height of the ground
    /// under the unit differ by no more than `gap` plus the distance from the
    /// unit to that point (see [`same_level`]). A negative `gap` is taken as 0.
    /// On a mesh with no heights every height is 0, so the list is
    /// `walls_near_into`'s whole.
    pub(crate) fn walls_on_level_into(
        &self,
        at: Location,
        reach: Coord,
        gap: Coord,
        out: &mut Vec<(Point, Point)>,
    ) {
        self.collect_walls(at, reach, Some(gap), out);
    }

    /// The search behind [`walls_near_into`](NavMesh::walls_near_into) and
    /// [`walls_on_level_into`](NavMesh::walls_on_level_into): the same pieces
    /// in the same order, and with a `gap` only the walls on the unit's level.
    fn collect_walls(
        &self,
        at: Location,
        reach: Coord,
        gap: Option<Coord>,
        out: &mut Vec<(Point, Point)>,
    ) {
        out.clear();
        let Some(root) = self.piece_in(at.poly.index(), at.point) else {
            return;
        };
        if reach < 0 {
            return;
        }
        let reach = i128::from(reach);
        let level = gap.map(|gap| ByLevel {
            mesh: self,
            height: self.height_in(at.poly.index(), at.point),
            gap,
        });
        WALL_SCRATCH.with_borrow_mut(|scratch| {
            let WallScratch { seen, covers } = scratch;
            seen.clear();
            seen.push(root);
            let mut head = 0;
            while head < seen.len() {
                let node = seen[head];
                let piece = self.live.piece(node);
                head += 1;
                push_walls(piece, node.0 as usize, at.point, reach, level, covers, out);
                for link in &piece.links {
                    if seen.len() < WALL_PIECES
                        && !seen.contains(&link.to)
                        && near_segment(link.from, link.until, at.point, reach)
                    {
                        seen.push(link.to);
                    }
                }
            }
        });
    }

    /// The straight walk of [`cast`](NavMesh::cast), with the stop not yet
    /// rounded, and the piece it arrived or stopped on.
    fn walk_to(&self, from: Location, to: Point) -> Result<(Location, Node), Blocked> {
        let Some(root) = self.piece_in(from.poly.index(), from.point) else {
            return Err(Blocked::stay(from));
        };
        self.walk_from(root, from, to)
    }

    /// [`walk_to`](NavMesh::walk_to), starting on the piece `root` instead of
    /// the piece `from` reads as. `from` is on `root` or within rounding of
    /// it.
    fn walk_from(
        &self,
        root: Node,
        from: Location,
        to: Point,
    ) -> Result<(Location, Node), Blocked> {
        if !to.in_range() {
            return Err(Blocked::stay(from));
        }
        if from.point == to {
            let at = Location {
                poly: from.poly,
                point: to,
            };
            return Ok((at, root));
        }
        self.straight_walk(root, from.point, to, None, |end, trail| match end {
            Some(node) => {
                let at = Location {
                    poly: PolyId(node.0),
                    point: to,
                };
                Ok((at, node))
            }
            None => self.furthest(trail, from, to),
        })
    }

    /// Where a line leaves the ground, given the pieces a walk along it
    /// reached and could not get beyond.
    ///
    /// Every piece in `trail` meets the line, and together they cover a
    /// stretch of it from its start. So the line is on the ground as far as
    /// the largest of the places where it leaves a piece. Each piece is
    /// clipped to the line exactly, by Cyrus and Beck's method: an edge with
    /// the line's end further out than its start bounds where the line leaves
    /// the piece, at `c0 / (c0 - c1)` of the way along, where `c0` and `c1`
    /// are how far inside the edge the two ends are. Fractions are compared
    /// by cross-multiplying, so nothing is rounded. Ties go to the first
    /// piece in the trail, then to the lowest edge. But where the line runs
    /// along a wall on from the place it leaves by, that wall is the one
    /// reported (see [`wall_along`](NavMesh::wall_along)).
    fn furthest(
        &self,
        trail: &[(Node, u32)],
        from: Location,
        to: Point,
    ) -> Result<(Location, Node), Blocked> {
        let line = (from.point, to);
        // Nearly always the furthest place of all is on its piece, so only
        // that one is looked at; if it is not, each is, as it is found.
        let mut best = self.furthest_exit(trail, line, |_| true);
        if best.is_some_and(|exit| !self.on_piece(exit, line)) {
            best = self.furthest_exit(trail, line, |exit| self.on_piece(exit, line));
        }
        let Some((node, along, whole, edge)) = best else {
            return Err(Blocked::stay(from));
        };
        if along == whole {
            let poly = PolyId(node.0);
            return Ok((Location { poly, point: to }, node));
        }
        let (node, edge) = self
            .wall_along(trail, line, (along, whole), (node, edge))
            .unwrap_or((node, edge));
        Err(Blocked {
            poly: PolyId(node.0),
            node: Some(node),
            line,
            along,
            whole,
            wall: self.edge_of(node, edge),
        })
    }

    /// The largest of the places where the line passes out of a piece in
    /// `trail`, among those `keep` takes: see
    /// [`furthest`](NavMesh::furthest).
    fn furthest_exit(
        &self,
        trail: &[(Node, u32)],
        (from, to): (Point, Point),
        keep: impl Fn(Exit) -> bool,
    ) -> Option<Exit> {
        let mut best: Option<Exit> = None;
        for &(node, _) in trail {
            let corners = &self.live.piece(node).corners;
            let mut leaves: Option<(i128, i128, usize)> = None;
            for i in 0..corners.len() {
                let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
                let Some((along, whole)) = leaves_by(a, b, from, to) else {
                    continue;
                };
                if leaves.is_none_or(|(sooner, of, _)| along * of < sooner * whole) {
                    leaves = Some((along, whole, i));
                }
            }
            let Some((along, whole, edge)) = leaves else {
                continue;
            };
            // Before the start counts as the start, and past the end as the end.
            let (along, whole) = if along <= 0 {
                (0, 1)
            } else if along >= whole {
                (1, 1)
            } else {
                (along, whole)
            };
            if best.is_none_or(|(_, further, of, _)| along * of > further * whole)
                && keep((node, along, whole, edge))
            {
                best = Some((node, along, whole, edge));
            }
        }
        best
    }

    /// Whether the line is at its piece where it is said to pass out of it. A
    /// line that misses a piece still passes out through the lines of its
    /// edges, and past the tip of a thin one that can be far off the ground.
    fn on_piece(&self, (node, along, whole, edge): Exit, line: (Point, Point)) -> bool {
        if along == 0 {
            return true;
        }
        // An end of the edge on each side of the line: the line passes through
        // the edge itself. Only otherwise is the place measured.
        let (a, b) = self.edge_of(node, edge);
        if along < whole && cross(line.0, line.1, a) <= 0 && cross(line.0, line.1, b) >= 0 {
            return true;
        }
        let at = point_along(line, along, whole);
        let piece = self.live.piece(node);
        dist_sq(at, piece.closest_point(at)) <= CONVEX_SLACK * CONVEX_SLACK
    }

    /// The ends of the edge `edge` of the piece `node`.
    fn edge_of(&self, node: Node, edge: usize) -> (Point, Point) {
        let corners = &self.live.piece(node).corners;
        (corners[edge], corners[(edge + 1) % corners.len()])
    }

    /// The wall that the line runs along from where it leaves the ground,
    /// `along / whole` of the way, where [`furthest`] found the edge `first`.
    /// `None` if there is none.
    ///
    /// A line that leaves the ground at a corner leaves several edges there at
    /// once, of one piece or of several, and `first` is only the first of them.
    /// It may be an opening into another piece, which is no wall, or the wall
    /// on the other side of the corner. And a wall on a slant that no run of
    /// whole millimetres follows has the ends of moves along it rounded to
    /// just beyond it, so a unit on such a corner that was slid along another
    /// edge could stay there for good, or go up the other wall. So the wall
    /// here is the first edge, in the order of the trail and then of the
    /// edges, that the line leaves by at that place and that [`runs_along`]
    /// it.
    ///
    /// [`furthest`]: NavMesh::furthest
    fn wall_along(
        &self,
        trail: &[(Node, u32)],
        line: (Point, Point),
        (along, whole): (i128, i128),
        first: (Node, usize),
    ) -> Option<(Node, usize)> {
        // In the middle of a wall, which is where nearly every walk that is
        // stopped leaves the ground, there is no other edge to take.
        let first_piece = self.live.piece(first.0);
        if wall_beside(first_piece, first.1, line, (along, whole)) == (true, true) {
            return None;
        }
        let (from, to) = line;
        let at = point_along(line, along, whole);
        // The line may be outside an edge that is nowhere near: only a polygon
        // with a dent (see `CONVEX_SLACK`) has such an edge, and nothing is
        // chosen among its walls here.
        let near = |(a, b): (Point, Point)| near_segment(a, b, at, i128::from(CONVEX_SLACK));
        if !near(self.edge_of(first.0, first.1)) {
            return None;
        }
        for &(node, _) in trail {
            let edges = || {
                (0..self.live.piece(node).corners.len()).filter_map(|i| {
                    let (a, b) = self.edge_of(node, i);
                    let (mine, of) = leaves_by(a, b, from, to)?;
                    Some((i, mine.clamp(0, of), of))
                })
            };
            // The piece must let the line out here, and no sooner. Each
            // fraction is at most 2^62 over 2^62, so the products fit.
            if edges().any(|(_, mine, of)| mine * whole < along * of) {
                continue;
            }
            let found = edges().find(|&(i, mine, of)| {
                mine * whole == along * of
                    && near(self.edge_of(node, i))
                    && runs_along(self.live.piece(node), i, line, (along, whole))
            });
            if let Some((i, ..)) = found {
                return Some((node, i));
            }
        }
        None
    }
}

/// Where a line from `from` to `to` passes out of a convex piece by the side
/// of its edge `a`-`b`, as the fraction `c0 / (c0 - c1)` of the way, with the
/// second number positive: before 0 if `from` is already outside, past 1 if
/// `to` is still inside. `None` if the line does not go outward across the
/// edge.
fn leaves_by(a: Point, b: Point, from: Point, to: Point) -> Option<(i128, i128)> {
    let start = i128::from(cross(a, b, from));
    let end = i128::from(cross(a, b, to));
    (end < start).then(|| (start, start - end))
}

/// Where a line passes out of a piece: the piece, how far along the line as a
/// fraction (the part and the whole), and the edge it passes out by.
type Exit = (Node, i128, i128, usize);

/// The point `along / whole` of the way along a line, rounded to the nearest
/// millimetre on each axis, halves up.
fn point_along((from, to): (Point, Point), along: i128, whole: i128) -> Point {
    let offset =
        |delta: i64| (2 * i128::from(delta) * along + whole).div_euclid(2 * whole) as Coord;
    Point::new(
        from.x + offset(i64::from(to.x) - i64::from(from.x)),
        from.y + offset(i64::from(to.y) - i64::from(from.y)),
    )
}

/// Whether the line `line` runs along a wall of the edge `edge` of `piece`
/// from where it passes out of it, `along / whole` of the way: a wall that
/// goes on from there the way the line leans, with the end of the line less
/// than a millimetre beyond it.
fn runs_along(
    piece: &Piece,
    edge: usize,
    (from, to): (Point, Point),
    (along, whole): (i128, i128),
) -> bool {
    let a = piece.corners[edge];
    let b = piece.corners[(edge + 1) % piece.corners.len()];
    // The end of the line is `-cross / length` beyond the edge's line.
    let beyond = i128::from(cross(a, b, to));
    if beyond * beyond >= i128::from(dot(a, b, b)) {
        return false;
    }
    let (before, after) = wall_beside(piece, edge, (from, to), (along, whole));
    match dot(a, b, to).cmp(&dot(a, b, from)) {
        Ordering::Greater => after,
        Ordering::Less => before,
        Ordering::Equal => false,
    }
}

/// Whether there is wall just before and just after the place where the line
/// `line` passes out of the edge `edge` of `piece`, `along / whole` of the way
/// along the line; before and after as the edge runs. A wall is the edge less
/// what the piece's links cover, as [`push_walls`] lists it.
fn wall_beside(
    piece: &Piece,
    edge: usize,
    (from, to): (Point, Point),
    (along, whole): (i128, i128),
) -> (bool, bool) {
    let a = piece.corners[edge];
    let b = piece.corners[(edge + 1) % piece.corners.len()];
    // The place along the edge, and the edge's length, both in `dot`'s units
    // times `whole`. The dots are at most 2^61 and `whole` at most 2^62, so
    // the products fit.
    let length = i128::from(dot(a, b, b)) * whole;
    let (start, end) = (i128::from(dot(a, b, from)), i128::from(dot(a, b, to)));
    let here = (start * whole + along * (end - start)).clamp(0, length);
    // Whether there is wall just before the place, and just after it.
    let (mut before, mut after) = (here > 0, here < length);
    for link in &piece.links {
        if !(lies_on(a, b, link.from) && lies_on(a, b, link.until)) {
            continue;
        }
        let one = i128::from(dot(a, b, link.from)) * whole;
        let other = i128::from(dot(a, b, link.until)) * whole;
        let (low, high) = (one.min(other), one.max(other));
        before &= !(low < here && here <= high);
        after &= !(low <= here && here < high);
    }
    (before, after)
}

/// Whether `p` is on the line through `a` and `b`, to within rounding.
fn lies_on(a: Point, b: Point, p: Point) -> bool {
    let side = i128::from(cross(a, b, p));
    side * side <= i128::from(CONVEX_SLACK * CONVEX_SLACK) * i128::from(dot(a, b, b))
}

/// The point on the whole-millimetre lattice nearest to the exact point
/// `(x, y) / scale` among the four round it that pass `allowed`, if any do.
/// `scale` is positive. Ties go to the lower corner on x, then on y.
fn nearest_point(x: i128, y: i128, scale: i128, allowed: impl Fn(Point) -> bool) -> Option<Point> {
    let (low_x, left) = (x.div_euclid(scale), x.rem_euclid(scale));
    let (low_y, below) = (y.div_euclid(scale), y.rem_euclid(scale));
    let mut best: Option<(i128, Point)> = None;
    for (step_y, off_y) in [(0, below), (1, below - scale)] {
        for (step_x, off_x) in [(0, left), (1, left - scale)] {
            let corner = Point::new((low_x + step_x) as Coord, (low_y + step_y) as Coord);
            // Both offsets are at most `scale`, below 2^62, so this fits.
            let apart = off_x * off_x + off_y * off_y;
            if allowed(corner) && best.is_none_or(|(nearest, _)| apart < nearest) {
                best = Some((apart, corner));
            }
        }
    }
    best.map(|(_, corner)| corner)
}

/// The part of the way from `there` to `exact`, in micrometres, that runs
/// along `wall`, at most a millimetre either way on each axis.
///
/// A unit that slides along a wall ends on a whole millimetre, but where it
/// should be along the wall is `exact` projected onto it: this is the
/// difference.
fn along_wall(wall: (Point, Point), exact: (i64, i64), there: Point) -> (i32, i32) {
    let (a, b) = wall;
    let (wx, wy) = (
        i128::from(b.x) - i128::from(a.x),
        i128::from(b.y) - i128::from(a.y),
    );
    let length_squared = wx * wx + wy * wy;
    if length_squared == 0 {
        return (0, 0);
    }
    // exact - there is below 2^42 um and a wall below 2^31 mm, so the
    // products fit.
    let (dx, dy) = (
        i128::from(exact.0) - i128::from(there.x) * 1000,
        i128::from(exact.1) - i128::from(there.y) * 1000,
    );
    let along = dx * wx + dy * wy;
    let part = |wall_axis: i128| (wall_axis * along / length_squared).clamp(-999, 999) as i32;
    (part(wx), part(wy))
}

/// What a level-aware list of walls judges a wall by: the height of the ground
/// under the unit, and the gap (see [`same_level`]).
#[derive(Clone, Copy)]
struct ByLevel<'a> {
    mesh: &'a NavMesh,
    height: Coord,
    gap: Coord,
}

impl ByLevel<'_> {
    /// Whether the wall `from`-`to` of a piece of `polygon` is on the level of
    /// the unit at `p`: the ground of the polygon at the wall's point nearest
    /// to `p` is at a height that differs from the unit's by no more than the
    /// gap plus the distance on the plan from `p` to that point.
    fn holds(self, polygon: usize, from: Point, to: Point, p: Point) -> bool {
        let nearest = closest_on_segment(p, from, to);
        same_level(
            self.height,
            self.mesh.height_in(polygon, nearest),
            self.gap,
            dist(p, nearest),
        )
    }
}

/// Adds the walls of one piece, of the polygon `polygon`, that are within
/// `reach` of `p`: each edge, less the stretches its links cover. With a
/// `level`, a wall is left out if it is on another level than the unit at `p`.
/// `covers` is working space.
fn push_walls(
    piece: &Piece,
    polygon: usize,
    p: Point,
    reach: i128,
    level: Option<ByLevel>,
    covers: &mut Vec<(i64, i64, Point, Point)>,
    walls: &mut Vec<(Point, Point)>,
) {
    for (i, &a) in piece.corners.iter().enumerate() {
        let b = piece.corners[(i + 1) % piece.corners.len()];
        let length_squared = dot(a, b, b);
        // Links are joined across edges that are collinear to within
        // rounding, so a link's ends may sit a little off this edge's line.
        covers.clear();
        for link in piece
            .links
            .iter()
            .filter(|l| lies_on(a, b, l.from) && lies_on(a, b, l.until))
        {
            let (first, second) = (dot(a, b, link.from), dot(a, b, link.until));
            let (mut low, mut high) = if first <= second {
                ((first, link.from), (second, link.until))
            } else {
                ((second, link.until), (first, link.from))
            };
            if high.0 <= 0 || low.0 >= length_squared {
                continue;
            }
            if low.0 < 0 {
                low = (0, a);
            }
            if high.0 > length_squared {
                high = (length_squared, b);
            }
            covers.push((low.0, high.0, low.1, high.1));
        }
        covers.sort_by_key(|cover| cover.0);

        let mut keep = |from: Point, to: Point| {
            if near_segment(from, to, p, reach)
                && level.is_none_or(|level| level.holds(polygon, from, to, p))
            {
                walls.push((from, to));
            }
        };
        // What the links have covered so far, as far along the edge as it
        // goes, and the point it ends at.
        let (mut covered, mut end) = (0_i64, a);
        for &(low, high, low_at, high_at) in covers.iter() {
            if low > covered {
                keep(end, low_at);
            }
            if high > covered {
                (covered, end) = (high, high_at);
            }
        }
        if covered < length_squared {
            keep(end, b);
        }
    }
}

/// How a mover's position and speed change, a tick at a time.
///
/// `at` is the unit's place in whole millimetres. Underneath it is a
/// remainder in micrometres, of up to half a millimetre on each axis, or up
/// to a millimetre after a slide along a wall, so the true position is
/// `at.point · 1000 + remainder` micrometres, and a slow unit moves exactly
/// as far as its speed says. See [`exact`](Mover::exact).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Mover {
    /// Where the unit is.
    pub at: Location,
    /// The way it faces and moves.
    pub heading: Angle,
    /// The speed it is commanded to go along `heading`, in micrometres a
    /// tick.
    pub speed: u32,
    /// How far it actually moved last tick, in micrometres: less than
    /// `speed` along `heading` where a wall stopped it. Clamped to what an
    /// `i32` holds.
    pub velocity: Velocity,
    /// What the true position is off `at.point`, in micrometres. After a step
    /// or a push that no wall stops, each axis is from -500 up to, but not
    /// including, 500. After a slide along a wall it is the part that runs
    /// along the wall of the way from `at.point` to where the move was aimed,
    /// and each axis is from -999 to 999. It is zero in a new mover, after
    /// [`place`](Mover::place), and after a move that a wall stops dead or
    /// stops again on its slide, or that ends beside a point where two
    /// obstacles meet.
    rest: (i32, i32),
}

/// A distance in micrometres, in whole millimetres, rounded to the nearest,
/// halves up.
fn millimetres(micrometres: i64) -> Coord {
    (micrometres + 500).div_euclid(1000) as Coord
}

impl Mover {
    /// A mover standing still at `at`, facing `heading`.
    pub fn new(at: Location, heading: Angle) -> Self {
        Self {
            at,
            heading,
            speed: 0,
            velocity: Velocity::ZERO,
            rest: (0, 0),
        }
    }

    /// The true position in micrometres: `at` and the remainder below a
    /// millimetre.
    pub fn exact(&self) -> (i64, i64) {
        (
            i64::from(self.at.point.x) * 1000 + i64::from(self.rest.0),
            i64::from(self.at.point.y) * 1000 + i64::from(self.rest.1),
        )
    }

    /// Puts the mover somewhere else: the game moved it by its own rules.
    /// The remainder is dropped; speed, heading and velocity stay.
    ///
    /// A unit placed exactly on a point where two obstacles meet is read as
    /// the first piece of ground that holds the point, whichever side the
    /// game meant (see [`NavMesh::move_along`]).
    pub fn place(&mut self, at: Location) {
        self.at = at;
        self.rest = (0, 0);
    }

    /// One tick toward the velocity `want`, and the velocity it moved at.
    ///
    /// The mover turns toward the heading of `want`, by no more than
    /// `limits.turn`, keeping its heading if `want` is zero. It then finds the
    /// speed to go for from the turn that is left, as `limits.turning` says.
    /// For [`Turning::Slowing`] that is the wanted speed, no more than
    /// `limits.top_speed`, times the cosine of what is left of the turn, and
    /// nothing at all once that is more than a quarter turn. For
    /// [`Turning::Driving`] it is the wanted speed, no more than
    /// `limits.top_speed`, and nothing at all while what is left of the turn is
    /// more than the pivot. Its speed then rises toward that by at most
    /// `limits.accel`, or falls toward it by at most `limits.brake`. Last it
    /// moves along its heading at that speed with [`NavMesh::move_along`], so a
    /// wall stops it or turns its move to run along the wall.
    ///
    /// If the move gets where it is going, the remainder below a millimetre
    /// is kept. If a wall stops it and it slides, the part of the remainder
    /// along the wall is kept, so that a unit that meets a wall nearly head
    /// on still creeps along it, a fraction of a millimetre a tick. If a
    /// wall stops it and it gets no further, the remainder is dropped. It is
    /// dropped too where the move ends beside a point where two obstacles
    /// meet, which the unit came to from the side the point does not read as
    /// (see [`NavMesh::move_along`]).
    ///
    /// A mover that is not on the ground does not move, and its velocity
    /// becomes zero.
    pub fn step(&mut self, mesh: &NavMesh, limits: &Kinematics, want: Velocity) -> Velocity {
        if mesh.piece_in(self.at.poly.index(), self.at.point).is_none() {
            self.velocity = Velocity::ZERO;
            return self.velocity;
        }

        // Turn, and find the speed the turn that is left allows.
        let wanted = want.speed().min(limits.top_speed);
        let toward = Angle::of(i64::from(want.x), i64::from(want.y)).unwrap_or(self.heading);
        self.heading = self.heading.turn_toward(toward, limits.turn);
        let cap = match limits.turning {
            Turning::Slowing => {
                let facing = i64::from((toward - self.heading).unit().0).max(0);
                ((u64::from(wanted) * facing as u64) >> 30) as u32
            }
            Turning::Driving { pivot } => {
                if self.heading.between(toward).unsigned_abs() <= u64::from(pivot.0) {
                    wanted
                } else {
                    0
                }
            }
        };
        self.speed = if self.speed < cap {
            cap.min(self.speed.saturating_add(limits.accel))
        } else {
            cap.max(self.speed.saturating_sub(limits.brake))
        };

        // Move.
        let (x, y) = self.exact();
        let step = Velocity::of(self.heading, self.speed);
        let (x_next, y_next) = (x + i64::from(step.x), y + i64::from(step.y));
        let target = Point::new(millimetres(x_next), millimetres(y_next));
        let (there, ended) = mesh.move_core(self.at, target);
        self.rest = match ended {
            Ended::Free => (
                (x_next - i64::from(target.x) * 1000) as i32,
                (y_next - i64::from(target.y) * 1000) as i32,
            ),
            Ended::Slid { wall } => along_wall(wall, (x_next, y_next), there.point),
            Ended::Held => (0, 0),
        };
        self.at = there;
        let (x_now, y_now) = self.exact();
        let clamp = |d: i64| d.clamp(i64::from(i32::MIN), i64::from(i32::MAX)) as i32;
        self.velocity = Velocity {
            x: clamp(x_now - x),
            y: clamp(y_now - y),
        };
        self.velocity
    }

    /// Moves the unit by `by`, in micrometres, as something outside its own
    /// control has pushed it: another unit, say. Heading, speed and velocity
    /// stay as they are, so a push is not part of how fast the unit goes.
    ///
    /// The move is [`NavMesh::move_along`]: a wall stops the push and turns
    /// what is left of it along the wall. The remainder below a millimetre is
    /// kept as [`step`](Mover::step) keeps it, so that a push of a few
    /// micrometres a tick still adds up, and is dropped only where a wall
    /// stops the unit dead, or where the push ends beside a point where two
    /// obstacles meet (see [`NavMesh::move_along`]). A mover that is not on
    /// the ground does not move. Each part of the push counts as at most 2^40
    /// micrometres, about a thousand kilometres.
    pub fn push(&mut self, mesh: &NavMesh, by: (i64, i64)) {
        if mesh.piece_in(self.at.poly.index(), self.at.point).is_none() {
            return;
        }
        const MOST: i64 = 1 << 40;
        let (x, y) = self.exact();
        let (x_next, y_next) = (x + by.0.clamp(-MOST, MOST), y + by.1.clamp(-MOST, MOST));
        let target = Point::new(millimetres(x_next), millimetres(y_next));
        let (there, ended) = mesh.move_core(self.at, target);
        self.rest = match ended {
            Ended::Free => (
                (x_next - i64::from(target.x) * 1000) as i32,
                (y_next - i64::from(target.y) * 1000) as i32,
            ),
            Ended::Slid { wall } => along_wall(wall, (x_next, y_next), there.point),
            Ended::Held => (0, 0),
        };
        self.at = there;
    }
}

#[cfg(test)]
pub(crate) mod tests {
    //! The walls round a unit on a mesh with heights: the platform of the
    //! suite's fixtures, a plaza with a platform over part of it, reached by a
    //! ramp whose foot is on the plaza's west side. And which wall a line
    //! leaves the ground by at a point of the boundary that several edges meet
    //! at.

    use super::*;
    use crate::follow::FollowSettings;

    /// The corners, in metres, of the six polygons of the platform scene, in
    /// the order of the suite's `platform()`, with the height of each in
    /// metres. Polygon 3 is the plaza under the platform, 4 the ramp, which
    /// is 2 m wide and has a wall 1 m thick at each side, and 5 the platform.
    fn platform_polygons() -> [&'static [(i32, i32, i32)]; 6] {
        const TOP: i32 = 6;
        [
            &[
                (0, 0, 0),
                (10, 0, 0),
                (10, 8, 0),
                (10, 9, 0),
                (10, 11, 0),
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
            &[(10, 9, 0), (20, 9, TOP), (20, 11, TOP), (10, 11, 0)],
            &[
                (20, 8, TOP),
                (38, 8, TOP),
                (38, 12, TOP),
                (20, 12, TOP),
                (20, 11, TOP),
                (20, 9, TOP),
            ],
        ]
    }

    /// The corners, in metres, of the nine polygons of the suite's `flyover()`,
    /// with the height of each in metres: a road along x, and a deck 20 m over
    /// it that crosses it along y (polygons 1, the road under the deck, and 8,
    /// the deck's span), joined by a ramp at the east end.
    fn flyover_polygons() -> [&'static [(i32, i32, i32)]; 9] {
        const D: i32 = 20;
        [
            &[(0, 0, 0), (27, 0, 0), (27, 6, 0), (0, 6, 0)],
            &[(27, 0, 0), (33, 0, 0), (33, 6, 0), (27, 6, 0)],
            &[(33, 0, 0), (54, 0, 0), (54, 6, 0), (33, 6, 0)],
            &[(54, 0, 0), (60, 0, 0), (60, 6, 0), (54, 6, 0)],
            &[(54, 6, 0), (60, 6, 0), (60, 30, D), (54, 30, D)],
            &[(54, 30, D), (60, 30, D), (60, 36, D), (54, 36, D)],
            &[(33, 30, D), (54, 30, D), (54, 36, D), (33, 36, D)],
            &[(27, 30, D), (33, 30, D), (33, 36, D), (27, 36, D)],
            &[(27, -30, D), (33, -30, D), (33, 30, D), (27, 30, D)],
        ]
    }

    fn build(polygons: &[&[(i32, i32, i32)]], with_heights: bool) -> NavMesh {
        let (mut vertices, mut heights, mut lists) = (Vec::new(), Vec::new(), Vec::new());
        for corners in polygons {
            let first = vertices.len() as u32;
            for &(x, y, height) in *corners {
                vertices.push(Point::new(x * 1000, y * 1000));
                heights.push(height * 1000);
            }
            lists.push((first..vertices.len() as u32).collect::<Vec<u32>>());
        }
        if with_heights {
            NavMesh::from_polygons_with_heights(&vertices, &heights, &lists).unwrap()
        } else {
            NavMesh::from_polygons(&vertices, &lists).unwrap()
        }
    }

    /// The platform scene, with its heights, or without.
    pub(crate) fn platform(with_heights: bool) -> NavMesh {
        build(&platform_polygons(), with_heights)
    }

    /// The flyover scene, with its heights, or without.
    pub(crate) fn flyover(with_heights: bool) -> NavMesh {
        build(&flyover_polygons(), with_heights)
    }

    #[test]
    fn the_scenes_are_linked_the_same_with_heights_and_without() {
        for (with, without) in [
            (platform(true), platform(false)),
            (flyover(true), flyover(false)),
        ] {
            assert!(with.has_heights() && !without.has_heights());
            assert_eq!(with.polygon_count(), without.polygon_count());
            for k in 0..with.polygon_count() as u32 {
                assert_eq!(
                    with.neighbors(PolyId(k)).collect::<Vec<_>>(),
                    without.neighbors(PolyId(k)).collect::<Vec<_>>(),
                    "polygon {k}"
                );
                assert_eq!(
                    with.corners(PolyId(k)).collect::<Vec<_>>(),
                    without.corners(PolyId(k)).collect::<Vec<_>>()
                );
            }
        }
    }

    fn at(poly: u32, x: Coord, y: Coord) -> Location {
        Location {
            poly: PolyId(poly),
            point: Point::new(x, y),
        }
    }

    /// The two sides of the ramp, each with the ground on its left.
    const RAMP_SIDES: [(Point, Point); 2] = [
        (Point::new(10_000, 9_000), Point::new(20_000, 9_000)),
        (Point::new(20_000, 11_000), Point::new(10_000, 11_000)),
    ];

    /// The edges of the platform that are walls.
    const PLATFORM_WALLS: [(Point, Point); 4] = [
        (Point::new(20_000, 8_000), Point::new(38_000, 8_000)),
        (Point::new(38_000, 12_000), Point::new(20_000, 12_000)),
        (Point::new(20_000, 12_000), Point::new(20_000, 11_000)),
        (Point::new(20_000, 9_000), Point::new(20_000, 8_000)),
    ];

    fn gap() -> Coord {
        FollowSettings::default().level_gap
    }

    fn on_level(mesh: &NavMesh, from: Location, reach: Coord) -> Vec<(Point, Point)> {
        let mut walls = Vec::new();
        mesh.walls_on_level_into(from, reach, gap(), &mut walls);
        walls
    }

    #[test]
    fn the_ramp_walls_are_a_metre_from_the_unit_on_the_plan_and_over_it() {
        let mesh = platform(true);
        let unit = at(3, 17_000, 10_000);
        // The nearest point of the south side to the unit is straight south of
        // it, 1 m away on the plan, and the ramp is 4.2 m up there.
        let nearest = Point::new(17_000, 9_000);
        assert_eq!(dist(unit.point, nearest), 1_000);
        assert_eq!(mesh.height_in(4, nearest), 4_200);
        assert_eq!(mesh.height_in(3, unit.point), 0);
        // The same for the north side.
        let nearest = Point::new(17_000, 11_000);
        assert_eq!(dist(unit.point, nearest), 1_000);
        assert_eq!(mesh.height_in(4, nearest), 4_200);
        // The gap is 2 m, so 4.2 m over a unit 1 m away is another level.
        assert_eq!(gap(), 2_000);
        assert!(!same_level(0, 4_200, gap(), 1_000));
    }

    #[test]
    fn a_unit_under_the_ramp_is_given_none_of_its_walls_nor_the_platform_s() {
        let mesh = platform(true);
        let unit = at(3, 17_000, 10_000);
        let by_plan = mesh.walls_near(unit, 8_000);
        // Judged by the plan, the unit has both sides of the ramp, and the
        // walls of the platform, which is over the ground it stands on, in a
        // list of 11.
        for wall in RAMP_SIDES.into_iter().chain(PLATFORM_WALLS) {
            assert!(by_plan.contains(&wall), "{wall:?} in {by_plan:?}");
        }
        assert_eq!(by_plan.len(), 11, "{by_plan:?}");
        let by_level = on_level(&mesh, unit, 8_000);
        for wall in RAMP_SIDES.into_iter().chain(PLATFORM_WALLS) {
            assert!(!by_level.contains(&wall), "{wall:?} in {by_level:?}");
        }
        // It keeps the walls of its own ground, in the order of the list by
        // the plan.
        assert_eq!(by_level.len(), by_plan.len() - 6, "{by_level:?}");
        let mut rest = by_plan.iter();
        for wall in &by_level {
            assert!(rest.any(|other| other == wall), "{wall:?} out of order");
        }
        // The public lists are by the plan whatever the heights.
        let mut into = Vec::new();
        mesh.walls_near_into(unit, 8_000, &mut into);
        assert_eq!(into, by_plan);
    }

    #[test]
    fn a_unit_on_the_ramp_is_given_both_its_sides() {
        let mesh = platform(true);
        for x in [11_000, 15_000, 19_000] {
            let unit = at(4, x, 10_000);
            let by_level = on_level(&mesh, unit, 8_000);
            for wall in RAMP_SIDES {
                assert!(by_level.contains(&wall), "x {x}: {wall:?} in {by_level:?}");
            }
        }
    }

    #[test]
    fn a_unit_on_the_platform_is_given_its_walls_and_not_the_plaza_s() {
        let mesh = platform(true);
        let unit = at(5, 24_000, 10_000);
        let by_level = on_level(&mesh, unit, 8_000);
        for wall in PLATFORM_WALLS {
            assert!(by_level.contains(&wall), "{wall:?} in {by_level:?}");
        }
        // The plaza's own walls, under the platform, are 6 m under it.
        let plaza = mesh.walls_near(at(3, 24_000, 10_000), 8_000);
        for wall in plaza.iter().filter(|wall| !PLATFORM_WALLS.contains(wall)) {
            assert!(!by_level.contains(wall), "{wall:?}");
        }
    }

    #[test]
    fn on_a_mesh_with_no_heights_the_two_lists_are_the_same() {
        let mesh = platform(false);
        assert!(!mesh.has_heights());
        let mut state = 0x2545_F491_4F6C_DD1D_u64;
        let mut next = |most: i64| {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            (state >> 11) as i64 % most
        };
        let mut compared = 0;
        for _ in 0..400 {
            let point = Point::new(next(40_000) as Coord, next(20_000) as Coord);
            let reach = next(14_000) as Coord;
            for poly in 0..mesh.polygon_count() as u32 {
                let place = Location {
                    poly: PolyId(poly),
                    point,
                };
                if mesh.piece_in(place.poly.index(), point).is_none() {
                    continue;
                }
                let by_plan = mesh.walls_near(place, reach);
                for level_gap in [0, gap(), 20_000] {
                    let mut by_level = Vec::new();
                    mesh.walls_on_level_into(place, reach, level_gap, &mut by_level);
                    assert_eq!(by_level, by_plan, "{place:?} reach {reach} gap {level_gap}");
                }
                compared += 1;
            }
        }
        assert!(compared > 100, "{compared}");
    }

    #[test]
    fn a_wall_is_judged_at_its_nearest_point_to_the_unit() {
        // The south side of the ramp runs from the foot, at ground level, to
        // 6 m up at the platform. A unit on the plaza at the foot's end of it
        // is level with the side there, and one under its upper end is not.
        let mesh = platform(true);
        let side = RAMP_SIDES[0];
        let mut walls = Vec::new();
        mesh.walls_on_level_into(at(3, 16_000, 10_000), 8_000, gap(), &mut walls);
        // 16 m: the side is 3.6 m up there, 1 m to the south.
        assert!(!walls.contains(&side), "{walls:?}");
        // From the unit on poly 0, level with the foot, the side is in the list.
        mesh.walls_on_level_into(at(0, 9_000, 10_000), 8_000, gap(), &mut walls);
        assert!(walls.contains(&side), "{walls:?}");
        // A gap of 6 m takes in the whole of the side under the plaza.
        mesh.walls_on_level_into(at(3, 16_000, 10_000), 8_000, 6_000, &mut walls);
        assert!(walls.contains(&side), "{walls:?}");
        // A negative gap is 0.
        let mut zero = Vec::new();
        mesh.walls_on_level_into(at(3, 16_000, 10_000), 8_000, 0, &mut zero);
        mesh.walls_on_level_into(at(3, 16_000, 10_000), 8_000, -5_000, &mut walls);
        assert_eq!(walls, zero);
    }

    /// Two polygons with a wall along their north side that bends at (10, 20)
    /// m, where they meet: 0 on the west, under a wall that rises 19 mm in 9
    /// m, and 1 on the east, under a wall that falls 2 mm in 9 m.
    fn bent_wall() -> NavMesh {
        let corners = [
            (1_000, 20_019),
            (1_000, 15_000),
            (10_000, 14_000),
            (10_000, 20_000),
            (19_000, 15_000),
            (19_000, 19_998),
        ];
        let corners = corners.map(|(x, y)| Point::new(x, y));
        NavMesh::from_polygons(&corners, &[[0, 1, 2, 3], [3, 2, 4, 5]]).unwrap()
    }

    #[test]
    fn at_a_bend_a_line_along_the_wall_ahead_leaves_by_that_wall() {
        let mesh = bent_wall();
        let bend = Point::new(10_000, 20_000);
        // East from the bend, along the wall ahead to within rounding: off the
        // ground at once, north of both walls.
        let line = (bend, Point::new(10_900, 20_000));
        let runs =
            |line, poly, edge| runs_along(mesh.live.piece((poly, 0)), edge, line, (0, 1_000));
        // The opening into polygon 1, the wall behind, and the wall ahead.
        assert!(!runs(line, 0, 2));
        assert!(!runs(line, 0, 3));
        assert!(runs(line, 1, 3));
        // Not a move that ends a millimetre or more beyond the wall.
        let into = (bend, Point::new(10_900, 20_001));
        assert!(!runs(into, 1, 3));
        // Whichever of the three was found first, it is the wall ahead.
        let trail = [((0, 0), 0), ((1, 0), 0)];
        for first in [((0, 0), 2), ((0, 0), 3), ((1, 0), 3)] {
            let found = mesh.wall_along(&trail, line, (0, 1_000), first);
            assert_eq!(found, Some(((1, 0), 3)), "from {first:?}");
        }
        assert_eq!(mesh.wall_along(&trail, into, (0, 1_000), ((0, 0), 2)), None);
        // A walk that never reached polygon 1 has no such wall.
        let found = mesh.wall_along(&trail[..1], line, (0, 1_000), ((0, 0), 2));
        assert_eq!(found, None);
    }
}
