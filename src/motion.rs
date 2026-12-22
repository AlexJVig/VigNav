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

use crate::angle::Angle;
use crate::geom::{Coord, Point, cross, dot};
use crate::live::{Node, Piece};
use crate::mesh::{CONVEX_SLACK, Location, NavMesh, PolyId};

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

/// What a kind of unit can do: how fast it goes, and how quickly it speeds
/// up, slows down and turns.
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
    /// The most it turns in a tick. A unit turns on the spot: there is no
    /// minimum turning radius.
    pub turn: Angle,
}

impl Kinematics {
    /// Limits from per-second values, as a game's unit data gives them. Each
    /// value is rounded to the nearest whole unit once, from exact integer
    /// arithmetic.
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
        let (from, to) = self.line;
        let offset = |delta: i64| {
            (2 * i128::from(delta) * self.along + self.whole).div_euclid(2 * self.whole) as Coord
        };
        Point::new(
            from.x + offset(i64::from(to.x) - i64::from(from.x)),
            from.y + offset(i64::from(to.y) - i64::from(from.y)),
        )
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
    /// through.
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
    /// a point where two obstacles meet (below). A unit that is not on the
    /// ground stays where it is.
    ///
    /// The stop and the slide are each rounded to the millimetre, on the
    /// ground side of the wall, so the unit is never further from `from` than
    /// `to` is, by more than 2 mm of rounding, and is always on the ground to
    /// within 2 mm. A move that ends beside a point, as below, can be 2 mm
    /// further again.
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
        let (a, b) = blocked.wall;
        let Some(stop_node) = blocked.node.filter(|_| a != b) else {
            return (blocked.into_hit().at, Ended::Held);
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
            if own {
                return (here, Ended::Held);
            }
            return self.held_beside(from, here, stop_node);
        };
        // From the piece the stop reads as, unless that is another side: then
        // from the piece the first walk stopped on.
        let walked = match read {
            None => Err(Blocked::stay(here)),
            Some(read) => self.walk_from(if own { read } else { stop_node }, here, slide),
        };
        match walked {
            Ok((there, node)) => self.ended(from, there, node, Ended::Slid { wall: (a, b) }),
            Err(second) => {
                let node = second.node.unwrap_or(stop_node);
                self.ended(from, second.into_hit().at, node, Ended::Held)
            }
        }
    }

    /// `end`, a place on the piece `node`, if it reads as `node`'s own side
    /// (see [`own_side`](NavMesh::own_side)); if not, the place beside it
    /// that [`held_beside`](NavMesh::held_beside) gives.
    fn ended(&self, from: Location, end: Location, node: Node, how: Ended) -> (Location, Ended) {
        if self.own_side(node, end.point) {
            (end, how)
        } else {
            self.held_beside(from, end, node)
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
            (piece.contains(point) && self.own_side(node, point)).then_some(point)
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

    /// Whether a unit on the piece `node` that is at `p` is read as on `node`'s
    /// own side. A [`Location`] is a polygon and a point, so `p` is read as
    /// the first piece of the polygon that holds it. That is `node`'s own
    /// side if it is `node`, or a piece joined to `node` by openings that
    /// each pass within [`CONVEX_SLACK`] of `p`; and if no piece holds `p`
    /// the move is taken as it is. A polygon in one piece has no other side,
    /// so it is answered without a lookup.
    fn own_side(&self, node: Node, p: Point) -> bool {
        // A polygon in one piece has no other side to read.
        if self.live.pieces[node.0 as usize].len() == 1 {
            return true;
        }
        match self.piece_in(node.0 as usize, p) {
            None => true,
            Some(read) => read == node || self.joined_near(read, node, p),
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
    pub fn walls_near(&self, at: Location, reach: Coord) -> Vec<(Point, Point)> {
        let mut walls = Vec::new();
        self.walls_near_into(at, reach, &mut walls);
        walls
    }

    /// [`walls_near`](NavMesh::walls_near) into a list the caller keeps:
    /// `out` is cleared and then holds exactly what `walls_near` returns.
    ///
    /// The lists the search works in are kept between calls, so a call whose
    /// `out` has room for the answer allocates nothing.
    pub fn walls_near_into(&self, at: Location, reach: Coord, out: &mut Vec<(Point, Point)>) {
        out.clear();
        let Some(root) = self.piece_in(at.poly.index(), at.point) else {
            return;
        };
        if reach < 0 {
            return;
        }
        let reach = i128::from(reach);
        WALL_SCRATCH.with_borrow_mut(|scratch| {
            let WallScratch { seen, covers } = scratch;
            seen.clear();
            seen.push(root);
            let mut head = 0;
            while head < seen.len() {
                let piece = self.live.piece(seen[head]);
                head += 1;
                push_walls(piece, at.point, reach, covers, out);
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
    /// piece in the trail, then to the lowest edge.
    fn furthest(
        &self,
        trail: &[(Node, u32)],
        from: Location,
        to: Point,
    ) -> Result<(Location, Node), Blocked> {
        // The best so far: the piece, the fraction and the edge.
        let mut best: Option<(Node, i128, i128, usize)> = None;
        for &(node, _) in trail {
            let corners = &self.live.piece(node).corners;
            let mut leaves: Option<(i128, i128, usize)> = None;
            for i in 0..corners.len() {
                let (a, b) = (corners[i], corners[(i + 1) % corners.len()]);
                let start = i128::from(cross(a, b, from.point));
                let end = i128::from(cross(a, b, to));
                if end >= start {
                    continue;
                }
                let (along, whole) = (start, start - end);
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
            if best.is_none_or(|(_, further, of, _)| along * of > further * whole) {
                best = Some((node, along, whole, edge));
            }
        }
        let Some((node, along, whole, edge)) = best else {
            return Err(Blocked::stay(from));
        };
        let poly = PolyId(node.0);
        if along == whole {
            return Ok((Location { poly, point: to }, node));
        }
        let corners = &self.live.piece(node).corners;
        Err(Blocked {
            poly,
            node: Some(node),
            line: (from.point, to),
            along,
            whole,
            wall: (corners[edge], corners[(edge + 1) % corners.len()]),
        })
    }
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

/// Whether the segment `a`-`b` has a point within `reach` of `p`, exactly.
fn near_segment(a: Point, b: Point, p: Point, reach: i128) -> bool {
    let length_squared = i128::from(dot(a, b, b));
    let along = i128::from(dot(a, b, p));
    let squared = |from: Point| {
        let (dx, dy) = (
            i128::from(p.x) - i128::from(from.x),
            i128::from(p.y) - i128::from(from.y),
        );
        dx * dx + dy * dy
    };
    if along <= 0 || length_squared == 0 {
        squared(a) <= reach * reach
    } else if along >= length_squared {
        squared(b) <= reach * reach
    } else {
        // The distance from the line is |cross| / |ab|.
        let side = i128::from(cross(a, b, p));
        side * side <= reach * reach * length_squared
    }
}

/// Adds the walls of one piece that are within `reach` of `p`: each edge,
/// less the stretches its links cover. `covers` is working space.
fn push_walls(
    piece: &Piece,
    p: Point,
    reach: i128,
    covers: &mut Vec<(i64, i64, Point, Point)>,
    walls: &mut Vec<(Point, Point)>,
) {
    let slack = i128::from(CONVEX_SLACK * CONVEX_SLACK);
    for (i, &a) in piece.corners.iter().enumerate() {
        let b = piece.corners[(i + 1) % piece.corners.len()];
        let length_squared = dot(a, b, b);
        // Links are joined across edges that are collinear to within
        // rounding, so a link's ends may sit a little off this edge's line.
        let on_line = |end: Point| {
            let side = i128::from(cross(a, b, end));
            side * side <= slack * i128::from(length_squared)
        };
        covers.clear();
        for link in piece
            .links
            .iter()
            .filter(|l| on_line(l.from) && on_line(l.until))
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
            if near_segment(from, to, p, reach) {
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
/// remainder of up to half a millimetre on each axis, in micrometres, so the
/// true position is `at.point · 1000 + remainder` micrometres, and a slow
/// unit moves exactly as far as its speed says. See [`exact`](Mover::exact).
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
    /// The part of the true position below a millimetre, in micrometres,
    /// each axis from -500 up to, but not including, 500.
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
    /// `limits.turn`, keeping its heading if `want` is zero. It then slows to
    /// the speed it can go while the turn that is left is large: the wanted
    /// speed, no more than `limits.top_speed`, times the cosine of what is
    /// left of the turn, and nothing at all once that is more than a quarter
    /// turn. Its speed then rises toward that by at most `limits.accel`, or
    /// falls toward it by at most `limits.brake`. Last it moves along its
    /// heading at that speed with [`NavMesh::move_along`], so a wall stops it
    /// or turns its move to run along the wall.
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

        // Turn, and slow for the turn that is left.
        let wanted = want.speed().min(limits.top_speed);
        let toward = Angle::of(i64::from(want.x), i64::from(want.y)).unwrap_or(self.heading);
        self.heading = self.heading.turn_toward(toward, limits.turn);
        let facing = i64::from((toward - self.heading).unit().0).max(0);
        let cap = ((u64::from(wanted) * facing as u64) >> 30) as u32;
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
