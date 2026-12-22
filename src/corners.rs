//! The walls at the corners of a route.
//!
//! A route bends round the corners of walls. [`NavMesh::wall_corners`] says,
//! for each point of a route between its first and its last, which two
//! stretches of wall meet there and on which hand of the route they lie.
//!
//! The ground round a point is a fan of pieces. Each piece that has the point
//! on its boundary covers some of the directions round it, and each is next to
//! the one before it and the one after it where their pieces open onto each
//! other. From the piece the route arrives on, the query goes counter-clockwise
//! round the point, from piece to piece through the openings that touch the
//! point, until the boundary of a piece next to the point is not open: that
//! stretch is a wall. It then does the same clockwise. The two walls bound the
//! ground at the point, and which of the route's two legs comes first,
//! counting counter-clockwise from the second wall, says which hand the walls
//! are on.

use crate::geom::{Point, cross, dot};
use crate::live::{Link, Node, Piece};
use crate::mesh::{CONVEX_SLACK, NavMesh};
use crate::path::Path;

/// The most pieces to go through, one way round a point, before giving up.
const FAN_LIMIT: usize = 64;

/// A hand of a route: the left or the right of the way it goes.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Side {
    /// The hand on the left of the way the route goes.
    Left,
    /// The hand on the right of the way the route goes.
    Right,
}

/// The corner of wall that a route passes at one of its points.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct WallCorner {
    /// The hand of the route that the wall is on. The two legs of the route
    /// at the point cut the ground round it in two, and the wall is in one
    /// half. Where the route bends round the wall, that is the way the route
    /// turns. A route is good and not provably the shortest, so one can touch
    /// a corner of wall and turn away from it: the wall is then on the other
    /// hand from the turn. A route that turns back on itself is given `Right`.
    pub side: Side,
    /// The two stretches of wall that meet at the point, each from its start
    /// to its end as the ground winds, so with the ground on its left, as
    /// [`walls_near`](NavMesh::walls_near) gives them: the first ends at the
    /// point and the second starts at it.
    ///
    /// A stretch is the part of a wall along one piece of ground, so the wall
    /// may go on beyond its far end. What a caller can rely on is the
    /// direction of each wall, and that both meet at the point.
    pub walls: [(Point, Point); 2],
    /// Whether either stretch is the edge of ground to be avoided, and not a
    /// wall. The stretch is then the edge of that ground that touches the
    /// point. A route that started on that ground can cross it, and then
    /// `side` says nothing.
    pub avoided: bool,
}

impl NavMesh {
    /// The walls at each corner of a route: one entry for each point of
    /// `path.points` between the first and the last, in order, so
    /// `path.points.len().saturating_sub(2)` entries.
    ///
    /// An entry is `None` where no wall meets at the point: the point is
    /// inside the ground, or the ground goes all the way round it. That holds
    /// for a point a few millimetres from a corner of wall, too, as where an
    /// obstacle is cut. An entry is also `None` from the first leg that cannot
    /// be walked, and for every point after it: the mesh has changed since the
    /// route was found, or the route is not from this mesh. A route whose
    /// `corridor` is empty, or does not start on the ground at its first
    /// point, or whose points are out of range, has `None` all through.
    /// Nothing here panics, whatever the `Path`.
    ///
    /// The route is taken as it is found: over ordinary ground, never onto
    /// ground to be avoided unless it starts on some, on the surface that
    /// `path.corridor[0]` is on. Where surfaces overlap, the walls are those
    /// of that surface.
    pub fn wall_corners(&self, path: &Path) -> Vec<Option<WallCorner>> {
        let points = &path.points;
        let count = points.len().saturating_sub(2);
        let mut corners = Vec::with_capacity(count);
        if count == 0 {
            return corners;
        }
        // The pieces that a leg may start on: those round the point the last
        // leg ended at. A point on a corner of the mesh is on several pieces,
        // and the leg goes on from only some of them.
        let mut roots = path
            .corridor
            .first()
            .and_then(|poly| self.piece_in(poly.index(), points[0]))
            .map_or_else(Vec::new, |root| self.fan(root, points[0]).pieces);
        for i in 1..=count {
            let (from, at, next) = (points[i - 1], points[i], points[i + 1]);
            let walkable = from.in_range() && at.in_range() && next.in_range();
            let arrived = roots
                .iter()
                .filter(|_| walkable)
                .find_map(|&root| self.leg_walk(root, from, at, None, |end, _| end));
            let fan = arrived.map(|piece| self.fan(piece, at));
            corners.push(fan.as_ref().and_then(|fan| fan.corner(from, at, next)));
            roots = fan.map_or_else(Vec::new, |fan| fan.pieces);
        }
        corners
    }

    /// The ground round `p`, going round from the piece `node`, which has `p`
    /// on it.
    fn fan(&self, node: Node, p: Point) -> Fan {
        let mut pieces = vec![node];
        let before = self.fan_end(node, p, Turn::CounterClockwise, &mut pieces);
        let after = self.fan_end(node, p, Turn::Clockwise, &mut pieces);
        Fan {
            pieces,
            before,
            after,
        }
    }

    /// Goes round `p` from the piece `start`, piece by piece, to the wall
    /// where the ground ends, and adds each piece it goes through to
    /// `pieces`. Returns the far end of the stretch of that wall that touches
    /// `p`, and whether it is the edge of ground to be avoided; or `None` if
    /// the ground goes all the way round, goes on for more than `FAN_LIMIT`
    /// pieces, or does not fit together at `p`.
    fn fan_end(
        &self,
        start: Node,
        p: Point,
        turn: Turn,
        pieces: &mut Vec<Node>,
    ) -> Option<(Point, bool)> {
        let mut node = start;
        for _ in 0..FAN_LIMIT {
            match leave(self.live.piece(node), p, turn)? {
                Leave::Wall { far, avoided } => return Some((far, avoided)),
                Leave::Cross(next) if next == start => return None,
                Leave::Cross(next) => {
                    if !pieces.contains(&next) {
                        pieces.push(next);
                    }
                    node = next;
                }
            }
        }
        None
    }
}

/// The ground round a point of a route: the pieces that have the point on
/// them, and where the ground ends on each hand.
struct Fan {
    /// The piece the route arrived on first, then the pieces counter-clockwise
    /// from it, then those clockwise.
    pieces: Vec<Node>,
    /// The far end of the wall that ends at the point, as `fan_end` says.
    before: Option<(Point, bool)>,
    /// The far end of the wall that starts at the point.
    after: Option<(Point, bool)>,
}

impl Fan {
    /// The corner of wall at `p`, which a route reaches from `prev` and
    /// leaves for `next`.
    fn corner(&self, prev: Point, p: Point, next: Point) -> Option<WallCorner> {
        let ((before, avoided_before), (after, avoided_after)) = (self.before?, self.after?);
        if prev == p || next == p || before == p || after == p {
            return None;
        }
        Some(WallCorner {
            side: side_of(p, after, prev, next),
            walls: [(before, p), (p, after)],
            avoided: avoided_before || avoided_after,
        })
    }
}

/// Which way round a point to go.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Turn {
    /// Towards the boundary that arrives at the point.
    CounterClockwise,
    /// Towards the boundary that leaves the point.
    Clockwise,
}

/// Where a point is on the boundary of a piece.
#[derive(Clone, Copy)]
enum Place {
    /// At this corner.
    Corner(usize),
    /// Strictly along this edge, which runs from this corner to the next.
    Along(usize),
}

/// What is next, going round a point out of a piece.
#[derive(Clone, Copy)]
enum Leave {
    /// A wall. `far` is the end of its stretch that is not at the point.
    Wall { far: Point, avoided: bool },
    /// The piece beyond an opening.
    Cross(Node),
}

/// The edge of a piece from its corner `i` to the next.
fn edge(piece: &Piece, i: usize) -> (Point, Point) {
    let corners = &piece.corners;
    (corners[i], corners[(i + 1) % corners.len()])
}

/// Where `p` is on the boundary of `piece`: at a corner, or strictly along an
/// edge, to within the slack that links are joined across. Where `p` is within
/// the slack of two edges, as it can be near a short edge, it is on the one it
/// is nearest to. `None` if it is not on the boundary, such as when it is
/// inside the piece.
fn place_on(piece: &Piece, p: Point) -> Option<Place> {
    if let Some(i) = piece.corners.iter().position(|&corner| corner == p) {
        return Some(Place::Corner(i));
    }
    // How far `p` is from the line of an edge, squared and scaled by the
    // squared length of the edge, with that squared length.
    let off = |i: usize| {
        let (a, b) = edge(piece, i);
        (i128::from(cross(a, b, p)).pow(2), i128::from(dot(a, b, b)))
    };
    (0..piece.corners.len())
        .filter(|&i| {
            let (a, b) = edge(piece, i);
            strictly_between(a, b, p)
        })
        .min_by(|&i, &j| {
            let ((near_i, long_i), (near_j, long_j)) = (off(i), off(j));
            (near_i * long_j).cmp(&(near_j * long_i))
        })
        .map(Place::Along)
}

/// Whether `p` is strictly between `a` and `b`, along the line from one to
/// the other, to within `CONVEX_SLACK` of that line.
fn strictly_between(a: Point, b: Point, p: Point) -> bool {
    let (along, length_squared) = (dot(a, b, p), dot(a, b, b));
    if along <= 0 || along >= length_squared {
        return false;
    }
    let slack = i128::from(CONVEX_SLACK * CONVEX_SLACK);
    let side = i128::from(cross(a, b, p));
    side * side <= slack * i128::from(length_squared)
}

/// Whether the opening `link` is open to the boundary just next to `p` going
/// round it as `turn` says: it ends at `p` or runs on past it, going
/// counter-clockwise, and starts at `p` or runs on past it, going clockwise.
fn covers(link: &Link, p: Point, turn: Turn) -> bool {
    let end = match turn {
        Turn::CounterClockwise => link.until,
        Turn::Clockwise => link.from,
    };
    end == p || strictly_between(link.from, link.until, p)
}

/// What is next when going round `p` out of `piece`, which has `p` on its
/// boundary. The piece covers the directions at `p` from the boundary that
/// leaves it, counter-clockwise to the boundary that arrives, reversed. So
/// going counter-clockwise leaves by the boundary just before `p` in the
/// piece's winding, and going clockwise by the boundary just after it.
///
/// Where an opening covers that boundary, it leads on to the next piece,
/// unless it is to ground to be avoided and the piece is not. Otherwise the
/// boundary is wall. `None` if `p` is not on the boundary of the piece.
fn leave(piece: &Piece, p: Point, turn: Turn) -> Option<Leave> {
    let place = place_on(piece, p)?;
    let count = piece.corners.len();
    let along = match (turn, place) {
        (Turn::CounterClockwise, Place::Corner(i)) => (i + count - 1) % count,
        (Turn::Clockwise, Place::Corner(i)) | (_, Place::Along(i)) => i,
    };
    // Openings of the piece are on its edges, and are found as `walls_near`
    // finds them: both ends within the slack of the line of the edge.
    let (start, end) = edge(piece, along);
    let length_squared = dot(start, end, end);
    let slack = i128::from(CONVEX_SLACK * CONVEX_SLACK);
    let on_line = |q: Point| {
        let side = i128::from(cross(start, end, q));
        side * side <= slack * i128::from(length_squared)
    };
    let mut openings = piece
        .links
        .iter()
        .filter(|link| on_line(link.from) && on_line(link.until));

    if let Some(link) = openings.clone().find(|link| covers(link, p, turn)) {
        if link.avoid && !piece.avoid {
            let far = match turn {
                Turn::CounterClockwise => link.from,
                Turn::Clockwise => link.until,
            };
            return Some(Leave::Wall { far, avoided: true });
        }
        return Some(Leave::Cross(link.to));
    }

    // Wall, as far as the nearest opening on the same edge, or the end of the
    // edge.
    let here = dot(start, end, p);
    let far = match turn {
        Turn::CounterClockwise => openings
            .by_ref()
            .map(|link| {
                let (first, second) = (dot(start, end, link.from), dot(start, end, link.until));
                if first >= second {
                    (first, link.from)
                } else {
                    (second, link.until)
                }
            })
            .filter(|&(high, _)| 0 < high && high <= here)
            .max_by_key(|&(high, _)| high)
            .map_or(start, |(_, at)| at),
        Turn::Clockwise => openings
            .by_ref()
            .map(|link| {
                let (first, second) = (dot(start, end, link.from), dot(start, end, link.until));
                if first <= second {
                    (first, link.from)
                } else {
                    (second, link.until)
                }
            })
            .filter(|&(low, _)| here <= low && low < length_squared)
            .min_by_key(|&(low, _)| low)
            .map_or(end, |(_, at)| at),
    };
    Some(Leave::Wall {
        far,
        avoided: false,
    })
}

/// The hand of the route on which the wall is, for a route that arrives at
/// `p` from `prev` and leaves for `next`, with ground that starts, going
/// counter-clockwise round `p`, at the direction to `first` and ends where the
/// wall begins.
///
/// Both legs lie in that ground. Counting counter-clockwise from the
/// direction to `first`, the wall is on the left if the way back comes before
/// the way on, and on the right if it comes after.
fn side_of(p: Point, first: Point, prev: Point, next: Point) -> Side {
    // Whether a direction is in the second half of the turn from `first`.
    let late = |q: Point| {
        let turn = cross(p, first, q);
        turn < 0 || (turn == 0 && dot(p, first, q) < 0)
    };
    let before = match (late(prev), late(next)) {
        (false, true) => true,
        (true, false) => false,
        _ => cross(p, prev, next) > 0,
    };
    if before { Side::Left } else { Side::Right }
}
