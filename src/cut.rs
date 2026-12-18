//! Whether a route is shown to be cut: whether a unit that cannot see the point
//! it steers for can tell, from straight walks over the ground, that nothing
//! leads to the point any more.
//!
//! A unit out of sight of the next point of its route but near the route may
//! have been pushed behind a wall by a crowd. It cannot tell from that whether
//! its route is cut, so it goes on, slides along the wall and gets round it, or
//! is stalled. But the ground may have changed since the unit last saw the
//! point, a wall laid across the route, say, and then nothing the unit does
//! gets it there. [`is_cut`] tells the two apart with straight walks, as
//! [`line_of_sight`](NavMesh::line_of_sight) makes them, and no search. It
//! tries two ways to the point, and each gives one of three answers, a
//! [`Verdict`]:
//!
//! - **By the anchor**, where the unit last saw the point. If the point is no
//!   longer in sight from there, the ground has changed on that line: *cut*.
//!   If it is, and a straight walk leads from the unit to the anchor over any
//!   ground, the route *leads*. If no walk does, the unit cannot tell:
//!   *unknown*.
//! - **By the route.** From the unit to the last corner it passed over any
//!   ground: if no walk does, *unknown*. Then along each leg of the route to
//!   the point over ordinary ground, which is how a route is walked: a leg that
//!   cannot be walked is *cut*, and if all can be, the route *leads*. But a
//!   leg is cut only once the unit has passed a corner of its route. On the
//!   stretch a route starts on, a leg that cannot be walked is *unknown*:
//!   nothing shows that it was ever open, as a route that was made with it, or
//!   a unit that stands where its route begins, may have it so from the first.
//!   Once the unit has seen its point the anchor speaks for that stretch.
//!
//! The route is cut if no way leads and at least one is cut. A route that no
//! way leads, and no way shows to be cut, is not called cut, and the unit goes
//! on as it would without the test. What this gives up: a wall laid across the
//! first leg of a route before the unit has seen its first point (at most one
//! sight check) is not found, and the unit is stalled.
//!
//! A walk that gives up, because it reached [`TRAIL_LIMIT`] pieces, is not a
//! walk that is blocked: nobody can tell, so it counts as one that arrives.
//! Nothing here allocates: the pieces round a point where one walk ends and the
//! next begins are on the stack.

use crate::geom::{Point, dist_sq};
use crate::live::{Node, Piece};
use crate::mesh::{CONVEX_SLACK, Location, NavMesh};
use crate::path::TRAIL_LIMIT;

/// The most pieces looked at round a point where one walk ends and the next
/// begins, when the next cannot begin on the piece the first arrived on.
const JOIN_ROOM: usize = 32;

/// How a straight walk ended.
#[derive(Clone, Copy)]
enum Walked {
    /// On this piece, which has the end of the walk on it.
    Arrived(Node),
    /// Something is in the way.
    Blocked,
    /// The walk reached `TRAIL_LIMIT` pieces and gave up.
    GaveUp,
}

/// What one way to the point shows.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Verdict {
    /// The way can be walked to the point.
    Leads,
    /// The way is shown to be cut by the ground.
    Cut,
    /// The unit cannot tell from here.
    Unknown,
}

/// Whether the route of a unit at `at` is shown to be cut, when the unit
/// cannot see `points[next]`: no way leads to it, and at least one is cut.
/// `anchor` is where the unit last saw that point, if it has; the route is
/// walked from `points[since]`, the last corner the unit passed.
pub(crate) fn is_cut(
    mesh: &NavMesh,
    at: Location,
    anchor: Option<Location>,
    points: &[Point],
    since: usize,
    next: usize,
) -> bool {
    let here = mesh.piece_in(at.poly.index(), at.point);
    let by_anchor = anchor.map_or(Verdict::Unknown, |anchor| {
        by_anchor(mesh, here, at.point, anchor, points[next])
    });
    if by_anchor == Verdict::Leads {
        return false;
    }
    shown_cut(
        by_anchor,
        by_route(mesh, here, at.point, &points[since..=next], since > 0),
    )
}

/// Whether what the two ways show is a route that is cut: no way leads, and at
/// least one is cut.
fn shown_cut(by_anchor: Verdict, by_route: Verdict) -> bool {
    by_anchor != Verdict::Leads
        && by_route != Verdict::Leads
        && (by_anchor == Verdict::Cut || by_route == Verdict::Cut)
}

/// What the anchor shows: the point must be in sight from where the unit saw
/// it, in the polygon it stood in then, or the way is cut; and then a walk from
/// the unit `from`, on the piece `here` if it has one, to the anchor over any
/// ground leads.
fn by_anchor(
    mesh: &NavMesh,
    here: Option<Node>,
    from: Point,
    anchor: Location,
    point: Point,
) -> Verdict {
    let Some(root) = mesh.piece_in(anchor.poly.index(), anchor.point) else {
        return Verdict::Cut;
    };
    if matches!(walk(mesh, root, anchor.point, point, true), Walked::Blocked) {
        return Verdict::Cut;
    }
    let Some(here) = here else {
        return Verdict::Unknown;
    };
    match join(mesh, here, from, anchor.point, false) {
        Walked::Blocked => Verdict::Unknown,
        Walked::Arrived(_) | Walked::GaveUp => Verdict::Leads,
    }
}

/// What the route shows: whether the walk from `from`, on the piece `here` if
/// the unit has one, to the first of `stops` can be made over any ground, and
/// then the walks from each to the next over ordinary ground. A leg that cannot
/// be walked is cut only if the unit has passed a corner of its route
/// (`started`): on the stretch the route starts on, nothing shows that the leg
/// was ever open, and the way is unknown.
fn by_route(
    mesh: &NavMesh,
    here: Option<Node>,
    from: Point,
    stops: &[Point],
    started: bool,
) -> Verdict {
    let Some(mut piece) = here else {
        return Verdict::Unknown;
    };
    let mut from = from;
    for (k, &to) in stops.iter().enumerate() {
        match join(mesh, piece, from, to, k > 0) {
            Walked::Arrived(node) => piece = node,
            Walked::Blocked if k == 0 || !started => return Verdict::Unknown,
            Walked::Blocked => return Verdict::Cut,
            Walked::GaveUp => return Verdict::Leads,
        }
        from = to;
    }
    Verdict::Leads
}

/// The straight walk from `from` to `to`, starting on `last`, which is the piece
/// the walk before arrived on, over ordinary ground if `ordinary` and any
/// ground if not.
///
/// A point that is a corner of the ground is on several pieces, and the walk
/// before arrived on the first of them it reached. The way on may lie in
/// another piece round the point, so if the walk cannot start on `last` it is
/// started on each piece round `from` in turn, nearest `last` first: the
/// pieces that have `from` on them, or are within [`CONVEX_SLACK`] of it,
/// found breadth first over the links, which is how the ground goes round a
/// point. A vertex that rounding put a hair off the edge of the piece beside
/// it is on that piece for this: a leg that runs along the edge from there
/// cannot be walked from any other.
fn join(mesh: &NavMesh, last: Node, from: Point, to: Point, ordinary: bool) -> Walked {
    let mut round = [last; JOIN_ROOM];
    let (mut count, mut head) = (1, 0);
    while head < count {
        let root = round[head];
        match walk(mesh, root, from, to, ordinary) {
            Walked::Blocked => {}
            done => return done,
        }
        let piece = mesh.live.piece(root);
        for link in &piece.links {
            if ordinary && link.avoid && !piece.avoid {
                continue;
            }
            let new = !round[..count].contains(&link.to);
            if new && count < JOIN_ROOM && near(mesh.live.piece(link.to), from) {
                round[count] = link.to;
                count += 1;
            }
        }
        head += 1;
    }
    Walked::Blocked
}

/// Whether `point` is on `piece` or within [`CONVEX_SLACK`] of it: near enough
/// to count as on the ground when routing.
fn near(piece: &Piece, point: Point) -> bool {
    dist_sq(point, piece.closest_point(point)) <= CONVEX_SLACK * CONVEX_SLACK
}

/// One straight walk from `from`, on the piece `root`, to `to`.
///
/// A walk arrives on a piece that has `to` on it. The first and last points of
/// a route, and the place a unit stands, are moved onto the ground by rounding
/// to the millimetre, which can leave one a little outside every piece, and
/// then no walk arrives. A walk that is blocked arrives instead on the first
/// piece it reached that is within [`CONVEX_SLACK`] of `to`, if there is one:
/// a point that near counts as on the ground when routing.
fn walk(mesh: &NavMesh, root: Node, from: Point, to: Point, ordinary: bool) -> Walked {
    let near = |&(node, _): &(Node, u32)| near(mesh.live.piece(node), to);
    let then = |end: Option<Node>, trail: &[(Node, u32)]| match end {
        Some(node) => Walked::Arrived(node),
        // A walk that gives up has the most pieces a trail holds. So has one
        // that ends there with no piece left to try, which is taken to have
        // given up: that can only keep a route that is cut.
        None if trail.len() >= TRAIL_LIMIT => Walked::GaveUp,
        None => trail
            .iter()
            .find(|&entry| near(entry))
            .map_or(Walked::Blocked, |&(node, _)| Walked::Arrived(node)),
    };
    if ordinary {
        mesh.leg_walk(root, from, to, then)
    } else {
        mesh.straight_walk(root, from, to, then)
    }
}

#[cfg(test)]
mod tests {
    //! The two ways to a point and what they show, on rooms built here: a
    //! room 10 m by 6 m with walls 1 m thick hung from its top, at 4 m and at
    //! 8 m from the west, which leave the bottom metre open, and a low wall
    //! across the bottom metre where a test needs one.

    use super::*;
    use crate::live::ObstacleKind;
    use crate::mesh::PolyId;

    use Verdict::{Cut, Leads, Unknown};

    fn p(x: i32, y: i32) -> Point {
        Point::new(x, y)
    }

    /// The room, with a wall for each of `walls`, as the corners (x0, y0) and
    /// (x1, y1) of the wall in metres.
    fn room(walls: &[(i32, i32, i32, i32)]) -> NavMesh {
        let corners = [p(0, 0), p(10_000, 0), p(10_000, 6_000), p(0, 6_000)];
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        for &(x0, y0, x1, y1) in walls {
            let wall = [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
            mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
        }
        mesh
    }

    /// The two walls that hang from the top.
    const HANGING: [(i32, i32, i32, i32); 2] = [(4000, 1000, 5000, 6000), (8000, 1000, 9000, 6000)];

    fn at(mesh: &NavMesh, point: Point) -> Location {
        mesh.nearest(point, 0).unwrap()
    }

    fn piece_of(mesh: &NavMesh, location: Location) -> Option<Node> {
        mesh.piece_in(location.poly.index(), location.point)
    }

    const START: Point = Point::new(500, 500);
    const GOAL: Point = Point::new(9500, 500);

    #[test]
    fn the_route_leads_where_the_unit_and_every_leg_can_be_walked() {
        let mesh = room(&HANGING);
        // Out of sight of the goal behind the second wall, with a straight walk
        // to the start, which is in the west of the room.
        let unit = at(&mesh, p(1500, 4000));
        let here = piece_of(&mesh, unit);
        assert_eq!(
            by_route(&mesh, here, unit.point, &[START, GOAL], true),
            Leads
        );
    }

    #[test]
    fn the_route_is_unknown_where_no_walk_leads_to_the_corner_the_unit_passed() {
        let mesh = room(&HANGING);
        // Between the walls, the first of which is between the unit and the start.
        let unit = at(&mesh, p(6500, 2000));
        let here = piece_of(&mesh, unit);
        assert_eq!(
            by_route(&mesh, here, unit.point, &[START, GOAL], true),
            Unknown
        );
    }

    #[test]
    fn the_route_is_cut_where_a_leg_cannot_be_walked() {
        // A low wall across the leg, the way round it above being open.
        let mut walls = HANGING.to_vec();
        walls.push((6500, 0, 7000, 1000));
        let mesh = room(&walls);
        let unit = at(&mesh, p(1500, 4000));
        let here = piece_of(&mesh, unit);
        assert_eq!(by_route(&mesh, here, unit.point, &[START, GOAL], true), Cut);
    }

    #[test]
    fn a_leg_that_cannot_be_walked_on_the_first_stretch_is_unknown() {
        // The same, for a unit that has not passed a corner of its route:
        // nothing shows that the leg was ever open.
        let mut walls = HANGING.to_vec();
        walls.push((6500, 0, 7000, 1000));
        let mesh = room(&walls);
        let unit = at(&mesh, p(1500, 4000));
        let here = piece_of(&mesh, unit);
        assert_eq!(
            by_route(&mesh, here, unit.point, &[START, GOAL], false),
            Unknown
        );
    }

    #[test]
    fn the_route_of_a_unit_with_no_piece_under_it_is_unknown() {
        let mesh = room(&HANGING);
        assert_eq!(
            by_route(&mesh, None, p(1500, 4000), &[START, GOAL], true),
            Unknown
        );
        // Off the mesh, a location has no piece.
        let off = Location {
            poly: PolyId(0),
            point: p(-5000, -5000),
        };
        assert_eq!(piece_of(&mesh, off), None);
    }

    #[test]
    fn the_anchor_leads_where_the_point_is_in_sight_from_it_and_a_walk_leads_to_it() {
        let mesh = room(&HANGING);
        let anchor = at(&mesh, p(5500, 500));
        let unit = at(&mesh, p(6500, 2000));
        let here = piece_of(&mesh, unit);
        assert!(mesh.line_of_sight(anchor, GOAL).is_some());
        assert_eq!(by_anchor(&mesh, here, unit.point, anchor, GOAL), Leads);
    }

    #[test]
    fn the_anchor_is_cut_where_the_point_is_no_longer_in_sight_from_it() {
        // The low wall is across the line from the anchor to the goal.
        let mut walls = HANGING.to_vec();
        walls.push((7000, 0, 7500, 1000));
        let mesh = room(&walls);
        let anchor = at(&mesh, p(5500, 500));
        let unit = at(&mesh, p(6500, 2000));
        let here = piece_of(&mesh, unit);
        assert!(mesh.line_of_sight(anchor, GOAL).is_none());
        assert_eq!(by_anchor(&mesh, here, unit.point, anchor, GOAL), Cut);
        // A unit with no piece under it makes no difference to that.
        assert_eq!(by_anchor(&mesh, None, unit.point, anchor, GOAL), Cut);
    }

    #[test]
    fn the_anchor_with_no_piece_under_it_is_cut() {
        let mesh = room(&HANGING);
        let unit = at(&mesh, p(6500, 2000));
        let here = piece_of(&mesh, unit);
        let off = Location {
            poly: PolyId(0),
            point: p(-5000, -5000),
        };
        assert_eq!(by_anchor(&mesh, here, unit.point, off, GOAL), Cut);
    }

    #[test]
    fn the_anchor_is_unknown_where_no_walk_leads_to_it() {
        let mesh = room(&HANGING);
        // The anchor is west of the first wall, in sight of the goal under it,
        // and the unit is between the walls: the wall is between them.
        let anchor = at(&mesh, p(2000, 500));
        let unit = at(&mesh, p(6500, 2000));
        let here = piece_of(&mesh, unit);
        assert!(mesh.line_of_sight(anchor, GOAL).is_some());
        assert_eq!(by_anchor(&mesh, here, unit.point, anchor, GOAL), Unknown);
        // And a unit with no piece under it cannot tell either, with the point
        // still in sight from the anchor.
        let near = at(&mesh, p(5500, 500));
        assert_eq!(by_anchor(&mesh, None, unit.point, near, GOAL), Unknown);
    }

    #[test]
    fn a_route_is_cut_if_and_only_if_no_way_leads_and_one_is_cut() {
        let all = [Leads, Cut, Unknown];
        for anchor in all {
            for route in all {
                let cut = anchor != Leads && route != Leads && (anchor == Cut || route == Cut);
                assert_eq!(shown_cut(anchor, route), cut, "{anchor:?}, {route:?}");
            }
        }
        // The cases that matter, written out.
        assert!(shown_cut(Cut, Unknown));
        assert!(shown_cut(Unknown, Cut));
        assert!(shown_cut(Cut, Cut));
        assert!(!shown_cut(Leads, Cut));
        assert!(!shown_cut(Cut, Leads));
        assert!(!shown_cut(Unknown, Unknown));
    }

    #[test]
    fn a_unit_with_no_anchor_is_judged_by_the_route_alone() {
        let mut walls = HANGING.to_vec();
        walls.push((6500, 0, 7000, 1000));
        let cut = room(&walls);
        let open = room(&HANGING);
        // The unit has passed the first point and steers for the goal.
        let route = [p(200, 300), START, GOAL];
        // Cut by the route, and no anchor to say otherwise.
        let unit = at(&cut, p(1500, 4000));
        assert!(is_cut(&cut, unit, None, &route, 1, 2));
        // But on the first stretch, which starts at the first point, a leg that
        // cannot be walked shows nothing.
        assert!(!is_cut(&cut, unit, None, &route[1..], 0, 1));
        // Open: the route leads. And unknown: no walk to the corner, no anchor.
        let unit = at(&open, p(1500, 4000));
        assert!(!is_cut(&open, unit, None, &route, 1, 2));
        let unit = at(&open, p(6500, 2000));
        assert!(!is_cut(&open, unit, None, &route, 1, 2));
    }

    /// The room with a block of ground to be avoided from (x0, y0) to (x1, y1)
    /// in millimetres: a walk over ordinary ground stops at it, and one over
    /// any ground goes through.
    fn room_with_avoided(x0: i32, y0: i32, x1: i32, y1: i32) -> NavMesh {
        let mut mesh = room(&[]);
        let block = [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
        mesh.add_obstacle(&block, ObstacleKind::Avoid).unwrap();
        mesh
    }

    #[test]
    fn the_walk_back_to_the_anchor_goes_over_ground_to_be_avoided() {
        // Between the unit and the anchor, and not between the anchor and the
        // point.
        let mesh = room_with_avoided(5900, 1000, 6300, 1600);
        let anchor = at(&mesh, p(5500, 500));
        let unit = at(&mesh, p(6500, 2000));
        assert!(mesh.line_of_sight(unit, anchor.point).is_none());
        assert!(mesh.line_of_sight(anchor, GOAL).is_some());
        let here = piece_of(&mesh, unit);
        assert_eq!(by_anchor(&mesh, here, unit.point, anchor, GOAL), Leads);
    }

    #[test]
    fn the_line_from_the_anchor_to_the_point_is_cut_by_ground_to_be_avoided() {
        // The point is out of sight from the anchor, as `line_of_sight` says,
        // though a walk over any ground would reach it.
        let mesh = room_with_avoided(7000, 0, 7500, 1000);
        let anchor = at(&mesh, p(5500, 500));
        let unit = at(&mesh, p(6500, 2000));
        assert!(mesh.line_of_sight(anchor, GOAL).is_none());
        let here = piece_of(&mesh, unit);
        assert_eq!(by_anchor(&mesh, here, unit.point, anchor, GOAL), Cut);
    }

    #[test]
    fn the_walk_to_the_corner_the_unit_passed_goes_over_ground_to_be_avoided() {
        // Ground to be avoided between the unit and the start of the route, but
        // not on the leg: the way leads.
        let mesh = room_with_avoided(1000, 1000, 1500, 3000);
        let unit = at(&mesh, p(2500, 2000));
        assert!(mesh.line_of_sight(unit, START).is_none());
        let here = piece_of(&mesh, unit);
        assert_eq!(
            by_route(&mesh, here, unit.point, &[START, GOAL], true),
            Leads
        );
    }

    #[test]
    fn a_leg_over_ground_to_be_avoided_is_cut() {
        // On the leg, between the start and the goal.
        let mesh = room_with_avoided(5000, 0, 5500, 1000);
        let unit = at(&mesh, p(1500, 2000));
        let here = piece_of(&mesh, unit);
        assert_eq!(by_route(&mesh, here, unit.point, &[START, GOAL], true), Cut);
    }

    #[test]
    fn a_leg_from_a_corner_a_hair_off_the_piece_beside_it_can_be_walked() {
        // A sliver of ground to be avoided cuts the room into pieces, and
        // rounding to the millimetre puts its corner at (4725, 1051), 1.4 mm
        // off the edge of the big piece beside the sliver. The route ends its
        // first leg there and runs on across that big piece, to the corner of
        // the room. The walk cannot start on the sliver the unit arrived on,
        // and the big piece does not contain the corner, to the exact
        // arithmetic of [`Piece::contains`], but is within `CONVEX_SLACK` of it.
        let corners = [p(0, 0), p(6000, 0), p(6000, 4000), p(0, 4000)];
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        let sliver = [p(5050, 1320), p(4735, 1060), p(4471, 838)];
        mesh.add_obstacle(&sliver, ObstacleKind::Avoid).unwrap();
        let (corner, end) = (p(4725, 1051), p(6000, 0));
        let on_the_sliver = mesh.live.pieces[0]
            .iter()
            .position(|piece| piece.corners == [p(3451, 0), p(3474, 0), corner])
            .map(|i| (0, i as u32))
            .expect("the piece the walk before arrived on");
        let beside = mesh.piece_in(0, p(5500, 300)).unwrap();
        assert!(mesh.live.piece(on_the_sliver).contains(corner));
        assert!(!mesh.live.piece(beside).contains(corner));
        assert!(near(mesh.live.piece(beside), corner));
        assert!(matches!(
            walk(&mesh, on_the_sliver, corner, end, true),
            Walked::Blocked
        ));
        assert!(matches!(
            join(&mesh, on_the_sliver, corner, end, true),
            Walked::Arrived(_)
        ));
        // So the route that goes that way is not cut.
        assert_eq!(
            by_route(&mesh, Some(on_the_sliver), corner, &[corner, end], true),
            Leads
        );
    }
}
