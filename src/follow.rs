//! Following a route: which corner to steer for, how fast, and when the unit
//! has arrived, gone astray or got stuck.
//!
//! This is Reynolds's path following and arrival ("Steering Behaviors for
//! Autonomous Characters", Game Developers Conference, 1999): seek a point on
//! the route a little ahead, slow down so as to stop on the last point, and
//! slow down for sharp corners. A corner counts as passed once the unit is
//! near it, with the way on open, or has crossed the plane that bisects the
//! turn there, so a unit that overshoots a corner at speed still moves on to
//! the next one.
//!
//! A [`Follow`] decides what the unit wants; a [`Mover`] carries it out. A
//! game calls [`Follow::want`], then [`Mover::step`], then
//! [`Follow::update`] each tick, and replans when `update` says to.

use crate::angle::Angle;
use crate::geom::{Coord, Point, dist};
use crate::mesh::NavMesh;
use crate::motion::{Kinematics, Mover, Velocity};
use crate::path::Path;

/// The most corners a sight check skips at once.
const MOST_SKIPPED: usize = 4;

/// What a route follower reaches for, and what it puts up with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FollowSettings {
    /// A corner this near, in millimetres, counts as passed, provided the
    /// point after it is in sight: a unit does not cut a corner that the
    /// route turns at a wall.
    pub corner_reach: Coord,
    /// A unit is lost when the corner it steers for is out of sight and it is
    /// further than this, in millimetres, from the stretch of the route it is
    /// on: it [needs a route](Status::NeedsRoute). A unit nearer than that,
    /// pushed aside by a crowd, say, goes on steering for the corner and
    /// slides along walls, and is reported [`Stalled`](Status::Stalled) if it
    /// gets nowhere. At least `corner_reach`.
    pub lost_reach: Coord,
    /// The goal this near, in millimetres, counts as arrived at.
    pub arrive_reach: Coord,
    /// Ticks between checks for a corner that is already in sight. A route
    /// with a `stagger` checks on the ticks where `tick + stagger` is a
    /// multiple of this. 0 is taken as 1.
    pub sight_every: u32,
    /// Ticks without progress after which the unit is reported stalled.
    pub stall_ticks: u32,
    /// How much nearer the goal, along the route and in millimetres, the unit
    /// must get to have made progress.
    pub stall_progress: Coord,
}

impl Default for FollowSettings {
    /// Corners within half a metre are passed, the goal within a tenth of a
    /// metre is reached, a unit that cannot see where it is going and is
    /// more than 6 m from its route is lost, sight is checked every 4 ticks,
    /// and a unit that gets no half metre nearer in 40 ticks (2 s at 20
    /// ticks a second) is stalled.
    fn default() -> Self {
        Self {
            corner_reach: 500,
            lost_reach: 6000,
            arrive_reach: 100,
            sight_every: 4,
            stall_ticks: 40,
            stall_progress: 500,
        }
    }
}

/// Where a route follower stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Status {
    /// Still on its way.
    Moving,
    /// Within `arrive_reach` of the goal. The unit slows to a stop on it.
    Arrived,
    /// No progress for `stall_ticks`: a wall, a crowd or too little speed.
    Stalled,
    /// The corner it is steering for is out of sight and the unit is further
    /// than `lost_reach` from the stretch of the route it is on, so the unit
    /// has left its route, perhaps put elsewhere by the game: ask for a new
    /// one.
    NeedsRoute,
}

/// A unit's progress along a route.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Follow {
    points: Vec<Point>,
    /// The point it steers for now. The first point is where the route
    /// starts, so this begins at 1.
    next: usize,
    /// The last point it passed, not counting those it skipped: the start of
    /// the stretch of the route it is on.
    since: usize,
    /// The length of the route from each point to the end, in millimetres.
    to_go: Vec<i64>,
    /// For each point, the share of top speed, out of `Angle::UNIT`, that a
    /// unit can have as it turns the corner there: the cosine of the turn,
    /// and nothing for a quarter turn or more.
    pace: Vec<u32>,
    /// The least distance left to go so far, along the route.
    best: i64,
    /// Ticks since the distance left last fell by `stall_progress`.
    idle: u32,
    stagger: u32,
    status: Status,
}

impl Follow {
    /// Follows a route found by the mesh.
    pub fn new(path: Path) -> Self {
        Self::through(path.points)
    }

    /// Follows a route from another planner: the points in order, the first
    /// where the route starts.
    ///
    /// A route of one point, or of none, is arrived at at once: the first
    /// [`update`](Follow::update) reports [`Status::Arrived`].
    pub fn through(points: Vec<Point>) -> Self {
        let mut to_go = vec![0; points.len()];
        for i in (0..points.len().saturating_sub(1)).rev() {
            to_go[i] = to_go[i + 1] + dist(points[i], points[i + 1]);
        }
        let heading = |from: Point, to: Point| {
            Angle::of(
                i64::from(to.x) - i64::from(from.x),
                i64::from(to.y) - i64::from(from.y),
            )
        };
        let mut pace = vec![Angle::UNIT as u32; points.len()];
        for i in 1..points.len().saturating_sub(1) {
            if let (Some(coming), Some(going)) = (
                heading(points[i - 1], points[i]),
                heading(points[i], points[i + 1]),
            ) {
                pace[i] = (going - coming).unit().0.max(0) as u32;
            }
        }
        Self {
            points,
            next: 1,
            since: 0,
            to_go,
            pace,
            best: i64::MAX,
            idle: 0,
            stagger: 0,
            status: Status::Moving,
        }
    }

    /// Offsets this route's sight checks, so that many units do not all
    /// check on the same tick.
    pub fn with_stagger(mut self, stagger: u32) -> Self {
        self.stagger = stagger;
        self
    }

    /// The velocity the route asks for now: toward the next point, at top
    /// speed, or slower where the unit could not stop on the goal by braking
    /// from there, or slow enough for the next corner by braking from there,
    /// and on the last leg never more than the distance left in a tick. A
    /// corner allows top speed times the cosine of its turn: none for a
    /// quarter turn or more. Zero unless [`Moving`](Status::Moving).
    ///
    /// A unit that is near its leg of the route heads for the point on it a
    /// little ahead of where the unit is, or for the next point if that is
    /// nearer. It so comes back to the route, and runs along it, where it
    /// grazes the corner of a wall, instead of pressing against the wall a
    /// few millimetres wide of it.
    pub fn want(&self, mover: &Mover, limits: &Kinematics) -> Velocity {
        if self.status != Status::Moving {
            return Velocity::ZERO;
        }
        let Some(&target) = self.points.get(self.next) else {
            return Velocity::ZERO;
        };
        let (x, y) = mover.exact();
        let (aim_x, aim_y) = self.aim((x, y), target, limits);
        let Some(heading) = Angle::of(aim_x - x, aim_y - y) else {
            return Velocity::ZERO;
        };
        let mut speed = u128::from(limits.top_speed);
        // The differences are below 2^42, so the squares fit.
        let (dx, dy) = (
            i128::from(target.x) * 1000 - i128::from(x),
            i128::from(target.y) * 1000 - i128::from(y),
        );
        let ahead = (dx * dx + dy * dy).unsigned_abs().isqrt();
        if self.next + 1 == self.points.len() {
            speed = speed.min(ahead);
        }
        if limits.brake > 0 {
            // The unit must be able to stop on the goal, however many
            // corners are still before it: the route to go is at most
            // 2^63 mm, so at most 2^73 um.
            let left = ahead + self.to_go[self.next] as u128 * 1000;
            speed = speed.min(braking_speed(limits.brake, left, 0));
            // And to turn the next corner at the pace it allows.
            if self.next + 1 < self.points.len() {
                let pace = (u128::from(limits.top_speed) * u128::from(self.pace[self.next]))
                    >> Angle::UNIT.ilog2();
                speed = speed.min(braking_speed(limits.brake, ahead, pace));
            }
        }
        Velocity::of(heading, speed as u32)
    }

    /// How far the unit has to go along the route, in millimetres, rounded
    /// up: to the point it steers for, and from there to the end. Zero once
    /// the route has no point left to steer for.
    pub fn left(&self, mover: &Mover) -> i64 {
        let Some(&target) = self.points.get(self.next) else {
            return 0;
        };
        let (x, y) = mover.exact();
        // The differences are below 2^42, so the squares fit.
        let (dx, dy) = (
            i128::from(target.x) * 1000 - i128::from(x),
            i128::from(target.y) * 1000 - i128::from(y),
        );
        let ahead = (dx * dx + dy * dy).unsigned_abs().isqrt() as i64;
        (ahead + 999) / 1000 + self.to_go[self.next]
    }

    /// The point, in micrometres, that a unit at `here` heads for along the
    /// leg that ends at `target`: a lookahead along the leg from the nearest
    /// point on it, if the unit is within a lookahead of the leg; otherwise
    /// the end of the leg.
    ///
    /// The lookahead is four ticks of top speed, or the radius of the circle
    /// the unit turns in at top speed if that is more, so that a unit that
    /// turns slowly does not swing back and forth across the leg.
    fn aim(&self, here: (i64, i64), target: Point, limits: &Kinematics) -> (i64, i64) {
        // 2^32 / (2 pi), rounded: the radius of a turn of `turn` a tick at a
        // speed of one unit a tick is this over `turn`.
        const TURN_RADIUS: u128 = 683_565_276;
        let end = (i64::from(target.x) * 1000, i64::from(target.y) * 1000);
        let start = self.points[self.next - 1];
        let (ax, ay) = (i128::from(start.x) * 1000, i128::from(start.y) * 1000);
        let (along_x, along_y) = (i128::from(end.0) - ax, i128::from(end.1) - ay);
        // Every difference is below 2^42 um, so the products are below 2^84.
        let length = (along_x * along_x + along_y * along_y)
            .unsigned_abs()
            .isqrt() as i128;
        let top = u128::from(limits.top_speed);
        let radius = match u128::from(limits.turn.0) {
            0 => 0,
            turn => top * TURN_RADIUS / turn,
        };
        // Below 2^32 * 2^30, so it fits.
        let lookahead = (4 * top).max(radius) as i128;
        if length == 0 || lookahead == 0 {
            return end;
        }
        let (rel_x, rel_y) = (i128::from(here.0) - ax, i128::from(here.1) - ay);
        let nearest = ((rel_x * along_x + rel_y * along_y) / length).clamp(0, length);
        let beside = (rel_x * along_y - rel_y * along_x).abs();
        if beside > lookahead * length {
            return end;
        }
        let aim = (nearest + lookahead).min(length);
        // Rounded to the nearest micrometre.
        let point = |from: i128, along: i128| {
            (from + (2 * along * aim + length).div_euclid(2 * length)) as i64
        };
        (point(ax, along_x), point(ay, along_y))
    }

    /// Looks at where the mover has got to after a tick. Passes corners it
    /// has reached, skips corners it can already see past, and returns the
    /// new status on the tick it changes, and not otherwise.
    ///
    /// In order:
    ///
    /// 1. A corner is passed when the mover is within `corner_reach` of it
    ///    and the point after it is in sight, or is on the far side of the
    ///    plane that bisects the route's turn there. The goal is never
    ///    passed, and a near U-turn has no plane. Routes touch the corners of
    ///    walls, so a corner is cut only where the way across is open.
    /// 2. The goal within `arrive_reach` is [`Arrived`](Status::Arrived).
    /// 3. On ticks where `tick + stagger` is a multiple of `sight_every`, the
    ///    route skips ahead while the point after the next is in
    ///    [`line_of_sight`](NavMesh::line_of_sight), up to four times. If
    ///    the next point is not in sight and the mover is further than
    ///    `lost_reach` from the stretch of the route it is on, the route
    ///    [`NeedsRoute`](Status::NeedsRoute). (A unit that is wide of a leg,
    ///    where the leg grazes a wall, cannot see past the wall, and slides
    ///    along it, as does one pushed aside by others; if it gets nowhere
    ///    it is stalled.)
    /// 4. `stall_ticks` ticks without the distance left falling by
    ///    `stall_progress` are [`Stalled`](Status::Stalled).
    pub fn update(
        &mut self,
        mesh: &NavMesh,
        mover: &Mover,
        settings: &FollowSettings,
        tick: u64,
    ) -> Option<Status> {
        if self.status != Status::Moving {
            return None;
        }
        if self.next >= self.points.len() {
            return Some(self.finish(Status::Arrived));
        }
        let here = mover.exact();

        // Corners passed. Never the goal, which is arrived at instead.
        while self.next + 1 < self.points.len() && self.passed(mesh, mover, here, settings) {
            self.since = self.next;
            self.next += 1;
        }

        let goal = self.points[self.next];
        if self.next + 1 == self.points.len() {
            let reach = i128::from(settings.arrive_reach) * 1000;
            if apart(here, goal) <= reach * reach {
                return Some(self.finish(Status::Arrived));
            }
        }

        let every = u64::from(settings.sight_every.max(1));
        if (tick + u64::from(self.stagger)).is_multiple_of(every) {
            for _ in 0..MOST_SKIPPED {
                let Some(&after) = self.points.get(self.next + 1) else {
                    break;
                };
                if mesh.line_of_sight(mover.at, after).is_none() {
                    break;
                }
                self.next += 1;
            }
            if mesh
                .line_of_sight(mover.at, self.points[self.next])
                .is_none()
                && !self.on_route(here, settings)
            {
                return Some(self.finish(Status::NeedsRoute));
            }
        }

        // Progress is the distance left along the route.
        let left = dist(mover.at.point, self.points[self.next]) + self.to_go[self.next];
        if left.saturating_add(i64::from(settings.stall_progress)) < self.best {
            self.best = left;
            self.idle = 0;
        } else {
            self.idle += 1;
            if self.idle >= settings.stall_ticks {
                return Some(self.finish(Status::Stalled));
            }
        }
        None
    }

    /// The point the route is steering for, or `None` once it is not
    /// [`Moving`](Status::Moving).
    pub fn next_corner(&self) -> Option<Point> {
        if self.status == Status::Moving {
            self.points.get(self.next).copied()
        } else {
            None
        }
    }

    /// The place in [`points`](Follow::points) of the point steered for.
    /// It starts at 1 and only grows.
    pub fn next_index(&self) -> usize {
        self.next
    }

    /// The points of the route, the first being where it starts.
    pub fn points(&self) -> &[Point] {
        &self.points
    }

    /// Where the follower stands.
    pub fn status(&self) -> Status {
        self.status
    }

    fn finish(&mut self, status: Status) -> Status {
        self.status = status;
        status
    }

    /// Whether the mover, at `here` in micrometres, is within `lost_reach`
    /// of the stretch of the route it is on: the legs from the last corner it
    /// passed to the point it steers for, which are more than one if it has
    /// skipped corners.
    fn on_route(&self, here: (i64, i64), settings: &FollowSettings) -> bool {
        let near = i128::from(settings.lost_reach.max(settings.corner_reach)) * 1000;
        self.points[self.since..=self.next]
            .windows(2)
            .any(|leg| near_leg(here, leg[0], leg[1], near))
    }

    /// Whether the mover, at `here` in micrometres, has passed the point it
    /// steers for, which is not the last.
    fn passed(
        &self,
        mesh: &NavMesh,
        mover: &Mover,
        here: (i64, i64),
        settings: &FollowSettings,
    ) -> bool {
        let corner = self.points[self.next];
        let near = i128::from(settings.corner_reach) * 1000;
        if apart(here, corner) <= near * near
            && mesh
                .line_of_sight(mover.at, self.points[self.next + 1])
                .is_some()
        {
            return true;
        }

        // The plane through the corner whose normal is the sum of the unit
        // vectors along and away from it.
        let (before, after) = (self.points[self.next - 1], self.points[self.next + 1]);
        let heading = |from: Point, to: Point| {
            Angle::of(
                i64::from(to.x) - i64::from(from.x),
                i64::from(to.y) - i64::from(from.y),
            )
        };
        let (Some(coming), Some(going)) = (heading(before, corner), heading(corner, after)) else {
            return false;
        };
        let ((ax, ay), (bx, by)) = (coming.unit(), going.unit());
        let (nx, ny) = (
            i128::from(ax) + i128::from(bx),
            i128::from(ay) + i128::from(by),
        );
        // A turn back on itself leaves no plane to cross.
        let least = i128::from(Angle::UNIT / 100);
        if nx * nx + ny * ny < least * least {
            return false;
        }
        let (dx, dy) = (
            i128::from(here.0 - i64::from(corner.x) * 1000),
            i128::from(here.1 - i64::from(corner.y) * 1000),
        );
        dx * nx + dy * ny >= 0
    }
}

/// Whether a position in micrometres is within `near` micrometres of the
/// segment `a`-`b`.
fn near_leg(here: (i64, i64), a: Point, b: Point, near: i128) -> bool {
    let (ax, ay) = (i128::from(a.x) * 1000, i128::from(a.y) * 1000);
    let (bx, by) = (i128::from(b.x) * 1000, i128::from(b.y) * 1000);
    let (px, py) = (i128::from(here.0), i128::from(here.1));
    let (along_x, along_y) = (bx - ax, by - ay);
    let (rel_x, rel_y) = (px - ax, py - ay);
    let length_squared = along_x * along_x + along_y * along_y;
    let dot = rel_x * along_x + rel_y * along_y;
    // Every difference is below 2^41 um, so the products are below 2^83.
    if dot <= 0 || length_squared == 0 {
        return apart(here, a) <= near * near;
    }
    if dot >= length_squared {
        return apart(here, b) <= near * near;
    }
    // The distance to the line is the cross product over the length. The
    // length is rounded up, which can only make this test pass less easily,
    // by a micrometre.
    let cross = (rel_x * along_y - rel_y * along_x).unsigned_abs();
    let length = length_squared.unsigned_abs().isqrt() + 1;
    cross <= near.unsigned_abs() * length
}

/// The squared distance in micrometres squared from a position in
/// micrometres to a point.
fn apart(here: (i64, i64), to: Point) -> i128 {
    let dx = i128::from(here.0) - i128::from(to.x) * 1000;
    let dy = i128::from(here.1) - i128::from(to.y) * 1000;
    dx * dx + dy * dy
}

/// What a unit asks for, in a straight line to `target` where it means to
/// stop: the velocity, which is at top speed, or less where it could not stop
/// on the point by braking, or more than the distance left in a tick; and how
/// far there is to go, in millimetres, rounded up and no more than
/// `u32::MAX`. The velocity is zero if the unit is on the point.
pub(crate) fn toward(mover: &Mover, limits: &Kinematics, target: Point) -> (Velocity, u32) {
    let (x, y) = mover.exact();
    // The differences are below 2^42, so the squares fit.
    let (dx, dy) = (
        i64::from(target.x) * 1000 - x,
        i64::from(target.y) * 1000 - y,
    );
    let ahead = (i128::from(dx) * i128::from(dx) + i128::from(dy) * i128::from(dy))
        .unsigned_abs()
        .isqrt();
    let left = u32::try_from(ahead.div_ceil(1000)).unwrap_or(u32::MAX);
    let Some(heading) = Angle::of(dx, dy) else {
        return (Velocity::ZERO, left);
    };
    let mut speed = u128::from(limits.top_speed).min(ahead);
    if limits.brake > 0 {
        speed = speed.min(braking_speed(limits.brake, ahead, 0));
    }
    (Velocity::of(heading, speed as u32), left)
}

/// The greatest speed, in micrometres a tick, from which braking by `brake` a
/// tick slows to `then` within `left` micrometres.
///
/// Moving at `v`, then at `v - brake`, `v - 2 · brake` and so on down to
/// `then` covers `(v - then) · (v + then + brake) / (2 · brake)`, so `v` is
/// the largest speed with `v² + brake · v <= 2 · brake · left + then² +
/// brake · then`: the positive root of that, rounded down. It is at least
/// `then`.
fn braking_speed(brake: u32, left: u128, then: u128) -> u128 {
    let brake = u128::from(brake);
    // brake < 2^32, then < 2^32 and left < 2^73, so this stays below 2^108.
    let room = 2 * brake * left + then * then + brake * then;
    ((brake * brake + 4 * room).isqrt() - brake) / 2
}
