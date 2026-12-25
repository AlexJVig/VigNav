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
//! A unit skips a corner, and counts one as passed by being near it, only by a
//! sight that never steps onto ground that costs more than the ground it steps
//! from (see [`ObstacleKind::Costly`](crate::ObstacleKind::Costly)): a route
//! that goes round a cost area has chosen not to cross it, and a unit that cut
//! a corner over the area would undo that. A unit on ordinary ground sees only
//! over ordinary ground. A unit inside a cost area sees all of that area and
//! out onto cheaper ground, so that standing on dear ground does not stop it
//! from cutting across it, but not into ground that costs more. Cost changes
//! which way a route goes and nothing else: how a unit moves, and whether its
//! route is found cut, do not read it.
//!
//! A unit that drives through its turns (see [`Turning::Driving`]) keeps its
//! speed while it turns, so it is slowed only as much as the arc it drives
//! needs. It takes a corner at a speed whose arc stays by the corner, and it is
//! no faster than lets it reach the point it heads for on the circle it turns
//! in. Near its goal it slows for a turn as other units do, so that it does not
//! circle the goal. [`want`](Follow::want) gives the three rules.
//!
//! Where one surface passes over another, a route that has heights (see
//! [`Path::heights`]) is followed by level. A point of the route is seen,
//! passed or arrived at only on its own level: a straight walk to it that
//! reaches a piece with the point on it, but at another height, goes on and may
//! arrive on the right surface, and a unit is on a point's level when its height
//! differs from the point's by no more than `level_gap` plus its distance from
//! the point on the plan. So a unit on a plaza does not take the platform over
//! it to be a point in sight, or arrive at a goal on the platform while it is
//! under it. Only these checks read heights: how near the unit is to its route
//! (`lost_reach`), its progress, and what it wants are judged by the plan. A
//! route with no heights, or a mesh with none, is judged by the plan throughout,
//! as it always was.
//!
//! A follower judges and does not move the unit. A [`Mover`] goes over the links
//! of the polygon it is on and does not read heights, so a unit that reaches a
//! corner that several surfaces share (the foot of a ramp, reached over the
//! plaza beside it) on the wrong one goes on over that one. A follower that
//! keeps its level does not call that arrival: the unit is stalled under its
//! goal.
//!
//! A [`Follow`] decides what the unit wants; a [`Mover`] carries it out. A
//! game calls [`Follow::want`], then [`Mover::step`], then
//! [`Follow::update`] each tick, and plans a new route when `update` says to:
//! from the unit's own [`Mover::at`], with
//! [`find_path_between`](NavMesh::find_path_between).

use std::cell::Cell;

use crate::angle::Angle;
use crate::cut::{self, Levels};
use crate::geom::{Coord, Point, dist};
use crate::mesh::{Location, NavMesh};
use crate::motion::{Kinematics, Mover, Turning, Velocity};
use crate::path::{Path, same_level};

/// The most corners a sight check skips at once.
const MOST_SKIPPED: usize = 4;

/// 2^32 / (2 pi), rounded: the radius of a turn of `turn` a tick at a speed of
/// one unit a tick is this over `turn`.
const TURN_RADIUS: u128 = 683_565_276;

/// What a route follower reaches for, and what it puts up with.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FollowSettings {
    /// A corner this near, in millimetres, counts as passed, provided the
    /// point after it is in sight without a step onto ground that costs more
    /// than the ground stepped from: a unit does not cut a corner that the
    /// route turns at a wall, or one that it turns round a cost area.
    pub corner_reach: Coord,
    /// A unit is lost when the corner it steers for is out of sight and it is
    /// further than this, in millimetres, from the stretch of the route it is
    /// on: it [needs a route](Status::NeedsRoute). A unit nearer than that,
    /// pushed aside by a crowd, say, goes on steering for the corner and
    /// slides along walls, and is reported [`Stalled`](Status::Stalled) if it
    /// gets nowhere, unless straight walks show that its route is cut, when it
    /// needs a route too: see [`Follow::update`]. At least `corner_reach`.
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
    /// How far apart in height, in millimetres, two places may be and still
    /// be on one level, beyond their distance on the plan: two places are on
    /// different levels when their heights differ by more than `level_gap`
    /// plus their distance on the plan. At one point of the plan that is
    /// simply heights more than `level_gap` apart. A negative value is taken
    /// as 0.
    ///
    /// It applies only to a route that has heights (see
    /// [`Path::heights`](crate::Path::heights)), followed on a mesh that has
    /// them: a point of the route is seen, passed or arrived at only by a unit
    /// on its level, so a unit does not take the platform over its head for
    /// the goal that lies on it. A gap as great as the height between two
    /// surfaces that pass over each other takes them for one level.
    pub level_gap: Coord,
}

impl FollowSettings {
    /// These settings with the time of a half turn added to `stall_ticks`, for
    /// a unit of these limits: a half turn over `limits.turn`, in ticks, rounded
    /// up. Nothing is added for a unit whose `turn` is 0.
    ///
    /// A unit that turns about gets no nearer its goal while it turns. With
    /// `stall_ticks` alone a unit that turns slowly can so be reported
    /// [`Stalled`](Status::Stalled) though nothing is in its way.
    pub fn with_turn_time(mut self, limits: &Kinematics) -> Self {
        if limits.turn.0 > 0 {
            let half_turn = Angle::HALF.0.div_ceil(limits.turn.0);
            self.stall_ticks = self.stall_ticks.saturating_add(half_turn);
        }
        self
    }
}

impl Default for FollowSettings {
    /// Corners within half a metre are passed, the goal within a tenth of a
    /// metre is reached, a unit that cannot see where it is going and is
    /// more than 6 m from its route is lost, sight is checked every 4 ticks,
    /// and a unit that gets no half metre nearer in 40 ticks (2 s at 20
    /// ticks a second) is stalled. Two places 2 m apart in height or less,
    /// over and above their distance on the plan, are on one level.
    fn default() -> Self {
        Self {
            corner_reach: 500,
            lost_reach: 6000,
            arrive_reach: 100,
            sight_every: 4,
            stall_ticks: 40,
            stall_progress: 500,
            level_gap: 2000,
        }
    }
}

/// Where a route follower stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum Status {
    /// Still on its way.
    Moving,
    /// Within `arrive_reach` of the goal. The unit slows to a stop on it. A
    /// crowd with [`beside_reach`](crate::CrowdSettings::beside_reach) above 0
    /// says it too of a unit that units at rest hold off its goal, which stops
    /// where it is, up to that far from it.
    Arrived,
    /// No progress for `stall_ticks`: a wall, a crowd or too little speed.
    Stalled,
    /// The corner it is steering for is out of sight and either the unit is
    /// further than `lost_reach` from the stretch of the route it is on, so it
    /// has left its route, perhaps put elsewhere by the game, or straight walks
    /// show that the route is cut, because a wall has been laid across it, say:
    /// plan a new one from the unit's own place with
    /// [`find_path_between`](NavMesh::find_path_between). A unit that is near
    /// its route and cannot tell does not say this, nor does one whose first
    /// stretch of the route cannot be walked: see [`Follow::update`].
    NeedsRoute,
}

/// A unit's progress along a route.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Follow {
    points: Vec<Point>,
    /// The height of the ground at each point: one for each, or none if the
    /// route has no heights.
    heights: Vec<Coord>,
    /// The point it steers for now. The first point is where the route
    /// starts, so this begins at 1.
    next: usize,
    /// The last point it passed, not counting those it skipped: the start of
    /// the stretch of the route it is on.
    since: usize,
    /// The length of the route from each point to the end, in millimetres.
    to_go: Vec<i64>,
    /// For each point, the cosine of the turn the route makes there, out of
    /// `Angle::UNIT`, and so negative for more than a quarter turn. `UNIT` at
    /// the ends of the route and wherever it makes no turn.
    cosine: Vec<i32>,
    /// The least distance left to go so far, along the route.
    best: i64,
    /// Ticks since the distance left last fell by `stall_progress`, not
    /// counting those spent waiting (see [`Follow::update_held`]).
    idle: u32,
    /// Ticks since the distance left last fell by `stall_progress` that were
    /// spent waiting, and so are not in `idle`. Always 0 for a route that no
    /// crowd tells it is held up.
    waited: u32,
    stagger: u32,
    status: Status,
    /// Where the unit was at the last sight check that saw the point it steers
    /// for. Forgotten when that point changes.
    anchor: Option<Location>,
}

impl Follow {
    /// Follows a route found by the mesh, with the heights it records (see
    /// [`Path::heights`]): on a mesh with heights, a point of the route is seen,
    /// passed or arrived at only on its own level (see
    /// [`FollowSettings::level_gap`]).
    ///
    /// # Panics
    ///
    /// If `path.heights` is neither empty nor one for each of `path.points`.
    pub fn new(path: Path) -> Self {
        Self::through_at(path.points, path.heights)
    }

    /// Follows a route from another planner: the points in order, the first
    /// where the route starts. Each leg is taken to be a straight walk over the
    /// ground: a unit out of sight of its point, that has passed a corner of the
    /// route, and whose leg cannot be walked, is told
    /// [`NeedsRoute`](Status::NeedsRoute). On the first stretch of the route
    /// that is so only once the unit has seen its point, and a wall laid across
    /// the way is found from where it saw it.
    ///
    /// The route has no heights, so it is judged by the plan: on a mesh where
    /// one surface passes over another, a unit that takes a point to be in
    /// sight, or the goal to be arrived at, may be on the surface under or over
    /// it. [`through_at`](Follow::through_at) takes heights.
    ///
    /// A route of one point, or of none, is arrived at at once: the first
    /// [`update`](Follow::update) reports [`Status::Arrived`].
    pub fn through(points: Vec<Point>) -> Self {
        Self::through_at(points, Vec::new())
    }

    /// Follows a route from another planner that knows its heights: the points
    /// in order, as for [`through`](Follow::through), and the height of the
    /// ground at each, in millimetres, on the surface the route is on there. On
    /// a mesh with heights a point is then seen, passed or arrived at only on its
    /// own level (see [`FollowSettings::level_gap`]). With no heights it is
    /// `through` exactly, and so it is on a mesh with none, whatever the heights.
    ///
    /// # Panics
    ///
    /// If `heights` is neither empty nor one for each of `points`.
    pub fn through_at(points: Vec<Point>, heights: Vec<Coord>) -> Self {
        assert!(
            heights.is_empty() || heights.len() == points.len(),
            "a route has a height for each point or for none: {} heights for {} points",
            heights.len(),
            points.len()
        );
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
        let mut cosine = vec![Angle::UNIT as i32; points.len()];
        for i in 1..points.len().saturating_sub(1) {
            if let (Some(coming), Some(going)) = (
                heading(points[i - 1], points[i]),
                heading(points[i], points[i + 1]),
            ) {
                cosine[i] = (going - coming).unit().0;
            }
        }
        Self {
            points,
            heights,
            next: 1,
            since: 0,
            to_go,
            cosine,
            best: i64::MAX,
            idle: 0,
            waited: 0,
            stagger: 0,
            status: Status::Moving,
            anchor: None,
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
    /// and on the last leg never more than the distance left in a tick. Zero
    /// unless [`Moving`](Status::Moving).
    ///
    /// For a unit that slows for its turns ([`Turning::Slowing`]) a corner
    /// allows top speed times the cosine of its turn: none for a quarter turn
    /// or more.
    ///
    /// For a unit that drives through them ([`Turning::Driving`]):
    ///
    /// - A corner allows the speed whose arc, for the angle of the corner,
    ///   stays within the unit's radius of the corner, and no more than top
    ///   speed.
    /// - It is no faster than lets it reach the point it heads for on the
    ///   circle it turns in. A point more than a quarter turn off its heading
    ///   counts as one a quarter turn off.
    /// - When it steers for the goal and is nearer to it than the radius of
    ///   the circle it turns in at top speed, the rule above does not apply.
    ///   It is slowed for the turn that is left after this tick's turn, as a
    ///   unit that slows for its turns is: its speed times the cosine of that
    ///   turn, but no less than 1 mm a tick, so that it goes on turning.
    ///
    /// A unit that is near its leg of the route heads for the point on it a
    /// little ahead of where the unit is, or for the next point if that is
    /// nearer. It so comes back to the route, and runs along it, where it
    /// grazes the corner of a wall, instead of pressing against the wall a
    /// few millimetres wide of it.
    pub fn want(&self, mover: &Mover, limits: &Kinematics) -> Velocity {
        self.want_by(mover, limits, true)
    }

    /// [`want`](Follow::want) without the two rules of a unit that drives which
    /// read where its nose is: what the unit would ask with its nose already on
    /// the way. A crowd weighs velocities against it for a unit that drives and
    /// has been turning to and fro (see [Units that
    /// drive](crate::crowd#units-that-drive)).
    pub(crate) fn want_nose_on(&self, mover: &Mover, limits: &Kinematics) -> Velocity {
        self.want_by(mover, limits, false)
    }

    /// [`want`](Follow::want), with the rules that read the nose if `by_nose`.
    fn want_by(&self, mover: &Mover, limits: &Kinematics, by_nose: bool) -> Velocity {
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
        if by_nose && let Turning::Driving { .. } = limits.turning {
            if self.next + 1 == self.points.len() && ahead < turning_radius(limits) {
                // The end of the way. `speed` is no more than top speed, so
                // it fits.
                let after = mover.heading.turn_toward(heading, limits.turn);
                speed = u128::from(slowed_for_turn(speed as u32, heading - after));
            } else {
                // The differences are below 2^42, so the squares fit.
                let (ex, ey) = (i128::from(aim_x - x), i128::from(aim_y - y));
                let aimed = (ex * ex + ey * ey).unsigned_abs().isqrt();
                speed = speed.min(turn_cap(limits, mover.heading, heading, aimed));
            }
        }
        if limits.brake > 0 {
            // The unit must be able to stop on the goal, however many
            // corners are still before it: the route to go is at most
            // 2^63 mm, so at most 2^73 um.
            let left = ahead + self.to_go[self.next] as u128 * 1000;
            speed = speed.min(braking_speed(limits.brake, left, 0));
            // And to turn the next corner at the pace it allows.
            if self.next + 1 < self.points.len() {
                let pace = match limits.turning {
                    Turning::Slowing => {
                        let share = self.cosine[self.next].max(0) as u32;
                        (u128::from(limits.top_speed) * u128::from(share)) >> Angle::UNIT.ilog2()
                    }
                    Turning::Driving { .. } => self.driving_pace(limits, self.next),
                };
                speed = speed.min(braking_speed(limits.brake, ahead, pace));
            }
        }
        Velocity::of(heading, speed as u32)
    }

    /// The speed, in micrometres a tick, at which a unit that drives through
    /// its turns takes the corner at the point `corner`: the speed whose arc,
    /// for the angle of the corner, stays within the unit's radius of the
    /// corner, and no more than top speed.
    fn driving_pace(&self, limits: &Kinematics, corner: usize) -> u128 {
        let top = u128::from(limits.top_speed);
        // One less the cosine of the corner's angle, out of `Angle::UNIT`.
        let spread = Angle::UNIT - i64::from(self.cosine[corner]);
        if spread <= 0 {
            return top;
        }
        // An arc of radius `r` through an angle swings `r` times `spread` out,
        // and a unit that turns `turn` a tick drives it at `turn` times `r`.
        // Below 2^32 * 2^41 * 2^30, so it fits.
        let room = u128::from(limits.radius.max(0).unsigned_abs()) * 1000;
        (u128::from(limits.turn.0) * room * Angle::UNIT as u128 / (TURN_RADIUS * spread as u128))
            .min(top)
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
        let end = (i64::from(target.x) * 1000, i64::from(target.y) * 1000);
        let start = self.points[self.next - 1];
        let (ax, ay) = (i128::from(start.x) * 1000, i128::from(start.y) * 1000);
        let (along_x, along_y) = (i128::from(end.0) - ax, i128::from(end.1) - ay);
        // Every difference is below 2^42 um, so the products are below 2^84.
        let length = (along_x * along_x + along_y * along_y)
            .unsigned_abs()
            .isqrt() as i128;
        let top = u128::from(limits.top_speed);
        // Below 2^32 * 2^30, so it fits.
        let lookahead = (4 * top).max(turning_radius(limits)) as i128;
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
    ///    and the point after it is in sight (as in step 3), or is on the far
    ///    side of the plane that bisects the route's turn there. The goal is
    ///    never passed, and a near U-turn has no plane. Routes touch the
    ///    corners of walls, so a corner is cut only where the way across is
    ///    open; and a route turns at the border of a cost area that it goes
    ///    round, so a mover on ordinary ground cuts a corner only where the
    ///    ground across is ordinary.
    /// 2. The goal within `arrive_reach` is [`Arrived`](Status::Arrived).
    /// 3. On ticks where `tick + stagger` is a multiple of `sight_every`, the
    ///    route skips ahead while the point after the next is in sight, up to
    ///    four times. Sight here is the straight walk of
    ///    [`line_of_sight`](NavMesh::line_of_sight) that never steps onto
    ///    ground that costs more than the ground it steps from (see
    ///    [`ObstacleKind::Costly`](crate::ObstacleKind::Costly)). A mover on
    ///    ordinary ground therefore sees only over ordinary ground, so it does
    ///    not cut across a cost area that its route went round; a mover inside
    ///    a cost area sees all of it, and out onto cheaper ground, so it skips
    ///    ahead and cuts corners there as on ordinary ground, but not into
    ///    ground that costs more than where it stands. Only this test and the
    ///    first read the cost. The tests that follow do not: whether the next
    ///    point is in sight, the walks for a cut route and the mover's moves
    ///    treat the ground as ordinary, so a cost area never cuts a route and
    ///    never stops a unit. If the next point is in sight, the route notes
    ///    where the mover stands: its *anchor*. If it is not, and the mover is
    ///    further than `lost_reach` from the stretch of the route it is on, the
    ///    route [`NeedsRoute`](Status::NeedsRoute). If it is not, and the mover is
    ///    on the route, the route looks, by straight walks over the ground,
    ///    for a way that leads to the point, and for a way that is cut. A way
    ///    by the anchor leads if the point is still in sight from there and
    ///    the mover can walk straight to it over any ground; it is cut if the
    ///    point is no longer in sight from there. A way by the route leads if
    ///    the mover can walk straight to the last corner passed, over any
    ///    ground, and along each leg from there to the point, over ordinary
    ///    ground; it is cut if a leg cannot be walked, but only if the mover
    ///    has passed a corner of the route: on the first stretch, where
    ///    nothing shows that the leg was ever open, it is unknown. A way that
    ///    neither leads nor is cut is unknown. The route
    ///    [`NeedsRoute`](Status::NeedsRoute) when no way leads and at least one
    ///    is cut, as when a wall has been laid across it. A unit that cannot
    ///    tell goes on: one that is pushed aside by others, or round the wall
    ///    of a leg that grazes it, slides along the wall, and if it gets
    ///    nowhere it is stalled. A walk that gives up, as
    ///    [`line_of_sight`](NavMesh::line_of_sight) does on a very long way,
    ///    counts as one that arrives. (A wall laid across the first leg before
    ///    the mover has seen its first point is not found, and the mover is
    ///    stalled.) The anchor is forgotten when the point
    ///    the route steers for changes. The walks are made on each such check,
    ///    and nothing is remembered between checks but the anchor.
    /// 4. `stall_ticks` ticks without the distance left falling by
    ///    `stall_progress` are [`Stalled`](Status::Stalled).
    ///
    /// **Levels.** A route that has heights (see [`Path::heights`]), followed
    /// on a mesh that has them, adds the level of each point to these steps.
    /// The unit is on a point's level when its height, the height of the ground
    /// under it, differs from the point's by no more than
    /// [`level_gap`](FollowSettings::level_gap) plus its distance from the
    /// point on the plan.
    ///
    /// - A sight, in steps 1 and 3, is a straight walk that arrives only on a
    ///   piece that has the point on it and whose ground there is on the
    ///   point's level. A walk that reaches a piece with the point on it at
    ///   another height goes on, and may arrive on the right one. So a unit
    ///   under a deck does not see the point on the deck over it, to skip to it
    ///   or to note it as its anchor, nor take itself to be near it.
    /// - The plane that bisects a turn passes a corner in step 1 only for a
    ///   unit on the corner's level.
    /// - The goal in step 2 is arrived at only on its level as well as within
    ///   `arrive_reach` of it on the plan. A unit that is under its goal goes on
    ///   steering for it, and is reported stalled if the mover cannot get it
    ///   onto the right surface. (A [`Mover`] moves over the links of the
    ///   polygon it is on and does not read heights, so a unit that arrives at
    ///   a corner several surfaces share on the wrong one stays on it.)
    /// - The walks of a route that may be cut, in step 3, arrive on the level
    ///   of the point they go to: each point of the route at its own height, the
    ///   anchor at the height of the ground where the unit stood when it saw the
    ///   point.
    ///
    /// The unit's own height is read at most once in an update, and only when a
    /// check needs it. How near the unit is to its route (`lost_reach`), its
    /// progress and what it [wants](Follow::want) are judged by the plan. A
    /// route that has no heights, as one made with [`Follow::through`] has not,
    /// is judged by the plan throughout, and can be reported arrived on the
    /// surface under or over its goal.
    pub fn update(
        &mut self,
        mesh: &NavMesh,
        mover: &Mover,
        settings: &FollowSettings,
        tick: u64,
    ) -> Option<Status> {
        self.update_held(mesh, mover, settings, tick, false, 0)
    }

    /// [`update`](Follow::update), told by a crowd whether the unit is held up
    /// this tick by a unit ahead of it that is on its way (`held`), and for how
    /// many ticks, since the unit last made progress, it may wait so (`wait`).
    ///
    /// A tick without progress that is `held` is not counted toward
    /// `stall_ticks` while fewer than `wait` such ticks have been spent since
    /// the unit last made progress (the progress that sets the count back to
    /// zero). Every other tick without progress counts, as in `update`, which
    /// is this with `held` false and `wait` 0. So a unit that waits is stalled
    /// no later than `wait + stall_ticks` ticks after its last progress, and
    /// one that is never `held` exactly when it would be without this.
    pub(crate) fn update_held(
        &mut self,
        mesh: &NavMesh,
        mover: &Mover,
        settings: &FollowSettings,
        tick: u64,
        held: bool,
        wait: u32,
    ) -> Option<Status> {
        if self.status != Status::Moving {
            return None;
        }
        if self.next >= self.points.len() {
            return Some(self.finish(Status::Arrived));
        }
        let here = mover.exact();
        // A route with heights, on a mesh with heights, is judged by level: the
        // gap, and the height of the ground under the unit, which is read the
        // first time a check asks. Otherwise nothing here reads a height.
        let levels = !self.heights.is_empty() && mesh.has_heights();
        let gap = levels.then_some(settings.level_gap);
        let under = Under::new(mesh, mover.at);

        // Corners passed. Never the goal, which is arrived at instead.
        let before = self.next;
        while self.next + 1 < self.points.len()
            && self.passed(mesh, mover, here, settings, levels.then_some(&under))
        {
            self.since = self.next;
            self.next += 1;
        }
        if self.next != before {
            self.forget();
        }

        let goal = self.points[self.next];
        if self.next + 1 == self.points.len() {
            let reach = i128::from(settings.arrive_reach) * 1000;
            if apart(here, goal) <= reach * reach
                && (!levels
                    || under.is_level_with(self.heights[self.next], goal, settings.level_gap))
            {
                return Some(self.finish(Status::Arrived));
            }
        }

        let every = u64::from(settings.sight_every.max(1));
        if (tick + u64::from(self.stagger)).is_multiple_of(every) {
            let before = self.next;
            for _ in 0..MOST_SKIPPED {
                if self.next + 1 >= self.points.len()
                    || !self.in_sight(mesh, mover.at, self.next + 1, gap, true)
                {
                    break;
                }
                self.next += 1;
            }
            if self.next != before {
                self.forget();
            }
            if self.in_sight(mesh, mover.at, self.next, gap, false) {
                self.anchor = Some(mover.at);
            } else if !self.on_route(here, settings)
                || cut::is_cut(
                    mesh,
                    mover.at,
                    self.anchor,
                    &self.points,
                    gap.map(|gap| Levels {
                        heights: &self.heights,
                        gap,
                    }),
                    self.since,
                    self.next,
                )
            {
                return Some(self.finish(Status::NeedsRoute));
            }
        }

        // Progress is the distance left along the route.
        let left = dist(mover.at.point, self.points[self.next]) + self.to_go[self.next];
        if left.saturating_add(i64::from(settings.stall_progress)) < self.best {
            self.best = left;
            self.idle = 0;
            self.waited = 0;
        } else if held && self.waited < wait {
            self.waited += 1;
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

    /// The height of the ground at each point of the route, in millimetres, as
    /// [`points`](Follow::points) lists them: one for each, or none, if the
    /// route has no heights.
    pub fn heights(&self) -> &[Coord] {
        &self.heights
    }

    /// Where the follower stands.
    pub fn status(&self) -> Status {
        self.status
    }

    /// How many ticks, not counting those spent waiting (see
    /// [`update_held`](Follow::update_held)), have gone since the distance left
    /// last fell by `stall_progress`: the count that `stall_ticks` is the limit
    /// of. A crowd reads it to tell how long a member has been getting
    /// nowhere.
    pub(crate) fn idle(&self) -> u32 {
        self.idle
    }

    fn finish(&mut self, status: Status) -> Status {
        self.status = status;
        status
    }

    /// Says that the unit has arrived where it stands, short of its goal. A
    /// crowd says it of a unit that [arrives
    /// beside](crate::crowd#arriving-beside) its place.
    pub(crate) fn arrive_here(&mut self) {
        self.status = Status::Arrived;
    }

    /// Forgets where the point was last seen: the point the unit steers for
    /// has changed.
    fn forget(&mut self) {
        self.anchor = None;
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

    /// Whether the point at `index` is in sight of `at`: by the walk that never
    /// steps onto ground that costs more than the ground it steps from if
    /// `no_dearer`, and by [`line_of_sight`](NavMesh::line_of_sight) if not.
    /// With a `gap`, the walk arrives only on the point's own level (see
    /// [`FollowSettings::level_gap`]).
    fn in_sight(
        &self,
        mesh: &NavMesh,
        at: Location,
        index: usize,
        gap: Option<Coord>,
        no_dearer: bool,
    ) -> bool {
        let point = self.points[index];
        match (gap, no_dearer) {
            (None, true) => mesh.sight_no_dearer(at, point),
            (None, false) => mesh.line_of_sight(at, point),
            (Some(gap), true) => mesh.sight_no_dearer_at(at, point, self.heights[index], gap),
            (Some(gap), false) => mesh.line_of_sight_at(at, point, self.heights[index], gap),
        }
        .is_some()
    }

    /// Whether the mover, at `here` in micrometres, has passed the point it
    /// steers for, which is not the last. With `under`, which is there for a
    /// route with heights on a mesh with heights, the point after it must be in
    /// sight on its own level, and the unit that has crossed the plane must be
    /// on the corner's level.
    fn passed(
        &self,
        mesh: &NavMesh,
        mover: &Mover,
        here: (i64, i64),
        settings: &FollowSettings,
        under: Option<&Under>,
    ) -> bool {
        let corner = self.points[self.next];
        let near = i128::from(settings.corner_reach) * 1000;
        let gap = under.map(|_| settings.level_gap);
        if apart(here, corner) <= near * near
            && self.in_sight(mesh, mover.at, self.next + 1, gap, true)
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
        // Across the plane, and, with heights, not under or over the corner.
        dx * nx + dy * ny >= 0
            && under.is_none_or(|under| {
                under.is_level_with(self.heights[self.next], corner, settings.level_gap)
            })
    }
}

/// The place of a unit, and the height of the ground under it, which is read
/// the first time a check asks for it and no more than once in an update.
struct Under<'a> {
    mesh: &'a NavMesh,
    at: Location,
    height: Cell<Option<Coord>>,
}

impl<'a> Under<'a> {
    fn new(mesh: &'a NavMesh, at: Location) -> Self {
        Self {
            mesh,
            at,
            height: Cell::new(None),
        }
    }

    /// The height of the ground under the unit, or `None` for a unit that is on
    /// no polygon of the mesh, which is on no level.
    fn height(&self) -> Option<Coord> {
        if self.height.get().is_none() && self.at.poly.index() < self.mesh.polygon_count() {
            self.height.set(Some(self.mesh.height_at(self.at)));
        }
        self.height.get()
    }

    /// Whether the unit is on the level of `point`, whose ground is at `height`:
    /// the heights differ by no more than `gap` plus the distance from the
    /// unit to the point on the plan.
    fn is_level_with(&self, height: Coord, point: Point, gap: Coord) -> bool {
        self.height()
            .is_some_and(|ours| same_level(ours, height, gap, dist(self.at.point, point)))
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

/// The radius, in micrometres, of the circle a unit turns in at top speed, or
/// 0 if it cannot turn. No more than 2^62.
fn turning_radius(limits: &Kinematics) -> u128 {
    match u128::from(limits.turn.0) {
        0 => 0,
        turn => u128::from(limits.top_speed) * TURN_RADIUS / turn,
    }
}

/// The most speed, in micrometres a tick, at which a unit facing `heading`
/// that turns `limits.turn` a tick can reach a point `distance` micrometres
/// away in the direction `direction`, rather than circle it.
///
/// The circle that touches the heading and passes through the point has the
/// radius `distance / (2 sin e)`, with `e` the angle between heading and
/// direction, and the circle the unit turns in at speed `v` has the radius `v`
/// over its turn. `e` is taken as no more than a quarter turn. No cap
/// (`u128::MAX`) if the point is dead ahead.
fn turn_cap(limits: &Kinematics, heading: Angle, direction: Angle, distance: u128) -> u128 {
    // At most a half turn, so it fits.
    let off = heading.between(direction).unsigned_abs() as u32;
    let sin = Angle(off.min(Angle::QUARTER.0)).unit().1;
    if sin <= 0 {
        return u128::MAX;
    }
    // Distances are below 2^43 um, the turn is below 2^32 and UNIT is 2^30, so
    // the product is below 2^105.
    distance * u128::from(limits.turn.0) * Angle::UNIT as u128 / (TURN_RADIUS * 2 * sin as u128)
}

/// The speed of a unit that slows for the turn it has `left`: `speed` times the
/// cosine of that turn, and nothing for a quarter turn or more, but never less
/// than 1 mm a tick, or than `speed` where that is less, so that a [`Mover`]
/// still has a direction to turn to.
pub(crate) fn slowed_for_turn(speed: u32, left: Angle) -> u32 {
    let facing = i64::from(left.unit().0).max(0) as u64;
    // No more than `speed`, so it fits.
    (((u64::from(speed) * facing) >> 30) as u32).max(speed.min(1000))
}

/// What a unit asks for, in a straight line to `target` where it means to
/// stop: the velocity, which is at top speed, or less where it could not stop
/// on the point by braking, or more than the distance left in a tick; and how
/// far there is to go, in millimetres, rounded up and no more than
/// `u32::MAX`. The velocity is zero if the unit is on the point.
///
/// A unit that drives through its turns is also no faster than lets it reach
/// the point on the circle it turns in (see [`Follow::want`]), if `by_nose`;
/// without it, this is what the unit would ask with its nose already on the
/// way.
pub(crate) fn toward(
    mover: &Mover,
    limits: &Kinematics,
    target: Point,
    by_nose: bool,
) -> (Velocity, u32) {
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
    if by_nose && let Turning::Driving { .. } = limits.turning {
        speed = speed.min(turn_cap(limits, mover.heading, heading, ahead));
    }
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

#[cfg(test)]
mod tests {
    //! The test of whether a route is cut, tried on ground built here, with the
    //! unit put where each case needs it and a sight check made by hand. Sight
    //! is checked on ticks 0, 4, 8, ...: the routes here have no stagger.

    use super::*;
    use crate::live::ObstacleKind;
    use crate::path::TRAIL_LIMIT;

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    /// A strip of ground `length` squares long, 1 m wide, a polygon to the
    /// metre, with a bay 1 m deep on top of the three squares from each of
    /// `bays` on. A unit in a bay cannot see along the strip: the line from it
    /// runs out of the ground through the bay's roof.
    fn strip(length: i32, bays: &[i32]) -> NavMesh {
        let (mut vertices, mut polygons) = (Vec::new(), Vec::new());
        for x in 0..=length {
            vertices.push(p(x * 1000, 0));
            vertices.push(p(x * 1000, 1000));
        }
        for k in 0..length as u32 {
            polygons.push(vec![2 * k, 2 * k + 2, 2 * k + 3, 2 * k + 1]);
        }
        for &bay in bays {
            let top = vertices.len() as u32;
            for x in 0..=3 {
                vertices.push(p((bay + x) * 1000, 2000));
            }
            for k in 0..3_u32 {
                let at = 2 * (bay as u32 + k);
                polygons.push(vec![at + 1, at + 3, top + k + 1, top + k]);
            }
        }
        NavMesh::from_polygons(&vertices, &polygons).unwrap()
    }

    /// The whole width of the strip, `width` mm of it from `x` on.
    fn across(x: Coord, width: Coord) -> [Point; 4] {
        [p(x, 0), p(x + width, 0), p(x + width, 1000), p(x, 1000)]
    }

    /// A route through `points` after a first point that the unit has passed:
    /// it is on the leg from `points[0]` to `points[1]`, and so on.
    fn after_a_corner(mut points: Vec<Point>) -> Follow {
        points.insert(0, p(200, 300));
        let mut follow = Follow::through(points);
        (follow.since, follow.next) = (1, 2);
        follow
    }

    fn mover_at(mesh: &NavMesh, at: Point) -> Mover {
        Mover::new(mesh.nearest(at, 0).unwrap(), Angle::ZERO)
    }

    /// Puts `mover` at `at` and makes the sight check of tick `tick`.
    fn look(
        mesh: &NavMesh,
        mover: &mut Mover,
        follow: &mut Follow,
        at: Point,
        tick: u64,
    ) -> Option<Status> {
        mover.place(mesh.nearest(at, 0).unwrap());
        let settings = FollowSettings {
            lost_reach: 1_000_000,
            ..FollowSettings::default()
        };
        follow.update(mesh, mover, &settings, tick)
    }

    /// A room 10 m by 6 m with a wall for each of `walls`, as the corners
    /// (x0, y0) and (x1, y1) of the wall in millimetres.
    fn room(walls: &[(Coord, Coord, Coord, Coord)]) -> NavMesh {
        let corners = [p(0, 0), p(10_000, 0), p(10_000, 6_000), p(0, 6_000)];
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        for &(x0, y0, x1, y1) in walls {
            let wall = [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
            mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
        }
        mesh
    }

    /// The route along the bottom of the room, under any walls that hang from
    /// its top.
    const START: Point = Point::new(500, 500);
    const GOAL: Point = Point::new(9500, 500);

    #[test]
    fn a_leg_over_more_pieces_than_a_walk_follows_is_not_called_cut() {
        let mut mesh = strip(2500, &[0]);
        let (start, goal) = (p(500, 500), p(2_499_500, 500));
        let path = mesh.find_path(start, goal, 0).unwrap();
        assert_eq!(path.points, [start, goal]);
        // The walk along the leg gives up after `TRAIL_LIMIT` pieces, with
        // 2500 to go: it neither arrives nor is blocked.
        let at = mesh.nearest(start, 0).unwrap();
        let root = mesh.piece_in(at.poly.index(), start).unwrap();
        let (arrived, pieces) = mesh.leg_walk(root, start, goal, None, |end, trail| {
            (end.is_some(), trail.len())
        });
        assert_eq!((arrived, pieces), (false, TRAIL_LIMIT));

        // So the goal is out of sight from the start, and the route is not
        // called cut.
        let mut follow = Follow::new(path);
        let mut mover = mover_at(&mesh, start);
        assert_eq!(look(&mesh, &mut mover, &mut follow, start, 0), None);
        assert_eq!(follow.anchor, None);

        // A wall across the strip 1000 pieces along, which a walk reaches, is
        // found at the next check by a unit that has passed a corner, and not
        // on the first stretch of a route.
        let mut near = mesh.clone();
        near.add_obstacle(&across(1_000_000, 1000), ObstacleKind::Blocked)
            .unwrap();
        let mut copy = follow.clone();
        assert_eq!(look(&near, &mut mover, &mut copy, start, 4), None);
        let mut passed = after_a_corner(vec![start, goal]);
        assert_eq!(
            look(&near, &mut mover, &mut passed, start, 4),
            Some(Status::NeedsRoute)
        );
        // A wall 2300 pieces along is further than a walk goes, and is not.
        mesh.add_obstacle(&across(2_300_000, 1000), ObstacleKind::Blocked)
            .unwrap();
        let mut passed = after_a_corner(vec![start, goal]);
        assert_eq!(look(&mesh, &mut mover, &mut passed, start, 4), None);
    }

    #[test]
    fn a_walk_from_the_anchor_that_gives_up_is_not_called_cut() {
        // The anchor is the start of a strip of 2500 squares with the goal at
        // the far end: the walk from it gives up. The unit is in a bay 1000
        // squares along, with no straight walk back, to the anchor or to
        // the start. Nothing shows the route to be cut.
        let mesh = strip(2500, &[1000]);
        let (start, goal) = (p(500, 500), p(2_499_500, 500));
        let mut follow = Follow::through(vec![start, goal]);
        follow.anchor = mesh.nearest(start, 0);
        let mut mover = mover_at(&mesh, p(1_001_500, 1500));
        assert_eq!(
            look(&mesh, &mut mover, &mut follow, p(1_001_500, 1500), 0),
            None
        );
        // The same, with a wall across the strip 1500 squares along, which the
        // walk from the anchor reaches: that shows the route cut.
        let mut walled = mesh.clone();
        walled
            .add_obstacle(&across(1_500_000, 1000), ObstacleKind::Blocked)
            .unwrap();
        assert_eq!(
            look(&walled, &mut mover, &mut follow, p(1_001_500, 1500), 0),
            Some(Status::NeedsRoute)
        );
    }

    #[test]
    fn a_leg_that_gives_up_leads_even_where_the_anchor_is_cut() {
        // A strip of 4200 squares. The route runs from the first to the last,
        // a leg of 4050 squares that a walk gives up on. The unit saw the goal
        // from 3000 squares along, and a wall laid at 3500 now cuts that line.
        // The route leads as far as a walk can tell, and the unit, at the
        // start, is not told.
        let mut mesh = strip(4200, &[]);
        let (start, goal) = (p(100_500, 500), p(4_149_500, 500));
        let mut follow = Follow::through(vec![start, goal]);
        follow.anchor = mesh.nearest(p(3_000_500, 500), 0);
        let mut mover = mover_at(&mesh, start);
        mesh.add_obstacle(&across(3_500_000, 1000), ObstacleKind::Blocked)
            .unwrap();
        assert!(mesh.line_of_sight(follow.anchor.unwrap(), goal).is_none());
        assert_eq!(look(&mesh, &mut mover, &mut follow, start, 0), None);
    }

    #[test]
    fn a_unit_notes_where_it_saw_its_point_and_is_judged_at_each_check() {
        // A wall across the strip between two bays. The route begins to the
        // east of it.
        let mut mesh = strip(100, &[0, 49]);
        mesh.add_obstacle(&across(20_000, 1000), ObstacleKind::Blocked)
            .unwrap();
        let (start, goal) = (p(48_500, 500), p(99_500, 500));
        let mut follow = Follow::through(vec![start, goal]);
        let mut mover = mover_at(&mesh, start);

        // In sight of the goal, the unit notes where it is.
        assert_eq!(look(&mesh, &mut mover, &mut follow, start, 0), None);
        let seen_from = Some(mover.at);
        assert_eq!(follow.anchor, seen_from);

        // In the east bay, out of sight: a straight walk leads back to where
        // it saw the goal, and the goal is in sight from there. The anchor
        // stays.
        assert_eq!(
            look(&mesh, &mut mover, &mut follow, p(50_500, 1500), 4),
            None
        );
        assert_eq!(follow.anchor, seen_from);

        // In the west bay no straight walk leads back to the anchor, nor to
        // the start of the route: the wall is in the way. The unit cannot
        // tell that the route is cut, and goes on, check after check.
        for tick in [8, 12] {
            assert_eq!(
                look(&mesh, &mut mover, &mut follow, p(1500, 1500), tick),
                None
            );
        }
        assert_eq!(follow.anchor, seen_from);

        // A wall laid across the strip between the anchor and the goal cuts
        // the line from the anchor: the unit in the west bay is told at the
        // next check, though it still has no walk back.
        let mut changed = mesh.clone();
        changed
            .add_obstacle(&across(70_000, 1000), ObstacleKind::Blocked)
            .unwrap();
        let mut west = follow.clone();
        assert_eq!(
            look(&changed, &mut mover, &mut west, p(1500, 1500), 16),
            Some(Status::NeedsRoute)
        );
        // So is the unit in the east bay, which can walk back, but not along
        // the leg.
        let mut east = follow.clone();
        assert_eq!(
            look(&changed, &mut mover, &mut east, p(50_500, 1500), 16),
            Some(Status::NeedsRoute)
        );

        // Back on the strip with the goal in sight, the unit notes where it
        // stands now.
        assert_eq!(
            look(&mesh, &mut mover, &mut follow, p(40_500, 500), 20),
            None
        );
        assert_eq!(follow.anchor, Some(mover.at));
    }

    #[test]
    fn the_anchor_is_forgotten_when_the_point_the_unit_steers_for_changes() {
        // Three points in a line along the strip, and a bay beyond the middle
        // one, where the goal is out of sight.
        let mesh = strip(100, &[49]);
        let (start, middle, goal) = (p(500, 500), p(50_000, 500), p(99_500, 500));
        let mut follow = Follow::through(vec![start, middle, goal]);
        follow.anchor = mesh.nearest(start, 0);
        follow.next = 1;
        let mut mover = mover_at(&mesh, p(50_500, 1500));
        assert_eq!(
            look(&mesh, &mut mover, &mut follow, p(50_500, 1500), 4),
            None
        );
        // The unit has passed the middle point and steers for the goal, and
        // what it knew about the middle one is gone.
        assert_eq!((follow.since, follow.next), (1, 2));
        assert_eq!(follow.anchor, None);
    }

    #[test]
    fn a_wall_between_the_anchor_and_the_point_cuts_a_route_the_unit_cannot_walk_back_along() {
        // Under both of two walls that hang from the top of the room. The unit
        // is between them, out of sight of the goal, with the first wall
        // between it and the start of the route: by the route it cannot tell.
        let mut mesh = room(&[(4000, 1000, 5000, 6000), (8000, 1000, 9000, 6000)]);
        let (seen_from, pushed_to) = (p(5500, 500), p(6500, 2000));
        let mut follow = Follow::through(vec![START, GOAL]);
        let mut mover = mover_at(&mesh, seen_from);
        assert_eq!(look(&mesh, &mut mover, &mut follow, seen_from, 0), None);
        assert_eq!(follow.anchor, mesh.nearest(seen_from, 0));
        // It goes on while the anchor leads: the goal is in sight from there,
        // and a straight walk leads to it.
        assert_eq!(look(&mesh, &mut mover, &mut follow, pushed_to, 4), None);
        // A low wall laid across the bottom, between the anchor and the goal.
        mesh.add_obstacle(
            &[p(7000, 0), p(7500, 0), p(7500, 1000), p(7000, 1000)],
            ObstacleKind::Blocked,
        )
        .unwrap();
        assert!(mesh.line_of_sight(follow.anchor.unwrap(), GOAL).is_none());
        // The unit with an anchor is told.
        assert_eq!(
            look(&mesh, &mut mover, &mut follow, pushed_to, 8),
            Some(Status::NeedsRoute)
        );
        // The same unit with no anchor cannot tell, and goes on.
        let mut fresh = Follow::through(vec![START, GOAL]);
        assert_eq!(look(&mesh, &mut mover, &mut fresh, pushed_to, 8), None);
    }

    #[test]
    fn a_wall_that_cuts_the_anchor_but_not_the_route_does_not_cut_it() {
        // Open ground. The unit saw the goal from high up in the room, and a
        // wall laid since hides the goal from there, and from where the unit
        // is now. The leg along the bottom is open, and so is the way to its
        // start.
        let mut mesh = room(&[]);
        let (seen_from, pushed_to) = (p(4500, 3000), p(6000, 4000));
        let mut follow = Follow::through(vec![START, GOAL]);
        let mut mover = mover_at(&mesh, seen_from);
        assert_eq!(look(&mesh, &mut mover, &mut follow, seen_from, 0), None);
        mesh.add_obstacle(
            &[p(7000, 1500), p(7500, 1500), p(7500, 6000), p(7000, 6000)],
            ObstacleKind::Blocked,
        )
        .unwrap();
        assert!(mesh.line_of_sight(follow.anchor.unwrap(), GOAL).is_none());
        assert!(
            mesh.line_of_sight(mesh.nearest(pushed_to, 0).unwrap(), GOAL)
                .is_none()
        );
        for tick in [4, 8, 12] {
            assert_eq!(look(&mesh, &mut mover, &mut follow, pushed_to, tick), None);
        }
    }

    #[test]
    fn a_wall_across_the_leg_behind_a_unit_does_not_cut_it_while_the_anchor_leads() {
        // A wall that hangs from the top, hiding the goal from the middle of
        // the room, and a unit that saw the goal from under it, at 5.5 m.
        let mut mesh = room(&[(8000, 1000, 9000, 6000)]);
        let (seen_from, pushed_to) = (p(5500, 500), p(6500, 2000));
        let mut follow = after_a_corner(vec![START, GOAL]);
        let mut mover = mover_at(&mesh, seen_from);
        assert_eq!(look(&mesh, &mut mover, &mut follow, seen_from, 0), None);
        // A low wall laid across the leg behind the unit, between it and the
        // start. Nothing happens while the goal is in sight.
        mesh.add_obstacle(
            &[p(3000, 0), p(3500, 0), p(3500, 1000), p(3000, 1000)],
            ObstacleKind::Blocked,
        )
        .unwrap();
        assert_eq!(look(&mesh, &mut mover, &mut follow, seen_from, 4), None);
        // Pushed out of sight, the unit can walk back to where it saw the
        // goal, and the goal is in sight from there: no `NeedsRoute`, though
        // the leg is cut behind it.
        assert_eq!(look(&mesh, &mut mover, &mut follow, pushed_to, 8), None);
        // Without the anchor the route shows it: the unit can walk to the start,
        // and the leg from there is cut. (On the first stretch of a route it
        // shows nothing.)
        let mut fresh = after_a_corner(vec![START, GOAL]);
        assert_eq!(
            look(&mesh, &mut mover, &mut fresh, pushed_to, 8),
            Some(Status::NeedsRoute)
        );
        let mut first = Follow::through(vec![START, GOAL]);
        assert_eq!(look(&mesh, &mut mover, &mut first, pushed_to, 8), None);
    }

    #[test]
    fn a_leg_that_cannot_be_walked_is_cut_only_after_a_corner_of_the_route() {
        // Two walls that hang from the top, and a low one across the leg. A
        // unit west of the first wall has a walk back to the start, and the leg
        // from there is cut. On the first stretch of the route, which the unit
        // has not left, that shows nothing, check after check, and it goes on.
        let mesh = room(&[
            (4000, 1000, 5000, 6000),
            (8000, 1000, 9000, 6000),
            (6500, 0, 7000, 1000),
        ]);
        let mut first = Follow::through(vec![START, GOAL]);
        let mut mover = mover_at(&mesh, p(2000, 3000));
        for tick in [0, 4, 8, 12] {
            assert_eq!(
                look(&mesh, &mut mover, &mut first, p(2000, 3000), tick),
                None
            );
        }
        // After a corner of the route, the same unit, in the same place, is
        // told at once.
        let mut later = after_a_corner(vec![START, GOAL]);
        assert_eq!(
            look(&mesh, &mut mover, &mut later, p(2000, 3000), 0),
            Some(Status::NeedsRoute)
        );
        // And a route that has just been made, whose first leg is the one
        // that cannot be walked, is not told again and again.
        let mut again = Follow::through(vec![p(2000, 3000), GOAL]);
        for tick in [0, 4, 8, 12] {
            assert_eq!(
                look(&mesh, &mut mover, &mut again, p(2000, 3000), tick),
                None
            );
        }
    }

    #[test]
    fn a_unit_that_could_not_tell_is_told_at_the_check_where_it_can() {
        // Two walls that hang from the top, and a low one across the leg,
        // which the way above it goes round.
        let mesh = room(&[
            (4000, 1000, 5000, 6000),
            (8000, 1000, 9000, 6000),
            (6500, 0, 7000, 1000),
        ]);
        let mut follow = after_a_corner(vec![START, GOAL]);
        let mut mover = mover_at(&mesh, p(6000, 2000));
        // Between the walls, out of sight of the goal, with the first wall
        // between the unit and the start, and no anchor: it cannot tell, check
        // after check.
        for tick in [0, 4] {
            assert_eq!(
                look(&mesh, &mut mover, &mut follow, p(6000, 2000), tick),
                None
            );
        }
        // Put west of the first wall, out of sight of the goal behind it, with
        // a walk back to the start: the leg from there to the goal is cut, and
        // it is told at that check.
        assert_eq!(
            look(&mesh, &mut mover, &mut follow, p(2000, 3000), 8),
            Some(Status::NeedsRoute)
        );
    }

    // ------------------------------------------------------------ waiting

    /// Updates a route for a unit that stays where it is, for ticks 0, 1, 2
    /// and so on, `held` being what a crowd says of each tick, and returns the
    /// first tick that says `Stalled`, if any in `ticks`. The unit moves to
    /// `closer` on tick `step`, if there is one, 600 mm along the room.
    fn first_stall(
        stall_ticks: u32,
        ticks: u64,
        wait: u32,
        held: impl Fn(u64) -> bool,
        step: Option<u64>,
    ) -> Option<u64> {
        let mesh = room(&[]);
        let mut mover = mover_at(&mesh, START);
        let mut follow = Follow::through(vec![START, GOAL]);
        let settings = FollowSettings {
            stall_ticks,
            ..FollowSettings::default()
        };
        for tick in 0..ticks {
            if step == Some(tick) {
                mover.place(mesh.nearest(p(START.x + 600, START.y), 0).unwrap());
            }
            let said = follow.update_held(&mesh, &mover, &settings, tick, held(tick), wait);
            if said == Some(Status::Stalled) {
                return Some(tick);
            }
            assert_eq!(said, None, "tick {tick}");
        }
        None
    }

    #[test]
    fn a_unit_that_is_never_held_up_stalls_as_update_stalls_it() {
        // The first update is progress (the best so far is nothing), and then
        // there is none: 5 ticks idle, so the fifth tick after is the stall.
        assert_eq!(first_stall(5, 20, 100, |_| false, None), Some(5));
        // `update` is `update_held` with no tick held up, and no wait.
        let mesh = room(&[]);
        let mover = mover_at(&mesh, START);
        let settings = FollowSettings {
            stall_ticks: 5,
            ..FollowSettings::default()
        };
        let mut follow = Follow::through(vec![START, GOAL]);
        let said: Vec<_> = (0..7)
            .map(|tick| follow.update(&mesh, &mover, &settings, tick))
            .collect();
        assert_eq!(said[..5], [None; 5]);
        assert_eq!(said[5], Some(Status::Stalled));
        assert_eq!(said[6], None);
    }

    #[test]
    fn ticks_held_up_are_not_counted_until_the_wait_is_used_up() {
        // Held on every tick, and a wait of 3: ticks 1, 2 and 3 wait, and the
        // stall comes 5 ticks of idleness after, on tick 8.
        assert_eq!(first_stall(5, 20, 3, |_| true, None), Some(8));
        // With no wait at all, held or not, the stall is on tick 5.
        assert_eq!(first_stall(5, 20, 0, |_| true, None), Some(5));
        // Held up on only some of the ticks: those it is not held up in count
        // at once. Held up on ticks 1 to 3 and then not, a wait of 10 is
        // not used up, and ticks 4 to 8 count.
        assert_eq!(first_stall(5, 20, 10, |tick| tick <= 3, None), Some(8));
        // Held up on the odd ticks only, a wait of 10: the even ticks 2, 4, 6,
        // 8 and 10 count, so the stall is on tick 10.
        assert_eq!(first_stall(5, 40, 10, |tick| tick % 2 == 1, None), Some(10));
        // The same with a wait of 2: ticks 1 and 3 wait, and then the wait is
        // used up, so the held ticks after it count as the others do: ticks 2,
        // 4, 5, 6 and 7 are the five, and the stall is on tick 7.
        assert_eq!(first_stall(5, 40, 2, |tick| tick % 2 == 1, None), Some(7));
    }

    #[test]
    fn progress_gives_a_unit_its_wait_back() {
        // Held on every tick, a wait of 3 and 5 ticks to a stall. On tick 4 the
        // unit gets 600 mm nearer, which is progress: it counts nothing before
        // it, and waits again on ticks 5, 6 and 7, and the stall is 5 ticks
        // of idleness after, on tick 12.
        assert_eq!(first_stall(5, 30, 3, |_| true, Some(4)), Some(12));
        // Without a wait it is the same progress, and the stall comes 5 ticks
        // after: tick 9.
        assert_eq!(first_stall(5, 30, 0, |_| true, Some(4)), Some(9));
    }
}
