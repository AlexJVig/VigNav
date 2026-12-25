//! Choosing a velocity among other units and walls: sampled velocity
//! obstacles, with each unit taking a share of the avoidance by weight.
//!
//! # Method
//!
//! A unit that wants to go at `want` tries a fixed set of velocities and
//! takes the one with the lowest cost. This is the sampling of Mononen's
//! Detour crowd (Recast & Detour, zlib; the method only, no code): the cost
//! of a velocity is how far it is from the one wanted, how far from the one
//! the unit has now, whether it passes on the left, and how soon it would
//! touch something. A velocity that meets nothing within the horizon costs
//! the least on the last count. Detour has no part of the cost for standing
//! still; here there is one, and it grows with the time a unit has been held
//! up (see [Waiting](#waiting)).
//!
//! "Would touch" is the velocity obstacle of Fiorini and Shiller, "Motion
//! Planning in Dynamic Environments Using Velocity Obstacles", IJRR 1998: a
//! unit moving at `v` meets a disc moving at `v_B` when, at some time, the
//! relative velocity `v - v_B` carries it into the disc. Two units that both
//! avoid by that rule move aside twice as far as they need to and then back,
//! which is the "reciprocal dance". van den Berg, Lin and Manocha,
//! "Reciprocal Velocity Obstacles for Real-Time Multi-Agent Navigation", ICRA
//! 2008, as restated in Snape et al., "The Hybrid Reciprocal Velocity
//! Obstacle", IEEE T-RO 2011, have each unit take half the avoidance: it
//! tests `2v' - v_A - v_B`, the relative velocity it would have if the other
//! unit also moved by the same amount. The guarantee needs both units to
//! pass on the same side, so the cost of a velocity includes a term that
//! makes every unit prefer to pass on the right; two units that meet head on
//! so choose the same side, and a reciprocal dance does not start.
//!
//! # Shares
//!
//! A heavy unit should not move aside for a light one. Here a unit A takes a
//! share `k / 8` of the avoidance against a neighbour B, with `k` from 0 to
//! 8 and `k = 8 · w_B / (w_A + w_B)`, rounded. It tests the relative velocity
//!
//! ```text
//! u = v_A + (v' - v_A) · 8 / k - v_B
//! ```
//!
//! which is the plain velocity obstacle at `k = 8` and RVO's `2v' - v_A - v_B`
//! at `k = 4`. A neighbour that is `standing` takes `k = 8`: it will not move
//! out of the way. It is for a caller of [`choose`] that has a unit that
//! cannot, or will not, move. [`Crowd`](crate::crowd::Crowd) sets it for a
//! unit that [stands firm](crate::crowd#standing-firm), for a unit at rest of
//! another [side](crate::crowd#sides), and, for a unit that is going home, for
//! the units at rest in their places; its other idle units give way too, in
//! proportion to their weight. At `k = 0` the neighbour is much lighter and
//! is not avoided at all.
//!
//! This weighted form is derived here, not quoted: the RVO paper's own text
//! could not be read, and the HRVO paper restates RVO with equal shares only.
//! It is the form that gives RVO at one half and the plain obstacle at one,
//! and takes each unit's share in proportion to the other's weight.
//!
//! # Where the unit stops
//!
//! A velocity is taken to go on for the whole horizon, but a unit on its way
//! to a goal stops there. A touch that is later than the time the unit takes
//! to cover the distance it has left ([`Wish::left`]) is not counted. Without
//! this, a goal that is a little less than two radii from another unit, a
//! unit that has arrived, say, could not be approached: every velocity toward
//! it ran on into the unit that is standing by the goal.
//!
//! # Waiting
//!
//! In a crowd a unit is often held up: every velocity that gets it on costs
//! more than standing still, because whatever is in the way is also waiting.
//! Standing still then costs nothing, and the two wait for each other. So
//! standing still has a price, which grows with the number of ticks the unit
//! has been held up ([`Wish::waited`]) to `weights.restless` at
//! `settings.patience` ticks, and is nothing for a velocity at the top speed:
//! the price of a velocity is its price at full patience times how far its
//! speed is below the top speed. After a time some velocity that gets round
//! costs less than waiting, and the unit takes it.
//!
//! # Walls
//!
//! A wall is a segment of no width, since the mesh a unit walks on is already
//! shrunk by its radius. The unit's centre moves along a ray and the time it
//! takes to reach the segment is worked out exactly. There is no reciprocity
//! for walls. A wall the unit touches counts only for a velocity that points
//! into it.
//!
//! A wall is avoided less eagerly than a unit, as in Detour, because a unit
//! that reaches one slides along it. Detour counts the time to reach a wall
//! double; here it counts four times over (`WALL_DELAY`). With double, two
//! units that met head on in ground just two units wide both found the way
//! round on the side of the wall too costly, and both went the same way
//! instead of each to its right. A wall that the velocity wanted would reach
//! no later than a sample would is not counted against that sample: a unit
//! that is going along a wall is not made to steer away from it by a
//! neighbour.
//!
//! # Units that drive
//!
//! A velocity is judged as if the unit could take it at once. A unit that
//! drives through its turns (see [`Turning::Driving`]) cannot: its nose takes
//! time to come round, and until then it goes where its nose points, at its
//! speed. So, once a velocity is chosen for such a unit, the unit looks along
//! the heading it will have after this tick's turn. If at the chosen speed it
//! would touch a neighbour there sooner than it can stop, it keeps the chosen
//! direction and is slowed for the turn that is left, as a unit that slows for
//! its turns is: the speed times the cosine of that turn, but no less than 1 mm
//! a tick, so that its nose goes on coming round.
//!
//! The choice stands if the nose reaches the chosen direction within the tick,
//! or if the turn left is more than the unit's pivot, since the unit then
//! stands anyway; and so it does for a unit whose `brake` is 0. Walls are not
//! looked at, and nothing is kept from tick to tick.
//!
//! The velocity wanted may itself follow the nose, since a unit that drives
//! wants less speed the further its nose is off the way, and so may the choice.
//! A [`Crowd`](crate::Crowd) sees to it that a unit does not turn on the spot
//! for good over that (see [Units that drive](crate::crowd#units-that-drive));
//! a game that calls [`choose`] itself has no such guard.
//!
//! # Exactness
//!
//! There are no floats. Every speed is clamped to 2^23 micrometres a tick,
//! and a neighbour more than 2^26 micrometres away is ignored, so that every
//! product below fits an `i128` and most fit an `i64`; the bound is written
//! beside each. Times are whole thousandths of a tick, rounded so that they
//! are never later than the true time, and capped at the horizon.
//!
//! Sampling is cheap because most samples can be ruled out without being
//! worked out: a sample whose cost without the time term already exceeds the
//! best so far is skipped, and the search for a sample's earliest touch stops
//! as soon as it is early enough to lose. Neither changes the answer.

use std::cell::RefCell;

use crate::angle::Angle;
use crate::follow::slowed_for_turn;
use crate::geom::{Coord, Point, closest_on_segment, dist_sq};
use crate::motion::{Kinematics, Mover, Turning, Velocity};

/// How many times over a wall's time counts.
const WALL_DELAY: i64 = 4;

/// The fastest any velocity is taken to be, in micrometres a tick.
const MOST_SPEED: i64 = 1 << 23;

/// The furthest a neighbour's centre may be, in micrometres, and still be
/// looked at.
const MOST_DISTANCE: i64 = 1 << 26;

/// The longest horizon, in ticks.
const MOST_HORIZON: u32 = 1 << 16;

/// A unit this near a wall, in micrometres, is touching it.
const TOUCHING: i128 = 1000;

/// Another unit, as the unit choosing a velocity sees it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Neighbour {
    /// Where the centre is, in micrometres: [`Mover::exact`].
    pub at: (i64, i64),
    /// How far it moved last tick, in micrometres.
    pub velocity: Velocity,
    /// Its radius, in millimetres.
    pub radius: Coord,
    /// How heavy it is. Of two units that meet, each takes a share of the
    /// avoidance in proportion to the other's weight.
    pub weight: u16,
    /// It will not move out of the way, so the unit choosing takes the whole
    /// of the avoidance, as it does against a neighbour that weighs a good
    /// deal more. A [`Crowd`](crate::crowd::Crowd) sets it for a unit that
    /// [stands firm](crate::crowd#standing-firm), for a unit at rest of
    /// another [side](crate::crowd#sides), and, for a unit that is going home,
    /// for the units at rest in their places. Its other units, those at rest
    /// of the same side too, give way by weight.
    pub standing: bool,
}

/// How much each part of the cost of a velocity counts, in thousandths.
///
/// Each part is between 0 and 1 (the last between 0.91 and 10), so a weight
/// of 1000 counts it once. The defaults are Detour's: 2, 0.75, 0.75
/// and 2.5.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Weights {
    /// For every top speed's worth of distance from the velocity wanted.
    pub desired: u32,
    /// For every top speed's worth of distance from the velocity the unit
    /// has now.
    pub current: u32,
    /// For passing on the left of the velocity wanted: all of it for a
    /// velocity at a right angle, and none for one on the right.
    pub side: u32,
    /// For touching something: the earlier, the more. The part is the
    /// horizon over a tenth of the horizon plus the time to touch, so it
    /// falls from 10 for touching now to 0.91 for touching only at the
    /// horizon, and a velocity that touches nothing costs the same as that.
    pub impact: u32,
    /// For standing still, when the unit has been held up for as long as
    /// `patience`: all of it for a velocity of zero, none for the top speed,
    /// in proportion between. Not in Detour; see the module docs.
    pub restless: u32,
}

impl Default for Weights {
    /// Detour's: 2000, 750, 750 and 2500, and 4000 for standing still.
    fn default() -> Self {
        Self {
            desired: 2000,
            current: 750,
            side: 750,
            impact: 2500,
            restless: 4000,
        }
    }
}

/// What a unit looks at, and how it trades one velocity against another.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AvoidSettings {
    /// How far ahead to look, in ticks, from 1 to 65536. A unit that would
    /// touch nothing within the horizon is not avoiding anything.
    pub horizon: u32,
    /// The gap to keep between two units on top of their radii, in
    /// millimetres.
    pub comfort: Coord,
    /// How many directions to try round the one wanted. 0 tries none.
    pub directions: u8,
    /// How many speeds to try in each direction, the last being the fastest
    /// at `top_speed / rings`. 0 tries none.
    pub rings: u8,
    /// Whether to try eight more velocities close to the best of the others.
    pub refine: bool,
    /// How many ticks a unit must have been held up for standing still to
    /// cost all of [`Weights::restless`]. 0 makes it cost that at once.
    pub patience: u32,
    /// What each part of the cost counts for.
    pub weights: Weights,
}

impl Default for AvoidSettings {
    /// A horizon of 50 ticks (2.5 s at 20 ticks a second), no comfort gap, 16
    /// directions at 2 speeds, refined, a patience of 20 ticks (a second),
    /// with Detour's weights.
    fn default() -> Self {
        Self {
            horizon: 50,
            comfort: 0,
            directions: 16,
            rings: 2,
            refine: true,
            patience: 20,
            weights: Weights::default(),
        }
    }
}

/// What a unit asks for: the velocity it wants, and what its situation adds
/// to the choice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Wish {
    /// The velocity it would like, in micrometres a tick.
    pub velocity: Velocity,
    /// How far it has to go before it stops, in millimetres; `u32::MAX` if
    /// it is not going to stop. A touch later than the time it takes to cover
    /// this at the speed of a velocity is not counted against that velocity.
    pub left: u32,
    /// For how many ticks it has been held up: standing still costs more the
    /// longer, up to `settings.patience` ticks.
    pub waited: u32,
}

impl Wish {
    /// A wish for `velocity` by a unit that is not going to stop and has not
    /// been held up.
    pub const fn of(velocity: Velocity) -> Self {
        Self {
            velocity,
            left: u32::MAX,
            waited: 0,
        }
    }
}

/// How much of the avoidance a unit of weight `mine` takes against one of
/// weight `theirs`, in eighths from 0 to 8: `8 · theirs / (mine + theirs)`,
/// rounded to the nearest, halves up. Two weights of 0 count as two of 1.
pub(crate) fn share(mine: u16, theirs: u16) -> i64 {
    let (mine, theirs) = if mine == 0 && theirs == 0 {
        (1, 1)
    } else {
        (i64::from(mine), i64::from(theirs))
    };
    (8 * theirs + (mine + theirs) / 2) / (mine + theirs)
}

/// A neighbour as the search sees it, in micrometres and thousandths.
struct Near {
    /// Where its centre is relative to the unit's, `B - A`.
    p: (i64, i64),
    /// `p · p - R²`: negative if the two already overlap.
    c: i64,
    /// What the relative velocity `k · u` is without the unit's own new
    /// velocity: `(k - 8) · v_A - k · v_B`. With it, it is `base + 8 · v'`.
    base: (i64, i64),
    /// The share, in eighths, from 1 to 8.
    k: i64,
}

/// A wall as the search sees it, in micrometres relative to the unit.
struct Side {
    /// Where it starts.
    a: (i64, i64),
    /// From its start to its end.
    e: (i64, i64),
    /// `a × e`: positive when the unit is on the ground side, the left.
    tn: i128,
    /// Whether the unit is within a millimetre of it.
    touching: bool,
}

/// What a search works in, kept between calls so that a call allocates
/// nothing once these have grown.
#[derive(Default)]
struct Scratch {
    near: Vec<Near>,
    sides: Vec<Side>,
}

thread_local! {
    static SCRATCH: RefCell<Scratch> = RefCell::new(Scratch::default());
    /// The walls kept so far by [`nearest_walls`], kept between calls so
    /// that a warmed-up call allocates nothing.
    static KEPT: RefCell<Vec<(i64, usize)>> = const { RefCell::new(Vec::new()) };
}

/// Everything one call of [`choose`] is given.
struct Problem<'a> {
    me: &'a Mover,
    limits: &'a Kinematics,
    weight: u16,
    want: Velocity,
    /// What comes back where `want` wins: `want` itself, but for a unit that
    /// [`choose_at_pace`] is called for.
    pace: Velocity,
    left: u32,
    waited: u32,
    neighbours: &'a [Neighbour],
    walls: &'a [(Point, Point)],
    settings: &'a AvoidSettings,
}

/// The velocity with the lowest cost among a fixed set of samples.
///
/// `me` is the unit choosing, `limits` what it can do, `weight` how heavy it
/// is, `wish` the velocity it would like and how it stands, and `neighbours`
/// and `walls` what it must not run into. Walls are each from its start to
/// its end with the ground on its left, as
/// [`walls_near`](crate::NavMesh::walls_near) gives them; pass no more than a
/// unit needs, such as the few nearest ones ([`nearest_walls`]).
///
/// If nothing can be met within the horizon at top speed, `want` comes back
/// unchanged. Otherwise the samples are, in this order, and each ranked by
/// the cost in [`Weights`], the first of equal cost winning:
///
/// 1. `want`, standing still, and the velocity the unit has now;
/// 2. `settings.directions` directions at `settings.rings` speeds, starting at
///    the direction of `want` (or of the unit's heading, if `want` is zero),
///    the fastest speed first, ring `k` of `R` going at `top · (R - k) / R`;
/// 3. if `settings.refine`, eight velocities a quarter of the top speed from
///    the best so far.
///
/// A sample faster than `limits.top_speed` is skipped, and `want` is slowed
/// to it. The result is never faster.
///
/// For a unit that drives through its turns the velocity so chosen may then be
/// slowed, its direction kept: see [Units that drive](self#units-that-drive).
pub fn choose(
    me: &Mover,
    limits: &Kinematics,
    weight: u16,
    wish: Wish,
    neighbours: &[Neighbour],
    walls: &[(Point, Point)],
    settings: &AvoidSettings,
) -> Velocity {
    let pace = wish.velocity;
    choose_at_pace(me, limits, weight, wish, pace, neighbours, walls, settings)
}

/// [`choose`], with `pace` coming back wherever the velocity wanted wins: the
/// choice between the samples is made for `wish`, and a wish that wins is then
/// gone for at `pace`, which has its direction and may be slower. A crowd's
/// `pace` is the slower one for a unit that drives and has been turning to and
/// fro (see [Units that drive](crate::crowd#units-that-drive)); for every other
/// unit it is the wish's own velocity.
#[allow(clippy::too_many_arguments)]
pub(crate) fn choose_at_pace(
    me: &Mover,
    limits: &Kinematics,
    weight: u16,
    wish: Wish,
    pace: Velocity,
    neighbours: &[Neighbour],
    walls: &[(Point, Point)],
    settings: &AvoidSettings,
) -> Velocity {
    let problem = Problem {
        me,
        limits,
        weight,
        want: wish.velocity,
        pace,
        left: wish.left,
        waited: wish.waited,
        neighbours,
        walls,
        settings,
    };
    search(&problem, true)
}

/// [`choose`], and whether to skip the samples that cannot win. The two
/// answer the same; the test says so.
fn search(problem: &Problem, pruning: bool) -> Velocity {
    let top = i64::from(problem.limits.top_speed).min(MOST_SPEED);
    if top == 0 {
        return problem.pace;
    }
    let here = problem.me.exact();
    let horizon_ticks = problem.settings.horizon.clamp(1, MOST_HORIZON);
    let horizon = i64::from(horizon_ticks) * 1000;

    SCRATCH.with_borrow_mut(|scratch| {
        scratch.near.clear();
        scratch.sides.clear();
        let mine = limited(problem.me.velocity);
        let radius = i64::from(problem.limits.radius) + i64::from(problem.settings.comfort);
        for neighbour in problem.neighbours {
            if let Some(near) = prepare_near(
                neighbour,
                here,
                mine,
                radius,
                problem.weight,
                top,
                i64::from(horizon_ticks),
            ) {
                scratch.near.push(near);
            }
        }
        // A wall's time counts several times over, so a wall further than that
        // part of the horizon at top speed cannot be reached in time.
        let reach = (top * i64::from(horizon_ticks) / WALL_DELAY).max(TOUCHING as i64) + 1;
        for &wall in problem.walls {
            if let Some(side) = prepare_side(wall, here, reach) {
                scratch.sides.push(side);
            }
        }
        // Nothing to meet in time: carry on as wanted.
        if scratch.near.is_empty() && scratch.sides.is_empty() {
            return problem.pace;
        }
        sample(problem, scratch, top, horizon, pruning)
    })
}

/// A velocity clamped to the fastest speed there is, in micrometres a tick.
fn limited(v: Velocity) -> (i64, i64) {
    let (x, y) = (i64::from(v.x), i64::from(v.y));
    // Each square is at most 2^62, so their sum fits in 64 bits.
    let squared = (x * x) as u64 + (y * y) as u64;
    if squared <= (MOST_SPEED * MOST_SPEED) as u64 {
        return (x, y);
    }
    let length = squared.isqrt() as i64;
    // Each product is at most 2^31 · 2^23.
    (x * MOST_SPEED / length, y * MOST_SPEED / length)
}

/// A neighbour that could be touched within the horizon by some velocity, or
/// `None` if it is ignored, too far or too light to be avoided, or beyond
/// reach in the time there is.
fn prepare_near(
    neighbour: &Neighbour,
    here: (i64, i64),
    mine: (i64, i64),
    radius: i64,
    weight: u16,
    top: i64,
    horizon_ticks: i64,
) -> Option<Near> {
    let k = if neighbour.standing {
        8
    } else {
        share(weight, neighbour.weight)
    };
    if k == 0 {
        return None;
    }
    // Computed wide: the position is any `i64`.
    let (dx, dy) = (
        i128::from(neighbour.at.0) - i128::from(here.0),
        i128::from(neighbour.at.1) - i128::from(here.1),
    );
    let most = i128::from(MOST_DISTANCE);
    if dx.abs() > most || dy.abs() > most {
        return None;
    }
    // Each is at most 2^26, so each square is at most 2^52 and the sum
    // at most 2^53.
    let p = (dx as i64, dy as i64);
    let apart = p.0 * p.0 + p.1 * p.1;
    if apart > MOST_DISTANCE * MOST_DISTANCE {
        return None;
    }
    // The radii in micrometres, no more than the distance that is looked at.
    let combined = ((radius + i64::from(neighbour.radius)).max(0) * 1000).min(MOST_DISTANCE);
    let c = apart - combined * combined;
    // |v_A| and |v_B| are at most 2^23 and k at most 8, so each part is at
    // most 2^27 and the relative velocity with the new one is below 2^28.
    let theirs = limited(neighbour.velocity);
    let base = (
        (k - 8) * mine.0 - k * theirs.0,
        (k - 8) * mine.1 - k * theirs.1,
    );
    // The relative velocity is at most `base + 8 · top` long, and it takes
    // `horizon / k` ticks of it, so beyond that distance, and the radii,
    // nothing can be touched. The lengths are summed per axis, which can
    // only make the reach longer.
    let speed = base.0.abs() + base.1.abs() + 8 * top;
    // At most 2^16 · 2^29, so about 2^45.
    let along = (horizon_ticks * speed + k - 1) / k;
    let reach = i128::from(combined) + i128::from(along);
    if i128::from(apart) > reach * reach {
        return None;
    }
    Some(Near { p, c, base, k })
}

/// A wall as the unit sees it, or `None` if it cannot matter: farther than
/// `reach` micrometres, or behind the unit and not touched.
fn prepare_side(wall: (Point, Point), here: (i64, i64), reach: i64) -> Option<Side> {
    // Millimetres of at most 2^29 are at most 2^39 micrometres, and so is the
    // unit's position, so these are below 2^40.
    let relative = |p: Point| {
        (
            i64::from(p.x) * 1000 - here.0,
            i64::from(p.y) * 1000 - here.1,
        )
    };
    let (a, b) = (relative(wall.0), relative(wall.1));
    if (a.0 > reach && b.0 > reach)
        || (a.0 < -reach && b.0 < -reach)
        || (a.1 > reach && b.1 > reach)
        || (a.1 < -reach && b.1 < -reach)
    {
        return None;
    }
    let e = (b.0 - a.0, b.1 - a.1);
    // Each part is below 2^41, so each product is below 2^82, and the
    // difference below 2^83.
    let tn = i128::from(a.0) * i128::from(e.1) - i128::from(a.1) * i128::from(e.0);
    let touching = touches(a, b, e, tn);
    // On the far side of a wall that is not touched, a unit is going to the
    // ground, not into the wall.
    if (!touching && tn < 0) || e == (0, 0) {
        return None;
    }
    Some(Side { a, e, tn, touching })
}

/// Whether the origin is within a millimetre of the segment `a`-`b`, with
/// `e = b - a` and `tn = a × e`.
fn touches(a: (i64, i64), b: (i64, i64), e: (i64, i64), tn: i128) -> bool {
    let squared =
        |p: (i64, i64)| i128::from(p.0) * i128::from(p.0) + i128::from(p.1) * i128::from(p.1);
    let length_squared = squared(e);
    // How far along the segment the origin's nearest point is, times the
    // length squared. Each product is below 2^82.
    let along = -(i128::from(a.0) * i128::from(e.0) + i128::from(a.1) * i128::from(e.1));
    if along <= 0 || length_squared == 0 {
        squared(a) <= TOUCHING * TOUCHING
    } else if along >= length_squared {
        squared(b) <= TOUCHING * TOUCHING
    } else {
        // The distance to the line is |tn| over the length. Its length is at
        // most the sum of its parts, so a unit further than a millimetre
        // times that is not touching; and then `tn` is below 2^52, so its
        // square is below 2^104.
        let spread = i128::from(e.0.abs()) + i128::from(e.1.abs());
        tn.abs() <= TOUCHING * spread && tn * tn <= TOUCHING * TOUCHING * length_squared
    }
}

/// What standing still costs a unit that has been held up for `waited`
/// ticks, in thousandths.
fn restless_now(settings: &AvoidSettings, waited: u32) -> u64 {
    let weight = u64::from(settings.weights.restless);
    let patience = u64::from(settings.patience);
    weight
        .checked_mul(u64::from(waited).min(patience))
        .and_then(|held| held.checked_div(patience))
        .unwrap_or(weight)
}

/// The best of the samples, as a velocity.
fn sample(problem: &Problem, scratch: &Scratch, top: i64, horizon: i64, pruning: bool) -> Velocity {
    let settings = problem.settings;
    let weights = settings.weights;
    // The velocity wanted, slowed to the top speed.
    let mut want = (i64::from(problem.want.x), i64::from(problem.want.y));
    let want_squared = (want.0 * want.0) as u64 + (want.1 * want.1) as u64;
    if want_squared > (top * top) as u64 {
        let length = want_squared.isqrt() as i64;
        // |want| is at most 2^32, and the product with the top speed at most
        // 2^55.
        want = (want.0 * top / length, want.1 * top / length);
    }
    let want_length = ((want.0 * want.0 + want.1 * want.1) as u64).isqrt();
    // Costs in thousandths, in a `u64`. Every part is at most 2^36: the
    // distances are at most two top speeds and a weight is below 2^32, and
    // the horizon is at most 2^26.
    let near_zero = horizon / 10;
    let weight_horizon = u64::from(weights.impact) * horizon as u64;
    let mut search = Search {
        near: &scratch.near,
        sides: &scratch.sides,
        weights,
        top,
        too_fast: ((top + 1) * (top + 1)) as u64,
        want,
        want_wall: horizon,
        side_denominator: u128::from(want_length) * top as u128,
        left: if problem.left == u32::MAX {
            i64::MAX
        } else {
            i64::from(problem.left) * 1000
        },
        restless: restless_now(settings, problem.waited),
        current: limited(problem.me.velocity),
        horizon,
        near_zero,
        weight_horizon,
        min_impact: weight_horizon / (near_zero + horizon) as u64,
        pruning,
        best: want,
        best_cost: 0,
        have_best: false,
        prune_squared: u64::MAX,
        done: false,
    };

    search.want_wall = search.wall_time(want);
    search.consider(want);
    search.consider((0, 0));
    search.consider(search.current);
    let (rings, directions) = (u64::from(settings.rings), u64::from(settings.directions));
    if rings > 0 && directions > 0 {
        let start = Angle::of(want.0, want.1).unwrap_or(problem.me.heading);
        for ring in 0..rings {
            let speed = (top as u64 * (rings - ring) / rings) as u32;
            for direction in 0..directions {
                // `direction` is below 2^8, so the shift stays below 2^40.
                let turn = Angle(((direction << 32) / directions) as u32);
                let v = Velocity::of(start + turn, speed);
                search.consider((i64::from(v.x), i64::from(v.y)));
            }
        }
    }
    if settings.refine {
        let centre = search.best;
        let step = (top / 4) as u32;
        for direction in 0..8_u32 {
            let off = Velocity::of(Angle(direction << 29), step);
            search.consider((centre.0 + i64::from(off.x), centre.1 + i64::from(off.y)));
        }
    }
    let best = if search.best == search.want {
        problem.pace
    } else {
        Velocity {
            x: search.best.0 as i32,
            y: search.best.1 as i32,
        }
    };
    slow_for_the_nose(problem, &search, best)
}

/// The velocity `chosen` by the search, or, for a unit that drives through its
/// turns and whose nose would take it into a neighbour before it could stop, a
/// slower one the same way: see [Units that drive](self#units-that-drive).
fn slow_for_the_nose(problem: &Problem, search: &Search, chosen: Velocity) -> Velocity {
    let Turning::Driving { pivot } = problem.limits.turning else {
        return chosen;
    };
    let brake = problem.limits.brake;
    if brake == 0 {
        return chosen;
    }
    let Some(toward) = Angle::of(i64::from(chosen.x), i64::from(chosen.y)) else {
        return chosen;
    };
    // The heading the mover will have after this tick's turn.
    let nose = problem.me.heading.turn_toward(toward, problem.limits.turn);
    let left = nose.between(toward).unsigned_abs();
    if left == 0 || left > u64::from(pivot.0) {
        return chosen;
    }
    let speed = chosen.speed();
    let along = Velocity::of(nose, speed);
    // The ticks it takes to stop, and one more, in thousandths.
    let stop = (i64::from(speed.div_ceil(brake)) + 1) * 1000;
    let touch = search.neighbour_touch((i64::from(along.x), i64::from(along.y)));
    if touch.is_none_or(|t| t >= stop) {
        return chosen;
    }
    Velocity::of(toward, slowed_for_turn(speed, toward - nose))
}

/// The search for the cheapest sample, and the best it has found so far.
struct Search<'a> {
    near: &'a [Near],
    sides: &'a [Side],
    weights: Weights,
    top: i64,
    /// A speed squared at which a sample is too fast: one more than the top
    /// speed, squared, since speeds are whole micrometres, rounded down.
    too_fast: u64,
    /// The velocity wanted, no faster than the top speed.
    want: (i64, i64),
    /// When the velocity wanted would reach a wall: the horizon if never.
    want_wall: i64,
    /// `|want| · top`, for scaling the side.
    side_denominator: u128,
    /// How far the unit has to go before it stops, in micrometres:
    /// `i64::MAX` if it does not stop.
    left: i64,
    /// What standing still costs the unit now, in thousandths.
    restless: u64,
    current: (i64, i64),
    /// The horizon in thousandths of a tick.
    horizon: i64,
    /// A tenth of it.
    near_zero: i64,
    /// `impact · horizon`.
    weight_horizon: u64,
    /// The impact cost of touching nothing: the least it can be.
    min_impact: u64,
    /// Whether to skip samples that cannot win.
    pruning: bool,
    best: (i64, i64),
    best_cost: u64,
    have_best: bool,
    /// A sample at least this far from `want`, squared, cannot win on the
    /// cost of that alone.
    prune_squared: u64,
    /// Nothing can cost less than the best.
    done: bool,
}

impl Search<'_> {
    /// The impact part of the cost of touching at `t` thousandths of a tick.
    fn impact(&self, t: i64) -> u64 {
        self.weight_horizon / (self.near_zero + t) as u64
    }

    /// The side part of the cost: how far left of `want` the sample is.
    fn side(&self, v: (i64, i64)) -> u64 {
        if self.side_denominator == 0 || self.weights.side == 0 {
            return 0;
        }
        // |want| and |v| are at most 2^24, so the cross product is below 2^49.
        let cross = self.want.0 * v.1 - self.want.1 * v.0;
        if cross <= 0 {
            return 0;
        }
        (u128::from(self.weights.side) * cross as u128 / self.side_denominator) as u64
    }

    /// The earliest touch of the sample, in thousandths of a tick: the
    /// horizon if there is none. `None` as soon as one is found before `least`.
    fn time_to_touch(&self, v: (i64, i64), least: i64) -> Option<i64> {
        let mut earliest = self.horizon;
        // Where the unit stops: a touch at or after this time does not count.
        let stops = self.stops_at(v);
        for near in self.near {
            // |base| < 2^27 and |8 v| <= 2^26, so below 2^28.
            let u = (near.base.0 + 8 * v.0, near.base.1 + 8 * v.1);
            if let Some(t) = near_time(near, u, self.horizon).filter(|&t| t < stops) {
                if t < least {
                    return None;
                }
                earliest = earliest.min(t);
            }
        }
        // A wall counts only if it is reached sooner than the velocity wanted
        // reaches it.
        let walls = self.wall_time(v);
        if walls < self.want_wall {
            if walls < least {
                return None;
            }
            earliest = earliest.min(walls);
        }
        Some(earliest)
    }

    /// The earliest touch of a neighbour, not of a wall, for a unit going at
    /// `v`, in thousandths of a tick, counted as
    /// [`time_to_touch`](Search::time_to_touch) counts it: `None` if there is
    /// none within the horizon.
    fn neighbour_touch(&self, v: (i64, i64)) -> Option<i64> {
        let stops = self.stops_at(v);
        self.near
            .iter()
            .filter_map(|near| {
                // As in `time_to_touch`: below 2^28.
                let u = (near.base.0 + 8 * v.0, near.base.1 + 8 * v.1);
                near_time(near, u, self.horizon).filter(|&t| t < stops)
            })
            .min()
    }

    /// When the unit would stop, going at `v`, in thousandths of a tick: the
    /// distance it has to go over its speed, or `i64::MAX` if it does not
    /// stop or does not go.
    fn stops_at(&self, v: (i64, i64)) -> i64 {
        // |v| < 2^24, so the squares are below 2^48.
        let speed = ((v.0 * v.0 + v.1 * v.1) as u64).isqrt() as i64;
        if self.left == i64::MAX || speed == 0 {
            return i64::MAX;
        }
        // At most 2^42 um, a thousand times that is below 2^52.
        self.left * 1000 / speed
    }

    /// The earliest time the sample reaches a wall: the horizon if none.
    fn wall_time(&self, v: (i64, i64)) -> i64 {
        let mut earliest = self.horizon;
        for side in self.sides {
            if let Some(t) = side_time(side, v, self.horizon) {
                earliest = earliest.min(t);
            }
        }
        earliest
    }

    /// Works out one sample, and keeps it if it costs less than the best.
    fn consider(&mut self, v: (i64, i64)) {
        if self.done {
            return;
        }
        // Each part is at most 2^25, so the squares are at most 2^50.
        let squared = (v.0 * v.0 + v.1 * v.1) as u64;
        if squared >= self.too_fast {
            return;
        }
        let away = (v.0 - self.want.0, v.1 - self.want.1);
        let away_squared = (away.0 * away.0 + away.1 * away.1) as u64;
        if self.pruning && self.have_best && away_squared >= self.prune_squared {
            return;
        }
        let top = self.top as u64;
        let desired = u64::from(self.weights.desired) * away_squared.isqrt() / top;
        let change = (v.0 - self.current.0, v.1 - self.current.1);
        let change_squared = (change.0 * change.0 + change.1 * change.1) as u64;
        let current = u64::from(self.weights.current) * change_squared.isqrt() / top;
        // Standing still, or going slowly, costs while the unit is held up.
        let restless = self.restless * (top - squared.isqrt().min(top)) / top;
        let base = desired + current + restless + self.side(v);

        // The latest touch a sample can have and still beat the best.
        let mut least = 0;
        if self.pruning && self.have_best {
            let room = self.best_cost - self.min_impact;
            if base >= room {
                return;
            }
            // The impact part must come to less than `best_cost - base`,
            // which is when `near_zero + t` is more than `weight_horizon`
            // over it.
            let slack = self.best_cost - base;
            least = ((self.weight_horizon / slack) as i64 + 1 - self.near_zero).max(0);
        }
        let touch = if self.weights.impact == 0 {
            Some(self.horizon)
        } else {
            self.time_to_touch(v, least)
        };
        let Some(touch) = touch else {
            return;
        };
        let cost = base + self.impact(touch);
        if self.have_best && cost >= self.best_cost {
            return;
        }
        self.best = v;
        self.best_cost = cost;
        self.have_best = true;
        // Nothing can cost less than the touch of nothing, so a cost that
        // low is the best there is. Otherwise a sample needs to be near
        // enough to `want` that its distance alone costs less than what is
        // left, that is, closer than the least `s` with `desired · s / top`
        // reaching it.
        let room = cost - self.min_impact;
        if room == 0 {
            self.done = true;
        }
        self.prune_squared = u64::MAX;
        if self.weights.desired > 0 {
            let desired = u64::from(self.weights.desired);
            // room < 2^37 and top <= 2^23, so the product is below 2^60.
            let reach = (room * top).div_ceil(desired);
            if reach <= 1 << 26 {
                self.prune_squared = reach * reach;
            }
        }
    }
}

/// Square root of `n`, rounded up.
fn isqrt_ceil(n: u128) -> u128 {
    let root = if n <= u128::from(u64::MAX) {
        u128::from((n as u64).isqrt())
    } else {
        n.isqrt()
    };
    if root * root < n { root + 1 } else { root }
}

/// When the unit, moving by a relative velocity `u / k`, first touches a
/// neighbour, in thousandths of a tick, if before `horizon`.
///
/// With `p` the neighbour's place relative to the unit, `R` the radii
/// together and `u` the relative velocity `k` times, the unit touches it when
/// `|τ·u - p| = R`: the smaller root of a quadratic, `τ = (b - √(b² - a·c)) /
/// a` with `a = u·u`, `b = p·u`, `c = p·p - R²`. The time in ticks is `k · τ`.
/// There is no touch if `a` is 0, if the discriminant is negative, or if the
/// unit is moving apart or past (`b <= 0` with `c >= 0`). If the two already
/// overlap (`c < 0`) the time is 0 if they are closing and there is no touch
/// if they are not.
///
/// The root is rounded up, so as to subtract more, and the time rounded down,
/// so the answer is never later than the true time. Nothing is compared
/// across two fractions.
fn near_time(near: &Near, u: (i64, i64), horizon: i64) -> Option<i64> {
    // |u| < 2^28, so a < 2^57; |p| < 2^27, so |b| < 2^55.
    let a = u.0 * u.0 + u.1 * u.1;
    if a == 0 {
        return None;
    }
    let b = near.p.0 * u.0 + near.p.1 * u.1;
    if near.c < 0 {
        return (b > 0).then_some(0);
    }
    if b <= 0 {
        return None;
    }
    // The root `b - √(b² - a·c)` is `a·c / (b + √(...))`, at least `a·c / 2b`,
    // so the time is at least `1000 k c / 2b` less the rounding, which is
    // under `1000 k / a + 1`, and 8001 covers it. Beyond the horizon without a
    // root.
    // k <= 8 and c < 2^53, so the left is below 2^66; b < 2^55 and the horizon
    // below 2^27, so the right is below 2^83.
    if 500 * i128::from(near.k) * i128::from(near.c) >= (i128::from(horizon) + 8001) * i128::from(b)
    {
        return None;
    }
    // b² < 2^110 and a·c < 2^57 · 2^53 = 2^110.
    let discriminant = i128::from(b) * i128::from(b) - i128::from(a) * i128::from(near.c);
    if discriminant < 0 {
        return None;
    }
    let root = isqrt_ceil(discriminant as u128);
    // The root is at most b, since c >= 0.
    let gap = b as u128 - root;
    // gap < 2^55 and 1000 k <= 8000 < 2^13, so the product is below 2^68.
    let scaled = gap * (1000 * near.k) as u128;
    if scaled >= horizon as u128 * a as u128 {
        return None;
    }
    Some((scaled / a as u128) as i64)
}

/// When the unit, moving by `v`, first reaches a wall, in thousandths of a
/// tick, if before `horizon`: `WALL_DELAY` times the time to reach it,
/// rounded down.
///
/// The unit's centre moves along the ray `t·v` and the wall is the segment
/// `a + s·e`, `0 <= s <= 1`. Crossing both sides with `e` and with `v` gives
/// `t = (a × e) / (v × e)` and `s = (a × v) / (v × e)`. The unit is on the
/// ground side of a wall it can reach, so the ray goes into it when `v × e`
/// is positive. A wall the unit touches counts at once, but only for a
/// velocity that points into it.
fn side_time(side: &Side, v: (i64, i64), horizon: i64) -> Option<i64> {
    // |v| <= 2^24 and |e| < 2^41, so each product is below 2^65.
    let den = i128::from(v.0) * i128::from(side.e.1) - i128::from(v.1) * i128::from(side.e.0);
    if den <= 0 {
        return None;
    }
    if side.touching {
        return Some(0);
    }
    let sn = i128::from(side.a.0) * i128::from(v.1) - i128::from(side.a.1) * i128::from(v.0);
    if sn < 0 || sn > den {
        return None;
    }
    // tn < 2^83, so 1000 · tn is below 2^93; the horizon is at most 2^26 and
    // den below 2^67, so the other side is below 2^92.
    let scaled = side.tn * 1000;
    if scaled >= i128::from(horizon / WALL_DELAY) * den {
        return None;
    }
    Some(WALL_DELAY * (scaled / den) as i64)
}

/// Keeps the `most` walls of `walls` that are nearest to `at`, in their
/// order, in `out`, which is cleared first.
///
/// A wall's distance is the squared distance from `at` to the point of it
/// nearest to `at`, rounded to the millimetre; the nearer wall is kept, and
/// of two the same distance the one earlier in `walls`.
pub fn nearest_walls(
    at: Point,
    walls: &[(Point, Point)],
    most: usize,
    out: &mut Vec<(Point, Point)>,
) {
    out.clear();
    if most == 0 {
        return;
    }
    if walls.len() <= most {
        out.extend_from_slice(walls);
        return;
    }
    // The `most` nearest so far, as (distance, place), kept in ascending order
    // of distance and then place. `most` is small, so insertion is cheap.
    KEPT.with_borrow_mut(|kept| nearest_kept(at, walls, most, out, kept));
}

fn nearest_kept(
    at: Point,
    walls: &[(Point, Point)],
    most: usize,
    out: &mut Vec<(Point, Point)>,
    kept: &mut Vec<(i64, usize)>,
) {
    kept.clear();
    for (place, &(a, b)) in walls.iter().enumerate() {
        // The box of the wall is a lower bound on the distance.
        let outside = |p: i32, low: i32, high: i32| i64::from((low - p).max(p - high).max(0));
        let (dx, dy) = (
            outside(at.x, a.x.min(b.x), a.x.max(b.x)),
            outside(at.y, a.y.min(b.y), a.y.max(b.y)),
        );
        if kept.len() == most && dx * dx + dy * dy >= kept[most - 1].0 {
            continue;
        }
        let distance = dist_sq(at, closest_on_segment(at, a, b));
        if kept.len() == most && distance >= kept[most - 1].0 {
            continue;
        }
        let at_place = kept.partition_point(|&entry| entry <= (distance, place));
        kept.insert(at_place, (distance, place));
        kept.truncate(most);
    }
    kept.sort_by_key(|&(_, place)| place);
    out.extend(kept.iter().map(|&(_, place)| walls[place]));
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::{Location, PolyId};

    fn mover_at(x_mm: Coord, y_mm: Coord, v: (i32, i32)) -> Mover {
        let at = Location {
            poly: PolyId(0),
            point: Point::new(x_mm, y_mm),
        };
        let mut mover = Mover::new(at, Angle::ZERO);
        mover.velocity = Velocity { x: v.0, y: v.1 };
        mover
    }

    fn limits(top: u32) -> Kinematics {
        Kinematics {
            radius: 500,
            top_speed: top,
            accel: top,
            brake: top,
            turn: Angle::HALF,
            turning: Turning::Slowing,
        }
    }

    fn near(p: (i64, i64), radius_sum: i64, k: i64, va: (i64, i64), vb: (i64, i64)) -> Near {
        Near {
            p,
            c: p.0 * p.0 + p.1 * p.1 - radius_sum * radius_sum,
            base: ((k - 8) * va.0 - k * vb.0, (k - 8) * va.1 - k * vb.1),
            k,
        }
    }

    #[test]
    fn shares_are_in_proportion_to_the_other_weight() {
        assert_eq!(share(1, 1), 4);
        assert_eq!(share(0, 0), 4);
        assert_eq!(share(100, 100), 4);
        assert_eq!(share(1, 3), 6);
        assert_eq!(share(3, 1), 2);
        assert_eq!(share(1, 100), 8);
        assert_eq!(share(100, 1), 0);
        assert_eq!(share(0, 5), 8);
        assert_eq!(share(5, 0), 0);
        assert_eq!(share(u16::MAX, u16::MAX), 4);
        for a in 0..40_u16 {
            for b in 0..40_u16 {
                // Together the two shares are the whole, give or take the
                // rounding of a half.
                let (mine, theirs) = (share(a, b), share(b, a));
                assert!(
                    (0..=8).contains(&mine) && (mine + theirs - 8).abs() <= 1,
                    "{a} {b}"
                );
            }
        }
    }

    #[test]
    fn a_neighbour_straight_ahead_is_touched_at_the_time_worked_out_by_hand() {
        // Ten metres ahead, radii of a metre together, standing: k = 8, so
        // the relative velocity is the unit's own, 0.5 m a tick along x.
        // It touches at 9 m, after 18 ticks.
        let standing = near((10_000_000, 0), 1_000_000, 8, (0, 0), (0, 0));
        let u = (4_000_000, 0);
        assert_eq!(near_time(&standing, u, 50_000), Some(18_000));
        // Not within a horizon of 18 ticks, nor of 17.
        assert_eq!(near_time(&standing, u, 18_000), None);
        assert_eq!(near_time(&standing, u, 18_001), Some(18_000));
        // Moving apart, or past.
        assert_eq!(near_time(&standing, (-4_000_000, 0), 50_000), None);
        assert_eq!(near_time(&standing, (0, 4_000_000), 50_000), None);
        assert_eq!(near_time(&standing, (0, 0), 50_000), None);
        // Along the edge of the disc: a graze, at exactly one radius off.
        let off = near((10_000_000, 1_000_000), 1_000_000, 8, (0, 0), (0, 0));
        assert_eq!(near_time(&off, u, 50_000), Some(20_000));
        // Just clear of it.
        let clear = near((10_000_000, 1_000_001), 1_000_000, 8, (0, 0), (0, 0));
        assert_eq!(near_time(&clear, u, 50_000), None);
        // Overlapping already: now if closing, never if opening.
        let inside = near((500_000, 0), 1_000_000, 8, (0, 0), (0, 0));
        assert_eq!(near_time(&inside, u, 50_000), Some(0));
        assert_eq!(near_time(&inside, (-4_000_000, 0), 50_000), None);
        // Touching exactly counts as closing, and as not.
        let edge = near((1_000_000, 0), 1_000_000, 8, (0, 0), (0, 0));
        assert_eq!(near_time(&edge, u, 50_000), Some(0));
        assert_eq!(near_time(&edge, (-4_000_000, 0), 50_000), None);
        // A half share, and the other unit coming the other way at the same
        // speed as ours, 0.5 m a tick: u = k · (v_A - v_B) + 8 · (v' - v_A) is
        // 4 · 1 m = 4 m a tick for v' = v_A, the two closing at 1 m a tick, so
        // they touch after 9 m of it, which is 9 ticks.
        let equal = near((10_000_000, 0), 1_000_000, 4, (500_000, 0), (-500_000, 0));
        assert_eq!(equal.base, (0, 0));
        assert_eq!(near_time(&equal, (4_000_000, 0), 50_000), Some(9_000));
    }

    #[test]
    fn neighbour_times_never_come_later_than_the_true_time() {
        const HORIZON: i64 = 1_000_000;
        let mut rng = Rng(0x2545_F491_4F6C_DD1D);
        let (mut touches, mut misses) = (0, 0);
        for _ in 0..20_000 {
            let k = 1 + rng.below(8) as i64;
            let p = (rng.range(6_000_000), rng.range(6_000_000));
            let radius = 300_000 + rng.range(2_000_000).abs();
            let va = (rng.range(400_000), rng.range(400_000));
            let vb = (rng.range(400_000), rng.range(400_000));
            let v = (rng.range(400_000), rng.range(400_000));
            let n = near(p, radius, k, va, vb);
            let u = (n.base.0 + 8 * v.0, n.base.1 + 8 * v.1);
            let found = near_time(&n, u, HORIZON);
            // The same in floating point: the smaller root, if any.
            let (px, py, ux, uy) = (p.0 as f64, p.1 as f64, u.0 as f64, u.1 as f64);
            let a = ux * ux + uy * uy;
            let b = px * ux + py * uy;
            let c = px * px + py * py - (radius as f64).powi(2);
            let exact = if a == 0.0 || (c >= 0.0 && b <= 0.0) {
                None
            } else if c < 0.0 {
                (b > 0.0).then_some(0.0)
            } else {
                let d = b * b - a * c;
                (d >= 0.0).then(|| 1000.0 * k as f64 * (b - d.sqrt()) / a)
            };
            // Rounding the root up to a micrometre moves the time by under
            // 8000 / a, and the floor by one.
            let early = 8000.0 / a.max(1.0) + 2.0;
            match (found, exact) {
                (Some(t), Some(e)) if e < HORIZON as f64 => {
                    touches += 1;
                    let t = t as f64;
                    assert!(t <= e + 1e-3 && t >= e - early, "{t} against {e}");
                }
                (Some(t), _) => {
                    // The true time is past the horizon, or there is none, and
                    // the answer must be within rounding of the horizon.
                    assert!(t as f64 >= HORIZON as f64 - early, "{t} against {exact:?}");
                    assert!(exact.is_some(), "{t} against no touch");
                }
                (None, Some(e)) => {
                    assert!(e >= HORIZON as f64 - early - 1e-3, "no touch against {e}");
                    misses += 1;
                }
                (None, None) => misses += 1,
            }
        }
        assert!(touches > 1000 && misses > 1000, "{touches} {misses}");
    }

    fn wall_side(a: Point, b: Point, mover_at: (i64, i64)) -> Option<Side> {
        prepare_side((a, b), mover_at, 100_000_000)
    }

    #[test]
    fn a_wall_is_reached_at_four_times_the_time_worked_out_by_hand() {
        // A wall along x = 5 m from y = -10 m to y = 10 m, going up, so the
        // ground, on its left, is toward -x, where the unit is.
        let wall = wall_side(Point::new(5000, -10_000), Point::new(5000, 10_000), (0, 0))
            .expect("in reach");
        assert!(!wall.touching);
        // Half a metre a tick straight at it: 10 ticks, counted as 40.
        assert_eq!(side_time(&wall, (500_000, 0), 80_000), Some(40_000));
        // Not in a horizon of 40 ticks, in one a thousandth longer.
        assert_eq!(side_time(&wall, (500_000, 0), 40_000), None);
        assert_eq!(side_time(&wall, (500_000, 0), 40_004), Some(40_000));
        // At an angle, through its end.
        assert_eq!(side_time(&wall, (500_000, 500_000), 100_000), Some(40_000));
        assert_eq!(
            side_time(&wall, (500_000, -1_000_000), 100_000),
            Some(40_000)
        );
        // Away from it, along it, and past its end.
        assert_eq!(side_time(&wall, (-500_000, 0), 100_000), None);
        assert_eq!(side_time(&wall, (0, 500_000), 100_000), None);
        assert_eq!(side_time(&wall, (500_000, 1_100_000), 100_000), None);
        // From the other side, it is not a wall to the unit.
        assert!(
            wall_side(
                Point::new(5000, -10_000),
                Point::new(5000, 10_000),
                (9_000_000, 0)
            )
            .is_none()
        );
    }

    #[test]
    fn a_touched_wall_counts_only_for_a_velocity_into_it() {
        // 0.5 mm from the wall, the ground on the left, the wall going up.
        let wall = wall_side(
            Point::new(5000, -10_000),
            Point::new(5000, 10_000),
            (4_999_500, 0),
        )
        .expect("in reach");
        assert!(wall.touching);
        assert_eq!(side_time(&wall, (1, 0), 50_000), Some(0));
        assert_eq!(side_time(&wall, (1_000, 1), 50_000), Some(0));
        assert_eq!(side_time(&wall, (0, 1_000), 50_000), None);
        assert_eq!(side_time(&wall, (-1, 100), 50_000), None);
        // Past the end of it by less than a millimetre still counts.
        let end = wall_side(
            Point::new(5000, 0),
            Point::new(5000, 10_000),
            (4_999_500, -500),
        )
        .expect("in reach");
        assert!(end.touching);
        let far = wall_side(
            Point::new(5000, 0),
            Point::new(5000, 10_000),
            (4_999_500, -2_000),
        )
        .expect("in reach");
        assert!(!far.touching);
        // Two millimetres from the wall is not touching.
        let two = wall_side(
            Point::new(5000, -10_000),
            Point::new(5000, 10_000),
            (4_998_000, 0),
        )
        .expect("in reach");
        assert!(!two.touching);
        assert_eq!(side_time(&two, (1_000, 0), 50_000), Some(8_000));
    }

    #[test]
    fn nothing_near_leaves_the_wish_alone() {
        let mover = mover_at(0, 0, (100_000, 0));
        let settings = AvoidSettings::default();
        let want = Velocity { x: 100_000, y: 7 };
        let far = Neighbour {
            at: (500_000_000, 0),
            velocity: Velocity::ZERO,
            radius: 500,
            weight: 1,
            standing: false,
        };
        let wall = (Point::new(60_000, 0), Point::new(60_000, -3000));
        for (neighbours, walls) in [
            (&[][..], &[][..]),
            (&[far][..], &[][..]),
            (&[][..], &[wall][..]),
        ] {
            let chosen = choose(
                &mover,
                &limits(250_000),
                1,
                Wish::of(want),
                neighbours,
                walls,
                &settings,
            );
            assert_eq!(chosen, want);
        }
    }

    #[test]
    fn a_standing_unit_in_the_way_is_rounded_on_the_right() {
        let mover = mover_at(0, 0, (250_000, 0));
        let settings = AvoidSettings::default();
        let blocker = Neighbour {
            at: (6_000_000, 0),
            velocity: Velocity::ZERO,
            radius: 500,
            weight: 1,
            standing: true,
        };
        let want = Velocity { x: 250_000, y: 0 };
        let chosen = choose(
            &mover,
            &limits(250_000),
            1,
            Wish::of(want),
            &[blocker],
            &[],
            &settings,
        );
        assert_ne!(chosen, want);
        assert!(chosen.y < 0, "passes on the right: {chosen:?}");
        assert!(chosen.speed() <= 250_000);
    }

    /// A unit at rest with a standing unit one diameter ahead, at the very
    /// least that two units can be apart: every velocity with a part toward it
    /// touches it at once, and standing still touches nothing.
    fn held_up(waited: u32, left: u32) -> Velocity {
        let mover = mover_at(0, 0, (0, 0));
        let blocker = Neighbour {
            at: (1_000_000, 0),
            velocity: Velocity::ZERO,
            radius: 500,
            weight: 1,
            standing: true,
        };
        let wish = Wish {
            velocity: Velocity { x: 250_000, y: 0 },
            left,
            waited,
        };
        choose(
            &mover,
            &limits(250_000),
            1,
            wish,
            &[blocker],
            &[],
            &AvoidSettings::default(),
        )
    }

    #[test]
    fn a_unit_held_up_stands_still_at_first_and_goes_round_when_it_has_waited() {
        // Standing still costs 2000 for the velocity not got and nothing
        // else; the quickest way round, a right angle at the top speed, costs
        // 2828 for the same and 750 for the change, so the unit waits.
        assert_eq!(held_up(0, u32::MAX), Velocity::ZERO);
        // After the patience of 20 ticks standing still costs 4000 more than
        // a velocity at the top speed, and the unit goes round, on the right,
        // at the top speed and without any part of its velocity toward the
        // blocker.
        let chosen = held_up(20, u32::MAX);
        assert!(chosen.y < 0 && chosen.x <= 0, "{chosen:?}");
        assert_eq!(chosen.speed() / 1000, 250);
        // At half the patience standing still already costs 2000 more than
        // going at the top speed, and the unit goes round.
        assert!(held_up(10, u32::MAX).y < 0);
    }

    #[test]
    fn a_touch_after_the_unit_would_have_stopped_is_not_counted() {
        let mover = mover_at(0, 0, (250_000, 0));
        let blocker = Neighbour {
            at: (6_000_000, 0),
            velocity: Velocity::ZERO,
            radius: 500,
            weight: 1,
            standing: true,
        };
        let want = Velocity { x: 250_000, y: 0 };
        let go = |left| {
            let wish = Wish {
                velocity: want,
                left,
                waited: 0,
            };
            choose(
                &mover,
                &limits(250_000),
                1,
                wish,
                &[blocker],
                &[],
                &AvoidSettings::default(),
            )
        };
        // The touch is 5 m on, at 20 ticks. A unit with 4.9 m to go stops
        // first and carries on as wanted; one with 5.1 m, or that does not
        // stop, does not.
        assert_eq!(go(4900), want);
        assert_ne!(go(5100), want);
        assert_ne!(go(u32::MAX), want);
    }

    #[test]
    fn a_much_heavier_neighbour_is_not_avoided_and_a_lighter_one_is_not_either_way() {
        let mover = mover_at(0, 0, (250_000, 0));
        let settings = AvoidSettings::default();
        let want = Velocity { x: 250_000, y: 0 };
        let ahead = |weight| Neighbour {
            at: (6_000_000, 0),
            velocity: Velocity { x: -250_000, y: 0 },
            radius: 500,
            weight,
            standing: false,
        };
        // A much lighter unit coming the other way: k = 0, ignored.
        let kept = choose(
            &mover,
            &limits(250_000),
            100,
            Wish::of(want),
            &[ahead(1)],
            &[],
            &settings,
        );
        assert_eq!(kept, want);
        // A much heavier one: all of the avoidance is ours.
        let moved = choose(
            &mover,
            &limits(250_000),
            1,
            Wish::of(want),
            &[ahead(100)],
            &[],
            &settings,
        );
        assert_ne!(moved, want);
    }

    /// A small fixed-seed generator.
    struct Rng(u64);

    impl Rng {
        fn below(&mut self, n: u64) -> u64 {
            self.0 ^= self.0 >> 12;
            self.0 ^= self.0 << 25;
            self.0 ^= self.0 >> 27;
            (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 33) % n
        }

        fn range(&mut self, most: i64) -> i64 {
            self.below(2 * most as u64 + 1) as i64 - most
        }
    }

    #[test]
    fn skipping_samples_that_cannot_win_does_not_change_the_answer() {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
        let mut changed = 0;
        for round in 0..3000 {
            let top = 50_000 + rng.below(300_000) as u32;
            let k = limits(top);
            let angle = Angle(rng.below(1 << 32) as u32);
            let mover = {
                let mut mover = mover_at(
                    rng.range(100_000) as Coord,
                    rng.range(100_000) as Coord,
                    (0, 0),
                );
                mover.velocity = Velocity::of(angle, rng.below(u64::from(top) + 1) as u32);
                mover.heading = angle;
                mover
            };
            let here = mover.exact();
            let want = Velocity::of(
                Angle(rng.below(1 << 32) as u32),
                rng.below(u64::from(top) + 1) as u32,
            );
            let neighbours: Vec<Neighbour> = (0..rng.below(7))
                .map(|_| Neighbour {
                    at: (here.0 + rng.range(9_000_000), here.1 + rng.range(9_000_000)),
                    velocity: Velocity::of(
                        Angle(rng.below(1 << 32) as u32),
                        rng.below(u64::from(top) + 1) as u32,
                    ),
                    radius: 300 + rng.below(700) as Coord,
                    weight: [0, 1, 1, 2, 10, 100][rng.below(6) as usize],
                    standing: rng.below(4) == 0,
                })
                .collect();
            let walls: Vec<(Point, Point)> = (0..rng.below(9))
                .map(|_| {
                    let a = Point::new(
                        (here.0 / 1000) as Coord + rng.range(6000) as Coord,
                        (here.1 / 1000) as Coord + rng.range(6000) as Coord,
                    );
                    let b = Point::new(
                        a.x + rng.range(4000) as Coord,
                        a.y + rng.range(4000) as Coord,
                    );
                    (a, b)
                })
                .collect();
            let settings = AvoidSettings {
                horizon: 10 + rng.below(80) as u32,
                comfort: rng.below(3) as Coord * 200,
                directions: [0, 1, 8, 16, 7][rng.below(5) as usize],
                rings: [0, 1, 2, 3][rng.below(4) as usize],
                refine: rng.below(2) == 0,
                weights: Weights {
                    desired: [0, 2000, 500][rng.below(3) as usize],
                    current: [0, 750, 3000][rng.below(3) as usize],
                    side: [0, 750][rng.below(2) as usize],
                    impact: [0, 2500, 9000][rng.below(3) as usize],
                    restless: [0, 4000, 20_000][rng.below(3) as usize],
                },
                patience: [0, 5, 20][rng.below(3) as usize],
            };
            let problem = Problem {
                me: &mover,
                limits: &k,
                weight: [0, 1, 5, 100][rng.below(4) as usize],
                want,
                pace: want,
                left: [u32::MAX, 0, 300, 5000][rng.below(4) as usize],
                waited: rng.below(30) as u32,
                neighbours: &neighbours,
                walls: &walls,
                settings: &settings,
            };
            let quick = search(&problem, true);
            let slow = search(&problem, false);
            assert_eq!(quick, slow, "round {round}");
            assert!(quick.speed() <= top.max(want.speed()));
            changed += usize::from(quick != want);
        }
        // Enough of the rounds had something to avoid.
        assert!(changed > 500, "{changed}");
    }

    #[test]
    fn the_nearest_walls_are_kept_in_order() {
        let wall = |x: i32| (Point::new(x, -500), Point::new(x, 500));
        let walls: Vec<_> = [9000, 1000, 7000, -2000, 3000, 5000, -1000]
            .into_iter()
            .map(wall)
            .collect();
        let mut kept = Vec::new();
        nearest_walls(Point::new(0, 0), &walls, 3, &mut kept);
        assert_eq!(kept, [walls[1], walls[3], walls[6]]);
        nearest_walls(Point::new(0, 0), &walls, 7, &mut kept);
        assert_eq!(kept, walls);
        nearest_walls(Point::new(0, 0), &walls, 0, &mut kept);
        assert!(kept.is_empty());
        // Equal distances keep the earlier wall.
        let equal = [wall(2000), wall(-2000), wall(2000)];
        nearest_walls(Point::new(0, 0), &equal, 2, &mut kept);
        assert_eq!(kept, [equal[0], equal[1]]);
    }
}
