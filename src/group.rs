//! Groups: spots for a group of units at its goal, which unit takes which
//! spot, and the route a member of a group follows.
//!
//! A group moves at one speed, the slowest member's, and each member ends on
//! a spot of its own at the goal. It keeps no shape on the way. This is
//! Pottinger's coordinated movement ("Coordinated Unit Movement" and
//! "Implementing Coordinated Movement", Game Developer, January and February
//! 1999): units that are told to go together share the speed of the slowest,
//! so that they arrive together, and each is given a slot of its own at the
//! goal, so that they do not all try to stand on one point.
//!
//! - [`NavMesh::spots_round`] finds the spots: a square lattice round the
//!   goal, on ground the group can reach and can see from the goal. Where one
//!   surface passes over another, find the centre by its height with
//!   [`NavMesh::nearest_reachable_at`] and take the spots round it with
//!   [`NavMesh::spots_round_at`]. The spots are made from the mesh alone; to
//!   keep them off units that stand, use
//!   [`NavMesh::spots_round_where`] or [`NavMesh::spots_round_at_where`] with
//!   [`Crowd::taken`](crate::Crowd::taken).
//! - [`assign`] says which unit takes which spot, so that the units walk the
//!   least in all and no two walks cross. It is the Hungarian method (Kuhn,
//!   "The Hungarian Method for the Assignment Problem", Naval Research
//!   Logistics Quarterly, 1955; Munkres, "Algorithms for the Assignment and
//!   Transportation Problems", Journal of the Society for Industrial and
//!   Applied Mathematics, 1957) on walks measured in micrometres, in the
//!   form with potentials that takes `O(n² · m)` steps for `n` units and `m`
//!   spots.
//! - [`Crowd::move_group`](crate::Crowd::move_group) moves the units: one
//!   route for all of them, the slowest member's top speed, and an end on
//!   each member's own spot. The crowd keeps the group until every member
//!   has arrived and then says so with [`Event::GroupArrived`](crate::Event).
//!   [`Crowd::move_group_by_layer`](crate::Crowd::move_group_by_layer) is the
//!   same group for units of more than one class, each class on its own
//!   mesh: a route for each layer, in place of one route.
//!
//! What stays the game's: choosing the goal, planning the route (from near
//! the members to the goal; for each layer, in a group of more than one
//! class), and what to do with a member that reports
//! [`Stalled`](crate::Event::Stalled) or [`NeedsRoute`](crate::Event::NeedsRoute).

use std::ops::{Add, Sub};

use crate::follow::Follow;
use crate::geom::{COORD_LIMIT, Coord, Point, cross};
use crate::mesh::{CONVEX_SLACK, Location, NavMesh};
use crate::path::Path;

/// How far from the goal, in millimetres, [`NavMesh::spots_round`] looks for
/// ground the group can reach to put the centre of its spots on.
const CENTRE_REACH: Coord = 100_000;

/// How many lattice steps from the centre [`NavMesh::spots_round`] looks for
/// spots: a disc of about 3,200 places.
const MOST_RINGS: i64 = 32;

/// Names a group in a [`Crowd`](crate::Crowd). Ids are handed out in order
/// and never reused.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct GroupId(pub(crate) u32);

impl GroupId {
    /// The number of the id: the first group made in a crowd is 0.
    pub const fn index(self) -> u32 {
        self.0
    }
}

impl NavMesh {
    /// Spots for a group that comes from `from` to stand round `goal`: up to
    /// `count` of them, on ground the group can reach, at least `spacing`
    /// millimetres apart, the nearest to the goal first. A `spacing` below 1
    /// is taken as 1.
    ///
    /// The *centre* is the point of ordinary ground nearest to `goal` that a
    /// unit at `from` can reach ([`nearest_reachable`](NavMesh::nearest_reachable)),
    /// within 100 m. A goal on ground to be avoided, in a wall, or on ground
    /// the group cannot get to, gets the centre on the nearest ground that it
    /// can. If there is none, or `from` is off the mesh, there are no spots.
    /// Where one surface passes over another at the goal, the centre is on
    /// the one with the lowest id, whatever surface the caller means: on a mesh
    /// with heights, find the centre with
    /// [`nearest_reachable_at`](NavMesh::nearest_reachable_at) and take the
    /// spots round it with [`spots_round_at`](NavMesh::spots_round_at).
    ///
    /// The spots are places on a square lattice of side `spacing` through the
    /// centre, taken in order of their distance from it: the squares of the
    /// lattice steps first, then the vertical step, then the horizontal one,
    /// so the order is exact and always the same. A place is kept if it is on
    /// ordinary ground, not blocked and not avoided, that is joined to the
    /// centre, and the centre has it in [`line_of_sight`](NavMesh::line_of_sight),
    /// so that no spot is round a wall from the goal. The first spot is the
    /// centre itself, unless the centre lies a rounding outside the ground it
    /// was moved onto, as a point moved onto a slanted edge can: then the
    /// first spot is the nearest place of the lattice that is on the ground.
    ///
    /// The search stops at `count` spots, or at 32 lattice steps from the
    /// centre, so a goal in a pocket of ground that has room for fewer spots
    /// than `count`, or a `count` of more than about 3,000, gets fewer.
    ///
    /// The cost is a line of sight for each place looked at, so a group on
    /// open ground costs about what a route query does for each unit.
    pub fn spots_round(
        &self,
        from: Location,
        goal: Point,
        count: usize,
        spacing: Coord,
    ) -> Vec<Location> {
        self.spots_round_where(from, goal, count, spacing, |_| true)
    }

    /// [`spots_round`](NavMesh::spots_round), keeping a place only if `keep`
    /// takes it too. It gives a group spots that keep off units that stand,
    /// with [`Crowd::taken`](crate::Crowd::taken), or off whatever else the
    /// game knows of.
    ///
    /// The centre, the lattice, its order, the sight from the centre and the
    /// limit of 32 lattice steps are those of `spots_round`. The centre stays
    /// where it is whether or not `keep` takes it, so the centre, and a route
    /// that ends at it, can be on a place that `keep` refuses; the first spot
    /// is the centre only if `keep` takes it. `keep` is asked once for each
    /// lattice place that passes the other tests, in lattice order, until
    /// `count` places are kept, and not at all if there is no centre. Where it
    /// refuses places the search goes further out, so the spots can lie further
    /// from the goal, and there can be fewer than `count`, where [`assign`]
    /// needs one for each unit. In a lockstep match `keep` must answer the same
    /// on every machine.
    pub fn spots_round_where(
        &self,
        from: Location,
        goal: Point,
        count: usize,
        spacing: Coord,
        keep: impl FnMut(Location) -> bool,
    ) -> Vec<Location> {
        if count == 0 {
            return Vec::new();
        }
        let Some(centre) = self.nearest_reachable(from, goal, CENTRE_REACH) else {
            return Vec::new();
        };
        self.spots_round_at_where(centre, count, spacing, keep)
    }

    /// Spots round a `centre` that the caller has found: the part of
    /// [`spots_round`](NavMesh::spots_round) that comes after the centre. Up to
    /// `count` of them, at least `spacing` millimetres apart, the nearest to
    /// the centre first. A `spacing` below 1 is taken as 1. The places, their
    /// order, and the limits of `count` and of 32 lattice steps from the
    /// centre are those of `spots_round`. The first spot is the centre itself,
    /// unless the centre lies a rounding outside the ground it names, as a point
    /// moved onto a slanted edge can: then it is the nearest place of the
    /// lattice that is on the ground.
    ///
    /// Use it where one surface passes over another, such as a platform over a
    /// plaza, and the group is to stand on the platform. On a mesh with heights,
    /// find the centre with `nearest_reachable_at(from, goal, height, reach)`
    /// ([`nearest_reachable_at`](NavMesh::nearest_reachable_at)), which gives
    /// ordinary ground that the group can reach, on the surface nearest to
    /// `height`. The spots follow the centre's own
    /// surface, because the places are found by
    /// [`line_of_sight`](NavMesh::line_of_sight), which walks from the
    /// centre's polygon, and so do not jump to a surface that passes over or
    /// under it.
    ///
    /// The centre is taken as given, so it is the caller's care that it is
    /// ground the group can reach. A centre that is on no ground, under a
    /// blocking obstacle or on a polygon the mesh does not have, gives no
    /// spots.
    ///
    /// To keep the spots off units that stand, use
    /// [`spots_round_at_where`](NavMesh::spots_round_at_where).
    pub fn spots_round_at(&self, centre: Location, count: usize, spacing: Coord) -> Vec<Location> {
        self.spots_round_at_where(centre, count, spacing, |_| true)
    }

    /// [`spots_round_at`](NavMesh::spots_round_at), keeping a place only if
    /// `keep` takes it too: what [`spots_round_where`](NavMesh::spots_round_where)
    /// is to [`spots_round`](NavMesh::spots_round). Use it with a centre that
    /// the caller has found, and [`Crowd::taken`](crate::Crowd::taken) to keep
    /// off units that stand. `keep` is asked once for each lattice place that
    /// passes the other tests, in lattice order, until `count` places are kept,
    /// the centre first; a centre that `keep` refuses stays the centre, and is
    /// not a spot.
    pub fn spots_round_at_where(
        &self,
        centre: Location,
        count: usize,
        spacing: Coord,
        mut keep: impl FnMut(Location) -> bool,
    ) -> Vec<Location> {
        let mut spots = Vec::new();
        if count == 0 || self.piece_in(centre.poly.index(), centre.point).is_none() {
            return spots;
        }
        let step = i64::from(spacing.max(1));
        spots.reserve(count.min(256));

        // The lattice steps `(i, j)` that are `radius` steps from the centre
        // and no nearer than the ring before, so that the places are taken a
        // ring at a time without working out the whole disc first. A ring is
        // put in order by the squared distance, then `j`, then `i`.
        let mut ring: Vec<(i64, i64, i64)> = Vec::new();
        for radius in 0..=MOST_RINGS {
            ring.clear();
            let outer = radius * radius;
            // The ring before holds the steps with `i * i + j * j` up to this
            // (none, for the first ring).
            let inner = if radius == 0 {
                -1
            } else {
                (radius - 1) * (radius - 1)
            };
            for j in -radius..=radius {
                let far = (outer - j * j).isqrt();
                let near = if inner < j * j {
                    0
                } else {
                    (inner - j * j).isqrt() + 1
                };
                for i in near..=far {
                    ring.push((i * i + j * j, j, i));
                    if i != 0 {
                        ring.push((i * i + j * j, j, -i));
                    }
                }
            }
            ring.sort_unstable();
            for &(_, j, i) in &ring {
                let (x, y) = (
                    i64::from(centre.point.x) + i * step,
                    i64::from(centre.point.y) + j * step,
                );
                let limit = i64::from(COORD_LIMIT);
                if x.abs() > limit || y.abs() > limit {
                    continue;
                }
                if let Some(spot) = self.line_of_sight(centre, Point::new(x as Coord, y as Coord))
                    && keep(spot)
                {
                    spots.push(spot);
                    if spots.len() == count {
                        return spots;
                    }
                }
            }
        }
        spots
    }
}

/// Which unit takes which spot: for each unit, by index, the index of the
/// spot it walks to. The spots are all different. There must be a spot for
/// every unit; spots left over go unused.
///
/// The units walk the least in all, each walk measured as a straight line in
/// micrometres, rounded down, and no two of the walks cross. Of several
/// answers with equal totals the method takes one that depends on the order of
/// its steps. It is always the same one for the same points in the same order,
/// but it does not always give the lower spot to the unit with the lower
/// index. The answer depends only on the points and their order.
///
/// # Method
///
/// The Hungarian method of Kuhn (1955) and Munkres (1957), in the form that
/// keeps a potential for each unit and each spot and takes the units one at a
/// time, finds the assignment with the least total of the rounded walks,
/// taking the units in index order and the lowest spot index first among
/// equal ways. It counts in 32 bits where the walks differ by less than about
/// 536 m, and in 64 bits otherwise, with the same answer either way. A walk is
/// a whole number of micrometres rounded down, so two assignments whose true
/// totals differ by less than that can be told apart wrongly, and the answer
/// can have two walks that cross while swapping their ends shortens the true
/// total by a few nanometres. A last pass takes care of that: while two walks
/// cross, it swaps their spots.
///
/// Two walks cross when they have a point in common and swapping the spots
/// makes the true total strictly shorter. Walks that cross in one point,
/// inside both, always satisfy that. Where they only touch (an end of one is
/// on the other) or lie along each other, they may not, and are left alone
/// when swapping makes no difference: units that stand on each other's route,
/// all in a line, say. Every swap makes the true Euclidean total strictly
/// shorter, and there are finitely many assignments, so the pass ends; after
/// it the answer is within `n` micrometres of the shortest there is.
///
/// # Cost
///
/// `O(n² · m)` time for `n` units and `m` spots, and `O(n · m)` memory for
/// the walks: 8 bytes for each, and 4 more while they are searched in 32 bits.
/// On an Apple M3, in a release build, 50 units take about 0.05 ms, 200 about
/// 1.4 ms and 400 about 9 ms (see the timing example). The cost grows about as
/// the cube of the size of the group. A thousand units, measured once, take
/// about 0.12 s, more than two ticks at 20 a second, so a group of that size
/// is better shared out in parts. Where some walks are more than about 536 m
/// longer than others, the search counts in 64 bits and takes about 1.5 to 1.8
/// times as long.
///
/// # Panics
///
/// If there are fewer spots than units. Coordinates must be within
/// [`COORD_LIMIT`], as everywhere in the crate.
pub fn assign(units: &[Point], spots: &[Point]) -> Vec<usize> {
    let (n, m) = (units.len(), spots.len());
    assert!(
        m >= n,
        "assign needs a spot for every unit, but was given {n} units and {m} spots"
    );
    let mut cost = Vec::with_capacity(n * m);
    for &unit in units {
        cost.extend(spots.iter().map(|&spot| walk(unit, spot)));
    }
    let mut spot_of = least_total(n, m, &cost);
    uncross(units, spots, &mut spot_of);
    spot_of
}

/// The length of the walk from `a` to `b`, in micrometres, rounded down.
fn walk(a: Point, b: Point) -> i64 {
    let (dx, dy) = (
        i64::from(b.x) - i64::from(a.x),
        i64::from(b.y) - i64::from(a.y),
    );
    // The squares are at most 2^64 together, so times 10^6 they are below
    // 2^85; the root is below 2^43.
    let squared = (i128::from(dx) * i128::from(dx) + i128::from(dy) * i128::from(dy)) as u128;
    (squared * 1_000_000).isqrt() as i64
}

/// Costs that differ by less than this are searched in 32 bits (see
/// [`least_total`]): walks, in micrometres, that differ by less than about
/// 536 m.
const NARROW: i64 = 1 << 29;

/// The assignment of `n` units to `m >= n` spots with the least total of
/// `cost`, where `cost[unit * m + spot]` is the cost of that unit taking that
/// spot. Returns the spot of each unit. Where several assignments have the
/// least total, which of them it gives depends on the order of its steps and
/// on nothing else, so it is the same for the same matrix.
///
/// It takes costs from 0 to `i64::MAX / 3`. That is more than 2^61, the
/// greatest squared distance in square millimetres between two points in
/// range. Where the largest cost less the smallest is below `NARROW` it counts
/// in 32 bits, and the compiler can then try several spots at a time.
///
/// # Method
///
/// The Hungarian method in the form with potentials (Kuhn 1955, Munkres 1957),
/// as a shortest augmenting path for one unit after another. A unit's search
/// settles spots in order of their distance from the unit, the lowest index
/// first among equals, until it settles a free one. Then the potentials take
/// what the search found, all at once, and the spots on the way to the free
/// one pass along.
///
/// # Why the answers are those of the textbook form
///
/// The textbook form, which the tests keep as a reference, changes potentials
/// and reaches after each spot it settles, by the distance `d` that the search
/// moved on. Here they stay as they were, and a reach holds the textbook's
/// reach plus every `d` so far. Each comparison is between two reaches of one
/// step, or between a new way and a reach in one step, so the same number is
/// added to both sides and the outcome is the same. At the end of the search a
/// settled spot, and the unit that held it, take in one go the `d` that came
/// after the spot was settled, so the potentials are the same too.
///
/// The 32-bit search works on the costs less the smallest of them, which
/// changes no outcome either. A way goes from unit to spot to unit and so on,
/// adding a cost on the way out and taking one off on the way back, so it adds
/// one cost more than it takes off. So every reach of a search is lower by
/// what was taken from the costs, and so is the potential of each unit that
/// has been placed, while the potentials of the spots are as they were.
///
/// # No overflow
///
/// Let the costs searched be from 0 to `c`. The potential `u` of a unit and
/// `v` of a spot add up to no more than the cost between them, and to just that
/// for a unit and the spot it holds; `u >= 0` and `v <= 0`; and a free spot
/// has `v = 0`, as only a settled spot loses potential, and a settled spot is
/// held from then on. While a unit is being placed some spot is free, so
/// `u <= c`, and then `v >= -c`, by the unit that holds the spot. A search goes
/// no further than `c`, the cost of the unit's own step to a free spot. So a
/// way tried, `(cost - v) + (distance - u)`, is from 0 to `3c`, its first part
/// from 0 to `2c` and its second from `-c` to `c`. `3c` is below the greatest
/// value of `i32` for `c < NARROW`, and below that of `i64` for
/// `c <= i64::MAX / 3`.
pub(crate) fn least_total(n: usize, m: usize, cost: &[i64]) -> Vec<usize> {
    debug_assert!(n <= m && cost.len() == n * m);
    let smallest = cost.iter().copied().min().unwrap_or(0);
    let largest = cost.iter().copied().max().unwrap_or(0);
    debug_assert!(smallest >= 0 && largest <= i64::MAX / 3);
    match narrowed(cost, smallest, largest) {
        Some(cost) => search(n, m, &cost),
        None => search(n, m, cost),
    }
}

/// Every cost of `cost` less `smallest`, its smallest, as an `i32`, or `None`
/// where `largest`, its largest, is [`NARROW`] or more above the smallest.
fn narrowed(cost: &[i64], smallest: i64, largest: i64) -> Option<Vec<i32>> {
    (largest - smallest < NARROW).then(|| cost.iter().map(|&c| (c - smallest) as i32).collect())
}

/// The integers that [`search`] counts in: `i32` or `i64`.
trait Count: Copy + Default + Ord + Add<Output = Self> + Sub<Output = Self> {
    /// The reach of a spot before any way to it is tried: above every way.
    const FAR: Self;
    /// What marks the reach of a settled spot: below every way, so that no way
    /// replaces it, and above every other value when read without a sign.
    const SETTLED: Self;
    /// The integer of the same width without a sign.
    type Bits: Copy + Ord;
    /// The bits of the value read without a sign. The least of these over the
    /// reaches is the least reach of a spot that is not settled.
    fn bits(self) -> Self::Bits;
}

impl Count for i32 {
    const FAR: Self = i32::MAX;
    const SETTLED: Self = -1;
    type Bits = u32;
    fn bits(self) -> u32 {
        self.cast_unsigned()
    }
}

impl Count for i64 {
    const FAR: Self = i64::MAX;
    const SETTLED: Self = -1;
    type Bits = u64;
    fn bits(self) -> u64 {
        self.cast_unsigned()
    }
}

/// The search of [`least_total`], on costs from 0 up, counted in `T`.
fn search<T: Count>(n: usize, m: usize, cost: &[T]) -> Vec<usize> {
    let mut unit_potential = vec![T::default(); n];
    let mut spot_potential = vec![T::default(); m];
    // The unit now holding each spot.
    let mut holder: Vec<Option<usize>> = vec![None; m];
    // For the search of one unit: the shortest way found to each spot, or
    // `SETTLED`; and the spots settled, in order, each with the unit that holds
    // it and its distance.
    let mut reach = vec![T::FAR; m];
    let mut settled: Vec<(usize, usize, T)> = Vec::with_capacity(n);

    for unit in 0..n {
        reach.fill(T::FAR);
        settled.clear();
        let (mut current, mut distance) = (unit, T::default());
        let end = loop {
            // Try the ways through `current`. There is no branch here, so that
            // the compiler can take several spots at a time.
            let row = &cost[current * m..][..m];
            let base = distance - unit_potential[current];
            let mut low = T::FAR.bits();
            for ((&cost, &potential), reach) in row.iter().zip(&spot_potential).zip(&mut reach) {
                *reach = (cost - potential + base).min(*reach);
                low = low.min(reach.bits());
            }
            // The nearest spot not settled, the lowest index among equals.
            let next = first(&reach, low);
            distance = reach[next];
            let Some(held_by) = holder[next] else {
                break next;
            };
            settled.push((next, held_by, distance));
            reach[next] = T::SETTLED;
            current = held_by;
        };
        // Make room along the path found: each spot on it passes to the unit
        // that held the spot before it. That is the unit of the first step that
        // came as near to the spot as any did, since only a shorter way takes
        // the place of one found before; the first step of all is the new
        // unit's own. It is looked up here, for the few spots of the path, so
        // that the loop above does not have to note it for every spot.
        let (mut spot, mut length, mut steps) = (end, distance, settled.len());
        while cost[unit * m + spot] - spot_potential[spot] != length {
            let step = settled[..steps]
                .iter()
                .position(|&(_, held_by, at)| {
                    let base = at - unit_potential[held_by];
                    cost[held_by * m + spot] - spot_potential[spot] + base == length
                })
                .expect("some step came that near");
            let (before, held_by, at) = settled[step];
            holder[spot] = Some(held_by);
            (spot, length, steps) = (before, at, step);
        }
        holder[spot] = Some(unit);
        // The unit had no potential. A settled spot and its holder take what
        // the search moved on after the spot was settled.
        unit_potential[unit] = distance;
        for &(spot, held_by, at) in &settled {
            unit_potential[held_by] = unit_potential[held_by] + (distance - at);
            spot_potential[spot] = spot_potential[spot] - (distance - at);
        }
    }
    let mut spot_of = vec![0; n];
    for (spot, &held_by) in holder.iter().enumerate() {
        if let Some(unit) = held_by {
            spot_of[unit] = spot;
        }
    }
    spot_of
}

/// The first place in `reach` whose bits are `low`. Sixteen places are looked
/// at together until one of them has it, so that the compiler can take several
/// at a time.
fn first<T: Count>(reach: &[T], low: T::Bits) -> usize {
    let mut at = 0;
    for places in reach.as_chunks::<16>().0 {
        if places
            .iter()
            .fold(false, |found, way| found | (way.bits() == low))
        {
            break;
        }
        at += 16;
    }
    let found = reach[at..].iter().position(|way| way.bits() == low);
    at + found.expect("there are at least as many spots as units, so one is not settled")
}

/// Swaps the spots of any two units whose walks cross, until none do. Each
/// swap makes the total of the true lengths strictly shorter, so this ends;
/// see [`assign`].
fn uncross(units: &[Point], spots: &[Point], spot_of: &mut [usize]) {
    let n = units.len();
    loop {
        let mut swapped = false;
        for a in 0..n {
            for b in a + 1..n {
                let ((u, s), (v, t)) =
                    ((units[a], spots[spot_of[a]]), (units[b], spots[spot_of[b]]));
                if swapping_is_shorter(u, s, v, t) {
                    spot_of.swap(a, b);
                    swapped = true;
                }
            }
        }
        if !swapped {
            return;
        }
    }
}

/// Whether the walks `u` to `s` and `v` to `t`, if they have a point in
/// common, are strictly shorter for swapping their ends, so that the walks
/// are `u` to `t` and `v` to `s`. Exact: it takes no roots.
///
/// Let `x` be a point on both walks. Then the two walks are together
/// `|ux| + |xs| + |vx| + |xt|`, and the triangle inequality gives
/// `|ut| <= |ux| + |xt|` and `|vs| <= |vx| + |xs|`, so the swapped walks are
/// never longer. They are as long only if both inequalities are equalities,
/// which they are exactly when `x` is on the walk from `u` to `t` and on the
/// walk from `v` to `s`. The same holds for every `x` the two walks share,
/// since the difference in length does not depend on which.
///
/// - If the walks cross at a point inside both, that point is on the line of
///   each and on the line from `u` to `t` only if `t` is on the line of the
///   first walk too, which puts `t` at the crossing, and it is an end of the
///   second walk, not inside it. So the swap is strictly shorter.
/// - Otherwise, if they have a point in common, an end of one is on the
///   other (two walks along each other have ends inside each other), and
///   that end serves as `x`.
fn swapping_is_shorter(u: Point, s: Point, v: Point, t: Point) -> bool {
    // Walks whose boxes do not meet have no point in common.
    if u.x.min(s.x) > v.x.max(t.x)
        || v.x.min(t.x) > u.x.max(s.x)
        || u.y.min(s.y) > v.y.max(t.y)
        || v.y.min(t.y) > u.y.max(s.y)
    {
        return false;
    }
    let side = |a: Point, b: Point, p: Point| cross(a, b, p).signum();
    if side(u, s, v) * side(u, s, t) < 0 && side(v, t, u) * side(v, t, s) < 0 {
        return true;
    }
    [u, s, v, t]
        .into_iter()
        .find(|&x| on_walk(u, s, x) && on_walk(v, t, x))
        .is_some_and(|x| !(on_walk(u, t, x) && on_walk(v, s, x)))
}

/// Whether `p` is on the straight walk from `a` to `b`, ends included.
fn on_walk(a: Point, b: Point, p: Point) -> bool {
    cross(a, b, p) == 0
        && (a.x.min(b.x)..=a.x.max(b.x)).contains(&p.x)
        && (a.y.min(b.y)..=a.y.max(b.y)).contains(&p.y)
}

/// The route one member of a group follows, from where it stands: its own
/// place, then the points of `route` after the first, and last its own `spot`.
/// The route's last point is the goal, so the member goes to the goal and on
/// to its spot; a [`Follow`] skips the goal once the spot is in sight, which
/// is how the members of a group fan out to their spots and do not all pass
/// through the goal.
///
/// A member that cannot see the second point of `route` from where it stands
/// first walks to the start of the route, by [`find_path_between`](NavMesh::find_path_between):
/// the points of that route come before the rest. If there is no route to the
/// start, the member heads for the second point as it is, and its [`Follow`]
/// says what is wrong. A route of one point is a goal at the start, and its
/// second point is itself.
///
/// The start is a place on `mesh`: in the first polygon of the route's
/// corridor if the start is in that polygon on `mesh`, and otherwise the
/// nearest ground of `mesh` within [`CONVEX_SLACK`]. A route found on another
/// mesh names that mesh's polygons, and the same id on this one can be other
/// ground: it is what a group of two classes sent with one route gets.
///
/// A member that can see the second point, but not as a follower sees (see
/// [`Follow::update`]: the straight walk steps onto ground that costs more than
/// the ground it steps from, as when a cost area lies across it), would undo
/// the route's choice by walking straight to it, as the route goes round such
/// ground where that is cheaper. It gets a route of its own to the second point
/// instead, by `find_path_between` too, and the rest of the route from there
/// on; if there is none it heads straight for the second point as it is. A
/// member that stands inside a cost area, with no ground that costs more
/// between it and the second point, sees the second point as a follower does
/// and heads straight for it, as it does with no cost area on the mesh; and no
/// member is sent to the start of the route for standing on dear ground, which
/// would crowd the members onto one point. With no cost area on the mesh the
/// own-route case never comes up.
///
/// A route that has heights (see [`Path::heights`]), on a mesh that has heights,
/// gives a member that keeps its level, made with [`Follow::through_at`]: the
/// member's own place at the height of the ground it stands on, the points of
/// the route at the route's heights, and the spot at the height of the ground of
/// the spot's polygon (at the height of the route's last point if the spot's
/// polygon is not one of this mesh's). A route of its own to the start or to the
/// second point brings its own heights. The two sights above go to the level of
/// the point they look at, with `gap` as the level gap (see
/// [`FollowSettings::level_gap`](crate::FollowSettings::level_gap)): a member on
/// the plaza does not take the platform over it to be the second point in
/// sight. A route with no heights, or a mesh with none, gives the member of
/// before, judged by the plan, and nothing here reads a height.
pub(crate) fn member_route(
    mesh: &NavMesh,
    at: Location,
    route: &Path,
    spot: Location,
    gap: Coord,
) -> Follow {
    // A height for each point of the route, a mesh that has heights, and a
    // member that is on one of its polygons.
    let levels = mesh.has_heights()
        && !route.heights.is_empty()
        && route.heights.len() == route.points.len()
        && at.poly.index() < mesh.polygon_count();
    let mut points = vec![at.point];
    let mut heights = if levels {
        vec![mesh.height_at(at)]
    } else {
        Vec::new()
    };
    // The second point of the route, or its only one.
    let index = usize::from(route.points.len() > 1);
    if let Some(&ahead) = route.points.get(index) {
        // The level of `ahead`, for the sights that go to it.
        let level = levels.then(|| route.heights[index]);
        let sight = match level {
            Some(height) => mesh.line_of_sight_at(at, ahead, height, gap),
            None => mesh.line_of_sight(at, ahead),
        };
        let no_dearer = || match level {
            Some(height) => mesh.sight_no_dearer_at(at, ahead, height, gap),
            None => mesh.sight_no_dearer(at, ahead),
        };
        match sight {
            None => {
                let start = route.points[0];
                // The route's first polygon is a polygon of the mesh it was
                // found on, which may not be this one: it is used only if the
                // start is in it on this mesh, and otherwise the start is
                // found here.
                let there = route
                    .corridor
                    .first()
                    .filter(|&&poly| {
                        poly.index() < mesh.polygon_count() && mesh.contains(poly, start)
                    })
                    .map(|&poly| Location { poly, point: start })
                    .or_else(|| mesh.nearest(start, CONVEX_SLACK as Coord));
                if let Some(path) = there.and_then(|there| mesh.find_path_between(at, there)) {
                    points = path.points;
                    if levels {
                        heights = path.heights;
                    }
                }
            }
            // The way is clear, and the second point is where the sight
            // arrives, but the way steps up onto ground that costs more than
            // the ground it leaves.
            Some(there) if no_dearer().is_none() => {
                if let Some(path) = mesh.find_path_between(at, there) {
                    points = path.points;
                    if levels {
                        heights = path.heights;
                    }
                }
            }
            Some(_) => {}
        }
        // The route's points after the first, or its only point.
        points.extend_from_slice(&route.points[index..]);
        if levels {
            heights.extend_from_slice(&route.heights[index..]);
        }
    }
    points.push(spot.point);
    if !levels {
        points.dedup();
        return Follow::through(points);
    }
    heights.push(if spot.poly.index() < mesh.polygon_count() {
        mesh.height_at(spot)
    } else {
        route.heights[route.heights.len() - 1]
    });
    // A place is a point and a height: two in a row that are at one point on
    // another level are two places.
    let (mut kept_points, mut kept_heights) = (Vec::new(), Vec::new());
    for (&point, &height) in points.iter().zip(&heights) {
        if kept_points.last() != Some(&point) || kept_heights.last() != Some(&height) {
            kept_points.push(point);
            kept_heights.push(height);
        }
    }
    Follow::through_at(kept_points, kept_heights)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::follow::FollowSettings;
    use crate::live::ObstacleKind;
    use crate::mesh::PolyId;

    fn p(x: Coord, y: Coord) -> Point {
        Point::new(x, y)
    }

    /// [`super::member_route`] for a spot given as a point, with the default
    /// level gap: every mesh here has no heights, so the polygon of the spot is
    /// not read.
    fn member_route(mesh: &NavMesh, at: Location, route: &Path, spot: Point) -> Follow {
        let spot = Location {
            poly: PolyId(0),
            point: spot,
        };
        super::member_route(mesh, at, route, spot, FollowSettings::default().level_gap)
    }

    /// A 100 m square of ground in one polygon, with a 10 m square in the middle
    /// of it that costs `cost` (nothing laid if it is 1000), and with a wall
    /// laid 40 m to the right of the middle if `wall` is set: from 40 m to 60 m
    /// up, a metre wide.
    fn field(cost: u16, wall: bool) -> NavMesh {
        let side = 100_000;
        let corners = [p(0, 0), p(side, 0), p(side, side), p(0, side)];
        let mut mesh = NavMesh::from_polygons(&corners, &[[0, 1, 2, 3]]).unwrap();
        let shape = |x0, y0, x1, y1| [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
        if cost > 1000 {
            let area = shape(45_000, 45_000, 55_000, 55_000);
            mesh.add_obstacle(&area, ObstacleKind::Costly(cost))
                .unwrap();
        }
        if wall {
            let wall = shape(85_000, 40_000, 86_000, 60_000);
            mesh.add_obstacle(&wall, ObstacleKind::Blocked).unwrap();
        }
        mesh
    }

    fn standing(mesh: &NavMesh, q: Point) -> Location {
        mesh.nearest(q, 0).unwrap()
    }

    /// Whether any of the legs of `points` goes more than 2 mm inside the area
    /// of `field`, sampled every 50 mm.
    fn crosses_the_area(points: &[Point]) -> bool {
        let inside = |q: Point| {
            let depth = (q.x - 45_000)
                .min(55_000 - q.x)
                .min(q.y - 45_000)
                .min(55_000 - q.y);
            depth > 2
        };
        points.windows(2).any(|leg| {
            let steps = (crate::geom::dist(leg[0], leg[1]) / 50).max(1);
            (0..=steps).any(|k| {
                let along = |a: Coord, b: Coord| a + (i64::from(b - a) * k / steps) as Coord;
                inside(p(along(leg[0].x, leg[1].x), along(leg[0].y, leg[1].y)))
            })
        })
    }

    #[test]
    fn a_member_that_sees_the_second_point_over_ordinary_ground_heads_straight_for_it() {
        for cost in [1000, 5000] {
            let mesh = field(cost, false);
            let route = mesh
                .find_path(p(20_000, 50_000), p(80_000, 50_000), 0)
                .unwrap();
            // On the same side of the area as the route's second point.
            let ahead = route.points[1];
            let here = p(20_000, if cost == 1000 { 40_000 } else { ahead.y });
            let spot = p(81_000, 50_000);
            let follow = member_route(&mesh, standing(&mesh, here), &route, spot);
            let mut expected = vec![here];
            expected.extend_from_slice(&route.points[1..]);
            expected.push(spot);
            assert_eq!(follow.points(), expected, "cost {cost}");
        }
    }

    #[test]
    fn a_member_that_sees_the_second_point_across_a_cost_area_goes_round_it() {
        let mesh = field(5000, false);
        let route = mesh
            .find_path(p(20_000, 50_000), p(80_000, 50_000), 0)
            .unwrap();
        let (ahead, spot) = (route.points[1], p(81_000, 50_000));
        assert_eq!(route.points.len(), 4);
        // The other side of the area from the route: the straight walk is
        // clear, and goes through the area.
        let here = p(50_000, 50_000 + 2 * (50_000 - ahead.y));
        let at = standing(&mesh, here);
        assert!(mesh.line_of_sight(at, ahead).is_some());
        assert!(crosses_the_area(&[here, ahead]));

        let follow = member_route(&mesh, at, &route, spot);
        let points = follow.points();
        assert_eq!(points[0], here);
        assert_eq!(points[points.len() - 1], spot);
        // The group's route from the second point on, whole.
        assert_eq!(
            &points[points.len() - 4..],
            [ahead, route.points[2], route.points[3], spot]
        );
        // Its own way to the second point goes round, by a corner of the area.
        assert!(points.len() > 5, "{points:?}");
        assert!(!crosses_the_area(points), "{points:?}");
    }

    #[test]
    fn a_member_on_dear_ground_heads_straight_out_over_ground_no_dearer() {
        let mesh = field(5000, false);
        // The route is the first unit's, from inside the area to beyond it.
        let start = p(46_000, 50_000);
        let route = mesh.find_path(start, p(80_000, 50_000), 0).unwrap();
        let spot = p(81_000, 50_000);
        for here in [
            p(50_000, 46_000),
            p(50_000, 54_000),
            p(53_000, 50_000),
            start,
        ] {
            let at = standing(&mesh, here);
            assert_eq!(mesh.cost_at(at), Some(5000));
            let follow = member_route(&mesh, at, &route, spot);
            let points = follow.points();
            assert_eq!(points[0], here);
            assert_eq!(points[points.len() - 1], spot);
            // It is not sent to the start of the route, and there is no ground
            // that costs more between it and the second point, which lies on
            // ordinary ground: it heads straight for it, as with no cost area
            // on the mesh, and the rest of the route, whole, follows.
            let mut straight = vec![here];
            straight.extend_from_slice(&route.points[1..]);
            straight.push(spot);
            straight.dedup();
            assert_eq!(points, straight, "{here:?}");
        }
    }

    #[test]
    fn a_member_inside_one_cost_area_does_not_cross_a_dearer_one_inside_it() {
        // A 4000 area of 20 m, with an 8000 area of 6 m in the middle of it.
        // The route goes round the outer one; a member in the ring between
        // them sees the second point, at a corner of the outer area, along a
        // line that goes through the inner one, and takes a way of its own.
        let mut mesh = field(1000, false);
        let shape = |x0, y0, x1, y1| [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
        let outer = shape(40_000, 40_000, 60_000, 60_000);
        mesh.add_obstacle(&outer, ObstacleKind::Costly(4000))
            .unwrap();
        let inner = shape(47_000, 47_000, 53_000, 53_000);
        mesh.add_obstacle(&inner, ObstacleKind::Costly(8000))
            .unwrap();
        let route = mesh
            .find_path(p(20_000, 50_000), p(80_000, 50_000), 0)
            .unwrap();
        assert_eq!(route.points.len(), 4, "{:?}", route.points);
        let (ahead, spot) = (route.points[1], p(81_000, 50_000));
        let in_the_inner =
            |q: Point| (47_002..=52_998).contains(&q.x) && (47_002..=52_998).contains(&q.y);
        let enters_the_inner = |points: &[Point]| {
            points.windows(2).any(|leg| {
                let steps = (crate::geom::dist(leg[0], leg[1]) / 50).max(1);
                (0..=steps).any(|k| {
                    let along = |a: Coord, b: Coord| a + (i64::from(b - a) * k / steps) as Coord;
                    in_the_inner(p(along(leg[0].x, leg[1].x), along(leg[0].y, leg[1].y)))
                })
            })
        };
        // On the far side of the inner area from the second point.
        let here = p(
            100_000 - ahead.x + if ahead.x < 50_000 { -1_000 } else { 1_000 },
            100_000 - ahead.y + if ahead.y < 50_000 { -1_000 } else { 1_000 },
        );
        let at = standing(&mesh, here);
        assert_eq!(mesh.cost_at(at), Some(4000), "{here:?}");
        assert!(mesh.line_of_sight(at, ahead).is_some());
        assert!(enters_the_inner(&[here, ahead]));
        let follow = member_route(&mesh, at, &route, spot);
        let points = follow.points();
        assert_eq!(points[0], here);
        assert!(points.len() > route.points.len() + 1, "{points:?}");
        assert!(!enters_the_inner(points), "{points:?}");
        // From inside the inner area itself the member sees the second point:
        // it steps down onto the ring and out, never up.
        let deep = standing(&mesh, p(50_000, 50_000));
        assert_eq!(mesh.cost_at(deep), Some(8000));
        let follow = member_route(&mesh, deep, &route, spot);
        let mut straight = vec![p(50_000, 50_000)];
        straight.extend_from_slice(&route.points[1..]);
        straight.push(spot);
        assert_eq!(follow.points(), straight);
    }

    #[test]
    fn a_member_that_cannot_see_the_second_point_still_goes_to_the_start_of_the_route() {
        // A wall between the member and the second point, and a cost area as
        // well: only the sight over any ground says whether the start comes first.
        let mesh = field(5000, true);
        let (start, goal) = (p(20_000, 50_000), p(95_000, 50_000));
        let route = mesh.find_path(start, goal, 0).unwrap();
        let ahead = route.points[1];
        let spot = p(96_000, 50_000);
        let here = p(92_000, 50_000);
        let at = standing(&mesh, here);
        assert!(mesh.line_of_sight(at, ahead).is_none());
        let follow = member_route(&mesh, at, &route, spot);
        let points = follow.points();
        assert_eq!(points[0], here);
        assert!(points.contains(&start), "{points:?}");
        assert_eq!(points[points.len() - 1], spot);
    }

    #[test]
    fn with_no_cost_area_a_member_goes_where_it_always_did() {
        // Nothing laid, so the sight over ordinary ground is the sight.
        let mesh = field(1000, true);
        let (start, goal) = (p(20_000, 50_000), p(95_000, 50_000));
        let route = mesh.find_path(start, goal, 0).unwrap();
        let spot = p(96_000, 50_000);
        for here in [p(30_000, 20_000), p(92_000, 50_000), p(50_000, 50_000)] {
            let at = standing(&mesh, here);
            let seen = route
                .points
                .get(1)
                .is_some_and(|&ahead| mesh.line_of_sight(at, ahead).is_some());
            let follow = member_route(&mesh, at, &route, spot);
            let points = follow.points();
            assert_eq!(points[0], here);
            assert_eq!(points[points.len() - 1], spot);
            // Seen: at, then the route's points after the first, then the spot.
            // Not seen: by way of the start.
            let mut straight = vec![here];
            straight.extend_from_slice(&route.points[1..]);
            straight.push(spot);
            assert_eq!(points == straight, seen, "{here:?}: {points:?}");
        }
    }

    /// Two halves of a 100 m square side by side, as two polygons. The left
    /// half is polygon `left` and the right half is the other one.
    fn halves(left: u32) -> NavMesh {
        let corners = [
            p(0, 0),
            p(50_000, 0),
            p(100_000, 0),
            p(0, 100_000),
            p(50_000, 100_000),
            p(100_000, 100_000),
        ];
        let (l, r) = ([0, 1, 4, 3], [1, 2, 5, 4]);
        let polygons = if left == 0 { [l, r] } else { [r, l] };
        NavMesh::from_polygons(&corners, &polygons).unwrap()
    }

    #[test]
    fn a_route_from_another_mesh_does_not_name_the_start_by_a_polygon_that_is_other_ground() {
        // The members' mesh has the left half as polygon 0 and the right half
        // as polygon 1. The route was found on another mesh of the same ground,
        // where the halves are the other way round: the start, on the left, is
        // in polygon 1 there, and the route's corridor begins with polygon 1.
        let own = {
            let mut mesh = halves(0);
            let shape = |x0, y0, x1, y1| [p(x0, y0), p(x1, y0), p(x1, y1), p(x0, y1)];
            // A wall on the left, between the member and the route's start,
            // 1 m thick and from 40 m to 55 m up, and a wall on the right,
            // across the way from the member to the route's second point.
            let near = shape(30_000, 40_000, 31_000, 55_000);
            mesh.add_obstacle(&near, ObstacleKind::Blocked).unwrap();
            let far = shape(60_000, 30_000, 61_000, 70_000);
            mesh.add_obstacle(&far, ObstacleKind::Blocked).unwrap();
            mesh
        };
        let other = halves(1);
        let (start, goal, spot) = (p(20_000, 50_000), p(90_000, 50_000), p(91_000, 50_000));
        let route = other.find_path(start, goal, 0).unwrap();
        assert_eq!(route.points, [start, goal]);
        assert_eq!(route.corridor.first(), Some(&PolyId(1)));

        // Polygon 1 is a polygon of the members' mesh, but the start is not
        // in it: it is in polygon 0.
        assert!(PolyId(1).index() < own.polygon_count());
        assert!(!own.contains(PolyId(1), start));
        assert!(own.contains(PolyId(0), start));
        // Before: the member's route began with that polygon and the start,
        // `find_path_between` was given a place that is not on its polygon and
        // found no way, and the member kept to the one point it was at and
        // headed straight for the second point, `goal`, behind the right
        // wall, where it would stand until it said `Stalled`.
        let off = Location {
            poly: PolyId(1),
            point: start,
        };
        assert!(
            own.find_path_between(standing(&own, p(40_000, 50_000)), off)
                .is_none()
        );

        // Worked out by hand. The member stands at (40 m, 50 m), on the left
        // half, and cannot see `goal` for the right wall. The start is 20 m
        // to its left, and the left wall, from (30 m, 40 m) to (31 m, 55 m),
        // is across the way. The shortest way is over the top of the wall:
        // pulled tight, it bends at the wall's top right corner, (31 m, 55 m),
        // and top left corner, (30 m, 55 m), and ends at the start. Under the
        // wall it is longer, as the wall reaches down to 40 m. Then the
        // route's points after the first, `goal`, and the spot.
        let here = p(40_000, 50_000);
        let at = standing(&own, here);
        assert!(own.line_of_sight(at, goal).is_none());
        let follow = member_route(&own, at, &route, spot);
        assert_eq!(
            follow.points(),
            [
                here,
                p(31_000, 55_000),
                p(30_000, 55_000),
                start,
                goal,
                spot
            ]
        );
    }

    /// Where the spots of the tests of `keep` are centred: clear ground of
    /// `field(1000, false)`, with room for 32 steps of 1.2 m each way.
    const MIDDLE: Point = Point::new(50_000, 50_000);

    /// The points of the spots round `MIDDLE`, 1.2 m apart.
    fn points(spots: &[Location]) -> Vec<Point> {
        spots.iter().map(|spot| spot.point).collect()
    }

    #[test]
    fn a_keep_that_takes_every_place_gives_the_spots_of_spots_round() {
        let mesh = field(1000, true);
        let from = standing(&mesh, p(10_000, 10_000));
        // In the open, and by the wall, which hides places from the centre.
        for goal in [MIDDLE, p(84_000, 50_000)] {
            for count in [1, 5, 40] {
                let today = mesh.spots_round(from, goal, count, 1_200);
                assert_eq!(today.len(), count);
                assert_eq!(
                    mesh.spots_round_where(from, goal, count, 1_200, |_| true),
                    today
                );
                assert_eq!(
                    mesh.spots_round_at_where(today[0], count, 1_200, |_| true),
                    mesh.spots_round_at(today[0], count, 1_200)
                );
            }
        }
        // The first five in the order of the lattice: the centre, and south,
        // west, east and north of it.
        let five = mesh.spots_round_where(from, MIDDLE, 5, 1_200, |_| true);
        assert_eq!(
            points(&five),
            [
                MIDDLE,
                p(50_000, 48_800),
                p(48_800, 50_000),
                p(51_200, 50_000),
                p(50_000, 51_200)
            ]
        );
    }

    #[test]
    fn a_place_that_keep_refuses_is_left_out_and_the_rest_keep_their_order() {
        // The centre and the place west of it are refused, so the centre of the
        // lattice stays where it was: the four spots are the next four of the
        // six places of `spots_round`.
        let mesh = field(1000, false);
        let from = standing(&mesh, p(10_000, 10_000));
        let six = points(&mesh.spots_round(from, MIDDLE, 6, 1_200));
        let refused = [MIDDLE, p(48_800, 50_000)];
        let mut asked = Vec::new();
        let spots = mesh.spots_round_where(from, MIDDLE, 4, 1_200, |place| {
            asked.push(place.point);
            !refused.contains(&place.point)
        });
        let kept: Vec<Point> = six
            .iter()
            .copied()
            .filter(|point| !refused.contains(point))
            .collect();
        assert_eq!(points(&spots), kept);
        // Each place was asked once, in that order, and none after the last
        // that was needed.
        assert_eq!(asked, six);
    }

    #[test]
    fn keep_is_asked_once_of_each_place_in_sight_until_there_are_enough() {
        // By the wall, with a keep that refuses all: it is asked of each place
        // that `spots_round_at` would give, and of no other, in that order.
        let mesh = field(1000, true);
        let from = standing(&mesh, p(10_000, 10_000));
        let goal = p(84_000, 50_000);
        let mut asked = Vec::new();
        let none = mesh.spots_round_where(from, goal, 3, 1_200, |place| {
            asked.push(place);
            false
        });
        assert!(none.is_empty());
        let all = mesh.spots_round(from, goal, 10_000, 1_200);
        assert_eq!(asked, all);
        // Hidden places were not asked.
        assert!(
            all.iter().all(|spot| spot.point.x < 85_000
                || spot.point.y < 40_000
                || spot.point.y > 60_000)
        );
        // No spots are wanted, or there is no centre, or the centre is on no
        // ground: it is not asked at all.
        let never = |_| -> bool { panic!("keep was asked") };
        assert!(
            mesh.spots_round_where(from, goal, 0, 1_200, never)
                .is_empty()
        );
        let off = Location {
            poly: PolyId(0),
            point: p(-5_000, 0),
        };
        assert!(
            mesh.spots_round_where(off, goal, 3, 1_200, never)
                .is_empty()
        );
        assert!(mesh.spots_round_at_where(off, 3, 1_200, never).is_empty());
    }

    #[test]
    fn a_keep_that_refuses_most_places_gets_fewer_spots_than_were_asked_for() {
        // Open ground with room for 32 steps each way: a disc of 3,209 places.
        let mesh = field(1000, false);
        let from = standing(&mesh, p(10_000, 10_000));
        let all = mesh.spots_round_where(from, MIDDLE, 10_000, 1_200, |_| true);
        assert_eq!(all.len(), 3_209);
        // Kept only 32 steps out, north, south, east or west: four places, and
        // the search stops there.
        let far = 32 * 1_200;
        let spots = mesh.spots_round_where(from, MIDDLE, 10, 1_200, |place| {
            (place.point.x - MIDDLE.x).abs() == far || (place.point.y - MIDDLE.y).abs() == far
        });
        assert_eq!(
            points(&spots),
            [
                p(50_000, 50_000 - far),
                p(50_000 - far, 50_000),
                p(50_000 + far, 50_000),
                p(50_000, 50_000 + far)
            ]
        );
    }

    #[test]
    fn a_walk_is_its_length_in_micrometres_rounded_down() {
        assert_eq!(walk(p(0, 0), p(3, 4)), 5000);
        assert_eq!(walk(p(7, 7), p(7, 7)), 0);
        // The square root of 2 is 1.41421356..., so a millimetre across and up
        // is 1414 micrometres.
        assert_eq!(walk(p(0, 0), p(1, 1)), 1414);
        assert_eq!(walk(p(-5, 2), p(5, 2)), 10_000);
        // The longest walk there is: across the whole range of coordinates.
        let far = COORD_LIMIT;
        assert_eq!(walk(p(-far, -far), p(far, far)), 1_518_500_249_988);
    }

    #[test]
    fn no_units_need_no_spots_and_one_unit_takes_the_nearest() {
        assert_eq!(assign(&[], &[]), Vec::<usize>::new());
        assert_eq!(assign(&[], &[p(1, 1)]), Vec::<usize>::new());
        assert_eq!(assign(&[p(0, 0)], &[p(50, 0), p(10, 0), p(30, 0)]), [1]);
    }

    #[test]
    #[should_panic(expected = "needs a spot for every unit, but was given 2 units and 1 spots")]
    fn too_few_spots_is_a_mistake() {
        assign(&[p(0, 0), p(1, 1)], &[p(2, 2)]);
    }

    #[test]
    fn of_two_answers_with_one_total_the_lower_unit_need_not_take_the_lower_spot() {
        let units = [p(0, 1000), p(1000, 0)];
        let spots = [p(2000, 2000), p(0, 0)];
        assert_eq!(
            walk(units[0], spots[0]) + walk(units[1], spots[1]),
            3_236_067
        );
        assert_eq!(
            walk(units[0], spots[1]) + walk(units[1], spots[0]),
            3_236_067
        );
        assert_eq!(assign(&units, &spots), [1, 0]);
    }

    /// The Hungarian method as the textbooks give it, which changes every
    /// potential and every reach after each spot that it settles: the reference
    /// that [`least_total`] is held to. It takes costs whose totals stay well
    /// below a quarter of the greatest `i64`.
    fn textbook(n: usize, m: usize, cost: &[i64]) -> Vec<usize> {
        const FAR: i64 = i64::MAX / 4;
        // Row `i` and column `j` are counted from 1 in the arrays, so that 0
        // can stand for "none".
        let mut unit_potential = vec![0_i64; n + 1];
        let mut spot_potential = vec![0_i64; m + 1];
        let mut holder = vec![0_usize; m + 1];
        let mut before = vec![0_usize; m + 1];
        let mut reach = vec![FAR; m + 1];
        let mut seen = vec![false; m + 1];
        for unit in 1..=n {
            holder[0] = unit;
            let mut spot = 0;
            reach.fill(FAR);
            seen.fill(false);
            loop {
                seen[spot] = true;
                let current = holder[spot];
                let row = &cost[(current - 1) * m..current * m];
                let (mut delta, mut next) = (FAR, 0);
                for j in 1..=m {
                    if seen[j] {
                        continue;
                    }
                    let slack = row[j - 1] - unit_potential[current] - spot_potential[j];
                    if slack < reach[j] {
                        reach[j] = slack;
                        before[j] = spot;
                    }
                    if reach[j] < delta {
                        delta = reach[j];
                        next = j;
                    }
                }
                for j in 0..=m {
                    if seen[j] {
                        unit_potential[holder[j]] += delta;
                        spot_potential[j] -= delta;
                    } else {
                        reach[j] -= delta;
                    }
                }
                spot = next;
                if holder[spot] == 0 {
                    break;
                }
            }
            while spot != 0 {
                let back = before[spot];
                holder[spot] = holder[back];
                spot = back;
            }
        }
        let mut spot_of = vec![0; n];
        for j in 1..=m {
            if holder[j] != 0 {
                spot_of[holder[j] - 1] = j - 1;
            }
        }
        spot_of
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

        /// A number from 0 to `n - 1`.
        fn index(&mut self, n: usize) -> usize {
            self.below(n as u64) as usize
        }

        /// `count` different points of a square lattice of `side` points a
        /// side, `step` apart, from `corner`.
        fn lattice(&mut self, count: usize, side: usize, step: Coord, corner: Point) -> Vec<Point> {
            let mut places: Vec<usize> = (0..side * side).collect();
            for i in 0..count {
                let j = i + self.index(places.len() - i);
                places.swap(i, j);
            }
            places[..count]
                .iter()
                .map(|&k| {
                    p(
                        corner.x + (k % side) as Coord * step,
                        corner.y + (k / side) as Coord * step,
                    )
                })
                .collect()
        }

        /// `count` points of that lattice, any of them more than once.
        fn scatter(&mut self, count: usize, side: usize, step: Coord, corner: Point) -> Vec<Point> {
            (0..count)
                .map(|_| {
                    p(
                        corner.x + self.index(side) as Coord * step,
                        corner.y + self.index(side) as Coord * step,
                    )
                })
                .collect()
        }
    }

    /// Holds [`least_total`] and [`assign`] to the textbook form for `units`
    /// and `spots`, and says whether the walks were searched in 32 bits.
    fn same_as_the_textbook(units: &[Point], spots: &[Point]) -> bool {
        let (n, m) = (units.len(), spots.len());
        let cost: Vec<i64> = units
            .iter()
            .flat_map(|&unit| spots.iter().map(move |&spot| walk(unit, spot)))
            .collect();
        let mut expected = textbook(n, m, &cost);
        assert_eq!(least_total(n, m, &cost), expected, "{units:?} to {spots:?}");
        uncross(units, spots, &mut expected);
        assert_eq!(assign(units, spots), expected, "{units:?} to {spots:?}");
        let smallest = cost.iter().copied().min().unwrap_or(0);
        let largest = cost.iter().copied().max().unwrap_or(0);
        narrowed(&cost, smallest, largest).is_some()
    }

    #[test]
    fn the_search_gives_the_answers_of_the_textbook_form_where_ties_are_many() {
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
        for case in 0..3000 {
            // Mostly a few units, and now and then some tens of them.
            let n = if case % 50 == 0 {
                20 + rng.index(30)
            } else {
                1 + rng.index(8)
            };
            let m = n + rng.index(4);
            let step = [1, 1000, 1200][rng.index(3)];
            // Room for the spots, and not much more.
            let side = (2..).find(|s| s * s >= m).unwrap() + rng.index(2);
            let corner = p(-3 * step, 5 * step);
            let mut spots = rng.lattice(m, side, step, corner);
            let units = match case % 5 {
                // Anywhere on the lattice of the spots, more than one to a
                // point.
                0 => rng.scatter(n, side, step, corner),
                // Each on a spot of its own.
                1 => {
                    let mut units = spots[..n].to_vec();
                    units.rotate_left(rng.index(n));
                    units.reverse();
                    units
                }
                // All on one or two points.
                2 => {
                    let two = rng.scatter(2, side, step, corner);
                    (0..n).map(|_| two[rng.index(2)]).collect()
                }
                // Everyone on one line.
                3 => {
                    spots = (0..m as Coord).map(|k| p(k * step, 0)).collect();
                    let places = rng.index(m + 2) + 1;
                    (0..n)
                        .map(|_| p(rng.index(places) as Coord * step, 0))
                        .collect()
                }
                // Units on a line, spots in pairs on the two sides of it.
                _ => {
                    spots = (0..m as Coord)
                        .map(|k| p(k / 2 * step, if k % 2 == 0 { step } else { -step }))
                        .collect();
                    (0..n)
                        .map(|_| p(rng.index(m / 2 + 1) as Coord * step, 0))
                        .collect()
                }
            };
            // The lattice is small, so the walks are close together.
            assert!(same_as_the_textbook(&units, &spots), "case {case}");
        }
    }

    #[test]
    fn the_search_gives_the_answers_of_the_textbook_form_far_off_and_wide_apart() {
        let mut rng = Rng(0x2545_F491_4F6C_DD1D);
        let far = COORD_LIMIT;
        let (mut narrow, mut wide) = (0, 0);
        for case in 0..1200 {
            let n = 1 + rng.index(if case % 50 == 0 { 40 } else { 8 });
            let m = n + rng.index(4);
            let side = (2..).find(|s| s * s >= m).unwrap() + rng.index(2);
            let span = |step: Coord| (side as Coord - 1) * step;
            let (units, spots) = match case % 4 {
                // A lattice in a corner of the range.
                0 => {
                    let step = 1000;
                    let edge = |high: bool| if high { far - span(step) } else { -far };
                    let corner = p(edge(rng.index(2) == 0), edge(rng.index(2) == 0));
                    let units = rng.scatter(n, side, step, corner);
                    (units, rng.lattice(m, side, step, corner))
                }
                // Units in one corner of the range, or in both, and spots in
                // the other: walks of up to the whole range.
                1 => {
                    let step = 1000;
                    let low = p(-far, -far);
                    let high = p(far - span(step), far - span(step));
                    let mut units = rng.scatter(n, side, step, low);
                    for unit in units.iter_mut() {
                        if rng.index(3) == 0 {
                            *unit = rng.scatter(1, side, step, high)[0];
                        }
                    }
                    (units, rng.lattice(m, side, step, high))
                }
                // A lattice with 100 km between its points.
                2 => {
                    let step = 100_000_000;
                    let corner = p(-2 * step, -2 * step);
                    let units = rng.scatter(n, side, step, corner);
                    (units, rng.lattice(m, side, step, corner))
                }
                // Lattices about as wide as 32 bits hold, on both sides of
                // that.
                _ => {
                    let step = 60_000_000 + rng.index(200_000_000) as Coord;
                    let step = step / side as Coord;
                    let corner = p(far - span(step), -far);
                    let units = rng.scatter(n, side, step, corner);
                    (units, rng.lattice(m, side, step, corner))
                }
            };
            if same_as_the_textbook(&units, &spots) {
                narrow += 1;
            } else {
                wide += 1;
            }
        }
        assert!(narrow > 300 && wide > 300, "{narrow} narrow, {wide} wide");
    }

    /// Costs of `n` units for `n` spots, all 0 or `top`, by kind: every unit
    /// wants the first spot; or the first two; or each pair of units one
    /// spot; or each unit a spot and the next, and the last unit the first
    /// spot only, so that the last search walks the whole chain.
    fn wanted(kind: usize, n: usize, top: i64) -> Vec<i64> {
        (0..n * n)
            .map(|k| {
                let (unit, spot) = (k / n, k % n);
                let cheap = match kind {
                    0 => spot == 0,
                    1 => spot < 2,
                    2 => spot == unit / 2,
                    _ if unit + 1 == n => spot == 0,
                    _ => spot == unit || spot == unit + 1,
                };
                if cheap { 0 } else { top }
            })
            .collect()
    }

    /// Four units whose last search tries a way of three times `top`, the
    /// longest that any search can try. The first unit ends with no potential
    /// and the first spot with `-top`.
    fn three_times_the_top(top: i64) -> Vec<i64> {
        let t = top;
        [[t, 0, t, t], [0, t, t, t], [0, t, t, t], [t, t, t, t]].concat()
    }

    #[test]
    fn costs_at_the_edge_of_32_bits_give_the_answers_of_the_textbook_form() {
        // The widest costs that are searched in 32 bits, and one more, which
        // is searched in 64. The overflow checks of the test build are on.
        let narrow = NARROW - 1;
        let fits = |cost: &[i64]| {
            let smallest = cost.iter().copied().min().unwrap();
            let largest = cost.iter().copied().max().unwrap();
            narrowed(cost, smallest, largest).is_some()
        };
        let mut rng = Rng(0x9E37_79B9_7F4A_7C15);
        for top in [narrow, narrow + 1] {
            let mut cases = vec![(4, 4, three_times_the_top(top))];
            for n in [2, 3, 40, 101] {
                for kind in 0..4 {
                    cases.push((n, n, wanted(kind, n, top)));
                }
            }
            for case in 0..300 {
                let n = 2 + rng.index(if case % 20 == 0 { 60 } else { 8 });
                let m = n + rng.index(3);
                // All at the top or at the bottom, a few at the bottom; and
                // some a step from either.
                let cost: Vec<i64> = (0..n * m)
                    .map(|_| match rng.index(n + 4) {
                        0 => 0,
                        1 if case % 2 == 0 => 1,
                        2 if case % 2 == 0 => top - 1,
                        _ => top,
                    })
                    .collect();
                cases.push((n, m, cost));
            }
            for (n, m, mut cost) in cases {
                // Both ends of the range, so that it is exactly `top`.
                if !cost.contains(&0) {
                    cost[0] = 0;
                }
                if !cost.contains(&top) {
                    cost[n * m - 1] = top;
                }
                assert_eq!(fits(&cost), top == narrow, "{n} units, top {top}");
                let expected = textbook(n, m, &cost);
                assert_eq!(least_total(n, m, &cost), expected, "{cost:?}");
                // The same costs far above 0.
                let moved: Vec<i64> = cost.iter().map(|&c| c + (1 << 40)).collect();
                assert_eq!(fits(&moved), top == narrow);
                assert_eq!(least_total(n, m, &moved), expected, "{cost:?}");
            }
        }
        // The widest costs taken at all. They are too wide for the textbook
        // form as it is written here, but to make every cost so many times
        // larger changes no comparison, so the answers are those of the narrow
        // costs.
        let widest = i64::MAX / 3;
        assert_eq!(
            least_total(4, 4, &three_times_the_top(widest)),
            [1, 0, 2, 3]
        );
        assert_eq!(textbook(4, 4, &three_times_the_top(narrow)), [1, 0, 2, 3]);
        for n in [2, 3, 40, 101] {
            for kind in 0..4 {
                assert_eq!(
                    least_total(n, n, &wanted(kind, n, widest)),
                    textbook(n, n, &wanted(kind, n, narrow)),
                    "{n} units, kind {kind}"
                );
            }
        }
    }

    #[test]
    fn units_on_the_same_point_take_spots_in_index_order() {
        let spots = [p(10, 0), p(20, 0), p(30, 0)];
        assert_eq!(assign(&[p(0, 0); 3], &spots), [0, 1, 2]);
        // And with a spot to spare, the nearest two.
        assert_eq!(
            assign(&[p(0, 0); 2], &[p(30, 0), p(10, 0), p(20, 0)]),
            [1, 2]
        );
    }

    #[test]
    fn walks_that_touch_end_to_end_are_not_swapped() {
        // All on a line: the walks overlap, and swapping makes no difference.
        assert!(!swapping_is_shorter(
            p(0, 0),
            p(2000, 0),
            p(1000, 0),
            p(3000, 0)
        ));
        // Two units on one point.
        assert!(!swapping_is_shorter(p(0, 0), p(9, 9), p(0, 0), p(9, 0)));
        // Two walks to the same spot.
        assert!(!swapping_is_shorter(p(0, 0), p(9, 9), p(0, 9), p(9, 9)));
        // A walk that ends on another's route: shorter to hand it that
        // route's end... no: the total is the same either way.
        assert!(!swapping_is_shorter(p(0, 0), p(5, 0), p(10, 0), p(5, 0)));
    }

    #[test]
    fn walks_that_cross_are_swapped_and_walks_that_do_not_are_left() {
        assert!(swapping_is_shorter(p(0, 0), p(10, 10), p(0, 10), p(10, 0)));
        assert!(!swapping_is_shorter(p(0, 0), p(10, 0), p(0, 10), p(10, 10)));
        // A walk that ends on the middle of another is not a cross, but the
        // swap is shorter all the same: one unit stands on the other's way.
        assert!(swapping_is_shorter(p(0, 0), p(10, 0), p(5, 5), p(5, 0)));
        // Collinear and overlapping, the walks going opposite ways: a swap
        // gives two short walks for two long ones.
        assert!(swapping_is_shorter(p(0, 0), p(10, 0), p(8, 0), p(2, 0)));
    }

    /// A member's route on a mesh with heights, from the plaza of the platform
    /// scene to spots at its top, and the same where there are none.
    mod with_heights {
        use super::super::member_route;
        use super::p;
        use crate::follow::{Follow, FollowSettings};
        use crate::mesh::{Location, PolyId};
        use crate::motion::tests::platform;

        fn on(poly: u32, x: i32, y: i32) -> Location {
            Location {
                poly: PolyId(poly),
                point: p(x, y),
            }
        }

        fn follow_to(spot: Location, with_heights: bool) -> Follow {
            let mesh = platform(true);
            let from = on(1, 35_000, 2_000);
            let route = mesh.find_path_between(from, on(5, 30_000, 10_000)).unwrap();
            assert_eq!(route.heights, [0, 0, 0, 6_000]);
            let route = if with_heights {
                route
            } else {
                crate::path::Path {
                    heights: Vec::new(),
                    ..route
                }
            };
            let gap = FollowSettings::default().level_gap;
            let at = on(1, 33_000, 3_000);
            member_route(&mesh, at, &route, spot, gap)
        }

        #[test]
        fn a_member_keeps_the_heights_of_the_ground_it_walks_over() {
            // The member stands on the plaza, sees the route's second point,
            // and walks the route's points after the first and then its spot,
            // on the platform.
            let spot = on(5, 31_000, 10_000);
            let follow = follow_to(spot, true);
            assert_eq!(
                follow.points(),
                [
                    p(33_000, 3_000),
                    p(10_000, 8_000),
                    p(10_000, 9_000),
                    p(30_000, 10_000),
                    p(31_000, 10_000)
                ]
            );
            assert_eq!(follow.heights(), [0, 0, 0, 6_000, 6_000]);
        }

        #[test]
        fn a_spot_under_the_goal_is_a_place_of_its_own() {
            // The spot is on the plaza under the goal: the same point, 6 m
            // lower. The two places are two places in a row, and both stay.
            let spot = on(3, 30_000, 10_000);
            let follow = follow_to(spot, true);
            let n = follow.points().len();
            assert_eq!(follow.points()[n - 2..], [p(30_000, 10_000); 2]);
            assert_eq!(follow.heights()[n - 2..], [6_000, 0]);
        }

        #[test]
        fn a_spot_on_a_polygon_the_mesh_does_not_have_takes_the_last_height_of_the_route() {
            let spot = on(99, 31_000, 10_000);
            let follow = follow_to(spot, true);
            assert_eq!(follow.heights().last(), Some(&6_000));
        }

        #[test]
        fn a_route_with_no_heights_gives_a_member_that_goes_by_the_plan() {
            let spot = on(3, 30_000, 10_000);
            let follow = follow_to(spot, false);
            assert!(follow.heights().is_empty());
            // The goal and the spot are one point, and one place.
            assert_eq!(follow.points().last(), Some(&p(30_000, 10_000)));
            assert_eq!(
                follow
                    .points()
                    .iter()
                    .filter(|&&q| q == p(30_000, 10_000))
                    .count(),
                1
            );
        }
    }
}
